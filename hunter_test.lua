-- ============================================================================
-- hunter_test.lua (v3) — Fast Pursuit + Zero-Orbit Hover + Smart Obstacle Brake
-- Fixed from test #2:
--   1. Zero-orbit braking: uses real autopilot sqrt braking curve
--      v = sqrt(2 * a_brake * dist) + adaptive tilt limit (up to ~16 deg when
--      chasing far, smoothly drops to v7's dead-still ~7 deg when close!).
--   2. Smart obstacle avoidance accounting for drone size (3x3x2) & speed:
--      - Reaction distance scales with speed: 6.5 + speed * 1.2 blocks
--      - Automatically BRAKES horizontal speed when obstacle is ahead while
--        climbing +4 blocks over it!
--      - Fast terrain-following climb if bottom Lidar sees rising ground.
--
-- Connections on UAV computer:
--   bottom   : Bottom Lidar (altitude AGL)
--   right    : Front Lidar (obstacle avoidance, faces forward)
--   Signal 2 : Signal Port -> Front Aviation Radar (Create Radar)
--   Signal 3 : Signal Port -> Back Aviation Radar (Create Radar)
--
-- Controls:
--   Space / Shift : +1m / -1m target height
--   P             : toggle Patrol / Hold Home
--   L             : smooth landing (bottom Lidar)
--   X / Ctrl+T    : immediate stop (thrusters.release)
-- ============================================================================

local RADAR_FRONT_PIN = 2
local RADAR_BACK_PIN  = 3

local TARGET_AGL      = 10.0  -- cruise/follow height above ground/player
local PATROL_RADIUS   = 20.0  -- patrol circle radius around takeoff (blocks)
local PATROL_SPEED    = 3.5   -- patrol cruise speed (m/s)
local CHASE_SPEED     = 8.5   -- fast pursuit speed (faster than 5.6 m/s sprint)
local BRAKE_DECEL     = 1.4   -- smooth sqrt braking decel (prevents overshoot!)
local STANDOFF_DIST   = 4.5   -- horizontal standoff distance from player
local LOST_TIMEOUT    = 5.0   -- seconds without radar lock before resuming patrol
local DRONE_MARGIN    = 4.0   -- vertical clearance margin for drone body size
local MAX_CLIMB_VEL   = 3.5
local LAND_SPEED      = 0.65
local TOUCHDOWN_DIST  = 1.25
local MAX_LOG_TICKS   = 400   -- 40 seconds of full 10 Hz telemetry -> hunter.log

-- Attitude PID (v7 calibrated for 10 Hz)
local KP_TILT    = 52.0
local KD_TILT    = 30.0
local KP_YAW     = 22.0
local KD_YAW     = 16.0
local MAX_TORQUE = 28.0

-- Altitude & Horizontal Velocity PID
local KP_ALT     = 1.3
local KD_ALT     = 2.2
local KI_ALT     = 0.30
local KV_Z       = 2.4   -- direct RCS axis (local Z)
local KV_X       = 1.65  -- tilt axis (local X): smooth, zero oscillation
local MAX_TILT_HOVER = 1.4  -- ~7 deg when hovering close (v7 dead-still!)
local MAX_TILT_CHASE = 3.2  -- ~16 deg when chasing far
local MAX_Z_A        = 5.0

-- ---------- API Check ----------
if not ship or not thrusters then
  error("Missing 'ship' or 'thrusters' API (Create: Propulsion).")
end
if not ship.isOnShip() then
  error("UAV is not assembled as a ship.")
end

local rawList = thrusters.list()
if #rawList == 0 then
  error("thrusters.list() is empty!")
end

-- ---------- Zero-Tick Lua 16-Nozzle RCS Solver ----------
local nozzles  = {}
local W_FORCE  = 1.0
local W_TORQUE = 16.0
local REG_U    = 1e-4

for _, t in ipairs(rawList) do
  local d = t.direction or { x = 0, y = 0, z = 0 }
  local q = t.torque    or { x = 0, y = 0, z = 0 }
  local a1, a2, a3 = d.x or 0, d.y or 0, d.z or 0
  local a4, a5, a6 = q.x or 0, q.y or 0, q.z or 0
  local denom = W_FORCE * (a1*a1 + a2*a2 + a3*a3)
              + W_TORQUE * (a4*a4 + a5*a5 + a6*a6)
              + REG_U
  nozzles[#nozzles + 1] = {
    id = t.id,
    maxT = tonumber(t.maxThrust) or 120.0,
    a1 = a1, a2 = a2, a3 = a3,
    a4 = a4, a5 = a5, a6 = a6,
    invD = 1.0 / denom,
    u = 0.0,
  }
end

local function solveNozzles(fx, fy, fz, tx, ty, tz)
  local r1, r2, r3 = -fx, -fy, -fz
  local r4, r5, r6 = -tx, -ty, -tz

  for i = 1, #nozzles do
    local n = nozzles[i]
    local u = n.u
    if u > 0 then
      r1 = r1 + n.a1 * u; r2 = r2 + n.a2 * u; r3 = r3 + n.a3 * u
      r4 = r4 + n.a4 * u; r5 = r5 + n.a5 * u; r6 = r6 + n.a6 * u
    end
  end

  for _ = 1, 18 do
    for i = 1, #nozzles do
      local n = nozzles[i]
      local grad = W_FORCE * (n.a1*r1 + n.a2*r2 + n.a3*r3)
                 + W_TORQUE * (n.a4*r4 + n.a5*r5 + n.a6*r6)
                 + REG_U * n.u
      local uNew = n.u - grad * n.invD
      if uNew < 0 then uNew = 0 elseif uNew > n.maxT then uNew = n.maxT end
      local du = uNew - n.u
      if du ~= 0 then
        n.u = uNew
        r1 = r1 + n.a1 * du; r2 = r2 + n.a2 * du; r3 = r3 + n.a3 * du
        r4 = r4 + n.a4 * du; r5 = r5 + n.a5 * du; r6 = r6 + n.a6 * du
      end
    end
  end

  local out = {}
  for i = 1, #nozzles do
    out[nozzles[i].id] = nozzles[i].u
  end
  return out
end

-- ---------- Peripherals ----------
local lidarDown  = peripheral.wrap("bottom")
local lidarFront = peripheral.wrap("right")

-- ---------- Persistent Telemetry Logger (hunter.log) ----------
local logFile = fs.open("hunter.log", "w")
local function logLine(s)
  if logFile then logFile.writeLine(s) end
end

local function readLidar(lidar)
  if not lidar or not lidar.raycast then return nil end
  local ok, hit = pcall(lidar.raycast)
  if ok and type(hit) == "table" then
    return hit.distance or hit.dist
  end
  return nil
end

-- Scan both aviation radars (Signal 2 & Signal 3) and return closest PLAYER
local function findNearestPlayer(myPos)
  if not cee then return nil, 0 end
  local best = nil
  local bestDistSq = math.huge
  local radarCount = 0

  for _, pin in ipairs({ RADAR_FRONT_PIN, RADAR_BACK_PIN }) do
    if cee.hasPeripheral(pin) then
      local radar = cee.getPeripheral(pin)
      if radar and radar.getTracks then
        radarCount = radarCount + 1
        local ok, tracks = pcall(radar.getTracks)
        if ok and type(tracks) == "table" then
          for _, t in ipairs(tracks) do
            local cat = string.upper(tostring(t.category or ""))
            local et  = string.lower(tostring(t.entityType or ""))
            local isPlayer = (cat == "PLAYER") or (et == "minecraft:player")
            if isPlayer and t.position then
              local dx = (t.position.x or 0) - myPos.x
              local dy = (t.position.y or 0) - myPos.y
              local dz = (t.position.z or 0) - myPos.z
              local d2 = dx*dx + dy*dy + dz*dz
              if d2 < bestDistSq then
                bestDistSq = d2
                best = {
                  id   = t.id,
                  x    = t.position.x or 0,
                  y    = t.position.y or 0,
                  z    = t.position.z or 0,
                  dist = math.sqrt(d2),
                }
              end
            end
          end
        end
      end
    end
  end

  return best, radarCount
end

-- ---------- Math ----------
local function clamp(v, lo, hi)
  if v < lo then return lo elseif v > hi then return hi end
  return v
end

local function cross(a, b)
  return {
    x = a.y * b.z - a.z * b.y,
    y = a.z * b.x - a.x * b.z,
    z = a.x * b.y - a.y * b.x,
  }
end

local function normalize(v)
  local len = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
  if len < 1e-6 then return { x = 0, y = 1, z = 0 } end
  return { x = v.x / len, y = v.y / len, z = v.z / len }
end

local function quatRotate(q, v)
  local qx, qy, qz, qw = q.x, q.y, q.z, q.w
  local tx = 2 * (qy * v.z - qz * v.y)
  local ty = 2 * (qz * v.x - qx * v.z)
  local tz = 2 * (qx * v.y - qy * v.x)
  return {
    x = v.x + qw * tx + (qy * tz - qz * ty),
    y = v.y + qw * ty + (qz * tx - qx * tz),
    z = v.z + qw * tz + (qx * ty - qy * tx),
  }
end

local function quatRotateInv(q, v)
  return quatRotate({ x = -q.x, y = -q.y, z = -q.z, w = q.w }, v)
end

local function wrapAngle(a)
  while a > math.pi do a = a - 2 * math.pi end
  while a < -math.pi do a = a + 2 * math.pi end
  return a
end

local function getNoseWorld(st, q)
  local r = (st.computerAxes and st.computerAxes.right) or quatRotate(q, { x = 1, y = 0, z = 0 })
  return { x = -r.x, y = -r.y, z = -r.z }
end

local function getYaw(fwd)
  return math.atan2(-fwd.z, fwd.x)
end

-- ---------- Initial State ----------
local st0   = ship.getState()
local p0    = st0.position
local q0    = st0.orientation
local nose0 = getNoseWorld(st0, q0)
local d0    = readLidar(lidarDown)

local state = {
  running      = true,
  mode         = "PATROL", -- "PATROL" | "TRACK" | "HOLD" | "LAND"
  homeX        = p0.x,
  homeZ        = p0.z,
  patrolAngle  = 0.0,
  targetAgl    = TARGET_AGL,
  goalX        = p0.x,
  goalZ        = p0.z,
  targetY      = d0 and (p0.y - d0 + TARGET_AGL) or (p0.y + TARGET_AGL),
  curYaw       = getYaw(nose0),
  targetYaw    = getYaw(nose0),
  altInt       = 0.0,
  agl          = d0,
  frontDist    = nil,
  obstacleHold = 0,        -- ticks remaining of obstacle-brake-and-climb
  tiltDeg      = 0.0,
  speed        = 0.0,
  radarsFound  = 0,
  targetPlayer = nil,
  lastSeenAt   = -999,
}

logLine(string.format("=== HUNTER LOG v3 | mass=%.2f | p0=(%.2f,%.2f,%.2f) | targetY=%.2f ===",
  st0.mass, p0.x, p0.y, p0.z, state.targetY))
logLine("tick dt mode | pos(x,y,z) | vel(x,y,z) spd | tilt | agl fDist obs | hErr desSpd | aLocX aLocZ | fLocY fLocZ | tx ty tz | plDist")

-- ---------- Main Control Loop (10 Hz) ----------
local function flightLoop()
  local tick = 0
  local prevPos = p0
  local prevClock = os.clock()
  local vx, vy, vz = 0, 0, 0

  while state.running do
    tick = tick + 1

    local st  = ship.getState()
    local now = os.clock()
    local dt  = math.max(0.04, now - prevClock)
    prevClock = now

    local pos       = st.position
    local angVelDeg = st.angularVelocity
    local q         = st.orientation
    local mass      = st.mass
    local grav      = st.gravity
    local gMag      = math.max(1.0, math.abs(grav.y or 11.0))

    local rawVx = (pos.x - prevPos.x) / dt
    local rawVy = (pos.y - prevPos.y) / dt
    local rawVz = (pos.z - prevPos.z) / dt
    prevPos = pos

    vx = vx * 0.2 + rawVx * 0.8
    vy = vy * 0.2 + rawVy * 0.8
    vz = vz * 0.2 + rawVz * 0.8
    state.speed = math.sqrt(vx*vx + vz*vz)

    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    state.tiltDeg = math.deg(math.acos(clamp(upWorld.y, -1, 1)))

    -- 1) Bottom Lidar (terrain clearance + fast climb over rising hills!)
    local lidarPeriod = (state.mode == "LAND") and 3 or 6
    if tick % lidarPeriod == 0 then
      local d = readLidar(lidarDown)
      if d and d > 0.1 then
        state.agl = d
        if state.mode ~= "LAND" and upWorld.y > 0.88 then
          local groundY  = pos.y - d
          local desiredY = groundY + state.targetAgl
          if state.mode == "TRACK" and state.targetPlayer then
            desiredY = math.max(desiredY, state.targetPlayer.y + state.targetAgl)
          end
          -- If ground suddenly rises close underneath (< 7m), climb FAST!
          if d < (state.targetAgl - 3.0) then
            state.targetY = math.max(state.targetY, desiredY)
          else
            state.targetY = state.targetY * 0.75 + desiredY * 0.25
          end
        end
      end
    end

    -- 2) Front Lidar (speed-scaled obstacle detection + brake & climb!)
    if tick % 4 == 2 and state.mode ~= "LAND" then
      local fd = readLidar(lidarFront)
      state.frontDist = fd
      local safeFrontDist = 6.5 + state.speed * 1.2
      if fd and fd < safeFrontDist then
        state.obstacleHold = 12 -- brake and climb for ~1.2s
        state.targetY = math.max(state.targetY, pos.y + DRONE_MARGIN)
      end
    end
    if state.obstacleHold > 0 then
      state.obstacleHold = state.obstacleHold - 1
    end

    -- 3) Aviation Radars (every 6 ticks, PLAYERS only)
    if tick % 6 == 0 and state.mode ~= "LAND" then
      local pl, rCount = findNearestPlayer(pos)
      state.radarsFound = rCount
      if pl then
        state.targetPlayer = pl
        state.lastSeenAt   = now
        if state.mode == "PATROL" or state.mode == "HOLD" then
          state.mode = "TRACK"
        end
      elseif state.mode == "TRACK" and (now - state.lastSeenAt) > LOST_TIMEOUT then
        state.targetPlayer = nil
        state.mode = "PATROL"
      end
    end

    -- 4) Navigation -> goal position
    local maxSpd = PATROL_SPEED

    if state.mode == "PATROL" then
      if (state.targetY - pos.y) < 3.0 then
        local angSpeed = PATROL_SPEED / math.max(5.0, PATROL_RADIUS)
        state.patrolAngle = state.patrolAngle + angSpeed * dt
        state.goalX = state.homeX + math.cos(state.patrolAngle) * PATROL_RADIUS
        state.goalZ = state.homeZ + math.sin(state.patrolAngle) * PATROL_RADIUS
        local dx = state.goalX - pos.x
        local dz = state.goalZ - pos.z
        if dx*dx + dz*dz > 1.5 then
          state.targetYaw = math.atan2(-dz, dx)
        end
      end
      maxSpd = PATROL_SPEED

    elseif state.mode == "TRACK" and state.targetPlayer then
      local pl = state.targetPlayer
      local dx = pl.x - pos.x
      local dz = pl.z - pos.z
      local hDist = math.sqrt(dx*dx + dz*dz)
      if hDist > 0.6 then
        state.targetYaw = math.atan2(-dz, dx)
      end
      if hDist > STANDOFF_DIST then
        local ratio = (hDist - STANDOFF_DIST) / hDist
        state.goalX = pos.x + dx * ratio
        state.goalZ = pos.z + dz * ratio
      else
        -- Inside standoff zone: lock current spot for zero-orbit hover!
        state.goalX = pos.x
        state.goalZ = pos.z
      end
      maxSpd = CHASE_SPEED

    elseif state.mode == "HOLD" then
      state.goalX = state.homeX
      state.goalZ = state.homeZ
      maxSpd = PATROL_SPEED
    end

    -- 5) Smooth square-root braking curve (zero overshoot, zero circling!)
    local errX = state.goalX - pos.x
    local errY = state.targetY - pos.y
    local errZ = state.goalZ - pos.z
    local hErr = math.sqrt(errX*errX + errZ*errZ)

    local desVx, desVz = 0, 0
    if state.mode ~= "LAND" and state.obstacleHold == 0 and hErr > 0.35 then
      -- Physics braking speed: v = sqrt(2 * a * d), capped at maxSpd
      local desSpd = math.min(maxSpd, math.sqrt(2.0 * BRAKE_DECEL * hErr))
      -- Extra gentle inside 2m so it settles dead-still without orbiting
      if hErr < 2.0 then
        desSpd = math.min(desSpd, hErr * 0.6)
      end
      desVx = (errX / hErr) * desSpd
      desVz = (errZ / hErr) * desSpd
    end

    -- 6) Vertical Control
    local ay
    if state.mode == "LAND" then
      if state.agl and state.agl <= TOUCHDOWN_DIST then
        state.running = false
        break
      end
      ay = clamp((-LAND_SPEED - vy) * KD_ALT, -3.0, 3.0)
    else
      state.altInt    = clamp(state.altInt + errY * dt, -3.0, 3.0)
      local desiredVy = clamp(errY * KP_ALT, -MAX_CLIMB_VEL, MAX_CLIMB_VEL)
      ay = clamp((desiredVy - vy) * KD_ALT + state.altInt * KI_ALT, -3.5, 5.5)
    end

    -- 7) Horizontal Velocity Control with Adaptive Tilt Limit (zero orbit!)
    local zAxisW = quatRotate(q, { x = 0, y = 0, z = 1 })
    local zHoriz = normalize({ x = zAxisW.x, y = 0, z = zAxisW.z })
    local xAxisW = quatRotate(q, { x = 1, y = 0, z = 0 })
    local xHoriz = normalize({ x = xAxisW.x, y = 0, z = xAxisW.z })

    local desVZ = desVx * zHoriz.x + desVz * zHoriz.z
    local curVZ = vx    * zHoriz.x + vz    * zHoriz.z
    local aLocZ = clamp((desVZ - curVZ) * KV_Z, -MAX_Z_A, MAX_Z_A)

    -- Adaptive tilt: gentle ~7 deg when close/hovering, up to ~16 deg when chasing far!
    local chaseBlend = clamp((hErr - 3.0) / 8.0, 0.0, 1.0)
    local curMaxTiltA = MAX_TILT_HOVER + (MAX_TILT_CHASE - MAX_TILT_HOVER) * chaseBlend
    if state.obstacleHold > 0 then
      curMaxTiltA = MAX_TILT_CHASE -- allow strong braking lean if obstacle ahead!
    end

    local desVX = desVx * xHoriz.x + desVz * xHoriz.z
    local curVX = vx    * xHoriz.x + vz    * xHoriz.z
    local aLocX = clamp((desVX - curVX) * KV_X, -curMaxTiltA, curMaxTiltA)

    local desiredUp = normalize({
      x = xHoriz.x * aLocX,
      y = gMag,
      z = xHoriz.z * aLocX,
    })

    local fLocY = mass * (gMag + ay) / math.max(0.55, upWorld.y)
    local fLocZ = mass * aLocZ

    local tiltErr   = cross(upWorld, desiredUp)
    local noseWorld = getNoseWorld(st, q)
    local curYaw    = getYaw(noseWorld)
    state.curYaw    = curYaw
    local yawErr    = wrapAngle(state.targetYaw - curYaw)

    local torqueW = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE, MAX_TORQUE),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
    }

    local tLoc = quatRotateInv(q, torqueW)
    local thrustsMap = solveNozzles(0.0, fLocY, fLocZ, tLoc.x, tLoc.y, tLoc.z)
    pcall(thrusters.setAll, thrustsMap)

    if tick <= MAX_LOG_TICKS then
      local dSpdNow = math.sqrt(desVx*desVx + desVz*desVz)
      logLine(string.format(
        "%03d %.2f %-6s | %.1f %.1f %.1f | %+.1f %+.1f %+.1f %.1f | %.1f | %s %s %d | %.1f %.1f | %+.2f %+.2f | %+.0f %+.0f | %+.1f %+.1f %+.1f | %s",
        tick, dt, state.mode,
        pos.x, pos.y, pos.z,
        vx, vy, vz, state.speed,
        state.tiltDeg,
        state.agl and string.format("%.1f", state.agl) or "-",
        state.frontDist and string.format("%.1f", state.frontDist) or "-",
        state.obstacleHold,
        hErr, dSpdNow,
        aLocX, aLocZ,
        fLocY, fLocZ,
        torqueW.x, torqueW.y, torqueW.z,
        state.targetPlayer and string.format("%.1f", state.targetPlayer.dist) or "-"
      ))
      if tick % 10 == 0 and logFile then logFile.flush() end
    end

    -- 8) HUD
    if tick % 10 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HUNTER UAV v3 (SMART BRAKE) ===")
      print(("Mode: %-6s | Spd: %.1f m/s | %s"):format(
        state.mode, state.speed, state.obstacleHold > 0 and "OBSTACLE!" or ("Tilt " .. math.floor(state.tiltDeg) .. "d")))
      print(("AGL: %s / %.0fm | Front: %s"):format(
        state.agl and string.format("%.1fm", state.agl) or "---",
        state.targetAgl,
        state.frontDist and string.format("%.1fm", state.frontDist) or "---"))
      if state.targetPlayer then
        local pl = state.targetPlayer
        print(("TARGET PLAYER: %.1fm | Radars: %d"):format(pl.dist, state.radarsFound))
        print(("  X=%.1f Y=%.1f Z=%.1f"):format(pl.x, pl.y, pl.z))
      else
        print(("TARGET PLAYER: scanning... (R:%d)"):format(state.radarsFound))
        print(("  Pos: %.1f, %.1f, %.1f"):format(pos.x, pos.y, pos.z))
      end
      print("[Spc/Shf]+-1m [P]Patrol/Hold [L]Land [X]Off")
    end
  end
end

-- ---------- Keyboard ----------
local function keyLoop()
  while state.running do
    local _, key = os.pullEvent("key")
    if key == keys.x then
      state.running = false
      break
    elseif key == keys.l then
      state.mode = "LAND"
      local p = ship.getPosition()
      state.goalX = p.x
      state.goalZ = p.z
    elseif key == keys.p then
      state.mode = (state.mode == "HOLD") and "PATROL" or "HOLD"
    elseif key == keys.space then
      state.targetAgl = state.targetAgl + 1.0
      state.targetY   = state.targetY + 1.0
    elseif key == keys.leftShift then
      state.targetAgl = math.max(3.0, state.targetAgl - 1.0)
      state.targetY   = state.targetY - 1.0
    end
  end
end

local ok, err = pcall(parallel.waitForAny, flightLoop, keyLoop)
pcall(thrusters.release)
if logFile then
  logFile.flush()
  logFile.close()
end

term.setTextColor(colors.yellow)
print("\nThrusters released (OFF). Saved hunter.log.")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
