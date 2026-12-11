-- ============================================================================
-- hunter_test.lua — Autonomous Recon UAV: 10m AGL Patrol + Player Tracking
-- Built on the rock-solid v7/v8 10 Hz flight core (ship.getState + Lua mixer)
--
-- Connections on UAV computer:
--   bottom   : Bottom Lidar (altitude AGL)
--   right    : Front Lidar (obstacle avoidance, faces forward)
--   Signal 2 : Signal Port -> Front Aviation Radar (Create Radar)
--   Signal 3 : Signal Port -> Back Aviation Radar (Create Radar)
--
-- Behavior:
--   1. Takes off to 10m above ground and patrols a circle around home.
--   2. Scans both aviation radars for PLAYERS only (ignores mobs/animals).
--   3. When a player is detected, turns nose toward them, flies to them
--      at 10m above ground/player, and follows them smoothly!
--   4. If front Lidar sees an obstacle < 6m ahead, climbs over it.
--   5. If player is lost for 5s, resumes patrol.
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
local PATROL_RADIUS   = 18.0  -- patrol circle radius around takeoff (blocks)
local PATROL_SPEED    = 2.2   -- patrol cruise speed (m/s)
local CHASE_SPEED     = 4.5   -- max pursuit speed (m/s)
local STANDOFF_DIST   = 4.0   -- horizontal standoff distance from player (blocks)
local LOST_TIMEOUT    = 5.0   -- seconds without radar lock before resuming patrol
local OBSTACLE_DIST   = 6.0   -- front Lidar obstacle climb threshold (blocks)
local MAX_CLIMB_VEL   = 2.5
local LAND_SPEED      = 0.65
local TOUCHDOWN_DIST  = 1.25

-- Attitude PID (v7 calibrated for 10 Hz)
local KP_TILT    = 50.0
local KD_TILT    = 30.0
local KP_YAW     = 22.0
local KD_YAW     = 16.0
local MAX_TORQUE = 28.0

-- Altitude & Horizontal Position PID (v7 calibrated)
local KP_ALT     = 1.2
local KD_ALT     = 2.2
local KI_ALT     = 0.30
local KP_POS_Z   = 1.0
local KD_VEL_Z   = 2.4
local KP_POS_X   = 0.45
local KD_VEL_X   = 1.90
local MAX_TILT_A = 1.6
local MAX_Z_A    = 3.5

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

local function getYaw(fwd)
  return math.atan2(-fwd.z, fwd.x)
end

-- ---------- Initial State ----------
local st0  = ship.getState()
local p0   = st0.position
local q0   = st0.orientation
local fwd0 = (st0.computerAxes and st0.computerAxes.right) or quatRotate(q0, { x = 1, y = 0, z = 0 })
local d0   = readLidar(lidarDown)

local state = {
  running      = true,
  mode         = "PATROL", -- "PATROL" | "TRACK" | "HOLD" | "LAND"
  homeX        = p0.x,
  homeZ        = p0.z,
  patrolAngle  = 0.0,
  targetAgl    = TARGET_AGL,
  targetX      = p0.x,
  targetZ      = p0.z,
  targetY      = d0 and (p0.y - d0 + TARGET_AGL) or (p0.y + TARGET_AGL),
  curYaw       = getYaw(fwd0),
  targetYaw    = getYaw(fwd0),
  altInt       = 0.0,
  agl          = d0,
  frontDist    = nil,
  tiltDeg      = 0.0,
  radarsFound  = 0,
  targetPlayer = nil,
  lastSeenAt   = -999,
}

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

    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    state.tiltDeg = math.deg(math.acos(clamp(upWorld.y, -1, 1)))

    -- 1) Poll sensors periodically so flight loop stays fast (~10 Hz)
    local lidarPeriod = (state.mode == "LAND") and 3 or 10
    if tick % lidarPeriod == 0 then
      local d = readLidar(lidarDown)
      if d and d > 0.1 then
        state.agl = d
        if state.mode ~= "LAND" and upWorld.y > 0.94 then
          local groundY = pos.y - d
          local desiredY = groundY + state.targetAgl
          -- In TRACK mode, stay at least TARGET_AGL above the player too
          if state.mode == "TRACK" and state.targetPlayer then
            desiredY = math.max(desiredY, state.targetPlayer.y + state.targetAgl)
          end
          state.targetY = state.targetY * 0.75 + desiredY * 0.25
        end
      end
    end

    if tick % 8 == 4 and state.mode ~= "LAND" then
      local fd = readLidar(lidarFront)
      state.frontDist = fd
      -- Obstacle ahead? Gently climb!
      if fd and fd < OBSTACLE_DIST then
        state.targetY = math.max(state.targetY, pos.y + 2.5)
      end
    end

    -- 2) Poll both Aviation Radars every 8 ticks (~1.2 Hz) for PLAYERS only
    if tick % 8 == 0 and state.mode ~= "LAND" then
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

    -- 3) Navigation: update (targetX, targetZ, targetYaw) based on mode
    local goalX, goalZ = state.targetX, state.targetZ
    local maxMoveSpeed = PATROL_SPEED

    if state.mode == "PATROL" then
      -- Only start patrolling once near cruise height
      if (state.targetY - pos.y) < 3.0 then
        local angSpeed = PATROL_SPEED / math.max(5.0, PATROL_RADIUS)
        state.patrolAngle = state.patrolAngle + angSpeed * dt
        goalX = state.homeX + math.cos(state.patrolAngle) * PATROL_RADIUS
        goalZ = state.homeZ + math.sin(state.patrolAngle) * PATROL_RADIUS
        -- Face along patrol tangent
        local dx = goalX - pos.x
        local dz = goalZ - pos.z
        if dx*dx + dz*dz > 1.0 then
          state.targetYaw = math.atan2(-dz, dx)
        end
      end
      maxMoveSpeed = PATROL_SPEED

    elseif state.mode == "TRACK" and state.targetPlayer then
      local pl = state.targetPlayer
      local dx = pl.x - pos.x
      local dz = pl.z - pos.z
      local hDist = math.sqrt(dx*dx + dz*dz)
      -- Always point nose at the player!
      if hDist > 0.5 then
        state.targetYaw = math.atan2(-dz, dx)
      end
      -- Approach until STANDOFF_DIST, then hover above/near player
      if hDist > STANDOFF_DIST then
        local ratio = (hDist - STANDOFF_DIST) / hDist
        goalX = pos.x + dx * ratio
        goalZ = pos.z + dz * ratio
      else
        goalX = pos.x
        goalZ = pos.z
      end
      maxMoveSpeed = CHASE_SPEED

    elseif state.mode == "HOLD" then
      goalX = state.homeX
      goalZ = state.homeZ
      maxMoveSpeed = PATROL_SPEED
    end

    -- Smoothly move targetX/targetZ toward goal so horizontal error stays bounded
    if state.mode ~= "LAND" then
      local gdx = goalX - state.targetX
      local gdz = goalZ - state.targetZ
      local gLen = math.sqrt(gdx*gdx + gdz*gdz)
      local maxStep = maxMoveSpeed * dt
      if gLen > maxStep then
        state.targetX = state.targetX + (gdx / gLen) * maxStep
        state.targetZ = state.targetZ + (gdz / gLen) * maxStep
      else
        state.targetX = goalX
        state.targetZ = goalZ
      end
      -- Prevent target from running far ahead of actual drone position
      local tdx = state.targetX - pos.x
      local tdz = state.targetZ - pos.z
      local tLen = math.sqrt(tdx*tdx + tdz*tdz)
      if tLen > 5.0 then
        state.targetX = pos.x + (tdx / tLen) * 5.0
        state.targetZ = pos.z + (tdz / tLen) * 5.0
      end
    end

    -- 4) Flight Control (exact v7 core!)
    local errX = state.targetX - pos.x
    local errY = state.targetY - pos.y
    local errZ = state.targetZ - pos.z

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
      ay = clamp((desiredVy - vy) * KD_ALT + state.altInt * KI_ALT, -3.5, 4.5)
    end

    local zAxisW = quatRotate(q, { x = 0, y = 0, z = 1 })
    local zHoriz = normalize({ x = zAxisW.x, y = 0, z = zAxisW.z })
    local xAxisW = quatRotate(q, { x = 1, y = 0, z = 0 })
    local xHoriz = normalize({ x = xAxisW.x, y = 0, z = xAxisW.z })

    local errLocZ = errX * zHoriz.x + errZ * zHoriz.z
    local velLocZ = vx   * zHoriz.x + vz   * zHoriz.z
    local aLocZ   = clamp(errLocZ * KP_POS_Z - velLocZ * KD_VEL_Z, -MAX_Z_A, MAX_Z_A)

    local errLocX = errX * xHoriz.x + errZ * xHoriz.z
    local velLocX = vx   * xHoriz.x + vz   * xHoriz.z
    local aLocX   = clamp(errLocX * KP_POS_X - velLocX * KD_VEL_X, -MAX_TILT_A, MAX_TILT_A)

    local desiredUp = normalize({
      x = xHoriz.x * aLocX,
      y = gMag,
      z = xHoriz.z * aLocX,
    })

    local fLocY = mass * (gMag + ay) / math.max(0.5, upWorld.y)
    local fLocZ = mass * aLocZ

    local tiltErr  = cross(upWorld, desiredUp)
    local fwdWorld = (st.computerAxes and st.computerAxes.right) or xAxisW
    local curYaw   = getYaw(fwdWorld)
    state.curYaw   = curYaw
    local yawErr   = wrapAngle(state.targetYaw - curYaw)

    local torqueW = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE, MAX_TORQUE),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
    }

    local tLoc = quatRotateInv(q, torqueW)
    local thrustsMap = solveNozzles(0.0, fLocY, fLocZ, tLoc.x, tLoc.y, tLoc.z)
    pcall(thrusters.setAll, thrustsMap)

    -- 5) HUD
    if tick % 10 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== RECON HUNTER UAV (10m AGL) ===")
      print(("Mode: %-6s | Radars: %d | Tilt: %.1f"):format(state.mode, state.radarsFound, state.tiltDeg))
      print(("AGL: %s / %.0fm | Front: %s"):format(
        state.agl and string.format("%.1fm", state.agl) or "---",
        state.targetAgl,
        state.frontDist and string.format("%.1fm", state.frontDist) or "---"))
      if state.targetPlayer then
        local pl = state.targetPlayer
        print(("TARGET PLAYER: %.1fm"):format(pl.dist))
        print(("  X=%.1f Y=%.1f Z=%.1f"):format(pl.x, pl.y, pl.z))
      else
        print("TARGET PLAYER: scanning...")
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
      state.targetX = ship.getPosition().x
      state.targetZ = ship.getPosition().z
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

term.setTextColor(colors.yellow)
print("\nThrusters released (OFF).")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
