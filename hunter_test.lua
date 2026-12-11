-- ============================================================================
-- hunter_test.lua (v6) — 10m AGL Patrol + Fast Player Pursuit
--                      + Turtle Mode ("Неваляшка" 180-deg Self-Righting!)
--                      + Smart Flat-Ground Landing Search (bottom Lidar)
--                      + Persistent Full Telemetry Logging (hunter.log)
--
-- Connections on UAV computer:
--   bottom   : Bottom Lidar (altitude AGL + flat landing zone scanner)
--   right    : Front Lidar (obstacle avoidance, faces forward)
--   Signal 2 : Signal Port -> Front Aviation Radar (Create Radar)
--   Signal 3 : Signal Port -> Back Aviation Radar (Create Radar)
--
-- Controls:
--   Space / Shift : +1m / -1m target height
--   P             : toggle Patrol / Hold Home
--   L             : smart landing (searches for a flat clearing first!)
--   X / Ctrl+T    : immediate stop (thrusters.release)
-- ============================================================================

local RADAR_FRONT_PIN = 2
local RADAR_BACK_PIN  = 3

local TARGET_AGL      = 10.0  -- cruise/follow height above ground/player
local PATROL_RADIUS   = 25.0  -- patrol circle radius around takeoff (blocks)
local PATROL_SPEED    = 8.0   -- patrol cruise speed (m/s)
local CHASE_SPEED     = 25.0  -- high-speed pursuit (25 m/s!)
local BRAKE_DECEL     = 6.0   -- strong sqrt braking decel (lets it hit 20-25 m/s fast!)
local STANDOFF_DIST   = 5.0   -- horizontal standoff distance from player
local LOST_TIMEOUT    = 5.0   -- seconds without radar lock before resuming patrol
local DRONE_MARGIN    = 4.5   -- vertical clearance margin for drone body size
local MAX_CLIMB_VEL   = 6.5
local LAND_SPEED      = 0.65
local TOUCHDOWN_DIST  = 1.25
local MAX_LOG_TICKS   = 400   -- 40s of full 10 Hz telemetry -> hunter.log

-- Flat-ground landing search parameters
local LAND_SCAN_AGL   = 6.5   -- altitude while scanning for a flat spot
local LAND_PATCH_R    = 2.2   -- check center + 4 corners (+-2.2 blocks)
local LAND_FLAT_MAX   = 0.55  -- max height spread (blocks) to count as flat!

-- Attitude PID (razor-sharp damping for 25 m/s turns)
local KP_TILT    = 65.0
local KD_TILT    = 38.0
local KP_YAW     = 22.0
local KD_YAW     = 18.0
local MAX_TORQUE = 36.0

-- Altitude & Horizontal Velocity PID (zero phase-lag -> no rocking at 25 m/s!)
local KP_ALT         = 1.4
local KD_ALT         = 2.2
local KI_ALT         = 0.30
local KV_Z           = 2.4
local KV_X           = 0.72  -- overdamped, zero pitch rocking even at 25 m/s!
local MAX_TILT_HOVER = 1.4
local MAX_TILT_CHASE = 7.0   -- ~32 deg forward lean for 25 m/s sprint!
local MAX_Z_A        = 10.0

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

-- ---------- Peripherals (cached once!) ----------
local lidarDown  = peripheral.wrap("bottom")
local lidarFront = peripheral.wrap("right")

local cachedRadars = {}
if cee then
  for _, pin in ipairs({ RADAR_FRONT_PIN, RADAR_BACK_PIN }) do
    if cee.hasPeripheral(pin) then
      local r = cee.getPeripheral(pin)
      if r and r.getTracks then
        cachedRadars[#cachedRadars + 1] = r
      end
    end
  end
end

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

-- 5-point flatness probe offsets around a candidate landing center
local PROBE_OFFSETS = {
  { 0, 0 },
  {  LAND_PATCH_R, 0 },
  { -LAND_PATCH_R, 0 },
  { 0,  LAND_PATCH_R },
  { 0, -LAND_PATCH_R },
}

local state = {
  running      = true,
  mode         = "PATROL", -- "PATROL" | "TRACK" | "HOLD" | "LAND_SCAN" | "LAND" | "SELF_RIGHT"
  prevMode     = "PATROL",
  homeX        = p0.x,
  homeZ        = p0.z,
  patrolAngle  = 0.0,
  curPos       = p0,
  upY          = 1.0,
  targetAgl    = TARGET_AGL,
  goalX        = p0.x,
  goalZ        = p0.z,
  targetY      = d0 and (p0.y - d0 + TARGET_AGL) or (p0.y + TARGET_AGL),
  curYaw       = getYaw(nose0),
  targetYaw    = getYaw(nose0),
  altInt       = 0.0,
  agl          = d0,
  frontDist    = nil,
  obstacleHold = 0,
  tiltDeg      = 0.0,
  speed        = 0.0,
  radarsFound  = #cachedRadars,
  targetPlayer = nil,
  lastSeenAt   = -999,
  -- Turtle mode ("неваляшка") state
  selfRightTicks = 0,
  -- Flat-ground landing search state
  landOriginX  = p0.x,
  landOriginZ  = p0.z,
  landCenterX  = p0.x,
  landCenterZ  = p0.z,
  landSpiral   = 0,
  landProbeIdx = 1,
  landSamples  = {},
  landSettle   = 0,
  landGroundY  = nil,
  landSpread   = nil,
}

local function startLandSearch(px, pz)
  state.mode         = "LAND_SCAN"
  state.landOriginX  = px
  state.landOriginZ  = pz
  state.landCenterX  = px
  state.landCenterZ  = pz
  state.landSpiral   = 0
  state.landProbeIdx = 1
  state.landSamples  = {}
  state.landSettle   = 0
  state.landSpread   = nil
  state.goalX        = px
  state.goalZ        = pz
end

logLine(string.format("=== HUNTER LOG v9 (25 m/s Zero-Lag Smooth) | mass=%.2f | radars=%d | targetY=%.2f ===",
  st0.mass, #cachedRadars, state.targetY))
logLine("tick dt mode | pos(x,y,z) | vel(x,y,z) spd | tilt upY | agl fDist obs | hErr desSpd | aLocX aLocZ | fLocY fLocZ | tx ty tz | plDist")

-- ---------- Parallel Sensor Coroutine (NEVER blocks flightLoop!) ----------
local function sensorLoop()
  while state.running do
    local pos = state.curPos
    local now = os.clock()

    -- Bottom Lidar (valid even at 34 deg forward sprint lean, upY > 0.72)
    if state.upY > 0.72 then
      local d = readLidar(lidarDown)
      if d and d > 0.1 then
        state.agl = d
        if state.mode == "PATROL" or state.mode == "TRACK" or state.mode == "HOLD" then
          local groundY  = pos.y - d * state.upY
          local desiredY = groundY + state.targetAgl
          if state.mode == "TRACK" and state.targetPlayer then
            desiredY = math.max(desiredY, state.targetPlayer.y + state.targetAgl)
          end
          if d < (state.targetAgl - 3.0) then
            state.targetY = math.max(state.targetY, desiredY)
          else
            state.targetY = state.targetY * 0.75 + desiredY * 0.25
          end
        elseif state.mode == "LAND_SCAN" then
          local groundY = pos.y - d
          state.targetY = state.targetY * 0.7 + (groundY + LAND_SCAN_AGL) * 0.3
        end
      end
    end

    -- Front Lidar (obstacle avoidance during flight)
    if state.mode == "PATROL" or state.mode == "TRACK" or state.mode == "HOLD" or state.mode == "LAND_SCAN" then
      if state.upY > 0.7 then
        local fd = readLidar(lidarFront)
        state.frontDist = fd
        local safeFrontDist = 6.5 + state.speed * 1.2
        if fd and fd < safeFrontDist then
          state.obstacleHold = 12
          state.targetY = math.max(state.targetY, pos.y + DRONE_MARGIN)
        end
      end
    end

    -- Cached Aviation Radars (PLAYERS only; paused while landing or self-righting)
    if (state.mode == "PATROL" or state.mode == "TRACK" or state.mode == "HOLD") and #cachedRadars > 0 then
      local best = nil
      local bestDistSq = math.huge
      for _, radar in ipairs(cachedRadars) do
        local ok, tracks = pcall(radar.getTracks)
        if ok and type(tracks) == "table" then
          for _, t in ipairs(tracks) do
            local cat = string.upper(tostring(t.category or ""))
            local et  = string.lower(tostring(t.entityType or ""))
            if (cat == "PLAYER" or et == "minecraft:player") and t.position then
              local dx = (t.position.x or 0) - pos.x
              local dy = (t.position.y or 0) - pos.y
              local dz = (t.position.z or 0) - pos.z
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

      if best then
        state.targetPlayer = best
        state.lastSeenAt   = now
        if state.mode == "PATROL" or state.mode == "HOLD" then
          state.mode = "TRACK"
        end
      elseif state.mode == "TRACK" and (now - state.lastSeenAt) > LOST_TIMEOUT then
        state.targetPlayer = nil
        state.mode = "PATROL"
      end
    end

    sleep(0.20)
  end
end

-- ---------- Pure 10 Hz Flight Control Loop ----------
local function flightLoop()
  local tick = 0
  local prevPos = p0
  local prevClock = os.clock()
  local vx, vy, vz = 0, 0, 0
  local smoothALocX = 0.0

  while state.running do
    tick = tick + 1

    local st  = ship.getState()
    local now = os.clock()
    local dt  = math.max(0.04, now - prevClock)
    prevClock = now

    local pos       = st.position
    state.curPos    = pos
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
    state.upY     = upWorld.y
    state.tiltDeg = math.deg(math.acos(clamp(upWorld.y, -1, 1)))

    -- ========================================================================
    -- TURTLE MODE ("НЕВАЛЯШКА"): Auto-detect flipped (> 95 deg) & self-right!
    -- ========================================================================
    if state.mode ~= "SELF_RIGHT" and upWorld.y < -0.10 then
      state.prevMode       = state.mode
      state.mode           = "SELF_RIGHT"
      state.selfRightTicks = 0
      smoothALocX          = 0.0
      state.altInt         = 0.0
    end

    if state.mode == "SELF_RIGHT" then
      state.selfRightTicks = state.selfRightTicks + 1
      local fLocY, fLocZ = 0.0, 0.0
      local tLocX, tLocY, tLocZ = 0.0, 0.0, 0.0

      -- Phase 1 ONLY when truly upside down (upY < -0.55) to hop clear of the ground
      if state.selfRightTicks <= 6 and upWorld.y < -0.55 then
        fLocY = -mass * (gMag + 7.5)
        local wLoc = quatRotateInv(q, { x = wx, y = wy, z = wz })
        tLocX = clamp(-wLoc.x * 8.0, -10.0, 10.0)
        tLocY = clamp(-wLoc.y * 8.0, -10.0, 10.0)
        tLocZ = clamp(-wLoc.z * 8.0, -10.0, 10.0)
      else
        -- Phase 2 (works at ANY angle: 95d, 100d, 140d, 180d!):
        -- Rotate directly along the SHORTEST 3D axis from upWorld to (0, 1, 0)!
        local fWorldUp = { x = 0, y = mass * (gMag + 3.5), z = 0 }
        local fLocUp   = quatRotateInv(q, fWorldUp)
        fLocY = fLocUp.y
        fLocZ = fLocUp.z

        local axisW = cross(upWorld, { x = 0, y = 1, z = 0 })
        local axisLen = math.sqrt(axisW.x*axisW.x + axisW.y*axisW.y + axisW.z*axisW.z)
        if axisLen < 0.15 then
          -- Dead-center 180 deg: pick light local roll axis
          axisW = quatRotate(q, { x = 0, y = 0, z = 1 })
        else
          axisW = { x = axisW.x / axisLen, y = axisW.y / axisLen, z = axisW.z / axisLen }
        end

        local targetRate = 3.0
        local tW = {
          x = clamp((axisW.x * targetRate - wx) * 18.0, -MAX_TORQUE, MAX_TORQUE),
          y = clamp((axisW.y * targetRate - wy) * 18.0, -MAX_TORQUE, MAX_TORQUE),
          z = clamp((axisW.z * targetRate - wz) * 18.0, -MAX_TORQUE, MAX_TORQUE),
        }
        local tL = quatRotateInv(q, tW)
        tLocX, tLocY, tLocZ = tL.x, tL.y, tL.z
      end

      local thrustsMap = solveNozzles(0.0, fLocY, fLocZ, tLocX, tLocY, tLocZ)
      pcall(thrusters.setAll, thrustsMap)

      if upWorld.y > 0.72 then
        state.mode = (state.prevMode == "SELF_RIGHT") and "PATROL" or state.prevMode
        state.targetY = pos.y + 3.0
        state.goalX   = pos.x
        state.goalZ   = pos.z
        local noseNow = getNoseWorld(st, q)
        state.targetYaw = getYaw(noseNow)
      end

      if tick <= MAX_LOG_TICKS then
        logLine(string.format(
          "%03d %.2f %-6s | %.1f %.1f %.1f | %+.1f %+.1f %+.1f %.1f | %.1f %+.2f | %s - 0 | 0.0 0.0 | +0.00 +0.00 | %+.0f %+.0f | %+.1f %+.1f %+.1f | -",
          tick, dt, "FLIP", pos.x, pos.y, pos.z, vx, vy, vz, state.speed,
          state.tiltDeg, upWorld.y, state.agl and string.format("%.1f", state.agl) or "-",
          fLocY, fLocZ, tLocX, tLocY, tLocZ
        ))
        if tick % 10 == 0 and logFile then logFile.flush() end
      end

      if tick % 5 == 0 then
        term.clear()
        term.setCursorPos(1, 1)
        print("=== TURTLE MODE (SELF-RIGHTING) ===")
        print(("Tilt: %.0f deg | upY: %+.2f | t: %d"):format(state.tiltDeg, upWorld.y, state.selfRightTicks))
        print(("Phase: %s"):format((state.selfRightTicks <= 6 and upWorld.y < -0.55) and "1: REVERSE HOP" or "2: SHORTEST FLIP"))
        print("[X] Emergency Stop")
      end
      goto continue_loop
    end

    -- ========================================================================
    -- NORMAL FLIGHT / PATROL / TRACK / FLAT-GROUND LANDING
    -- ========================================================================
    if state.obstacleHold > 0 then
      state.obstacleHold = state.obstacleHold - 1
    end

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
        state.goalX = pos.x
        state.goalZ = pos.z
      end
      maxSpd = CHASE_SPEED

    elseif state.mode == "HOLD" then
      state.goalX = state.homeX
      state.goalZ = state.homeZ
      maxSpd = PATROL_SPEED

    elseif state.mode == "LAND_SCAN" then
      -- Visit 5 probe points around (landCenterX, landCenterZ) to check flatness!
      local off = PROBE_OFFSETS[state.landProbeIdx]
      state.goalX = state.landCenterX + off[1]
      state.goalZ = state.landCenterZ + off[2]
      maxSpd = 4.5

      local pdx = state.goalX - pos.x
      local pdz = state.goalZ - pos.z
      if (pdx*pdx + pdz*pdz) < 1.6 and upWorld.y > 0.92 and state.agl then
        state.landSettle = state.landSettle + 1
        if state.landSettle >= 2 then
          state.landSamples[state.landProbeIdx] = pos.y - state.agl
          state.landSettle = 0

          -- Check flatness immediately (FAIL FAST if already uneven!)
          local minG, maxG = math.huge, -math.huge
          for _, gy in ipairs(state.landSamples) do
            if gy < minG then minG = gy end
            if gy > maxG then maxG = gy end
          end
          local spread = maxG - minG
          state.landSpread = spread

          if spread > LAND_FLAT_MAX then
            -- Uneven! Immediately advance spiral around ORIGINAL landOrigin (never circles back!)
            state.landSpiral   = state.landSpiral + 1
            local ang          = state.landSpiral * 1.15
            local rad          = 8.0 + state.landSpiral * 4.5
            state.landCenterX  = state.landOriginX + math.cos(ang) * rad
            state.landCenterZ  = state.landOriginZ + math.sin(ang) * rad
            state.landProbeIdx = 1
            state.landSamples  = {}
          else
            state.landProbeIdx = state.landProbeIdx + 1
            if state.landProbeIdx > #PROBE_OFFSETS then
              -- ALL 5 POINTS FLAT! Move to center and land!
              state.goalX       = state.landCenterX
              state.goalZ       = state.landCenterZ
              state.landGroundY = (minG + maxG) * 0.5
              state.mode        = "LAND"
            end
          end
        end
      else
        state.landSettle = 0
      end

    elseif state.mode == "LAND" then
      maxSpd = 2.0
      -- Safety check during descent: if ground underneath suddenly changes > 1.5m, re-scan!
      if state.agl and state.landGroundY and upWorld.y > 0.94 then
        local curGroundY = pos.y - state.agl
        if math.abs(curGroundY - state.landGroundY) > 1.5 and state.agl > 2.2 then
          startLandSearch(pos.x, pos.z)
        end
      end
    end

    -- Smooth sqrt braking curve
    local errX = state.goalX - pos.x
    local errY = state.targetY - pos.y
    local errZ = state.goalZ - pos.z
    local hErr = math.sqrt(errX*errX + errZ*errZ)

    local desVx, desVz = 0, 0
    if state.obstacleHold == 0 and hErr > 0.30 then
      local desSpd = math.min(maxSpd, math.sqrt(2.0 * BRAKE_DECEL * hErr))
      if hErr < 2.0 then
        desSpd = math.min(desSpd, hErr * 0.6)
      end
      desVx = (errX / hErr) * desSpd
      desVz = (errZ / hErr) * desSpd
    end

    -- Vertical Control
    local ay
    if state.mode == "LAND" then
      if state.agl and state.agl <= TOUCHDOWN_DIST then
        state.running = false
        break
      end
      -- Wait until centered over flat spot before descending fast
      local descent = (hErr < 1.2) and -LAND_SPEED or -0.2
      ay = clamp((descent - vy) * KD_ALT, -3.0, 3.0)
    else
      state.altInt    = clamp(state.altInt + errY * dt, -3.0, 3.0)
      local desiredVy = clamp(errY * KP_ALT, -MAX_CLIMB_VEL, MAX_CLIMB_VEL)
      ay = clamp((desiredVy - vy) * KD_ALT + state.altInt * KI_ALT, -3.5, 5.5)
    end

    -- Horizontal Velocity Control
    local zAxisW = quatRotate(q, { x = 0, y = 0, z = 1 })
    local zHoriz = normalize({ x = zAxisW.x, y = 0, z = zAxisW.z })
    local xAxisW = quatRotate(q, { x = 1, y = 0, z = 0 })
    local xHoriz = normalize({ x = xAxisW.x, y = 0, z = xAxisW.z })

    local desVZ = desVx * zHoriz.x + desVz * zHoriz.z
    local curVZ = vx    * zHoriz.x + vz    * zHoriz.z
    local aLocZ = clamp((desVZ - curVZ) * KV_Z, -MAX_Z_A, MAX_Z_A)

    local chaseBlend = clamp((hErr - 3.0) / 8.0, 0.0, 1.0)
    local curMaxTiltA = MAX_TILT_HOVER + (MAX_TILT_CHASE - MAX_TILT_HOVER) * chaseBlend
    if state.obstacleHold > 0 then
      curMaxTiltA = MAX_TILT_CHASE
    end

    local desVX = desVx * xHoriz.x + desVz * xHoriz.z
    local curVX = vx    * xHoriz.x + vz    * xHoriz.z
    local rawALocX = clamp((desVX - curVX) * KV_X, -curMaxTiltA, curMaxTiltA)
    -- Minimal lag (0.15) so pitch never oscillates 30d <-> 0d at 25 m/s
    smoothALocX = smoothALocX * 0.15 + rawALocX * 0.85
    local aLocX = smoothALocX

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
        "%03d %.2f %-6s | %.1f %.1f %.1f | %+.1f %+.1f %+.1f %.1f | %.1f %+.2f | %s %s %d | %.1f %.1f | %+.2f %+.2f | %+.0f %+.0f | %+.1f %+.1f %+.1f | %s",
        tick, dt, state.mode:sub(1, 6),
        pos.x, pos.y, pos.z,
        vx, vy, vz, state.speed,
        state.tiltDeg, upWorld.y,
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

    if tick % 10 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HUNTER UAV v9 (25 m/s SMOOTH) ===")
      print(("Mode: %-9s | Spd: %.1f | Tilt: %.0f"):format(state.mode, state.speed, state.tiltDeg))
      print(("AGL: %s / %.0fm | Front: %s"):format(
        state.agl and string.format("%.1fm", state.agl) or "---",
        state.targetAgl,
        state.frontDist and string.format("%.1fm", state.frontDist) or "---"))
      if state.mode == "LAND_SCAN" then
        print(("LAND SCAN: pt %d/5 | spot #%d"):format(state.landProbeIdx, state.landSpiral + 1))
        print(("  Last spread: %s"):format(state.landSpread and string.format("%.2fm", state.landSpread) or "---"))
      elseif state.targetPlayer then
        local pl = state.targetPlayer
        print(("TARGET PLAYER: %.1fm | R:%d"):format(pl.dist, state.radarsFound))
        print(("  X=%.1f Y=%.1f Z=%.1f"):format(pl.x, pl.y, pl.z))
      else
        print(("TARGET PLAYER: scanning... (R:%d)"):format(state.radarsFound))
        print(("  Pos: %.1f, %.1f, %.1f"):format(pos.x, pos.y, pos.z))
      end
      print("[Spc/Shf]+-1m [P]Patrol [L]FlatLand [X]Off")
    end

    ::continue_loop::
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
      startLandSearch(state.curPos.x, state.curPos.z)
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

local ok, err = pcall(parallel.waitForAny, flightLoop, sensorLoop, keyLoop)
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
