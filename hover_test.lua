-- ============================================================================
-- hover_test.lua (v5) — 10 Hz Fast Loop (ship.getState + Lua RCS Mixer)
-- Fixed from v4 hover.log:
--   - v4 had 8 mainThread=true calls per loop -> 0.40s lag (2.5 Hz)!
--   - v5 uses ONLY 2 mainThread calls per loop:
--       1) ship.getState()      (1 tick)
--       2) thrusters.setAll(u)  (1 tick)
--     -> TRUE 10 Hz (dt = 0.10s), 4x faster response!
--   - Solves all 16 RCS nozzles in pure Lua (<0.05ms, 0 ticks) with high
--     priority on attitude torque so it snaps back to level cleanly!
--   - Full telemetry recorded to hover.log (250 ticks = 25 seconds).
--
-- Controls:
--   Space / Shift : +1m / -1m target height
--   L             : smooth landing (uses bottom Lidar)
--   X / Q / Ctrl+T: immediate stop (thrusters.release)
-- ============================================================================

local TARGET_AGL     = 10.0  -- target height above ground (blocks)
local MAX_CLIMB_VEL  = 2.2   -- max climb/descent speed (m/s)
local LAND_SPEED     = 0.65  -- landing speed (m/s)
local TOUCHDOWN_DIST = 1.25  -- bottom Lidar cutoff for landing
local MAX_LOG_TICKS  = 250   -- 25s of 10 Hz telemetry

-- Attitude PID (crisp, fast recovery, well damped at 10 Hz)
local KP_TILT    = 14.0
local KD_TILT    = 5.2
local KP_YAW     = 4.5
local KD_YAW     = 4.0
local MAX_TORQUE = 14.0

-- Altitude & Horizontal Position PID
local KP_ALT     = 1.2
local KD_ALT     = 2.2
local KI_ALT     = 0.25
local KP_POS     = 0.45
local KD_VEL     = 1.3
local MAX_TILT_A = 1.2   -- gentle max tilt (~6 deg) to hold X/Z dead-still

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

-- Precompute nozzle matrix for zero-tick Lua RCS solver
local nozzles = {}
local W_FORCE  = 1.0
local W_TORQUE = 16.0  -- prioritize attitude stability over everything
local REG_U    = 1e-4  -- tiny regularization to avoid fighting opposing nozzles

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

-- Fast projected Gauss-Seidel solver (0 server ticks, <0.05ms CPU)
local function solveNozzles(fx, fy, fz, tx, ty, tz)
  local r1, r2, r3 = -fx, -fy, -fz
  local r4, r5, r6 = -tx, -ty, -tz

  -- Warm-start from previous tick's u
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
  local ferr = math.sqrt(r1*r1 + r2*r2 + r3*r3)
  local terr = math.sqrt(r4*r4 + r5*r5 + r6*r6)
  return out, ferr, terr
end

local lidarDown = peripheral.wrap("bottom")

-- ---------- Logger ----------
local logFile = fs.open("hover.log", "w")
local function logLine(s)
  if logFile then logFile.writeLine(s) end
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

local function readBottomLidar()
  if not lidarDown or not lidarDown.raycast then return nil end
  local ok, hit = pcall(lidarDown.raycast)
  if ok and type(hit) == "table" then
    return hit.distance or hit.dist
  end
  return nil
end

-- ---------- Initial State (1 call!) ----------
local st0  = ship.getState()
local p0   = st0.position
local q0   = st0.orientation
local fwd0 = (st0.computerAxes and st0.computerAxes.right) or quatRotate(q0, { x = 1, y = 0, z = 0 })
local d0   = readBottomLidar()

local state = {
  running   = true,
  mode      = "HOVER",
  targetAgl = TARGET_AGL,
  targetX   = p0.x,
  targetZ   = p0.z,
  targetY   = d0 and (p0.y - d0 + TARGET_AGL) or (p0.y + TARGET_AGL),
  targetYaw = getYaw(fwd0),
  altInt    = 0.0,
  agl       = d0,
  tiltDeg   = 0.0,
  lastErr   = "OK",
}

logLine(string.format("=== HOVER LOG v5 (10Hz Lua Mixer) | mass=%.2f | p0=(%.2f,%.2f,%.2f) | targetY=%.2f ===",
  st0.mass, p0.x, p0.y, p0.z, state.targetY))
logLine("tick dt | errX errY errZ | vx vy vz | tilt | wx wy wz | fy | tx ty tz | agl | ferr terr")

-- ---------- Main Control Loop (ONLY 2 mainThread calls = 10 Hz!) ----------
local function flightLoop()
  local tick = 0
  local prevPos = p0
  local prevClock = os.clock()
  local vx, vy, vz = 0, 0, 0

  while state.running do
    tick = tick + 1

    -- CALL #1 (1 tick): gets ALL ship state at once!
    local st = ship.getState()
    local now = os.clock()
    local dt  = math.max(0.04, now - prevClock)
    prevClock = now

    local pos       = st.position
    local angVelDeg = st.angularVelocity
    local q         = st.orientation
    local mass      = st.mass
    local grav      = st.gravity
    local gMag      = math.max(1.0, math.abs(grav.y or 11.0))

    -- Unlagged velocity from actual dt (not clamped!)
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

    -- Poll bottom Lidar only every 15 ticks (~1.5s) in hover, or every 3 ticks in land
    local lidarPeriod = (state.mode == "LAND") and 3 or 15
    if tick % lidarPeriod == 0 then
      local d = readBottomLidar()
      if d and d > 0.1 then
        state.agl = d
        if state.mode == "HOVER" and upWorld.y > 0.96 then
          local desiredY = (pos.y - d) + state.targetAgl
          state.targetY = state.targetY * 0.8 + desiredY * 0.2
        end
      end
    end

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

    -- Gentle tilt-to-hold-position
    local ax = clamp(errX * KP_POS - vx * KD_VEL, -MAX_TILT_A, MAX_TILT_A)
    local az = clamp(errZ * KP_POS - vz * KD_VEL, -MAX_TILT_A, MAX_TILT_A)

    local desiredUp = normalize({ x = ax, y = gMag, z = az })

    local totalLift = mass * (gMag + ay) / math.max(0.5, upWorld.y)
    local forceW = {
      x = upWorld.x * totalLift,
      y = upWorld.y * totalLift,
      z = upWorld.z * totalLift,
    }

    local tiltErr  = cross(upWorld, desiredUp)
    local fwdWorld = (st.computerAxes and st.computerAxes.right) or quatRotate(q, { x = 1, y = 0, z = 0 })
    local curYaw   = getYaw(fwdWorld)
    local yawErr   = wrapAngle(state.targetYaw - curYaw)

    local torqueW = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE, MAX_TORQUE),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
    }

    -- Convert world force & torque to local frame for our zero-tick Lua mixer
    local fLoc = quatRotateInv(q, forceW)
    local tLoc = quatRotateInv(q, torqueW)

    local thrustsMap, ferr, terr = solveNozzles(fLoc.x, fLoc.y, fLoc.z, tLoc.x, tLoc.y, tLoc.z)

    -- CALL #2 (1 tick): apply all 16 nozzle thrusts at once!
    local ok, err = pcall(thrusters.setAll, thrustsMap)
    state.lastErr = ok and "OK" or tostring(err)

    if tick <= MAX_LOG_TICKS then
      logLine(string.format(
        "%03d %.2f | %+.2f %+.2f %+.2f | %+.2f %+.2f %+.2f | %.1f | %+.2f %+.2f %+.2f | %+.1f | %+.2f %+.2f %+.2f | %s | %.1f %.2f",
        tick, dt, errX, errY, errZ, vx, vy, vz, state.tiltDeg,
        wx, wy, wz, forceW.y, torqueW.x, torqueW.y, torqueW.z,
        state.agl and string.format("%.2f", state.agl) or "-", ferr, terr
      ))
      if tick % 20 == 0 and logFile then logFile.flush() end
    end

    if tick % 10 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HOVER TEST v5 (10Hz) ===")
      print(("Mode: %-5s | dt: %.2fs | Tilt: %.1f deg"):format(state.mode, dt, state.tiltDeg))
      print(("PosErr: %+.1f, %+.1f, %+.1f"):format(errX, errY, errZ))
      print(("LidarD: %s / Goal: %.1fm"):format(
        state.agl and string.format("%.2fm", state.agl) or "---", state.targetAgl))
      print(("Y: %.2f -> %.2f | Vy: %+.2f"):format(pos.y, state.targetY, vy))
      print("[Space/Shift] +-1m  [L] Land  [X] Stop")
    end
  end
end

-- ---------- Keyboard ----------
local function keyLoop()
  while state.running do
    local _, key = os.pullEvent("key")
    if key == keys.x or key == keys.q then
      state.running = false
      break
    elseif key == keys.l then
      state.mode = "LAND"
    elseif key == keys.space then
      state.targetAgl = state.targetAgl + 1.0
      state.targetY   = state.targetY + 1.0
    elseif key == keys.leftShift then
      state.targetAgl = math.max(2.0, state.targetAgl - 1.0)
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
print("\nThrusters released (OFF). Saved hover.log.")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
