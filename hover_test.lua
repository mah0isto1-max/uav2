-- ============================================================================
-- hover_test.lua (v4) — Dead-Still 10m AGL Hover + Crisp 6-DOF Stabilization
-- Fixed from hover.log analysis:
--   1. Fixed YAW sign bug: atan2(-fwd.z, fwd.x) (was positive feedback!).
--   2. Removed extra sleep(0.05) lag & lowered Lidar poll to 2 Hz -> faster loop!
--   3. Quadcopter-style tilt-to-hold-position (since 4 side-mounted RCS have
--      no local-X sideways nozzles, gentle <=8 deg tilt holds X/Z with ~0 error).
--   4. Stronger, crisp self-leveling (KP_TILT=16, KD_TILT=5.5, MAX_TORQUE=14).
--
-- Controls:
--   Space / Shift : +1m / -1m target height
--   L             : smooth landing (uses bottom Lidar)
--   X / Q / Ctrl+T: immediate stop (thrusters.release)
-- ============================================================================

local TARGET_AGL     = 10.0  -- target height above ground (blocks)
local MAX_CLIMB_VEL  = 2.5   -- max climb/descent speed (m/s)
local LAND_SPEED     = 0.65  -- landing speed (m/s)
local TOUCHDOWN_DIST = 1.25  -- bottom Lidar cutoff for landing
local MAX_LOG_TICKS  = 250   -- optional telemetry log

-- Attitude PID (crisp recovery, zero overshoot)
local KP_TILT    = 16.0  -- fast self-leveling when pushed/tilted
local KD_TILT    = 5.5   -- angular damping (rad/s)
local KP_YAW     = 5.0   -- heading hold
local KD_YAW     = 4.5   -- yaw damping (rad/s)
local MAX_TORQUE = 14.0  -- strong enough for quick recovery, safe from flip

-- Altitude & Horizontal Position PID
local KP_ALT     = 1.2
local KD_ALT     = 1.9
local KI_ALT     = 0.30
local KP_POS     = 0.55
local KD_VEL     = 1.4
local MAX_TILT_A = 1.8   -- max horizontal accel via tilt (~9 deg)

-- ---------- API Check ----------
if not ship or not thrusters then
  error("Missing 'ship' or 'thrusters' API (Create: Propulsion).")
end
if not ship.isOnShip() then
  error("UAV is not assembled as a ship.")
end

local thrusterList = thrusters.list()
if #thrusterList == 0 then
  error("thrusters.list() is empty!")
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

local function wrapAngle(a)
  while a > math.pi do a = a - 2 * math.pi end
  while a < -math.pi do a = a + 2 * math.pi end
  return a
end

local function getForwardWorld(q)
  if ship.getComputerAxes then
    local ok, axes = pcall(ship.getComputerAxes, "world")
    if ok and axes and axes.right then
      return axes.right -- right side of computer faces forward
    end
  end
  return quatRotate(q, { x = 1, y = 0, z = 0 })
end

-- Right-hand rule around +Y: +Y rotation turns +X toward -Z!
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

-- ---------- Initial State ----------
local p0   = ship.getPosition()
local q0   = ship.getOrientation()
local fwd0 = getForwardWorld(q0)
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

logLine(string.format("=== HOVER LOG v4 | mass=%.2f | p0=(%.2f,%.2f,%.2f) | targetY=%.2f ===",
  ship.getMass(), p0.x, p0.y, p0.z, state.targetY))
logLine("tick dt | errX errY errZ | vx vy vz | tilt | wx wy wz | fy | tx ty tz | agl | resF_err")

-- ---------- Main Control Loop ----------
local function flightLoop()
  local tick = 0
  local prevPos = ship.getPosition()
  local prevClock = os.clock()
  local vx, vy, vz = 0, 0, 0

  while state.running do
    tick = tick + 1

    local now = os.clock()
    local dt  = clamp(now - prevClock, 0.04, 0.25)
    prevClock = now

    local pos       = ship.getPosition()
    local angVelDeg = ship.getAngularVelocity("world")
    local q         = ship.getOrientation()
    local mass      = ship.getMass()
    local grav      = ship.getGravity("world")
    local gMag      = math.max(1.0, math.abs(grav.y or 11.0))

    -- Fast, low-lag velocity estimate
    local rawVx = (pos.x - prevPos.x) / dt
    local rawVy = (pos.y - prevPos.y) / dt
    local rawVz = (pos.z - prevPos.z) / dt
    prevPos = pos

    vx = vx * 0.25 + rawVx * 0.75
    vy = vy * 0.25 + rawVy * 0.75
    vz = vz * 0.25 + rawVz * 0.75

    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    state.tiltDeg = math.deg(math.acos(clamp(upWorld.y, -1, 1)))

    -- Poll bottom Lidar only every 10 ticks (~2 Hz) so it never slows the PID loop
    if tick % 10 == 0 then
      local d = readBottomLidar()
      if d and d > 0.1 then
        state.agl = d
        if state.mode == "HOVER" and upWorld.y > 0.96 then
          local desiredY = (pos.y - d) + state.targetAgl
          state.targetY = state.targetY * 0.8 + desiredY * 0.2
        end
      end
    end

    -- Vertical acceleration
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

    -- Horizontal acceleration -> achieved cleanly by gentle tilt (like a quadcopter!)
    local ax = clamp(errX * KP_POS - vx * KD_VEL, -MAX_TILT_A, MAX_TILT_A)
    local az = clamp(errZ * KP_POS - vz * KD_VEL, -MAX_TILT_A, MAX_TILT_A)

    local desiredUp = normalize({ x = ax, y = gMag, z = az })

    -- Pure thrust along the drone's current UP axis (always 100% achievable by the 4 RCS!)
    local totalLift = mass * (gMag + ay) / math.max(0.5, upWorld.y)
    local force = {
      x = upWorld.x * totalLift,
      y = upWorld.y * totalLift,
      z = upWorld.z * totalLift,
    }

    -- Attitude stabilization toward desiredUp + locked Yaw (fixed sign!)
    local tiltErr  = cross(upWorld, desiredUp)
    local fwdWorld = getForwardWorld(q)
    local curYaw   = getYaw(fwdWorld)
    local yawErr   = wrapAngle(state.targetYaw - curYaw)

    local torque = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE, MAX_TORQUE),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
    }

    local resFerr = 0
    local ok, res = pcall(thrusters.allocate, force, torque, "world")
    if ok and res and res.thrusts then
      local ok2, err2 = pcall(thrusters.setAll, res.thrusts)
      state.lastErr = ok2 and "OK" or tostring(err2)
      if res.force then
        local dfx = (res.force.x or 0) - force.x
        local dfy = (res.force.y or 0) - force.y
        local dfz = (res.force.z or 0) - force.z
        resFerr = math.sqrt(dfx*dfx + dfy*dfy + dfz*dfz)
      end
    else
      state.lastErr = tostring(res)
    end

    if tick <= MAX_LOG_TICKS then
      logLine(string.format(
        "%03d %.2f | %+.2f %+.2f %+.2f | %+.2f %+.2f %+.2f | %.1f | %+.2f %+.2f %+.2f | %+.1f | %+.2f %+.2f %+.2f | %s | %.1f",
        tick, dt, errX, errY, errZ, vx, vy, vz, state.tiltDeg,
        wx, wy, wz, force.y, torque.x, torque.y, torque.z,
        state.agl and string.format("%.2f", state.agl) or "-", resFerr
      ))
      if tick % 20 == 0 and logFile then logFile.flush() end
    end

    if tick % 8 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HOVER TEST v4 (10m AGL) ===")
      print(("Mode: %-5s | dt: %.2fs | Tilt: %.1f deg"):format(state.mode, dt, state.tiltDeg))
      print(("PosErr: %+.1f, %+.1f, %+.1f"):format(errX, errY, errZ))
      print(("LidarD: %s / Goal: %.1fm"):format(
        state.agl and string.format("%.2fm", state.agl) or "---", state.targetAgl))
      print(("Y: %.2f -> %.2f | Vy: %+.2f"):format(pos.y, state.targetY, vy))
      print("[Space/Shift] +-1m  [L] Land  [X] Stop")
    end

    -- Only sleep if the loop ran faster than 1 tick (thrusters calls already yield!)
    if (os.clock() - now) < 0.04 then
      sleep(0.05)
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
print("\nThrusters released (OFF).")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
