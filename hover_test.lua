-- ============================================================================
-- hover_test.lua (v3) — 10m AGL Hover + Full 6-DOF Stabilization
-- Calibrated directly from diag.log:
--   - Measured effective rotational inertia in pN units: I_eff ~= 1.72
--   - Previous torque (43+ pN*m) was 10x too strong -> now capped at 8.0 pN*m
--   - Uses measured velocity (pos - prevPos)/dt + exact rad/s angular damping
--   - Clean ASCII HUD (no Cyrillic mojibake in CraftOS)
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

-- Attitude PID (total pN*m, calibrated for I_eff ~= 1.72 -> overdamped, zero flip!)
local KP_TILT    = 7.0   -- horizon leveling (roll & pitch -> 0)
local KD_TILT    = 6.5   -- angular rate damping (rad/s)
local KP_YAW     = 3.5   -- heading hold
local KD_YAW     = 4.5   -- yaw rate damping (rad/s)
local MAX_TORQUE = 8.0   -- safe torque cap (prevents flipping / thrust starvation)

-- Position & Altitude PID (in m/s^2, multiplied by mass)
local KP_POS = 0.8
local KD_VEL = 2.0
local KP_ALT = 1.4
local KD_ALT = 2.8
local KI_ALT = 0.25      -- eliminates any small gravity/mass offset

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
  targetYaw = math.atan2(fwd0.z, fwd0.x),
  altInt    = 0.0,
  agl       = d0,
  tiltDeg   = 0.0,
  lastErr   = "OK",
}

-- ---------- Main Control Loop (20 Hz) ----------
local function flightLoop()
  local tick = 0
  local prevPos = ship.getPosition()
  local prevClock = os.clock()
  local vx, vy, vz = 0, 0, 0

  while state.running do
    tick = tick + 1

    local now       = os.clock()
    local dt        = clamp(now - prevClock, 0.02, 0.2)
    prevClock       = now

    local pos       = ship.getPosition()
    local angVelDeg = ship.getAngularVelocity("world")
    local q         = ship.getOrientation()
    local mass      = ship.getMass()
    local grav      = ship.getGravity("world")

    -- Smooth finite-difference velocity (works even when ship.getVelocity reads 0)
    local rawVx = (pos.x - prevPos.x) / dt
    local rawVy = (pos.y - prevPos.y) / dt
    local rawVz = (pos.z - prevPos.z) / dt
    prevPos = pos

    vx = vx * 0.5 + rawVx * 0.5
    vy = vy * 0.5 + rawVy * 0.5
    vz = vz * 0.5 + rawVz * 0.5

    -- Angular velocity: degrees/sec -> rad/sec
    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    state.tiltDeg = math.deg(math.acos(clamp(upWorld.y, -1, 1)))

    -- Bottom Lidar (10 Hz)
    if tick % 2 == 0 then
      local d = readBottomLidar()
      if d and d > 0.1 then
        state.agl = d
        if state.mode == "HOVER" and upWorld.y > 0.94 then
          local desiredY = (pos.y - d) + state.targetAgl
          state.targetY = state.targetY * 0.85 + desiredY * 0.15
        end
      end
    end

    -- Vertical acceleration
    local ay
    if state.mode == "LAND" then
      if state.agl and state.agl <= TOUCHDOWN_DIST then
        state.running = false
        break
      end
      ay = clamp((-LAND_SPEED - vy) * KD_ALT, -3.0, 3.0)
    else
      local altErr    = state.targetY - pos.y
      state.altInt    = clamp(state.altInt + altErr * dt, -4.0, 4.0)
      local desiredVy = clamp(altErr * KP_ALT, -MAX_CLIMB_VEL, MAX_CLIMB_VEL)
      ay = clamp((desiredVy - vy) * KD_ALT + state.altInt * KI_ALT, -4.0, 5.0)
    end

    -- Horizontal position hold
    local ax = clamp((state.targetX - pos.x) * KP_POS - vx * KD_VEL, -2.5, 2.5)
    local az = clamp((state.targetZ - pos.z) * KP_POS - vz * KD_VEL, -2.5, 2.5)

    local force = {
      x = mass * (ax - grav.x),
      y = mass * (ay - grav.y),
      z = mass * (az - grav.z),
    }

    -- Attitude stabilization (calibrated directly to I_eff ~= 1.72)
    local tiltErr  = cross(upWorld, { x = 0, y = 1, z = 0 })
    local fwdWorld = getForwardWorld(q)
    local curYaw   = math.atan2(fwdWorld.z, fwdWorld.x)
    local yawErr   = wrapAngle(state.targetYaw - curYaw)

    local torque = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE, MAX_TORQUE),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
    }

    local ok, res = pcall(thrusters.allocate, force, torque, "world")
    if ok and res and res.thrusts then
      local ok2, err2 = pcall(thrusters.setAll, res.thrusts)
      state.lastErr = ok2 and "OK" or tostring(err2)
    else
      state.lastErr = tostring(res)
    end

    if tick % 5 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HOVER TEST v3 (10m AGL) ===")
      print(("Mode: %-5s | Mass: %.1f | Noz: %d"):format(state.mode, mass, #thrusterList))
      print(("Tilt: %.1f deg | Vy: %.2f m/s"):format(state.tiltDeg, vy))
      print(("LidarD: %s / Goal: %.1fm"):format(
        state.agl and string.format("%.2fm", state.agl) or "---", state.targetAgl))
      print(("Y: %.2f -> %.2f | Err: %s"):format(pos.y, state.targetY, state.lastErr))
      print("")
      print("[Space/Shift] +-1m  [L] Land  [X] Stop")
    end

    sleep(0.05)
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

term.setTextColor(colors.yellow)
print("\nThrusters released (OFF).")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
