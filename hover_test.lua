-- ============================================================================
-- hover_test.lua (v3-log) — 10m AGL Hover + Full 6-DOF Stabilization + hover.log
-- Records first 250 ticks (12.5s) of flight to hover.log for exact PID tuning.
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
local MAX_LOG_TICKS  = 250   -- 12.5 seconds of flight telemetry

-- Attitude PID (total pN*m)
local KP_TILT    = 7.0
local KD_TILT    = 6.5
local KP_YAW     = 3.5
local KD_YAW     = 4.5
local MAX_TORQUE = 8.0

-- Position & Altitude PID
local KP_POS = 0.8
local KD_VEL = 2.0
local KP_ALT = 1.4
local KD_ALT = 2.8
local KI_ALT = 0.25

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
  if logFile then
    logFile.writeLine(s)
  end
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
      return axes.right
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

logLine(string.format("=== HOVER LOG v3 | mass=%.2f | p0=(%.2f,%.2f,%.2f) | d0=%s | targetY=%.2f ===",
  ship.getMass(), p0.x, p0.y, p0.z, tostring(d0), state.targetY))
logLine("tick | dt | errX errY errZ | vx vy vz | tilt | wx wy wz | fx fy fz | tx ty tz | agl | targetY | resF_err")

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

    local rawVx = (pos.x - prevPos.x) / dt
    local rawVy = (pos.y - prevPos.y) / dt
    local rawVz = (pos.z - prevPos.z) / dt
    prevPos = pos

    vx = vx * 0.5 + rawVx * 0.5
    vy = vy * 0.5 + rawVy * 0.5
    vz = vz * 0.5 + rawVz * 0.5

    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    state.tiltDeg = math.deg(math.acos(clamp(upWorld.y, -1, 1)))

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

    local errX = state.targetX - pos.x
    local errY = state.targetY - pos.y
    local errZ = state.targetZ - pos.z

    local ax = clamp(errX * KP_POS - vx * KD_VEL, -2.5, 2.5)
    local az = clamp(errZ * KP_POS - vz * KD_VEL, -2.5, 2.5)

    local force = {
      x = mass * (ax - grav.x),
      y = mass * (ay - grav.y),
      z = mass * (az - grav.z),
    }

    local tiltErr  = cross(upWorld, { x = 0, y = 1, z = 0 })
    local fwdWorld = getForwardWorld(q)
    local curYaw   = math.atan2(fwdWorld.z, fwdWorld.x)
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
        "%03d %.2f | %+.2f %+.2f %+.2f | %+.2f %+.2f %+.2f | %.1f | %+.2f %+.2f %+.2f | %+.1f %+.1f %+.1f | %+.2f %+.2f %+.2f | %s | %.2f | %.1f",
        tick, dt, errX, errY, errZ, vx, vy, vz, state.tiltDeg,
        wx, wy, wz, force.x, force.y, force.z, torque.x, torque.y, torque.z,
        state.agl and string.format("%.2f", state.agl) or "-", state.targetY, resFerr
      ))
      if tick % 20 == 0 and logFile then logFile.flush() end
    end

    if tick % 5 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HOVER TEST v3 (LOG) ===")
      print(("Mode: %-5s | Log: %d/%d"):format(state.mode, math.min(tick, MAX_LOG_TICKS), MAX_LOG_TICKS))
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
if logFile then
  logFile.flush()
  logFile.close()
end

term.setTextColor(colors.yellow)
print("\nThrusters released. Saved hover.log!")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
