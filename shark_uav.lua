-- ============================================================================
-- shark_uav.lua (v2) — SHARK Recon UAV (Max 4096-Ray Lidar + Battery Telemetry
--                    + Rock-Solid Hover + Remote Player Patrol + 25 m/s Core)
--
-- Connections on UAV computer:
--   bottom   : Bottom Lidar (AGL + flat landing + 64m 90deg 4096-ray scan)
--   right    : Front Lidar (obstacle avoidance + 64m 90deg 4096-ray scan)
--   Signal 2 : Signal Port -> Front Aviation Radar
--   Signal 3 : Signal Port -> Back Aviation Radar
--   Signal 4 : Signal Port -> Accumulator (charge %, Wh, voltage, flight time)
--
-- Web GCS: ws://127.0.0.1:8765/uav (open http://127.0.0.1:8765 in browser)
-- ============================================================================

local WS_URL          = "ws://127.0.0.1:8765/uav"
local RADAR_FRONT_PIN = 2
local RADAR_BACK_PIN  = 3
local BATTERY_PIN     = 4

local DEFAULT_AGL     = 18.0
local DEFAULT_RADIUS  = 16.0
local ORBIT_SPEED     = 12.0
local PATROL_SPEED    = 10.0
local TRANSIT_SPEED   = 25.0
local BRAKE_DECEL     = 6.0
local STANDOFF_DIST   = 5.0
local LOST_TIMEOUT    = 5.0
local DRONE_MARGIN    = 4.5
local MAX_CLIMB_VEL   = 6.5
local LAND_SPEED      = 0.65
local TOUCHDOWN_DIST  = 1.25
local MAX_LOG_TICKS   = 1200  -- 2 min of 10 Hz telemetry -> shark.log

-- Lidar ABSOLUTE MAXIMUM (Create: Propulsion hard limits)
local LIDAR_MAX_RANGE = 64.0  -- getMaxRange() == 64.0
local LIDAR_MAX_ANGLE = 90.0  -- getMaxAngle() == 90.0 (180-deg full cone)
local LIDAR_SCAN_RAYS = 4096  -- getMaxScanRays() == 4096 (MAXIMUM!)

-- ElectroEnergetics default single-cell accumulator capacity (~24V * 10000C / 3600 ≈ 66.7 Wh; auto-scaled if peripheral reports capacity)
local DEFAULT_ACCUM_WH = 66.7

-- Flat-ground landing search parameters
local LAND_SCAN_AGL   = 6.5
local LAND_PATCH_R    = 2.2
local LAND_FLAT_MAX   = 0.55

-- Calibrated Attitude PID
local KP_TILT    = 65.0
local KD_TILT    = 38.0
local KP_YAW     = 22.0
local KD_YAW     = 18.0
local MAX_TORQUE = 36.0

-- Calibrated Altitude & Horizontal Velocity PID
local KP_ALT         = 1.4
local KD_ALT         = 2.2
local KI_ALT         = 0.30
local KV_Z           = 2.4
local KV_X           = 0.72
local KV_X_HOVER     = 0.42  -- ultra-smooth zero-wobble precision hover!
local MAX_TILT_HOVER = 0.75
local MAX_TILT_CHASE = 7.0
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

-- ---------- Persistent Telemetry Logger (shark.log) ----------
local logFile = fs.open("shark.log", "w")
local function logLine(s)
  if logFile then logFile.writeLine(s) end
end

-- ---------- Peripherals (cached once!) ----------
local lidarDown  = peripheral.wrap("bottom")
local lidarFront = peripheral.wrap("right")

local cachedRadars = {}
local batteryPeriph = nil
local batteryPeriphType = "none"

if cee then
  for _, pin in ipairs({ RADAR_FRONT_PIN, RADAR_BACK_PIN }) do
    if cee.hasPeripheral(pin) then
      local r = cee.getPeripheral(pin)
      if r and r.getTracks then
        cachedRadars[#cachedRadars + 1] = r
      end
    end
  end
  if cee.hasPeripheral(BATTERY_PIN) then
    batteryPeriph = cee.getPeripheral(BATTERY_PIN)
    local okT, pt = pcall(cee.getPeripheralType, BATTERY_PIN)
    if okT and pt then batteryPeriphType = tostring(pt) end
    local mList = {}
    if type(batteryPeriph) == "table" then
      for k, _ in pairs(batteryPeriph) do mList[#mList + 1] = tostring(k) end
    end
    logLine("BATTERY PERIPH pin=4 type=" .. batteryPeriphType .. " methods=" .. table.concat(mList, ","))
  else
    logLine("BATTERY PIN 4: no peripheral (using analog/voltage/cee power telemetry)")
  end
end

local function readLidarRay(lidar)
  if not lidar or not lidar.raycast then return nil end
  local ok, hit = pcall(lidar.raycast, { range = LIDAR_MAX_RANGE, blockState = false, fluids = true })
  if ok and type(hit) == "table" then
    return hit.distance or hit.dist
  end
  return nil
end

-- ---------- Battery & Electrical Telemetry Reader (Signal 4 + cee) ----------
local function readPowerStats()
  local busV = 0.0
  local powerW = 0.0
  local currentA = 0.0
  local pct = nil
  local energyWh = nil
  local capWh = DEFAULT_ACCUM_WH
  local src = "bus"

  if cee then
    local okV, v = pcall(cee.getPowerVoltage)
    if okV and type(v) == "number" then busV = v end
    local okW, w = pcall(cee.getDeliveredPower)
    if okW and type(w) == "number" then powerW = w end
    local okA, a = pcall(cee.getSupplyCurrent)
    if okA and type(a) == "number" then currentA = a end

    -- 1. Try peripheral on Signal 4 (if any energy/charge/gauge methods exist)
    if batteryPeriph then
      if batteryPeriph.getEnergy and batteryPeriph.getEnergyCapacity then
        local ok1, e = pcall(batteryPeriph.getEnergy)
        local ok2, c = pcall(batteryPeriph.getEnergyCapacity)
        if ok1 and ok2 and type(e) == "number" and type(c) == "number" and c > 0 then
          pct = (e / c) * 100.0
          energyWh = e
          capWh = c
          src = "periph"
        end
      elseif batteryPeriph.getCharge then
        local ok1, ch = pcall(batteryPeriph.getCharge)
        if ok1 and type(ch) == "number" then
          pct = (ch <= 1.0) and (ch * 100.0) or ch
          src = "periph"
        end
      elseif batteryPeriph.getValue then
        local ok1, val = pcall(batteryPeriph.getValue)
        if ok1 and type(val) == "number" then
          busV = math.abs(val)
          src = "gauge"
        end
      end
    end

    -- 2. Try Signal Port analog comparator input (0..15) on Signal 4
    if pct == nil then
      local okAn, an = pcall(cee.getAnalogInput, BATTERY_PIN)
      if okAn and type(an) == "number" and an > 0 then
        pct = (an / 15.0) * 100.0
        src = "analog"
      end
    end

    -- 3. Fallback: estimate SOC from ElectroEnergetics Accumulator OCV curve!
    --    V_oc(soc) = V_nom * (0.25 + log10(1000 * soc) / 4)
    if pct == nil then
      local okSV, sv = pcall(cee.getSignalVoltage, BATTERY_PIN)
      local measV = (okSV and type(sv) == "number" and math.abs(sv) > 1.0) and math.abs(sv) or busV
      if measV > 1.0 then
        -- Detect nominal bank voltage (10V, 24V, 48V, 110V, 220V)
        local vNom = 24.0
        if measV <= 12.0 then vNom = 10.0
        elseif measV <= 28.0 then vNom = 24.0
        elseif measV <= 56.0 then vNom = 48.0
        elseif measV <= 130.0 then vNom = 110.0
        else vNom = 220.0 end
        local ratio = measV / vNom
        local soc = (10 ^ (4.0 * (ratio - 0.25))) / 1000.0
        if soc < 0 then soc = 0 elseif soc > 1 then soc = 1 end
        pct = soc * 100.0
        src = "ocv"
      else
        pct = 0.0
      end
    end
  else
    pct = 100.0
  end

  if pct < 0 then pct = 0 elseif pct > 100 then pct = 100 end
  if energyWh == nil then
    energyWh = (pct / 100.0) * capWh
  end

  local flightSec = -1
  if powerW > 0.25 then
    flightSec = (energyWh * 3600.0) / powerW
  end

  return {
    v         = math.floor(busV * 10) / 10,
    w         = math.floor(powerW * 10) / 10,
    a         = math.floor(currentA * 100) / 100,
    pct       = math.floor(pct * 10) / 10,
    wh        = math.floor(energyWh * 10) / 10,
    flightSec = math.floor(flightSec),
    src       = src,
  }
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
local d0    = readLidarRay(lidarDown)

local PROBE_OFFSETS = {
  { 0, 0 },
  {  LAND_PATCH_R, 0 },
  { -LAND_PATCH_R, 0 },
  { 0,  LAND_PATCH_R },
  { 0, -LAND_PATCH_R },
}

local state = {
  running      = true,
  ws           = nil,
  wsConnected  = false,
  wsErr        = nil,
  mode         = "HOVER", -- "HOVER" | "ORBIT" | "LOCK" | "PATROL_PLAYERS" | "CHASE_PLAYER" | "RTH" | "GOTO_LAND" | "LAND_SCAN" | "LAND" | "LANDED" | "SELF_RIGHT"
  prevMode     = "HOVER",
  homeX        = p0.x,
  homeY        = p0.y,
  homeZ        = p0.z,
  patrolX      = p0.x,
  patrolZ      = p0.z,
  curPos       = p0,
  vel          = { x = 0, y = 0, z = 0 },
  upY          = 1.0,
  pitchDeg     = 0.0,
  rollDeg      = 0.0,
  tiltDeg      = 0.0,
  speed        = 0.0,
  targetAgl    = DEFAULT_AGL,
  orbitRadius  = DEFAULT_RADIUS,
  maxSpeed     = TRANSIT_SPEED,
  orbitAngle   = 0.0,
  targetX      = p0.x,
  targetZ      = p0.z,
  lockId       = nil,
  lockCat      = nil,
  lockName     = nil,
  chasePlayer  = nil,
  lastPlayerAt = -999,
  goalX        = p0.x,
  goalZ        = p0.z,
  targetY      = d0 and (p0.y - d0 + DEFAULT_AGL) or (p0.y + DEFAULT_AGL),
  curYaw       = getYaw(nose0),
  targetYaw    = getYaw(nose0),
  altInt       = 0.0,
  agl          = d0 or 0.0,
  frontDist    = nil,
  obstacleHold = 0,
  radarsFound  = #cachedRadars,
  radars       = {},
  lidarEnts    = {},
  fusedTracks  = {},
  nextTrackSeq = 1,
  power        = readPowerStats(),
  scansSent    = 0,
  -- Turtle mode
  selfRightTicks = 0,
  -- Flat-ground landing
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
  state.lockId       = nil
  state.chasePlayer  = nil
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

local function handleCommand(cmd)
  if type(cmd) ~= "table" or not cmd.action then return end
  local act = cmd.action

  if cmd.alt then
    state.targetAgl = clamp(tonumber(cmd.alt) or state.targetAgl, 5.0, 58.0)
  end
  if cmd.radius then
    state.orbitRadius = clamp(tonumber(cmd.radius) or state.orbitRadius, 6.0, 48.0)
  end
  if cmd.speed then
    state.maxSpeed = clamp(tonumber(cmd.speed) or state.maxSpeed, 3.0, 25.0)
  end

  if act == "orbit" and cmd.x and cmd.z then
    state.targetX     = tonumber(cmd.x)
    state.targetZ     = tonumber(cmd.z)
    state.lockId      = nil
    state.chasePlayer = nil
    state.orbitAngle  = math.atan2(state.curPos.z - state.targetZ, state.curPos.x - state.targetX)
    state.mode        = "ORBIT"
    logLine(string.format("CMD ORBIT (%.1f, %.1f) alt=%.0f rad=%.0f", state.targetX, state.targetZ, state.targetAgl, state.orbitRadius))
  elseif act == "hover" and cmd.x and cmd.z then
    state.targetX     = tonumber(cmd.x)
    state.targetZ     = tonumber(cmd.z)
    state.lockId      = nil
    state.chasePlayer = nil
    state.mode        = "HOVER"
    logLine(string.format("CMD HOVER (%.1f, %.1f) alt=%.0f", state.targetX, state.targetZ, state.targetAgl))
  elseif act == "lock" and cmd.id ~= nil then
    state.lockId      = tostring(cmd.id)
    state.lockCat     = cmd.cat and tostring(cmd.cat) or nil
    state.lockName    = cmd.name and tostring(cmd.name) or nil
    state.chasePlayer = nil
    -- Snap initial target position immediately from current radar list
    for _, r in ipairs(state.radars) do
      if r.id == state.lockId then
        state.targetX  = r.x
        state.targetZ  = r.z
        state.lockCat  = r.cat
        state.lockName = r.name
        break
      end
    end
    state.mode        = "LOCK"
    logLine("CMD LOCK id=" .. state.lockId .. " cat=" .. tostring(state.lockCat) .. " name=" .. tostring(state.lockName))
  elseif act == "patrol_players" then
    state.patrolX     = cmd.x and tonumber(cmd.x) or state.curPos.x
    state.patrolZ     = cmd.z and tonumber(cmd.z) or state.curPos.z
    state.targetX     = state.patrolX
    state.targetZ     = state.patrolZ
    state.lockId      = nil
    state.chasePlayer = nil
    state.mode        = "PATROL_PLAYERS"
    logLine(string.format("CMD PATROL_PLAYERS center=(%.1f, %.1f) rad=%.0f", state.patrolX, state.patrolZ, state.orbitRadius))
  elseif act == "rth" then
    state.targetX     = state.homeX
    state.targetZ     = state.homeZ
    state.lockId      = nil
    state.chasePlayer = nil
    state.mode        = "RTH"
    logLine("CMD RTH")
  elseif act == "land" then
    if state.mode ~= "LANDED" then
      startLandSearch(state.curPos.x, state.curPos.z)
      logLine("CMD LAND_SCAN")
    end
  elseif act == "land_now" then
    if state.mode ~= "LANDED" then
      state.lockId      = nil
      state.chasePlayer = nil
      state.goalX       = state.curPos.x
      state.goalZ       = state.curPos.z
      state.targetX     = state.curPos.x
      state.targetZ     = state.curPos.z
      state.landGroundY = nil
      state.mode        = "LAND"
      logLine("CMD LAND_NOW (instant)")
    end
  elseif act == "goto_land" and cmd.x and cmd.z then
    state.targetX     = tonumber(cmd.x)
    state.targetZ     = tonumber(cmd.z)
    state.lockId      = nil
    state.chasePlayer = nil
    state.landGroundY = nil
    state.mode        = "GOTO_LAND"
    logLine(string.format("CMD GOTO_LAND (%.1f, %.1f) alt=%.0f", state.targetX, state.targetZ, state.targetAgl))
  elseif act == "takeoff" then
    if state.mode == "LANDED" or state.mode == "LAND" or state.mode == "LAND_SCAN" then
      state.targetX = state.curPos.x
      state.targetZ = state.curPos.z
      state.targetY = state.curPos.y + state.targetAgl
      state.altInt  = 0.0
      state.mode    = "HOVER"
      logLine("CMD TAKEOFF")
    end
  elseif act == "set_params" then
    -- already applied alt & radius
  end
end

local function wsSendJson(tbl)
  if not state.ws or not state.wsConnected then return false end
  local okEnc, json = pcall(textutils.serialiseJSON, tbl)
  if not okEnc or not json then return false end
  local okSend = pcall(state.ws.send, json)
  if not okSend then
    state.wsConnected = false
    pcall(state.ws.close)
    state.ws = nil
    return false
  end
  return true
end

logLine(string.format("=== SHARK UAV v2 | mass=%.2f | radars=%d | rays=%d | WS=%s ===",
  st0.mass, #cachedRadars, LIDAR_SCAN_RAYS, WS_URL))
logLine("tick dt mode | pos(x,y,z) | spd tilt upY | agl fDist | hErr | aLocX aLocZ | scans V pct")

-- ---------- Coroutine 1: WebSocket Receiver & Auto-Reconnect ----------
local function wsLoop()
  while state.running do
    if not state.wsConnected then
      local ws, err = http.websocket(WS_URL)
      if ws then
        state.ws = ws
        state.wsConnected = true
        state.wsErr = nil
        logLine("WS CONNECTED to " .. WS_URL)
      else
        state.wsErr = tostring(err)
        sleep(2.0)
      end
    else
      local ok, msg = pcall(state.ws.receive, 0.5)
      if not ok then
        state.wsConnected = false
        pcall(state.ws.close)
        state.ws = nil
      elseif msg then
        local okDec, data = pcall(textutils.unserialiseJSON, msg)
        if okDec and type(data) == "table" and data.type == "cmd" then
          handleCommand(data)
        end
      end
    end
  end
end

-- ---------- Coroutine 2: MAX-SPEC (64m, 90deg, 4096-ray) Dual-Lidar Scanner ----------
local function lidarScanLoop()
  local useFront = false
  while state.running do
    if state.wsConnected and state.mode ~= "SELF_RIGHT" then
      local lidar = useFront and lidarFront or lidarDown
      useFront = not useFront
      if lidar and lidar.scan then
        local ok, hits = pcall(lidar.scan, {
          range      = LIDAR_MAX_RANGE,
          angle      = LIDAR_MAX_ANGLE,
          rays       = LIDAR_SCAN_RAYS,
          fluids     = true,
          nonSolid   = false,
          seeThrough = false,
          blockState = false,
          entities   = true,
          players    = true,
          ownShip    = false,
        })
        if ok and type(hits) == "table" and #hits > 0 then
          local byCol = {}
          local pts = {}
          local entsByKey = {}
          local nowScan = os.clock()
          local posNow = state.curPos
          for i = 1, #hits do
            local h = hits[i]
            if h.entity and h.entity.position then
              local ep = h.entity.position
              local ex, ey, ez = ep.x or 0, ep.y or 0, ep.z or 0
              local etype = string.lower(tostring(h.entity.type or ""))
              local isPl = (tostring(h.type or "") == "player") or (etype == "minecraft:player")
              local ename = tostring(h.entity.name or (isPl and "Player" or etype:gsub("^[^:]+:", "")))
              local ek = isPl and ("P:" .. ename) or ("E:" .. ename .. ":" .. math.floor(ex / 2) .. "," .. math.floor(ez / 2))
              if not entsByKey[ek] then
                local dx, dy, dz = ex - posNow.x, ey - posNow.y, ez - posNow.z
                entsByKey[ek] = {
                  id     = "lidar_" .. ek,
                  cat    = isPl and "PLAYER" or "MOB",
                  name   = ename,
                  src    = "LIDAR",
                  x      = math.floor(ex * 10) / 10,
                  y      = math.floor(ey * 10) / 10,
                  z      = math.floor(ez * 10) / 10,
                  vx     = 0,
                  vz     = 0,
                  dist   = math.floor(math.sqrt(dx*dx + dy*dy + dz*dz) * 10) / 10,
                  seenAt = nowScan,
                }
              end
            elseif h.position and h.block and h.block.id then
              local bx = math.floor(h.position.x)
              local by = math.floor(h.position.y)
              local bz = math.floor(h.position.z)
              local k = bx .. "," .. bz
              local prev = byCol[k]
              if not prev or by > prev[2] then
                byCol[k] = { bx, by, bz, h.block.id }
              end
            end
          end
          -- Update live Lidar entities cache (separate from terrain map!)
          local freshEnts = {}
          for _, e in pairs(entsByKey) do
            freshEnts[#freshEnts + 1] = e
          end
          state.lidarEnts = freshEnts

          for _, v in pairs(byCol) do
            pts[#pts + 1] = v
          end
          -- Stream in chunks of 1400 cells so even 4096-ray scans stay well under WS frame limits
          local CHUNK = 1400
          for i = 1, #pts, CHUNK do
            local slice = {}
            local last = math.min(#pts, i + CHUNK - 1)
            for j = i, last do slice[#slice + 1] = pts[j] end
            wsSendJson({ type = "lidar", pts = slice })
          end
          state.scansSent = state.scansSent + 1
        end
      end
      sleep(0.15)
    else
      sleep(0.40)
    end
  end
end

-- ---------- Coroutine 3: AGL, Obstacle Avoidance, Radars, Battery & Telemetry ----------
local function sensorLoop()
  while state.running do
    local pos = state.curPos
    local now = os.clock()

    -- Bottom Lidar AGL raycast (64m max)
    if state.upY > 0.72 then
      local d = readLidarRay(lidarDown)
      if d and d > 0.1 then
        state.agl = d
        if state.mode == "HOVER" or state.mode == "ORBIT" or state.mode == "LOCK"
           or state.mode == "PATROL_PLAYERS" or state.mode == "CHASE_PLAYER"
           or state.mode == "RTH" or state.mode == "GOTO_LAND" then
          local groundY  = pos.y - d * state.upY
          local desiredY = groundY + state.targetAgl
          if state.mode == "CHASE_PLAYER" and state.chasePlayer then
            desiredY = math.max(desiredY, state.chasePlayer.y + state.targetAgl)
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

    -- Front Lidar obstacle avoidance
    if state.mode ~= "LAND" and state.mode ~= "LANDED" and state.mode ~= "SELF_RIGHT" then
      if state.upY > 0.70 then
        local fd = readLidarRay(lidarFront)
        state.frontDist = fd
        local safeFrontDist = 6.5 + state.speed * 1.2
        if fd and fd < safeFrontDist then
          state.obstacleHold = 12
          state.targetY = math.max(state.targetY, pos.y + DRONE_MARGIN)
        end
      end
    end

    -- ========================================================================
    -- HYBRID SENSOR FUSION: Dual Aviation Radars + Dual 4096-Ray Lidars
    -- Combines Radar long-range/through-wall velocity + Lidar precision & names
    -- with persistent Track IDs and velocity coasting (zero handoff drops!)
    -- ========================================================================
    local rawRadar = {}
    local seenRadarIds = {}
    for _, radar in ipairs(cachedRadars) do
      local ok, tracks = pcall(radar.getTracks)
      if ok and type(tracks) == "table" then
        for _, t in ipairs(tracks) do
          if t.position then
            local tid = tostring(t.id or (math.floor(t.position.x) .. "_" .. math.floor(t.position.z)))
            if not seenRadarIds[tid] then
              seenRadarIds[tid] = true
              local cat = string.upper(tostring(t.category or "OTHER"))
              if string.lower(tostring(t.entityType or "")) == "minecraft:player" then
                cat = "PLAYER"
              end
              rawRadar[#rawRadar + 1] = {
                rid = tid,
                cat = cat,
                x   = t.position.x or 0,
                y   = t.position.y or 0,
                z   = t.position.z or 0,
                vx  = t.velocity and (t.velocity.x or 0) or 0,
                vz  = t.velocity and (t.velocity.z or 0) or 0,
              }
            end
          end
        end
      end
    end

    local rawLidar = {}
    for _, le in ipairs(state.lidarEnts) do
      if (now - (le.seenAt or 0)) <= 2.0 then
        rawLidar[#rawLidar + 1] = le
      end
    end

    -- Helper: find existing fused track by radar ID, player name, or nearest gate
    local function findFusedTrack(rid, cat, name, x, z, maxGateSq)
      if rid then
        for _, ft in ipairs(state.fusedTracks) do
          if ft.rid == rid then return ft end
        end
      end
      if cat == "PLAYER" and name and name ~= "" then
        for _, ft in ipairs(state.fusedTracks) do
          if ft.cat == "PLAYER" and ft.name == name then return ft end
        end
      end
      local best, bestD2 = nil, maxGateSq
      for _, ft in ipairs(state.fusedTracks) do
        local catOk = (ft.cat == cat) or (ft.cat == "OTHER") or (cat == "OTHER")
        if catOk then
          local dtC = math.min(2.0, now - ft.lastSeen)
          local px = ft.x + ft.vx * dtC
          local pz = ft.z + ft.vz * dtC
          local dx, dz = x - px, z - pz
          local d2 = dx*dx + dz*dz
          if d2 < bestD2 then
            bestD2 = d2
            best = ft
          end
        end
      end
      return best
    end

    -- Clear per-cycle sensor flags
    for _, ft in ipairs(state.fusedTracks) do
      ft.hasRdr = false
      ft.hasLdr = false
    end

    -- 1. Fuse Aviation Radar observations (long-range + velocity)
    for _, r in ipairs(rawRadar) do
      local ft = findFusedTrack(r.rid, r.cat, nil, r.x, r.z, 25.0)
      if not ft then
        ft = {
          id = "T" .. tostring(state.nextTrackSeq),
          rid = r.rid, cat = r.cat, name = nil,
          x = r.x, y = r.y, z = r.z, vx = r.vx, vz = r.vz,
          lastSeen = now, hasRdr = true, hasLdr = false,
        }
        state.nextTrackSeq = state.nextTrackSeq + 1
        state.fusedTracks[#state.fusedTracks + 1] = ft
      else
        ft.rid = r.rid
        if r.cat == "PLAYER" then ft.cat = "PLAYER" end
        ft.x, ft.y, ft.z = r.x, r.y, r.z
        ft.vx, ft.vz = r.vx, r.vz
        ft.lastSeen = now
        ft.hasRdr = true
      end
    end

    -- 2. Fuse Lidar observations (pinpoint 3D position + exact player/mob name!)
    for _, le in ipairs(rawLidar) do
      local ft = findFusedTrack(nil, le.cat, le.name, le.x, le.z, 20.25)
      if not ft then
        ft = {
          id = "T" .. tostring(state.nextTrackSeq),
          rid = nil, cat = le.cat, name = le.name,
          x = le.x, y = le.y, z = le.z, vx = 0, vz = 0,
          lastSeen = now, hasRdr = false, hasLdr = true,
        }
        state.nextTrackSeq = state.nextTrackSeq + 1
        state.fusedTracks[#state.fusedTracks + 1] = ft
      else
        local dtL = now - ft.lastSeen
        if not ft.hasRdr and dtL > 0.05 and dtL < 2.0 then
          ft.vx = ft.vx * 0.5 + ((le.x - ft.x) / dtL) * 0.5
          ft.vz = ft.vz * 0.5 + ((le.z - ft.z) / dtL) * 0.5
        end
        if le.cat == "PLAYER" then ft.cat = "PLAYER" end
        if le.name and le.name ~= "" then ft.name = le.name end
        -- Lidar gives sharper exact coordinates inside 64m!
        ft.x, ft.y, ft.z = le.x, le.y, le.z
        ft.lastSeen = now
        ft.hasLdr = true
      end
    end

    -- 3. Build clean active target list (prune tracks stale > 2.5s; coast brief occlusions!)
    local activeFused = {}
    local allRadars = {}
    local nearestPlayer = nil
    for _, ft in ipairs(state.fusedTracks) do
      local age = now - ft.lastSeen
      if age <= 2.5 then
        activeFused[#activeFused + 1] = ft
        local px = ft.x + ft.vx * math.min(age, 1.0)
        local pz = ft.z + ft.vz * math.min(age, 1.0)
        local dx, dy, dz = px - pos.x, ft.y - pos.y, pz - pos.z
        local dist = math.sqrt(dx*dx + dy*dy + dz*dz)
        local srcTag = (ft.hasRdr and ft.hasLdr) and "R+L" or (ft.hasRdr and "RDR" or (ft.hasLdr and "LDR" or "MEM"))
        local rec = {
          id   = ft.id,
          cat  = ft.cat,
          name = ft.name,
          src  = srcTag,
          x    = math.floor(px * 10) / 10,
          y    = math.floor(ft.y * 10) / 10,
          z    = math.floor(pz * 10) / 10,
          vx   = math.floor(ft.vx * 10) / 10,
          vz   = math.floor(ft.vz * 10) / 10,
          dist = math.floor(dist * 10) / 10,
        }
        allRadars[#allRadars + 1] = rec
        if rec.cat == "PLAYER" and (not nearestPlayer or dist < nearestPlayer.dist) then
          nearestPlayer = rec
        end
      end
    end
    state.fusedTracks = activeFused

    table.sort(allRadars, function(a, b) return a.dist < b.dist end)
    state.radars = allRadars

    -- Remote Player Patrol Mode logic (uses Hybrid Radar+Lidar!)
    if state.mode == "PATROL_PLAYERS" or state.mode == "CHASE_PLAYER" then
      if nearestPlayer then
        state.chasePlayer  = nearestPlayer
        state.lastPlayerAt = now
        -- Slight velocity lead (0.35s) for smooth interception of moving players
        state.targetX      = nearestPlayer.x + nearestPlayer.vx * 0.35
        state.targetZ      = nearestPlayer.z + nearestPlayer.vz * 0.35
        state.lockId       = nearestPlayer.id
        state.mode         = "CHASE_PLAYER"
      elseif state.mode == "CHASE_PLAYER" and (now - state.lastPlayerAt) > LOST_TIMEOUT then
        state.chasePlayer = nil
        state.lockId      = nil
        state.targetX     = state.patrolX
        state.targetZ     = state.patrolZ
        state.mode        = "PATROL_PLAYERS"
      end
    elseif state.mode == "LOCK" and state.lockId then
      local matched = nil
      for _, r in ipairs(allRadars) do
        if r.id == state.lockId then
          matched = r
          break
        end
      end
      if not matched and state.lockCat == "PLAYER" and state.lockName and state.lockName ~= "" then
        for _, r in ipairs(allRadars) do
          if r.cat == "PLAYER" and r.name == state.lockName then
            matched = r
            state.lockId = r.id
            break
          end
        end
      end
      if not matched then
        local bestD2 = 225.0 -- 15-block re-acquisition gate
        for _, r in ipairs(allRadars) do
          local sameCat = (not state.lockCat) or (r.cat == state.lockCat)
          if sameCat then
            local dx, dz = r.x - state.targetX, r.z - state.targetZ
            local d2 = dx*dx + dz*dz
            if d2 < bestD2 then
              bestD2 = d2
              matched = r
            end
          end
        end
        if matched then state.lockId = matched.id end
      end
      if matched then
        state.targetX  = matched.x + matched.vx * 0.35
        state.targetZ  = matched.z + matched.vz * 0.35
        state.lockCat  = matched.cat
        if matched.name and matched.name ~= "" then state.lockName = matched.name end
      end
    end

    -- Read Battery / Electrical Telemetry (Signal 4 + cee)
    state.power = readPowerStats()

    -- Send telemetry to SHARK Web GCS (5 Hz)
    if state.wsConnected then
      wsSendJson({
        type = "telemetry",
        mode = state.mode,
        pos  = {
          x = math.floor(pos.x * 10) / 10,
          y = math.floor(pos.y * 10) / 10,
          z = math.floor(pos.z * 10) / 10,
        },
        gs    = math.floor(state.speed * 10) / 10,
        agl   = math.floor((state.agl or 0) * 10) / 10,
        yaw   = math.floor(state.curYaw * 1000) / 1000,
        pitch = math.floor(state.pitchDeg * 10) / 10,
        roll  = math.floor(state.rollDeg * 10) / 10,
        home  = { x = math.floor(state.homeX), y = math.floor(state.homeY), z = math.floor(state.homeZ) },
        target = {
          x      = math.floor(state.targetX * 10) / 10,
          z      = math.floor(state.targetZ * 10) / 10,
          radius = state.orbitRadius,
          lockId = state.lockId,
        },
        power  = state.power,
        radars = allRadars,
      })
    end

    sleep(0.20)
  end
end

-- ---------- Coroutine 4: Pure 10 Hz Flight Control Loop ----------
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
    state.vel   = { x = vx, y = vy, z = vz }
    state.speed = math.sqrt(vx*vx + vz*vz)

    local wx = math.rad(angVelDeg.x or 0)
    local wy = math.rad(angVelDeg.y or 0)
    local wz = math.rad(angVelDeg.z or 0)

    local upWorld   = quatRotate(q, { x = 0, y = 1, z = 0 })
    local noseWorld = getNoseWorld(st, q)
    local rightW    = cross(noseWorld, upWorld)
    state.upY       = upWorld.y
    state.tiltDeg   = math.deg(math.acos(clamp(upWorld.y, -1, 1)))
    state.pitchDeg  = math.deg(math.asin(clamp(noseWorld.y, -1, 1)))
    state.rollDeg   = math.deg(math.asin(clamp(rightW.y, -1, 1)))
    state.curYaw    = getYaw(noseWorld)

    if state.mode == "LANDED" then
      pcall(thrusters.release)
      sleep(0.15)
      goto continue_loop
    end

    -- ========================================================================
    -- TURTLE MODE ("НЕВАЛЯШКА")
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

      if state.selfRightTicks <= 6 and upWorld.y < -0.55 then
        fLocY = -mass * (gMag + 7.5)
        local wLoc = quatRotateInv(q, { x = wx, y = wy, z = wz })
        tLocX = clamp(-wLoc.x * 8.0, -10.0, 10.0)
        tLocY = clamp(-wLoc.y * 8.0, -10.0, 10.0)
        tLocZ = clamp(-wLoc.z * 8.0, -10.0, 10.0)
      else
        local fWorldUp = { x = 0, y = mass * (gMag + 3.5), z = 0 }
        local fLocUp   = quatRotateInv(q, fWorldUp)
        fLocY = fLocUp.y
        fLocZ = fLocUp.z

        local axisW = cross(upWorld, { x = 0, y = 1, z = 0 })
        local axisLen = math.sqrt(axisW.x*axisW.x + axisW.y*axisW.y + axisW.z*axisW.z)
        if axisLen < 0.15 then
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

      pcall(thrusters.setAll, solveNozzles(0.0, fLocY, fLocZ, tLocX, tLocY, tLocZ))

      if upWorld.y > 0.72 then
        state.mode = (state.prevMode == "SELF_RIGHT") and "HOVER" or state.prevMode
        state.targetY   = pos.y + 3.0
        state.targetYaw = state.curYaw
      end
      goto continue_loop
    end

    -- ========================================================================
    -- NAVIGATION MODES
    -- ========================================================================
    if state.obstacleHold > 0 then
      state.obstacleHold = state.obstacleHold - 1
    end

    local maxSpd = state.maxSpeed
    local isPointHover = false

    if state.mode == "HOVER" or state.mode == "RTH" then
      state.goalX = state.targetX
      state.goalZ = state.targetZ
      isPointHover = true
      local dx = state.goalX - pos.x
      local dz = state.goalZ - pos.z
      if dx*dx + dz*dz > 16.0 then
        state.targetYaw = math.atan2(-dz, dx)
      end
      maxSpd = state.maxSpeed

    elseif state.mode == "GOTO_LAND" then
      state.goalX = state.targetX
      state.goalZ = state.targetZ
      isPointHover = true
      local dx = state.goalX - pos.x
      local dz = state.goalZ - pos.z
      local d2 = dx*dx + dz*dz
      if d2 > 9.0 then
        state.targetYaw = math.atan2(-dz, dx)
      end
      maxSpd = state.maxSpeed
      if d2 < 3.5 and state.speed < 2.0 then
        state.landGroundY = nil
        state.mode = "LAND"
        logLine(string.format("GOTO_LAND arrived at (%.1f, %.1f) -> LAND", pos.x, pos.z))
      end

    elseif state.mode == "CHASE_PLAYER" and state.chasePlayer then
      local pl = state.chasePlayer
      local dx = pl.x - pos.x
      local dz = pl.z - pos.z
      local hDist = math.sqrt(dx*dx + dz*dz)
      if hDist > 0.8 then
        state.targetYaw = math.atan2(-dz, dx)
      end
      if hDist > STANDOFF_DIST then
        local ratio = (hDist - STANDOFF_DIST) / hDist
        state.goalX = pos.x + dx * ratio
        state.goalZ = pos.z + dz * ratio
      else
        state.goalX = pos.x
        state.goalZ = pos.z
        isPointHover = true
      end
      maxSpd = state.maxSpeed

    elseif state.mode == "ORBIT" or state.mode == "LOCK" or state.mode == "PATROL_PLAYERS" then
      local cx = (state.mode == "PATROL_PLAYERS") and state.patrolX or state.targetX
      local cz = (state.mode == "PATROL_PLAYERS") and state.patrolZ or state.targetZ
      local dxC = pos.x - cx
      local dzC = pos.z - cz
      local distC = math.sqrt(dxC*dxC + dzC*dzC)
      local spdC = math.min((state.mode == "PATROL_PLAYERS") and PATROL_SPEED or ORBIT_SPEED, state.maxSpeed)

      if distC > state.orbitRadius + 10.0 then
        local ratio = (distC - state.orbitRadius) / distC
        state.goalX = pos.x - dxC * ratio
        state.goalZ = pos.z - dzC * ratio
        state.orbitAngle = math.atan2(dzC, dxC)
        state.targetYaw = math.atan2(-(state.goalZ - pos.z), state.goalX - pos.x)
        maxSpd = state.maxSpeed
      else
        local angSpeed = spdC / math.max(6.0, state.orbitRadius)
        state.orbitAngle = state.orbitAngle + angSpeed * dt
        state.goalX = cx + math.cos(state.orbitAngle) * state.orbitRadius
        state.goalZ = cz + math.sin(state.orbitAngle) * state.orbitRadius
        local gdx = state.goalX - pos.x
        local gdz = state.goalZ - pos.z
        if gdx*gdx + gdz*gdz > 1.5 then
          state.targetYaw = math.atan2(-gdz, gdx)
        end
        maxSpd = spdC
      end

    elseif state.mode == "LAND_SCAN" then
      local off = PROBE_OFFSETS[state.landProbeIdx]
      state.goalX = state.landCenterX + off[1]
      state.goalZ = state.landCenterZ + off[2]
      isPointHover = true
      maxSpd = 4.5

      local pdx = state.goalX - pos.x
      local pdz = state.goalZ - pos.z
      if (pdx*pdx + pdz*pdz) < 1.6 and upWorld.y > 0.92 and state.agl then
        state.landSettle = state.landSettle + 1
        if state.landSettle >= 2 then
          state.landSamples[state.landProbeIdx] = pos.y - state.agl
          state.landSettle = 0

          local minG, maxG = math.huge, -math.huge
          for _, gy in ipairs(state.landSamples) do
            if gy < minG then minG = gy end
            if gy > maxG then maxG = gy end
          end
          local spread = maxG - minG
          state.landSpread = spread

          if spread > LAND_FLAT_MAX then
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
      isPointHover = true
      maxSpd = 2.0
      if state.agl and state.landGroundY and upWorld.y > 0.94 then
        local curGroundY = pos.y - state.agl
        if math.abs(curGroundY - state.landGroundY) > 1.5 and state.agl > 2.2 then
          startLandSearch(pos.x, pos.z)
        end
      end
    end

    -- Smooth braking curve + Rock-Solid Precision Hover Deadband
    local errX = state.goalX - pos.x
    local errY = state.targetY - pos.y
    local errZ = state.goalZ - pos.z
    local hErr = math.sqrt(errX*errX + errZ*errZ)

    local inPrecisionHover = isPointHover and (hErr < 2.8)
    local hoverLocked      = isPointHover and (hErr < 0.65) and (state.speed < 0.35)

    local desVx, desVz = 0, 0
    if state.obstacleHold == 0 and not hoverLocked then
      if inPrecisionHover then
        local effErr = math.max(0.0, hErr - 0.20)
        local desSpd = effErr * 0.42
        if hErr > 1e-4 then
          desVx = (errX / hErr) * desSpd
          desVz = (errZ / hErr) * desSpd
        end
      elseif hErr > 0.30 then
        local desSpd = math.min(maxSpd, math.sqrt(2.0 * BRAKE_DECEL * hErr))
        desVx = (errX / hErr) * desSpd
        desVz = (errZ / hErr) * desSpd
      end
    end

    -- Vertical Control
    local ay
    if state.mode == "LAND" then
      if state.agl and state.agl <= TOUCHDOWN_DIST then
        state.mode = "LANDED"
        pcall(thrusters.release)
        logLine("TOUCHDOWN -> LANDED standby")
        goto continue_loop
      end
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

    local chaseBlend  = clamp((hErr - 3.0) / 8.0, 0.0, 1.0)
    local curMaxTiltA = MAX_TILT_HOVER + (MAX_TILT_CHASE - MAX_TILT_HOVER) * chaseBlend
    local curKvX      = inPrecisionHover and KV_X_HOVER or KV_X
    if state.obstacleHold > 0 then
      curMaxTiltA = MAX_TILT_CHASE
      curKvX      = KV_X
    end

    local desVX = desVx * xHoriz.x + desVz * xHoriz.z
    local curVX = vx    * xHoriz.x + vz    * xHoriz.z
    local rawALocX = 0.0
    if not hoverLocked then
      rawALocX = clamp((desVX - curVX) * curKvX, -curMaxTiltA, curMaxTiltA)
    end
    smoothALocX = hoverLocked and (smoothALocX * 0.4) or (smoothALocX * 0.15 + rawALocX * 0.85)
    local aLocX = smoothALocX

    local desiredUp = normalize({
      x = xHoriz.x * aLocX,
      y = gMag,
      z = xHoriz.z * aLocX,
    })

    local fLocY = mass * (gMag + ay) / math.max(0.55, upWorld.y)
    local fLocZ = mass * aLocZ

    local tiltErr = cross(upWorld, desiredUp)
    local yawErr  = wrapAngle(state.targetYaw - state.curYaw)

    local torqueW = {
      x = clamp(tiltErr.x * KP_TILT - wx * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
      y = clamp(yawErr    * KP_YAW  - wy * KD_YAW,  -MAX_TORQUE, MAX_TORQUE),
      z = clamp(tiltErr.z * KP_TILT - wz * KD_TILT, -MAX_TORQUE, MAX_TORQUE),
    }

    local tLoc = quatRotateInv(q, torqueW)
    pcall(thrusters.setAll, solveNozzles(0.0, fLocY, fLocZ, tLoc.x, tLoc.y, tLoc.z))

    if tick <= MAX_LOG_TICKS then
      local pw = state.power or {}
      logLine(string.format(
        "%04d %.2f %-6s | %.1f %.1f %.1f | %.1f %.1f %+.2f | %s %s | %.1f | %+.2f %+.2f | %d %.1f %.0f%%",
        tick, dt, state.mode:sub(1, 6),
        pos.x, pos.y, pos.z,
        state.speed, state.tiltDeg, upWorld.y,
        state.agl and string.format("%.1f", state.agl) or "-",
        state.frontDist and string.format("%.1f", state.frontDist) or "-",
        hErr, aLocX, aLocZ,
        state.scansSent, pw.v or 0, pw.pct or 0
      ))
      if tick % 10 == 0 and logFile then logFile.flush() end
    end

    if tick % 10 == 0 then
      local pw = state.power or {}
      term.clear()
      term.setCursorPos(1, 1)
      print("=== SHARK UAV v2 (MAX 4096-RAY) ===")
      print(("WS:%-3s | Scans:%d | Bat:%.0f%% (%.1fV)"):format(
        state.wsConnected and "OK" or "NO", state.scansSent, pw.pct or 0, pw.v or 0))
      print(("Mode: %-12s | Spd: %.1f"):format(state.mode, state.speed))
      print(("AGL: %.1fm / %.0fm | Radars: %d"):format(state.agl or 0, state.targetAgl, #state.radars))
      print(("Pos: %.0f, %.0f, %.0f"):format(pos.x, pos.y, pos.z))
      print("[L]Land [H]RTH [X]EmergencyOff")
    end

    ::continue_loop::
  end
end

-- ---------- Coroutine 5: Local Keyboard ----------
local function keyLoop()
  while state.running do
    local _, key = os.pullEvent("key")
    if key == keys.x then
      state.running = false
      break
    elseif key == keys.l then
      startLandSearch(state.curPos.x, state.curPos.z)
    elseif key == keys.h then
      state.targetX = state.homeX
      state.targetZ = state.homeZ
      state.mode    = "RTH"
    end
  end
end

local ok, err = pcall(parallel.waitForAny, flightLoop, sensorLoop, lidarScanLoop, wsLoop, keyLoop)
pcall(thrusters.release)
if state.ws then pcall(state.ws.close) end
if logFile then
  logFile.flush()
  logFile.close()
end

term.setTextColor(colors.yellow)
print("\nSHARK UAV stopped. Thrusters OFF. Saved shark.log.")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
