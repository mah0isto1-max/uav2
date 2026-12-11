-- ============================================================================
-- shark_uav.lua (v1) — SHARK-style Recon UAV with Real-Texture Lidar Mapping
--                    + 25 m/s Smooth 6-DOF Flight Core
--                    + Max-Range (64m, 90deg) Dual Lidar Scan -> Web GCS
--                    + Dual Aviation Radar Target Feed + Click-to-Orbit / Lock
--                    + Turtle Mode ("Неваляшка") + Flat-Ground Landing Search
--                    + Persistent Full Telemetry Log (shark.log)
--
-- Connections on UAV computer:
--   bottom   : Bottom Lidar (AGL + flat landing + 64m 180-deg terrain scan)
--   right    : Front Lidar (obstacle avoidance + 64m 180-deg forward scan)
--   Signal 2 : Signal Port -> Front Aviation Radar (Create Radar)
--   Signal 3 : Signal Port -> Back Aviation Radar (Create Radar)
--
-- Web GCS: ws://127.0.0.1:8765/uav (open http://127.0.0.1:8765 in browser)
-- ============================================================================

local WS_URL          = "ws://127.0.0.1:8765/uav"
local RADAR_FRONT_PIN = 2
local RADAR_BACK_PIN  = 3

local DEFAULT_AGL     = 18.0  -- default cruise altitude (AGL)
local DEFAULT_RADIUS  = 16.0  -- default SHARK orbit radius around target
local ORBIT_SPEED     = 12.0  -- smooth recon orbit speed (m/s)
local TRANSIT_SPEED   = 25.0  -- high-speed transit to target / lock (25 m/s!)
local BRAKE_DECEL     = 6.0
local DRONE_MARGIN    = 4.5
local MAX_CLIMB_VEL   = 6.5
local LAND_SPEED      = 0.65
local TOUCHDOWN_DIST  = 1.25
local MAX_LOG_TICKS   = 500   -- 50s of 10 Hz flight log -> shark.log

-- Lidar MAXIMUM range & wide hemisphere for real-texture mapping
local LIDAR_MAX_RANGE = 64.0  -- Create: Propulsion hard max (getMaxRange() == 64.0)
local LIDAR_MAX_ANGLE = 90.0  -- Create: Propulsion hard max (full 180-deg cone!)
local LIDAR_SCAN_RAYS = 600   -- dense rays per scan, deduplicated per (bx, bz)

-- Flat-ground landing search parameters
local LAND_SCAN_AGL   = 6.5
local LAND_PATCH_R    = 2.2
local LAND_FLAT_MAX   = 0.55

-- Calibrated Attitude PID (zero rocking at 25 m/s)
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
local MAX_TILT_HOVER = 1.4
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

-- ---------- Persistent Telemetry Logger (shark.log) ----------
local logFile = fs.open("shark.log", "w")
local function logLine(s)
  if logFile then logFile.writeLine(s) end
end

local function readLidarRay(lidar)
  if not lidar or not lidar.raycast then return nil end
  local ok, hit = pcall(lidar.raycast, { range = LIDAR_MAX_RANGE, blockState = false, fluids = true })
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
  mode         = "HOVER", -- "HOVER" | "ORBIT" | "LOCK" | "RTH" | "GOTO_LAND" | "LAND_SCAN" | "LAND" | "LANDED" | "SELF_RIGHT"
  prevMode     = "HOVER",
  homeX        = p0.x,
  homeY        = p0.y,
  homeZ        = p0.z,
  curPos       = p0,
  vel          = { x = 0, y = 0, z = 0 },
  upY          = 1.0,
  pitchDeg     = 0.0,
  rollDeg      = 0.0,
  tiltDeg      = 0.0,
  speed        = 0.0,
  targetAgl    = DEFAULT_AGL,
  orbitRadius  = DEFAULT_RADIUS,
  orbitAngle   = 0.0,
  targetX      = p0.x,
  targetZ      = p0.z,
  lockId       = nil,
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

  if act == "orbit" and cmd.x and cmd.z then
    state.targetX = tonumber(cmd.x)
    state.targetZ = tonumber(cmd.z)
    state.lockId  = nil
    state.orbitAngle = math.atan2(state.curPos.z - state.targetZ, state.curPos.x - state.targetX)
    state.mode    = "ORBIT"
    logLine(string.format("CMD ORBIT (%.1f, %.1f) alt=%.0f rad=%.0f", state.targetX, state.targetZ, state.targetAgl, state.orbitRadius))
  elseif act == "hover" and cmd.x and cmd.z then
    state.targetX = tonumber(cmd.x)
    state.targetZ = tonumber(cmd.z)
    state.lockId  = nil
    state.mode    = "HOVER"
    logLine(string.format("CMD HOVER (%.1f, %.1f) alt=%.0f", state.targetX, state.targetZ, state.targetAgl))
  elseif act == "lock" and cmd.id ~= nil then
    state.lockId = tostring(cmd.id)
    state.mode   = "LOCK"
    logLine("CMD LOCK id=" .. state.lockId)
  elseif act == "rth" then
    state.targetX = state.homeX
    state.targetZ = state.homeZ
    state.lockId  = nil
    state.mode    = "RTH"
    logLine("CMD RTH")
  elseif act == "land" then
    if state.mode ~= "LANDED" then
      startLandSearch(state.curPos.x, state.curPos.z)
      logLine("CMD LAND_SCAN")
    end
  elseif act == "land_now" then
    if state.mode ~= "LANDED" then
      state.lockId      = nil
      state.goalX       = state.curPos.x
      state.goalZ       = state.curPos.z
      state.targetX     = state.curPos.x
      state.targetZ     = state.curPos.z
      state.landGroundY = nil -- skip uneven re-scan check for forced instant landing!
      state.mode        = "LAND"
      logLine("CMD LAND_NOW (instant)")
    end
  elseif act == "goto_land" and cmd.x and cmd.z then
    state.targetX     = tonumber(cmd.x)
    state.targetZ     = tonumber(cmd.z)
    state.lockId      = nil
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
    -- already applied alt & radius above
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

logLine(string.format("=== SHARK UAV v1 | mass=%.2f | radars=%d | WS=%s ===",
  st0.mass, #cachedRadars, WS_URL))
logLine("tick dt mode | pos(x,y,z) | spd tilt upY | agl fDist | hErr | aLocX aLocZ | scans ws")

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

-- ---------- Coroutine 2: Max-Range (64m) Dual-Lidar Terrain Texture Scanner ----------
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
          entities   = false,
          players    = false,
          ownShip    = false,
        })
        if ok and type(hits) == "table" and #hits > 0 then
          -- Deduplicate per (bx, bz), keeping highest surface block
          local byCol = {}
          local pts = {}
          for i = 1, #hits do
            local h = hits[i]
            if h.position and h.block and h.block.id then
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
          for _, v in pairs(byCol) do
            pts[#pts + 1] = v
          end
          if #pts > 0 then
            if wsSendJson({ type = "lidar", pts = pts }) then
              state.scansSent = state.scansSent + 1
            end
          end
        end
      end
      sleep(0.40)
    else
      sleep(0.50)
    end
  end
end

-- ---------- Coroutine 3: Fast AGL, Obstacle Avoidance, Radar Feed & Telemetry ----------
local function sensorLoop()
  while state.running do
    local pos = state.curPos

    -- Bottom Lidar AGL raycast (max 64m range!)
    if state.upY > 0.72 then
      local d = readLidarRay(lidarDown)
      if d and d > 0.1 then
        state.agl = d
        if state.mode == "HOVER" or state.mode == "ORBIT" or state.mode == "LOCK" or state.mode == "RTH" or state.mode == "GOTO_LAND" then
          local groundY  = pos.y - d * state.upY
          local desiredY = groundY + state.targetAgl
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
    if state.mode == "HOVER" or state.mode == "ORBIT" or state.mode == "LOCK" or state.mode == "RTH" or state.mode == "GOTO_LAND" or state.mode == "LAND_SCAN" then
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

    -- Dual Aviation Radars (all targets, deduplicated by id)
    local allRadars = {}
    local seenIds = {}
    for _, radar in ipairs(cachedRadars) do
      local ok, tracks = pcall(radar.getTracks)
      if ok and type(tracks) == "table" then
        for _, t in ipairs(tracks) do
          if t.position then
            local tid = tostring(t.id or (math.floor(t.position.x) .. "_" .. math.floor(t.position.z)))
            if not seenIds[tid] then
              seenIds[tid] = true
              local tx = t.position.x or 0
              local ty = t.position.y or 0
              local tz = t.position.z or 0
              local dx = tx - pos.x
              local dy = ty - pos.y
              local dz = tz - pos.z
              local cat = string.upper(tostring(t.category or "OTHER"))
              if string.lower(tostring(t.entityType or "")) == "minecraft:player" then
                cat = "PLAYER"
              end
              allRadars[#allRadars + 1] = {
                id   = tid,
                cat  = cat,
                x    = math.floor(tx * 10) / 10,
                y    = math.floor(ty * 10) / 10,
                z    = math.floor(tz * 10) / 10,
                vx   = t.velocity and (math.floor((t.velocity.x or 0) * 10) / 10) or 0,
                vz   = t.velocity and (math.floor((t.velocity.z or 0) * 10) / 10) or 0,
                dist = math.floor(math.sqrt(dx*dx + dy*dy + dz*dz) * 10) / 10,
              }
            end
          end
        end
      end
    end
    table.sort(allRadars, function(a, b) return a.dist < b.dist end)
    state.radars = allRadars

    -- If LOCK mode, update targetX/targetZ from locked radar track
    if state.mode == "LOCK" and state.lockId then
      for _, r in ipairs(allRadars) do
        if r.id == state.lockId then
          state.targetX = r.x
          state.targetZ = r.z
          break
        end
      end
    end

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

    -- Standby when landed (thrusters off, WebSocket stays online for remote Takeoff!)
    if state.mode == "LANDED" then
      pcall(thrusters.release)
      sleep(0.15)
      goto continue_loop
    end

    -- ========================================================================
    -- TURTLE MODE ("НЕВАЛЯШКА"): Shortest-3D-axis self-righting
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
    -- NAVIGATION MODES: HOVER / ORBIT / LOCK / RTH / LAND_SCAN / LAND
    -- ========================================================================
    if state.obstacleHold > 0 then
      state.obstacleHold = state.obstacleHold - 1
    end

    local maxSpd = TRANSIT_SPEED

    if state.mode == "HOVER" or state.mode == "RTH" then
      state.goalX = state.targetX
      state.goalZ = state.targetZ
      local dx = state.goalX - pos.x
      local dz = state.goalZ - pos.z
      if dx*dx + dz*dz > 4.0 then
        state.targetYaw = math.atan2(-dz, dx)
      end
      maxSpd = TRANSIT_SPEED

    elseif state.mode == "GOTO_LAND" then
      state.goalX = state.targetX
      state.goalZ = state.targetZ
      local dx = state.goalX - pos.x
      local dz = state.goalZ - pos.z
      local d2 = dx*dx + dz*dz
      if d2 > 4.0 then
        state.targetYaw = math.atan2(-dz, dx)
      end
      maxSpd = TRANSIT_SPEED
      -- Arrived over target coordinates -> immediately start instant landing!
      if d2 < 3.5 and state.speed < 2.2 then
        state.landGroundY = nil
        state.mode = "LAND"
        logLine(string.format("GOTO_LAND arrived at (%.1f, %.1f) -> LAND", pos.x, pos.z))
      end

    elseif state.mode == "ORBIT" or state.mode == "LOCK" then
      local dxC = pos.x - state.targetX
      local dzC = pos.z - state.targetZ
      local distC = math.sqrt(dxC*dxC + dzC*dzC)

      if distC > state.orbitRadius + 10.0 then
        -- High-speed transit to orbit perimeter (25 m/s)
        local ratio = (distC - state.orbitRadius) / distC
        state.goalX = pos.x - dxC * ratio
        state.goalZ = pos.z - dzC * ratio
        state.orbitAngle = math.atan2(dzC, dxC)
        state.targetYaw = math.atan2(-(state.goalZ - pos.z), state.goalX - pos.x)
        maxSpd = TRANSIT_SPEED
      else
        -- Smooth SHARK recon orbit around (targetX, targetZ)
        local angSpeed = ORBIT_SPEED / math.max(6.0, state.orbitRadius)
        state.orbitAngle = state.orbitAngle + angSpeed * dt
        state.goalX = state.targetX + math.cos(state.orbitAngle) * state.orbitRadius
        state.goalZ = state.targetZ + math.sin(state.orbitAngle) * state.orbitRadius
        local gdx = state.goalX - pos.x
        local gdz = state.goalZ - pos.z
        if gdx*gdx + gdz*gdz > 1.5 then
          state.targetYaw = math.atan2(-gdz, gdx)
        end
        maxSpd = ORBIT_SPEED
      end

    elseif state.mode == "LAND_SCAN" then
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
      maxSpd = 2.0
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

    local chaseBlend = clamp((hErr - 3.0) / 8.0, 0.0, 1.0)
    local curMaxTiltA = MAX_TILT_HOVER + (MAX_TILT_CHASE - MAX_TILT_HOVER) * chaseBlend
    if state.obstacleHold > 0 then
      curMaxTiltA = MAX_TILT_CHASE
    end

    local desVX = desVx * xHoriz.x + desVz * xHoriz.z
    local curVX = vx    * xHoriz.x + vz    * xHoriz.z
    local rawALocX = clamp((desVX - curVX) * KV_X, -curMaxTiltA, curMaxTiltA)
    smoothALocX = smoothALocX * 0.15 + rawALocX * 0.85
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
      logLine(string.format(
        "%03d %.2f %-6s | %.1f %.1f %.1f | %.1f %.1f %+.2f | %s %s | %.1f | %+.2f %+.2f | %d %s",
        tick, dt, state.mode:sub(1, 6),
        pos.x, pos.y, pos.z,
        state.speed, state.tiltDeg, upWorld.y,
        state.agl and string.format("%.1f", state.agl) or "-",
        state.frontDist and string.format("%.1f", state.frontDist) or "-",
        hErr, aLocX, aLocZ,
        state.scansSent, state.wsConnected and "OK" or "NO"
      ))
      if tick % 10 == 0 and logFile then logFile.flush() end
    end

    if tick % 10 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== SHARK UAV v1 (WEB GCS) ===")
      print(("WS: %-7s | Scans: %d | R:%d"):format(
        state.wsConnected and "ONLINE" or "OFFLINE", state.scansSent, state.radarsFound))
      if not state.wsConnected and state.wsErr then
        print("WS Err: " .. state.wsErr:sub(1, 38))
      end
      print(("Mode: %-9s | Spd: %.1f | Tilt: %.0f"):format(state.mode, state.speed, state.tiltDeg))
      print(("AGL: %.1fm / %.0fm | Radars: %d"):format(state.agl or 0, state.targetAgl, #state.radars))
      print(("Pos: %.0f, %.0f, %.0f"):format(pos.x, pos.y, pos.z))
      print("[L]FlatLand [H]RTH [X]EmergencyOff")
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
