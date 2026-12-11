-- ============================================================================
-- diag.lua — Диагностика БПЛА: записывает подробный лог в diag.log
-- Проводит короткий безопасный тест (2 сек):
--   0.0 - 0.5 сек: покой (читает датчики без тяги)
--   0.5 - 1.5 сек: чистый hover (force = -m*g, torque = 0)
--   1.5 - 2.0 сек: маленький тестовый момент torque.x = +10 (проверка знака!)
--   2.0 сек:       полное выключение двигателей (thrusters.release)
-- ============================================================================

local LOG_FILE = "diag.log"
local f = fs.open(LOG_FILE, "w")
local function log(s)
  f.writeLine(s)
  f.flush()
end

local function fmtVec(v)
  if not v then return "nil" end
  return string.format("(%.3f, %.3f, %.3f)", v.x or 0, v.y or 0, v.z or 0)
end

local function fmtQuat(q)
  if not q then return "nil" end
  return string.format("(%.4f, %.4f, %.4f, %.4f)", q.x or 0, q.y or 0, q.z or 0, q.w or 0)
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

print("=== DIAG START ===")
log("=== UAV DIAGNOSTIC LOG ===")
log("Computer ID: " .. tostring(os.getComputerID()))
log("isOnShip: " .. tostring(ship and ship.isOnShip()))

if not ship or not thrusters or not ship.isOnShip() then
  log("ABORT: no ship or thrusters")
  f.close()
  error("Не на корабле!")
end

local rawMass = ship.getMass()
local gravW   = ship.getGravity("world")
local gravL   = ship.getGravity("local")
local pos0    = ship.getPosition()
local q0      = ship.getOrientation()
local h0, p0, r0 = ship.getEuler()

log(string.format("rawMass = %.4f", rawMass))
log("gravity(world) = " .. fmtVec(gravW))
log("gravity(local) = " .. fmtVec(gravL))
log("pos0 = " .. fmtVec(pos0))
log("quat0 = " .. fmtQuat(q0))
log(string.format("euler0 (h,p,r) = (%.3f, %.3f, %.3f)", h0 or 0, p0 or 0, r0 or 0))
log("upWorld0 = " .. fmtVec(quatRotate(q0, { x = 0, y = 1, z = 0 })))

if ship.getComputerAxes then
  local ok, ax = pcall(ship.getComputerAxes, "world")
  if ok and ax then
    log("axes.right=" .. fmtVec(ax.right) .. " up=" .. fmtVec(ax.up) .. " fwd=" .. fmtVec(ax.forward))
  end
end

if ship.getInertiaTensor then
  local ok, inertia = pcall(ship.getInertiaTensor)
  if ok and inertia then
    log("inertia = " .. textutils.serialize(inertia):gsub("\n", " "))
  end
end

-- Дамп всех сопел РСУ
local list = thrusters.list()
log("=== THRUSTERS (" .. #list .. ") ===")
local maxT = 0
for i, t in ipairs(list) do
  local mt = tonumber(t.maxThrust) or 0
  if mt > maxT then maxT = mt end
  log(string.format("#%02d id=%s type=%s noz=%s max=%.2f obs=%s pos=%s dir=%s trq=%s",
    i, tostring(t.id), tostring(t.type), tostring(t.nozzle), mt, tostring(t.obstruction),
    fmtVec(t.position), fmtVec(t.direction), fmtVec(t.torque)))
end

local massPN = rawMass
if rawMass > 500 and maxT > 0 and maxT < 5000 then
  massPN = rawMass / 1000.0
end
log(string.format("massPN = %.4f | hoverForceY = %.4f", massPN, -massPN * gravW.y))

-- Предварительный тест allocate (без включения)
local testF = { x = 0, y = -massPN * gravW.y, z = 0 }
local okA, resA = pcall(thrusters.allocate, testF, { x = 0, y = 0, z = 0 }, "world")
log("pre-test allocate ok=" .. tostring(okA))
if okA and resA then
  log("  res.force=" .. fmtVec(resA.force) .. " res.torque=" .. fmtVec(resA.torque))
  if resA.thrusts then
    for k, v in pairs(resA.thrusts) do
      if math.abs(v) > 0.01 then
        log(string.format("  thrust[%s] = %.3f", tostring(k), v))
      end
    end
  end
else
  log("  err=" .. tostring(resA))
end

-- Живой 2-секундный тест
log("=== LIVE TEST (40 ticks = 2.0s) ===")
print("Тест 2 сек... Не трогай ничего!")

local okRun, errRun = pcall(function()
  for tick = 1, 40 do
    local tSec = tick * 0.05
    local phase = "IDLE"
    local fReq = { x = 0, y = 0, z = 0 }
    local tReq = { x = 0, y = 0, z = 0 }

    if tick > 10 and tick <= 30 then
      phase = "HOVER_ONLY"
      fReq = { x = 0, y = -massPN * gravW.y, z = 0 }
    elseif tick > 30 and tick <= 40 then
      phase = "TORQUE_X+"
      fReq = { x = 0, y = -massPN * gravW.y, z = 0 }
      tReq = { x = 15, y = 0, z = 0 }
    end

    if phase == "IDLE" then
      pcall(thrusters.release)
    else
      local ok, res = pcall(thrusters.allocate, fReq, tReq, "world")
      if ok and res and res.thrusts then
        pcall(thrusters.setAll, res.thrusts)
      end
    end

    local pos = ship.getPosition()
    local vel = ship.getVelocity("world")
    local angW = ship.getAngularVelocity("world")
    local angL = ship.getAngularVelocity("local")
    local q = ship.getOrientation()
    local h, p, r = ship.getEuler()
    local upW = quatRotate(q, { x = 0, y = 1, z = 0 })

    log(string.format(
      "t=%.2f [%s] y=%.2f vy=%.2f eul=(%.1f,%.1f,%.1f) up=%s angW=%s angL=%s",
      tSec, phase, pos.y, vel.y, h or 0, p or 0, r or 0,
      fmtVec(upW), fmtVec(angW), fmtVec(angL)
    ))
    sleep(0.05)
  end
end)

pcall(thrusters.release)
log("=== END ok=" .. tostring(okRun) .. " err=" .. tostring(errRun) .. " ===")
f.close()

print("ГОТОВО! Лог сохранён в diag.log (ID ПК: " .. os.getComputerID() .. ")")
print("Двигатели выключены.")
