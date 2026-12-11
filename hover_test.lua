-- ============================================================================
-- hover_test.lua — Тест зависания БПЛА на 10 блоках над землёй + полная стабилизация
-- Create: Propulsion 2.1 (ship + thrusters + bottom Lidar)
--
-- Управление прямо на компьютере дрона:
--   L       — плавная посадка и выключение
--   Space   — +1 блок к высоте
--   Shift   — -1 блок к высоте
--   X / Q   — немедленно выключить двигатели и выйти
--   Ctrl+T  — аварийная остановка (двигатели автоматически выключатся)
-- ============================================================================

local TARGET_AGL     = 10.0  -- желаемая высота над землёй (блоков)
local MAX_CLIMB_VEL  = 2.5   -- макс. скорость подъёма/снижения (м/с)
local LAND_SPEED     = 0.7   -- скорость плавной посадки (м/с)
local TOUCHDOWN_DIST = 1.25  -- высота по нижнему лидару для отключения тяги

-- Коэффициенты PID (если дрожит — уменьши KP_TILT и KD_ANG; если вялый — увеличь)
local KP_POS  = 1.8   -- удержание X/Z на точке взлёта
local KD_VEL  = 3.2   -- гашение горизонтального сноса
local KP_ALT  = 2.5   -- удержание высоты Y
local KD_ALT  = 4.2   -- демпфирование вертикальной скорости
local KP_TILT = 16.0  -- выравнивание горизонта (крен + тангаж -> 0)
local KP_YAW  = 5.0   -- удержание курса (поворота)
local KD_ANG  = 7.5   -- гашение углового вращения

-- ---------- Проверка API ----------
if not ship or not thrusters then
  error("Нет API 'ship' или 'thrusters'! Проверь Create: Propulsion.")
end
if not ship.isOnShip() then
  error("БПЛА не собран в физику (ship.isOnShip() == false).")
end

local thrusterList = thrusters.list()
if #thrusterList == 0 then
  error("thrusters.list() пустой — двигатели РСУ не найдены!")
end

local lidarDown = peripheral.wrap("bottom")

-- ---------- Математика ----------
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
      return axes.right -- правая грань компьютера смотрит вперёд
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

-- ---------- Начальная точка ----------
local p0   = ship.getPosition()
local q0   = ship.getOrientation()
local fwd0 = getForwardWorld(q0)
local d0   = readBottomLidar()

local state = {
  running   = true,
  mode      = "hover", -- "hover" | "land"
  targetAgl = TARGET_AGL,
  targetX   = p0.x,
  targetZ   = p0.z,
  targetY   = d0 and (p0.y - d0 + TARGET_AGL) or (p0.y + TARGET_AGL),
  targetYaw = math.atan2(fwd0.z, fwd0.x),
  agl       = d0,
  tiltDeg   = 0,
  lastErr   = "OK",
}

-- ---------- Цикл стабилизации (20 Гц) ----------
local function flightLoop()
  local tick = 0
  while state.running do
    tick = tick + 1

    local pos    = ship.getPosition()
    local vel    = ship.getVelocity("world")
    local angVel = ship.getAngularVelocity("world")
    local q      = ship.getOrientation()
    local mass   = ship.getMass()
    local grav   = ship.getGravity("world")

    local upWorld = quatRotate(q, { x = 0, y = 1, z = 0 })
    state.tiltDeg = math.deg(math.acos(clamp(upWorld.y, -1, 1)))

    -- Опрашиваем нижний Лидар каждые 2 тика (10 Гц)
    if tick % 2 == 0 then
      local d = readBottomLidar()
      if d and d > 0.1 then
        state.agl = d
        -- Обновляем целевую мировую Y, только когда дрон держит горизонт
        if state.mode == "hover" and upWorld.y > 0.92 then
          local desiredY = (pos.y - d) + state.targetAgl
          -- Плавная фильтрация, чтобы не дёргаться на мелких кочках/траве
          state.targetY = state.targetY * 0.8 + desiredY * 0.2
        end
      end
    end

    -- Режим посадки
    local ay
    if state.mode == "land" then
      if state.agl and state.agl <= TOUCHDOWN_DIST then
        state.running = false
        break
      end
      ay = clamp((-LAND_SPEED - vel.y) * KD_ALT, -4.0, 4.0)
    else
      -- Ограничиваем желаемую вертикальную скорость для плавного подъёма
      local desiredVy = clamp((state.targetY - pos.y) * KP_ALT, -MAX_CLIMB_VEL, MAX_CLIMB_VEL)
      ay = clamp((desiredVy - vel.y) * KD_ALT, -6.0, 8.0)
    end

    -- Горизонтальное удержание точки (X, Z)
    local ax = clamp((state.targetX - pos.x) * KP_POS - vel.x * KD_VEL, -5.0, 5.0)
    local az = clamp((state.targetZ - pos.z) * KP_POS - vel.z * KD_VEL, -5.0, 5.0)

    -- Итоговая сила (компенсация гравитации + коррекция)
    local force = {
      x = mass * (ax - grav.x),
      y = mass * (ay - grav.y),
      z = mass * (az - grav.z),
    }

    -- Выравнивание горизонта (Roll/Pitch -> 0) + удержание курса (Yaw)
    local tiltErr  = cross(upWorld, { x = 0, y = 1, z = 0 })
    local fwdWorld = getForwardWorld(q)
    local curYaw   = math.atan2(fwdWorld.z, fwdWorld.x)
    local yawErr   = wrapAngle(state.targetYaw - curYaw)

    local torque = {
      x = mass * (tiltErr.x * KP_TILT - angVel.x * KD_ANG),
      y = mass * (yawErr    * KP_YAW  - angVel.y * KD_ANG),
      z = mass * (tiltErr.z * KP_TILT - angVel.z * KD_ANG),
    }

    local ok, res = pcall(thrusters.allocate, force, torque, "world")
    if ok and res and res.thrusts then
      local ok2, err2 = pcall(thrusters.setAll, res.thrusts)
      state.lastErr = ok2 and "OK" or tostring(err2)
    else
      state.lastErr = tostring(res)
    end

    -- Обновляем экран 4 раза в секунду
    if tick % 5 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HOVER TEST (10m AGL) ===")
      print(("Режим:  %s | Сопел: %d"):format(state.mode, #thrusterList))
      print(("Масса:  %.2f | Крен: %.1f°"):format(mass, state.tiltDeg))
      print(("Лидар↓: %s / Цель: %.1fм"):format(
        state.agl and string.format("%.2fм", state.agl) or "---", state.targetAgl))
      print(("Y: %.2f -> %.2f | Vy: %.2f"):format(pos.y, state.targetY, vel.y))
      print("Статус: " .. state.lastErr)
      print("")
      print("[Space/Shift] ±1м  [L] Посадка  [X] Стоп")
    end

    sleep(0.05)
  end
end

-- ---------- Горячие клавиши ----------
local function keyLoop()
  while state.running do
    local _, key = os.pullEvent("key")
    if key == keys.x or key == keys.q then
      state.running = false
      break
    elseif key == keys.l then
      state.mode = "land"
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
print("\nДвигатели выключены (thrusters.release).")
if not ok and err ~= "Terminated" then
  printError("Ошибка: " .. tostring(err))
end
