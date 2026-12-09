-- WSG 50 (firmware 4.0) teleop script, used by the ROS driver with control_mode: "script".
-- Spring law, run at ~100 Hz:
--   speed       = vff + KP * (target - width)
--   force limit = FMIN + (fmax - FMIN) * min(|target - width| / ftravel, 1)
-- Blocked on a part, the grip force grows with the target depth in it. The target may go down to -ftravel:
-- the fingers stop at WIDTH_MIN but the force uses the unclamped target (full force on thin parts).
--
-- Install: upload to /user (Scripting > File Manager), test from Scripting > Interactive Scripting, then set
-- it as autostart script (Settings > System).
--
-- Commands (payload floats: little-endian f32):
--   0xB0 READ
--   0xB1 TARGET  width[mm] vmax[mm/s] fmax[N] ftravel[mm] [target speed[mm/s]]
--   0xB5 STOP
-- Reply, same id: u16 status, u8 grasping state, u8 blocked, u8 busy, u8 mode, f32 width[mm],
--   f32 speed[mm/s], f32 force[N], f32 force limit[N], f32 contact width[mm] (always -1), f32 loop counter

local ID_READ, ID_TARGET, ID_STOP = 0xB0, 0xB1, 0xB5

local PERIOD_MS    = 10    -- ms
local KP           = 15.0  -- 1/s
local ACCEL        = 3000  -- mm/s^2 (gripper default is low)
local FMIN         = 5.0   -- N, WSG 50 minimum
local VMIN         = 5.0   -- mm/s, slower stalls on friction
local DEADBAND     = 0.5   -- mm
local WIDTH_MIN    = 1.0   -- mm, keeps off the end stops
local WIDTH_MAX    = 108.0
local END_ZONE     = 10.0  -- mm from an end stop: speed limited to END_SPEED
local END_SPEED    = 30.0  -- mm/s
local HOST_TIMEOUT = 20    -- loops without TARGET before stopping
local FORCE_STEP   = 1.0   -- N
local FORCE_CYCLES = 5     -- mc.force() is slow: sent every loop, the loop drops to ~20 Hz

local E_OK = E_SUCCESS or 0
local E_FAIL = E_CMD_FAILED or 18

local MODE_IDLE, MODE_TRACK = 0, 1
local mode = MODE_IDLE
local target, vmax, fmax, ftravel, vff = nil, 200.0, 20.0, 20.0, 0.0
local target_raw = nil  -- unclamped, sets the force
local accel_set = false
local force_set, force_age = nil, 0
local moving = false
local loop_count = 0
local loops_since_target = 0
local was_online = false

for _, id in ipairs({ ID_READ, ID_TARGET, ID_STOP }) do cmd.register(id) end

local function f32(p, i) return bton({ p[i], p[i + 1], p[i + 2], p[i + 3] }) end
local function clamp(x, lo, hi) return math.max(lo, math.min(hi, x)) end

local function reply(id, status)
  if not cmd.online() then return end
  local _, limit = mc.force()
  cmd.send(id, etob(status), grasping.state() % 256, mc.blocked(), mc.busy(), mode,
           { ntob(mc.position()), ntob(mc.speed()), ntob(mc.aforce()), ntob(limit), ntob(-1), ntob(loop_count) })
end

local function stop()
  if moving then mc.stop() end
  moving = false
  mode = MODE_IDLE
end

local function track()
  if not accel_set then
    mc.acceleration(ACCEL)
    accel_set, force_set = true, nil
  end
  local pos = mc.position()
  local e = target - pos
  local f = FMIN + (fmax - FMIN) * clamp(math.abs(target_raw - pos) / math.max(ftravel, 0.1), 0.0, 1.0)
  force_age = force_age + 1
  if force_set == nil or (force_age >= FORCE_CYCLES and math.abs(f - force_set) >= FORCE_STEP) then
    mc.force(f)
    force_set, force_age = f, 0
  end
  if math.abs(e) <= DEADBAND and math.abs(vff) < VMIN then
    if moving then mc.stop(); moving = false end
    return
  end
  local v = clamp(vff + KP * e, -vmax, vmax)
  if (pos < WIDTH_MIN + END_ZONE and v < 0) or (pos > WIDTH_MAX - END_ZONE and v > 0) then
    v = clamp(v, -END_SPEED, END_SPEED)
  end
  if math.abs(v) < VMIN then v = (e > 0) and VMIN or -VMIN end
  mc.speed(v)  -- also while blocked: keeps pushing at the force limit
  moving = true
end

local function handle(id, p)
  if id == ID_TARGET then
    target_raw, vmax, fmax, ftravel = f32(p, 1), math.abs(f32(p, 5)), f32(p, 9), f32(p, 13)
    target = clamp(target_raw, WIDTH_MIN, WIDTH_MAX)
    vff = (#p >= 20 and target == target_raw) and f32(p, 17) or 0.0  -- no feed-forward into an end stop
    fmax = math.max(fmax, FMIN)
    loops_since_target = 0
    mode = MODE_TRACK
  elseif id == ID_STOP then
    stop()
  end
end

printf("teleop_spring.lua running\n")
while true do
  local ok, err = pcall(function()
    -- New host connection: re-apply acceleration and force. No motion command (would abort a homing).
    local online = cmd.online()
    if online and not was_online then
      was_online = true
      accel_set = false
      stop()
    end
    if not online then was_online = false end
    -- Drain all commands, reply once: a reply per command is slower than the 50 Hz stream.
    local last_id, last_status = nil, E_OK
    while cmd.online() and cmd.available() > 0 do
      local id, payload = cmd.read()
      local hok, herr = pcall(handle, id, payload)
      if not hok then printf("command 0x%02X failed: %s\n", id, tostring(herr)) end
      if last_id == nil or last_status == E_OK then last_status = hok and E_OK or E_FAIL end
      last_id = id
    end
    if last_id ~= nil then
      pcall(reply, last_id, last_status)
    end
    loops_since_target = loops_since_target + 1
    if mode == MODE_TRACK and (not cmd.online() or loops_since_target > HOST_TIMEOUT) then
      stop()
    end
    if mode == MODE_TRACK and target ~= nil then track() end
  end)
  if not ok then
    printf("control error: %s\n", tostring(err))
    if moving then pcall(mc.stop) end  -- never abort a host command (homing)
    moving = false
    mode = MODE_IDLE
  end
  loop_count = (loop_count + 1) % 1000000
  sleep(PERIOD_MS)
end
