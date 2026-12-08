-- teleop_spring.lua - WSG 50 (firmware 4.0): position + stiffness control for teleoperation (SPRING law).
-- ROS driver: control_mode: "script". (teleop_clamp.lua: tracking + firmware clamping, same protocol.)
--
-- One law, no contact detection, run here at ~100 Hz:
--   speed       = vff + KP * e                                   (e = target - width, firmware speed loop)
--   force limit = FMIN + (fmax - FMIN) * min(|e| / ftravel, 1)    (motor current limit)
-- In free space the fingers track the target; blocked on a part, the speed loop saturates on the force limit,
-- so the grip force is FMIN + stiffness * depth of the target in the part (stiffness = (fmax - FMIN) / ftravel).
-- The target may go below 0 (down to -ftravel): the fingers stop at WIDTH_MIN but the force uses the unclamped
-- target, so a thin part can be gripped with fmax too.
--
-- Install: upload to /user on the gripper (Scripting > File Manager), run it from Scripting > Interactive
-- Scripting (console output visible there), or set it as autostart script (Settings > System) once tested.
--
-- Custom commands (binary protocol, payload floats are little-endian f32 as ntob/bton):
--   0xB0 READ                                       state reply only
--   0xB1 TARGET  width[mm] vmax[mm/s] fmax[N] ftravel[mm] [target speed[mm/s], feed-forward, optional]
--   0xB5 STOP                                       stop, idle
-- Every command is answered with the same id (same format as teleop_clamp.lua):
--   u16 status, u8 grasping state, u8 blocked, u8 busy, u8 mode, f32 width[mm], f32 speed[mm/s],
--   f32 force[N], f32 force limit[N], f32 contact width[mm] (always -1), f32 control loop counter

local ID_READ, ID_TARGET, ID_STOP = 0xB0, 0xB1, 0xB5

local PERIOD_MS    = 10    -- control loop period
local KP           = 15.0  -- 1/s, speed = vff + KP * position error
local ACCEL        = 3000  -- mm/s^2, finger acceleration limit (gripper default is low)
local FMIN         = 5.0   -- N, minimum force of the WSG 50
local VMIN         = 5.0   -- mm/s, slowest speed command (below, friction stalls the fingers)
local DEADBAND     = 0.5   -- mm, stop when this close to a target that does not move
local WIDTH_MIN    = 1.0   -- mm, targets are clamped to [WIDTH_MIN, WIDTH_MAX] (never drive into the end stops)
local WIDTH_MAX    = 108.0
local END_ZONE     = 10.0  -- mm, within this distance of an end stop the speed is limited to END_SPEED
local END_SPEED    = 30.0  -- mm/s
local HOST_TIMEOUT = 20    -- control loops (~0.2 s) without a new TARGET: stop
local FORCE_STEP   = 1.0   -- N, force limit changes smaller than this are not sent
local FORCE_CYCLES = 5     -- force limit sent at most every this many loops (mc.force() is slow: sent on every
                           -- change, the control loop dropped from ~85 Hz to 16-20 Hz)

local E_OK = E_SUCCESS or 0
local E_FAIL = E_CMD_FAILED or 18

local MODE_IDLE, MODE_TRACK = 0, 1
local mode = MODE_IDLE
local target, vmax, fmax, ftravel, vff = nil, 200.0, 20.0, 20.0, 0.0
local target_raw = nil  -- target before clamping to [WIDTH_MIN, WIDTH_MAX], sets the force
local accel_set = false
local force_set, force_age = nil, 0  -- force limit last sent, loops since
local moving = false                 -- a speed command is active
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
    v = clamp(v, -END_SPEED, END_SPEED)  -- slow down near the end stops
  end
  if math.abs(v) < VMIN then v = (e > 0) and VMIN or -VMIN end
  mc.speed(v)  -- sent every loop, also while blocked on a part (keeps pushing at the force limit)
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
    -- New host connection: start idle, re-apply acceleration and force limit (the host may have changed them).
    -- No motion command here: the host may be homing the gripper, a stop would abort it.
    local online = cmd.online()
    if online and not was_online then
      was_online = true  -- set first: an error below must not re-run this every loop
      accel_set = false
      stop()
    end
    if not online then was_online = false end
    -- Drain every pending command (only the latest target matters), then reply ONCE per loop: a reply per
    -- command is slower than a 50 Hz command stream and builds a backlog of stale targets.
    local last_id, last_status = nil, E_OK
    while cmd.online() and cmd.available() > 0 do
      local id, payload = cmd.read()
      local hok, herr = pcall(handle, id, payload)
      if not hok then printf("command 0x%02X failed: %s\n", id, tostring(herr)) end
      if last_id == nil or last_status == E_OK then last_status = hok and E_OK or E_FAIL end
      last_id = id
    end
    if last_id ~= nil then
      pcall(reply, last_id, last_status)  -- a failed reply (host gone / slow) must not stop the control
    end
    loops_since_target = loops_since_target + 1
    if mode == MODE_TRACK and (not cmd.online() or loops_since_target > HOST_TIMEOUT) then
      stop()  -- host gone or silent: do not keep a speed command running
    end
    if mode == MODE_TRACK and target ~= nil then track() end
  end)
  if not ok then
    printf("control error: %s\n", tostring(err))
    if moving then pcall(mc.stop) end  -- only stop our own motion (never abort a host command, e.g. homing)
    moving = false
    mode = MODE_IDLE
  end
  loop_count = (loop_count + 1) % 1000000
  sleep(PERIOD_MS)
end
