-- teleop_clamp.lua - WSG 50 (firmware 4.0): continuous position tracking + firmware force clamping for
-- teleoperation (CLAMP law; teleop_spring.lua is the simpler alternative). ROS driver: control_mode: "script".
--
-- Install: upload to /user on the gripper (Scripting > File Manager), run it from Scripting > Interactive
-- Scripting (console output visible there), or set it as autostart script (Settings > System) once tested.
--
-- Custom commands (binary protocol, payload floats are little-endian f32 as ntob/bton):
--   0xB0 READ                                       state reply only
--   0xB1 TARGET  width[mm] vmax[mm/s] fmax[N] ftravel[mm] [target speed[mm/s], feed-forward, optional]
--        The fingers track `width` with a speed loop running here at ~100 Hz (no stop/start per target).
--        Closing onto a part (axis blocked) clamps it with grasping.clamp(): the clamping force grows from
--        FMIN to fmax as the target goes ftravel mm inside the contact width. A target opened past the
--        contact releases it. The target may go below 0 (down to -ftravel): the fingers stop at WIDTH_MIN
--        but the force uses the unclamped target, so a thin part can be clamped with fmax too.
--   0xB2 SPEED   v[mm/s]                            raw mc.speed(v)                                  (test)
--   0xB3 MOVE    width[mm] speed[mm/s]              raw mc.move(width, speed, stop on block), no wait (test)
--   0xB4 CLAMP   force[N]                           raw mc.force(force) + grasping.clamp()           (test)
--   0xB5 STOP                                       stop motion / clamping, idle
-- Every command is answered with the same id:
--   u16 status, u8 grasping state, u8 blocked, u8 busy, u8 mode, f32 width[mm], f32 speed[mm/s],
--   f32 force[N], f32 force limit[N], f32 contact width[mm] (-1 if none), f32 control loop counter (rate = delta / host time)

local ID_READ, ID_TARGET, ID_SPEED, ID_MOVE, ID_CLAMP, ID_STOP = 0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5

local PERIOD_MS    = 10    -- control loop period
local KP           = 15.0  -- 1/s, speed = KP * position error
local ACCEL        = 3000  -- mm/s^2, finger acceleration limit set at start (gripper default is low)
local BLOCK_CYCLES = 3     -- consecutive blocked cycles (fingers stopped, closing) to accept a contact
local STALL_SPEED  = 5.0   -- mm/s, |speed| below this counts as stopped
local TRACK_FORCE  = 40.0  -- N, force (motor current) limit while tracking: it also caps acceleration and
                           -- braking, 10-15 N saturated the motor and capped the speed at ~120 mm/s
local VMIN         = 5.0   -- mm/s, slowest tracking speed (below, friction stalls the fingers)
local DEADBAND     = 0.5   -- mm, stop when this close to the target
local FMIN         = 5.0   -- N, minimum gripping force of the WSG 50
local CLAMP_TRAVEL = 10.0  -- mm, max finger travel to build up the clamping force
local RELEASE_HYST = 2.0   -- mm, target this far beyond the contact width releases the part
local CLAMP_SPEED  = 20.0  -- mm/s, grasp() speed when clamp() is refused (the part is already touched)
local WIDTH_MIN    = 1.0   -- mm, targets are clamped to [WIDTH_MIN, WIDTH_MAX] (never drive into the end stops)
local WIDTH_MAX    = 108.0
local END_ZONE     = 10.0  -- mm, within this distance of an end stop the speed is limited to END_SPEED
local END_SPEED    = 30.0  -- mm/s
local HOST_TIMEOUT = 20    -- control loops (~0.2 s) without a new TARGET: stop the speed command
local FORCE_STEP   = 1.0   -- N, re-clamp only for force changes larger than this
local PC_STOP_ON_BLOCK = 4 -- mc.move flag (D2)

local E_OK   = E_SUCCESS or 0
local E_FAIL = E_CMD_FAILED or 18

local MODE_IDLE, MODE_TRACK, MODE_CLAMPED = 0, 1, 2
local mode = MODE_IDLE
local target, vmax, fmax, ftravel, vff = nil, 200.0, 20.0, 20.0, 0.0
local target_raw = nil       -- target before clamping to [WIDTH_MIN, WIDTH_MAX], sets the force
local track_force_set = false
local contact = nil          -- width where the part was touched
local clamped_force = nil
local moving = false         -- a speed command is active
local blocked_count = 0      -- consecutive cycles blocked while closing
local loop_count = 0
local loops_since_target = 0
local was_online = false

for _, id in ipairs({ ID_READ, ID_TARGET, ID_SPEED, ID_MOVE, ID_CLAMP, ID_STOP }) do cmd.register(id) end

local function f32(p, i) return bton({ p[i], p[i + 1], p[i + 2], p[i + 3] }) end
local function clamp(x, lo, hi) return math.max(lo, math.min(hi, x)) end
local function hasbit(x, p) return x % (p + p) >= p end  -- no bit operators in Lua 5.1
local SF_BLOCKED_MINUS, SF_BLOCKED_PLUS = 4, 8            -- system state flags (gripper.state())

local function reply(id, status)
  if not cmd.online() then return end
  local _, limit = mc.force()
  cmd.send(id, etob(status), grasping.state() % 256, mc.blocked(), mc.busy(), mode,
           { ntob(mc.position()), ntob(mc.speed()), ntob(mc.aforce()), ntob(limit), ntob(contact or -1),
             ntob(loop_count) })
end

local function stop_all()
  if mode == MODE_CLAMPED or grasping.state() == 4 then grasping.stop_clamping() end
  mc.stop()
  moving = false
  mode = MODE_IDLE
  contact = nil
  clamped_force = nil
end

-- Force for the current target: FMIN at the contact width, fmax ftravel mm inside it.
local function target_force()
  local depth = contact - target_raw
  return FMIN + (fmax - FMIN) * clamp(depth / math.max(ftravel, 0.1), 0.0, 1.0)
end

-- Clamp the part already touched by the fingers with `force`. grasping.clamp() first (travel positive, the
-- direction comes from the block); if refused, grasp() the touched part (nominal width just inside it).
-- On failure, drop to the minimum force and stop instead of pushing with the tracking force.
local function do_clamp(force)
  track_force_set = false
  mc.force(force)
  local ok, err = pcall(grasping.clamp, CLAMP_TRAVEL, force)
  if not ok then
    printf("clamp refused (%s): grasping instead\n", tostring(err))
    local gok, held = pcall(grasping.grasp, math.max(mc.position() - 1.0, 0.0), CLAMP_SPEED, CLAMP_TRAVEL)
    if not (gok and held) then
      mc.force(FMIN)
      pcall(mc.stop)
      moving = false
      error("could not clamp the part (grasp: " .. tostring(held) .. ")")
    end
  end
  clamped_force = force
end

local function track()
  local pos = mc.position()

  if mode == MODE_CLAMPED then
    if target > contact + RELEASE_HYST then
      grasping.stop_clamping()          -- target opened past the part: let it go, track again
      mode, contact, clamped_force = MODE_TRACK, nil, nil
      track_force_set = false
    else
      local f = target_force()
      if math.abs(f - clamped_force) > FORCE_STEP then
        -- New force: re-clamp. If the firmware refuses a clamp while clamping, stop clamping first.
        if not pcall(do_clamp, f) then
          grasping.stop_clamping()
          do_clamp(f)
        end
      end
      return
    end
  end

  if not track_force_set then
    mc.force(TRACK_FORCE)
    mc.acceleration(ACCEL)
    track_force_set = true
  end
  local e = target - pos
  local flags = gripper.state()
  local blocked_closing = hasbit(flags, SF_BLOCKED_MINUS)
  local blocked_opening = hasbit(flags, SF_BLOCKED_PLUS)
  -- The block flag also flickers when the fingers reverse direction: a contact needs the fingers stopped while
  -- closing for BLOCK_CYCLES consecutive cycles.
  if blocked_closing and e < 0 and math.abs(mc.speed()) < STALL_SPEED then
    blocked_count = blocked_count + 1
  else
    blocked_count = 0
  end
  if blocked_count >= BLOCK_CYCLES then
    blocked_count = 0
    do
      -- Closing onto a part: clamp it with the force matching the target depth.
      contact = pos
      moving = false
      do_clamp(target_force())
      mode = MODE_CLAMPED
      track_force_set = false
      return
    end
  end
  if blocked_opening and e > 0 and math.abs(mc.speed()) < STALL_SPEED then
    -- Blocked while opening (end stop / obstacle): just stop.
    if moving then mc.stop(); moving = false end
    return
  end

  if math.abs(e) <= DEADBAND and math.abs(vff) < VMIN then
    -- On target and the target is not moving (else keep following it with the feed-forward speed).
    if moving then mc.stop(); moving = false end
    return
  end
  local v = clamp(vff + KP * e, -vmax, vmax)
  -- Slow down near the end stops (the target itself never goes beyond them).
  if (pos < WIDTH_MIN + END_ZONE and v < 0) or (pos > WIDTH_MAX - END_ZONE and v > 0) then
    v = clamp(v, -END_SPEED, END_SPEED)
  end
  if math.abs(v) < VMIN then v = (e > 0) and VMIN or -VMIN end
  mc.speed(v)
  moving = true
end

local function handle(id, p)
  if id == ID_TARGET then
    target_raw, vmax, fmax, ftravel = f32(p, 1), f32(p, 5), f32(p, 9), f32(p, 13)
    target = clamp(target_raw, WIDTH_MIN, WIDTH_MAX)
    loops_since_target = 0
    vff = (#p >= 20 and target == target_raw) and f32(p, 17) or 0.0  -- no feed-forward into an end stop
    vmax = math.abs(vmax)
    fmax = math.max(fmax, FMIN)
    if mode == MODE_IDLE then mode, contact = MODE_TRACK, nil end
  elseif id == ID_SPEED then
    mode = MODE_IDLE
    mc.speed(f32(p, 1)); moving = true
  elseif id == ID_MOVE then
    mode = MODE_IDLE
    mc.move(f32(p, 1), f32(p, 5), PC_STOP_ON_BLOCK)
  elseif id == ID_CLAMP then
    mode = MODE_IDLE
    do_clamp(f32(p, 1))
  elseif id == ID_STOP then
    stop_all()
  end
end

printf("teleop_clamp.lua running\n")
while true do
  local ok, err = pcall(function()
    -- New host connection: start idle (unless holding a part) and re-apply the tracking force limit and
    -- acceleration, which the host may have changed (e.g. the ROS driver sets its grasping force at startup).
    -- (No motion command here: the host may be homing the gripper, a stop would abort it.)
    local online = cmd.online()
    if online and not was_online then
      was_online = true                    -- set first: an error below must not re-run this every loop
      track_force_set = false              -- force limit + acceleration re-applied when tracking starts
      if mode == MODE_TRACK then
        if moving then mc.stop(); moving = false end
        mode = MODE_IDLE
      end
    end
    if not online then was_online = false end
    -- Drain every pending command (cheap: only the latest target matters), then reply ONCE per loop: a reply
    -- per command (state reads + TCP send) is slower than a 50 Hz command stream, which built a backlog of
    -- stale targets executed seconds late.
    local last_id, last_status = nil, E_OK
    while cmd.online() and cmd.available() > 0 do
      local id, payload = cmd.read()
      local hok, herr = pcall(handle, id, payload)
      if not hok then printf("command 0x%02X failed: %s\n", id, tostring(herr)) end
      if last_id == nil or last_status == E_OK then last_status = hok and E_OK or E_FAIL end
      last_id = id
    end
    if last_id ~= nil then
      pcall(reply, last_id, last_status)   -- a failed reply (host gone / slow) must not stop the control
    end
    loops_since_target = loops_since_target + 1
    if mode == MODE_TRACK and moving and (not cmd.online() or loops_since_target > HOST_TIMEOUT) then
      mc.stop(); moving = false              -- host gone or silent: do not keep a speed command running
    end
    if mode ~= MODE_IDLE and target ~= nil and loops_since_target <= HOST_TIMEOUT then track() end
  end)
  if not ok then
    printf("control error: %s\n", tostring(err))
    if moving then pcall(mc.stop) end       -- only stop our own motion (never abort a host command, e.g. homing)
    moving = false
    mode = MODE_IDLE
    contact = nil
  end
  loop_count = (loop_count + 1) % 1000000
  sleep(PERIOD_MS)
end
