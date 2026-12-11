-- designator.lua -- laser designator turret
--
-- Keeps the designation laser on the tracked target for the missile's seeker.
-- While the tracker has a solution the turret aims at the velocity-led target
-- point and cross-checks its own laser's measured range against the expected
-- range (a small residual proves the beam is on the target, not on terrain
-- behind it). Without a track it offers manual stick aiming and a rate-based
-- look mode.
--
-- NUMBER INPUTS: 1/2 point yaw/pitch feedback, 3/5/4 turret position (raw
-- physics-sensor order), 6-8 turret pitch / roll / heading, 9/10 manual
-- sticks, 11/12 look-rate sticks, 15-20 tracked target position and velocity,
-- 22 designator laser distance.
-- BOOL INPUTS: 1 laser return seen, 2 tracking, 3 look mode, 4 target mode
-- (inverted: false = point-target).
-- OUTPUTS: numbers 1/2 fine beam offsets, 3/4 turret yaw/pitch velocity
-- commands, 5 range residual, 6-8 pointing direction (world); bools 1 target
-- valid, 2 designation lock valid.

input_number  = input.getNumber
input_bool    = input.getBool
output_number = output.setNumber
output_bool   = output.setBool

m_sin = math.sin
m_cos = math.cos
m_atan = math.atan
m_abs = math.abs
m_sqrt = math.sqrt
m_min = math.min
m_max = math.max
m_floor = math.floor

TAU = math.pi * 2
TICKS_PER_SEC = 60
NO_HIT_MIN = 3995

DES_OFF_X = 0             -- designator emitter offset from the turret, blocks
DES_OFF_Y = 0.75
DES_OFF_Z = -0.25
POINT_OFF_X = 0
POINT_OFF_Y = 0.75
POINT_OFF_Z = 0
DES_LEAD_TICKS = 12       -- velocity lead on the aim point

LASER_CMD_TURNS = 0.125
RANGE_TOL_M = 10          -- residual tolerance for a valid designation lock

YAW_GEAR = 8
PITCH_GEAR = 8
GIMBAL_KP = 1.5

GIMBAL_BRAKE = 0.05
CMD_MAX_STEP = 0.22
COARSE_DB = 0.01          -- the turret only moves outside this; the fine beam
                          -- offsets cover the residual inside it

MANUAL_SENS = 0.5

MANUAL_X_SIGN = -1
MANUAL_Y_SIGN = 1
LOOK_X_SIGN = 1
LOOK_Y_SIGN = 1
LOOK_RATE_TPS = 0.1
LOOK_EL_MIN = -0.2
LOOK_EL_MAX = 0.24

YAW_CMD_SIGN = -1
PITCH_CMD_SIGN = 1

function pivot_tps(v)
    g = m_floor(v + 0.5)
    if m_abs(v - g) < 0.01 and (g == 1 or g == 2 or g == 4 or g == 8 or g == 16 or g == 32) then return 5 / g end
    return v
end
YAW_MAX_TPS = pivot_tps(YAW_GEAR)
PITCH_MAX_TPS = pivot_tps(PITCH_GEAR)

function vec3(x, y, z) return {x = x, y = y, z = z} end
function clamp(x, a, b) return m_min(m_max(x, a), b) end
function wrap_turns(t) return (t + 0.5) % 1 - 0.5 end
function remove_nan(x) return x == x and m_abs(x) < 1 / 0 and x or 0 end

function axes_from_ypr(yaw, pitch, roll)
    cy = m_cos(yaw); sy = m_sin(yaw)
    cp = m_cos(pitch); sp = m_sin(pitch)
    cr = m_cos(roll); sr = m_sin(roll)
    return {
        fwd = vec3(sy * cp, cy * cp, sp),
        r   = vec3(cy * cr + sy * sp * sr, -sy * cr + cy * sp * sr, -cp * sr),
        up  = vec3(cy * sr - sy * cr * sp, -sy * sr - cy * cr * sp, cr * cp)
    }
end

function vec_local_to_world(v, axes)
    return vec3(
        axes.r.x * v.x + axes.fwd.x * v.y + axes.up.x * v.z,
        axes.r.y * v.x + axes.fwd.y * v.y + axes.up.y * v.z,
        axes.r.z * v.x + axes.fwd.z * v.y + axes.up.z * v.z
    )
end

function vec_world_to_local(v, axes)
    return vec3(
        v.x * axes.r.x + v.y * axes.r.y + v.z * axes.r.z,
        v.x * axes.fwd.x + v.y * axes.fwd.y + v.z * axes.fwd.z,
        v.x * axes.up.x + v.y * axes.up.y + v.z * axes.up.z
    )
end

state = {}

function lp(s, target, gain)
    lpv = state[s] or 0
    state[s] = lpv + (target - lpv) * gain
    return state[s]
end

-- steer the turret toward a world direction: coarse turret motion with a rate
-- brake, plus fine beam offsets for the residual inside the deadband
function drive_to(aim)
    al = vec_world_to_local(aim, axes_des)
    aim_yaw = m_atan(al.x, al.y) / TAU
    aim_pitch = m_atan(al.z, m_max(m_sqrt(al.x * al.x + al.y * al.y), 1e-9)) / TAU

    yerr = aim_yaw - clamp(aim_yaw, -COARSE_DB, COARSE_DB)
    perr = aim_pitch - clamp(aim_pitch, -COARSE_DB, COARSE_DB)
    yaw_cmd = clamp(YAW_CMD_SIGN * yerr * GIMBAL_KP / m_max(YAW_MAX_TPS, 1e-6), -1, 1)
    yaw_cmd = clamp(yaw_cmd - yaw_rate / m_max(YAW_MAX_TPS, 1e-6) * GIMBAL_BRAKE, -1, 1)
    pitch_cmd = clamp(PITCH_CMD_SIGN * perr * GIMBAL_KP / m_max(PITCH_MAX_TPS, 1e-6), -1, 1)
    pitch_cmd = clamp(pitch_cmd - pitch_rate / m_max(PITCH_MAX_TPS, 1e-6) * GIMBAL_BRAKE, -1, 1)

    beam_x = clamp(YAW_CMD_SIGN * aim_yaw / LASER_CMD_TURNS, -1, 1)
    beam_y = clamp(PITCH_CMD_SIGN * aim_pitch / LASER_CMD_TURNS, -1, 1)
end

function onTick()
    point_seen = input_bool(1)
    tracking = input_bool(2)
    look_mode = input_bool(3)
    point_target_mode = not input_bool(4)

    point_x = input_number(1)
    point_y = input_number(2)

    des_pos = vec3(input_number(3), input_number(5), input_number(4))
    des_pitch = input_number(6)
    des_heading = input_number(8)
    axes_des = axes_from_ypr(-des_heading * TAU, des_pitch * TAU, input_number(7) * TAU)

    yaw_rate = lp(5, wrap_turns(des_heading - (state[3] or des_heading)) * TICKS_PER_SEC, 0.35)
    pitch_rate = lp(6, wrap_turns(des_pitch - (state[4] or des_pitch)) * TICKS_PER_SEC, 0.35)
    state[3] = des_heading
    state[4] = des_pitch

    tgt = vec3(input_number(15), input_number(16), input_number(17))
    tgt_valid = tracking and not (tgt.x == 0 and tgt.y == 0 and tgt.z == 0)

    yaw_cmd = 0
    pitch_cmd = 0
    beam_x = 0
    beam_y = 0
    range_res = 0
    lock_valid = false
    point_dir = axes_des.fwd

    if tgt_valid then
        -- designate: aim at the led target from the emitter position, then
        -- verify with the laser's own range measurement
        state[9] = nil
        lead = DES_LEAD_TICKS / TICKS_PER_SEC
        emit_off = vec_local_to_world(vec3(DES_OFF_X, DES_OFF_Y, DES_OFF_Z), axes_des)
        aim = vec3(
            tgt.x + input_number(18) * lead - (des_pos.x + emit_off.x),
            tgt.y + input_number(19) * lead - (des_pos.y + emit_off.y),
            tgt.z + input_number(20) * lead - (des_pos.z + emit_off.z)
        )
        expected_range = m_sqrt(aim.x * aim.x + aim.y * aim.y + aim.z * aim.z)
        drive_to(aim)
        if expected_range > 1e-6 then point_dir = vec3(aim.x / expected_range, aim.y / expected_range, aim.z / expected_range) end

        des_dist = input_number(22)
        range_res = des_dist - expected_range
        lock_valid = point_seen and des_dist > 0.5 and des_dist < NO_HIT_MIN and m_abs(range_res) < RANGE_TOL_M

    elseif point_target_mode and look_mode then
        -- look mode: rate-steer a held direction with the sticks
        if not state[9] then
            f = axes_des.fwd
            state[7] = m_atan(f.x, f.y) / TAU
            state[8] = m_atan(f.z, m_max(m_sqrt(f.x * f.x + f.y * f.y), 1e-9)) / TAU
            state[9] = 1
        end
        state[7] = wrap_turns(state[7] + LOOK_X_SIGN * input_number(11) * LOOK_RATE_TPS / TICKS_PER_SEC)
        state[8] = clamp(state[8] + LOOK_Y_SIGN * input_number(12) * LOOK_RATE_TPS / TICKS_PER_SEC, LOOK_EL_MIN, LOOK_EL_MAX)
        ca = m_cos(state[7] * TAU); sa = m_sin(state[7] * TAU)
        ce = m_cos(state[8] * TAU); se = m_sin(state[8] * TAU)
        look_dir = vec3(sa * ce, ca * ce, se)
        drive_to(look_dir)
        point_dir = look_dir

    elseif point_target_mode then
        -- direct manual stick control
        state[9] = nil
        yaw_cmd = clamp(MANUAL_X_SIGN * MANUAL_SENS * input_number(9), -1, 1)
        pitch_cmd = clamp(MANUAL_Y_SIGN * MANUAL_SENS * input_number(10), -1, 1)

    else

        state[9] = nil
    end

    yl = state[1] or 0
    pl = state[2] or 0
    yaw_cmd = clamp(yaw_cmd, yl - CMD_MAX_STEP, yl + CMD_MAX_STEP)
    pitch_cmd = clamp(pitch_cmd, pl - CMD_MAX_STEP, pl + CMD_MAX_STEP)
    state[1] = yaw_cmd
    state[2] = pitch_cmd

    output_number(1, remove_nan(beam_x))
    output_number(2, remove_nan(beam_y))
    output_number(3, remove_nan(yaw_cmd))
    output_number(4, remove_nan(pitch_cmd))
    output_number(5, remove_nan(range_res))
    output_number(6, remove_nan(point_dir.x))
    output_number(7, remove_nan(point_dir.y))
    output_number(8, remove_nan(point_dir.z))
    output_bool(1, tgt_valid)
    output_bool(2, lock_valid)
end
