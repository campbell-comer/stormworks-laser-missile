-- lidar-gimbal.lua -- lattice gimbal controller
--
-- Points the laser lattice's two-axis gimbal at the tracker's desired world
-- direction. Proportional steering with a rate brake (the pivot's own motion
-- is fed back as damping), a deadband, and a slew limit; pitch respects the
-- physical travel stops.
--
-- NUMBER INPUTS: 1-3 desired direction (world; 10-12 as fallback bus),
-- 4-6 grid pitch / roll / heading, 7-9 body pitch / roll / heading.
-- NUMBER OUTPUTS: 1/2 yaw/pitch velocity commands, 3/4 current elevation /
-- azimuth of the grid in the body frame, 5-7 body pose pass-through.

input_number  = input.getNumber
input_bool    = input.getBool
output_number = output.setNumber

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

YAW_GEAR = 8              -- pivot gear ratios (set to the vehicle's pivots)
PITCH_GEAR = 8

YAW_CMD_SIGN = -1
PITCH_CMD_SIGN = 1
PITCH_MIN_TURNS = -0.10   -- physical travel stops
PITCH_MAX_TURNS = 0.24

GIMBAL_KP = 2.0
GIMBAL_BRAKE = 0.05       -- rate feedback damping
CMD_MAX_STEP = 0.22       -- slew limit per tick on the command
GIMBAL_DB = 0.0005        -- deadband, turns

-- velocity pivot speed from its gear ratio (5/g turns per second)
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

function onTick()

    des = vec3(input_number(1), input_number(2), input_number(3))
    if des.x == 0 and des.y == 0 and des.z == 0 then
        des = vec3(input_number(10), input_number(11), input_number(12))
    end
    grid_pitch = input_number(4)
    grid_roll = input_number(5)
    grid_heading = input_number(6)
    body_pitch = input_number(7)
    body_roll = input_number(8)
    body_heading = input_number(9)

    axes_grid = axes_from_ypr(-grid_heading * TAU, grid_pitch * TAU, grid_roll * TAU)
    axes_body = axes_from_ypr(-body_heading * TAU, body_pitch * TAU, body_roll * TAU)

    -- grid boresight expressed in the body frame
    gridfwd_body = vec_world_to_local(axes_grid.fwd, axes_body)
    grid_horiz = m_sqrt(gridfwd_body.x * gridfwd_body.x + gridfwd_body.y * gridfwd_body.y)
    elev = m_atan(gridfwd_body.z, m_max(grid_horiz, 1e-9)) / TAU
    azim = m_atan(gridfwd_body.x, gridfwd_body.y) / TAU

    -- filtered own-motion rates for the brake terms
    yaw_rate = lp(5, wrap_turns(grid_heading - (state[3] or grid_heading)) * TICKS_PER_SEC, 0.35)
    pitch_rate = lp(6, wrap_turns(elev - (state[4] or elev)) * TICKS_PER_SEC, 0.35)
    state[3] = grid_heading
    state[4] = elev

    if des.x == 0 and des.y == 0 and des.z == 0 then

        yaw_cmd = 0
        pitch_cmd = 0
        state[1] = 0
        state[2] = 0
    else

        dl = vec_world_to_local(des, axes_grid)
        yaw_err = m_atan(dl.x, dl.y) / TAU
        yaw_err = yaw_err - clamp(yaw_err, -GIMBAL_DB, GIMBAL_DB)
        -- grid_horiz scales yaw authority down as the grid pitches up
        yaw_cmd = clamp(YAW_CMD_SIGN * yaw_err * GIMBAL_KP / m_max(YAW_MAX_TPS, 1e-6) * grid_horiz, -1, 1)
        yaw_cmd = clamp(yaw_cmd - yaw_rate / m_max(YAW_MAX_TPS, 1e-6) * GIMBAL_BRAKE, -1, 1)

        db = vec_world_to_local(des, axes_body)
        des_elev = m_atan(db.z, m_max(m_sqrt(db.x * db.x + db.y * db.y), 1e-9)) / TAU
        pitch_err = clamp(des_elev, PITCH_MIN_TURNS, PITCH_MAX_TURNS) - elev
        pitch_err = pitch_err - clamp(pitch_err, -GIMBAL_DB, GIMBAL_DB)
        pitch_cmd = clamp(PITCH_CMD_SIGN * pitch_err * GIMBAL_KP / m_max(PITCH_MAX_TPS, 1e-6), -1, 1)
        pitch_cmd = clamp(pitch_cmd - pitch_rate / m_max(PITCH_MAX_TPS, 1e-6) * GIMBAL_BRAKE, -1, 1)

        yl = state[1] or 0
        pl = state[2] or 0
        yaw_cmd = clamp(yaw_cmd, yl - CMD_MAX_STEP, yl + CMD_MAX_STEP)
        pitch_cmd = clamp(pitch_cmd, pl - CMD_MAX_STEP, pl + CMD_MAX_STEP)

        if (elev >= PITCH_MAX_TURNS and pitch_cmd > 0) or (elev <= PITCH_MIN_TURNS and pitch_cmd < 0) then
            pitch_cmd = 0
        end

        state[1] = yaw_cmd
        state[2] = pitch_cmd
    end

    output_number(1, remove_nan(yaw_cmd))
    output_number(2, remove_nan(pitch_cmd))
    output_number(3, elev)
    output_number(4, azim)
    output_number(5, body_pitch)
    output_number(6, body_roll)
    output_number(7, body_heading)
end
