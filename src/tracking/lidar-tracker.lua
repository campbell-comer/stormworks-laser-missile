-- lidar-tracker.lua -- 25-beam lidar scanner and target tracker
--
-- Drives a 5x5 lattice of laser distance sensors on a gimbal as a scanned
-- lidar: sweep patterns find a target, a per-beam background range map vetoes
-- terrain, and a constant-acceleration Kalman filter tracks the target once
-- acquired. Environment modes (AIR / SEA / LAND / STATIC, input 32) select
-- sweep pattern and filter tuning.
--
-- Timing: laser distances arrive LOOP_TICKS + POSE_SKEW ticks after the beam
-- command that produced them, so each distance frame is paired with the beam
-- directions commanded that many ticks earlier (dir_hist / dist_hist rings).
-- lidar-beam-bus.lua reproduces the same beam pattern from the 6 command
-- numbers this MC broadcasts, so per-laser commands never cross a bus.
--
-- NUMBER INPUTS: 1-25 laser distances, 26/28/27 lattice position (raw
-- physics-sensor order), 29-31 lattice pitch / roll / heading, 32 env mode.
-- BOOL INPUTS: 1 auto mode, 2 acquire push, 3 track enable.
-- NUMBER OUTPUTS: 1-3 desired gimbal direction (world), 4-9 beam-pattern
-- command bus (mode, centre yaw/pitch, spread, phase, step), 10-12 raw
-- measurement centroid, 13 valid beam count, 14 nearest range, 15-20 filtered
-- target position and velocity, 21 track health, 23 state code,
-- 24-32 diagnostics.
-- BOOL OUTPUTS: 1 any hit, 2 acquired, 3/6/7 mode echoes.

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
NO_HIT_MIN = 3995         -- laser reports ~4000 on no hit
DIST_VALID_MIN = 0.5

MODE_PARK = 0
MODE_FAN = 1
MODE_STAGGER = 2
MODE_TRACK = 3
MODE_SWEEP_AIR = 4        -- sweep modes are MODE_SWEEP_AIR + env

STAGGER_X = {0, 0.5, 0.5, 0}   -- 4-phase sub-grid dither for stagger mode
STAGGER_Y = {0, 0.5, 0, 0.5}

GRID_OFF_X = 0            -- lattice origin relative to the reported position
GRID_OFF_Y = 1.0
GRID_OFF_Z = 0
LASER_SPACING = 0.25      -- physical lattice spacing, blocks
LASER_CMD_TURNS = 0.125   -- laser pivot range, turns
LATTICE_X_SIGN = -1

LOOP_TICKS = 4            -- command-to-distance round trip
POSE_SKEW = 1             -- distance frame lags the pose by one more tick
SCAN_MODE_OVERRIDE = -1   -- force a beam mode for calibration; -1 = off
CALIB_TAP = false

FAN_SPACING = 0.005
STAGGER_DWELL = 2

-- per-environment tuning: 1 AIR, 2 SEA, 3 LAND, 4 STATIC
K_CONF = {2, 2, 3, 3}     -- confirmations before auto-acquire
CAND_GATE_M = 50
CAND_WINDOW = 90
LOSS_TICKS = 120
BG_ALPHA_UP = 0.2         -- background map learns range increases fast,
BG_ALPHA_DN = 0.01        -- decreases slowly (a target should not become bg)
BG_VETO = true
BG_VETO_M = 25            -- hits within this of the background are terrain

TRK_MIN_RANGE = 30

CAND_MAX_RANGE = 3900
TRK_SPREAD_M = 8          -- beam spread on target, m at target range

KF_Q       = {2.37, 1.25, 0.75, 1.14}   -- process noise
KF_R       = {0.96, 3.27, 0.90, 0.20}   -- measurement noise floor
KF_RHO     = {0.97, 0.95, 0.90, 0.95}   -- acceleration decay
KF_GATE    = {50, 50, 35, 15}           -- association gate, m
KF_LOWGATE = {6, 10, 999, 999}          -- tighter gate near the surface

KF_CMDLEAD = {20, 0, 14, 6}             -- ticks of velocity lead on the beam
KF_VMAX    = {450, 40, 25, 5}           -- state clamps
KF_P0V     = {40000, 400, 225, 25}      -- initial velocity variance
KF_P0A     = {900, 100, 64, 4}          -- initial acceleration variance
KF_AMAX    = {120, 15, 10, 5}

LOW_Z_ABS  = 0.8          -- z below which the low gate applies (sea surface)

SURF_ZGATE = true

KF_ZMAX    = {1e9, 40, 1e9, 1e9}        -- reject hits above this z (SEA mode)

KF_R_ANG   = 0.004        -- angular part of measurement noise (m per m range)

TRK_BLOB   = true

TRK_CLUSTER_M = 15        -- fuse gated hits by densest cluster

EST_HOLD_TICKS = 45       -- publish the estimate this long into a loss

-- Sweep pattern tables per mode: a column fan rotating in azimuth, rows
-- stacked in elevation, with sub-tick pitch shifts so revisits interleave.
SW_ROWS   = {5, 5, 25, 25}
SW_COLS   = {5, 5, 1, 1}
SW_DR     = {0.0015, 0.0003, 0.0004, 0.0005}
SW_GROWTH = {0.3, 0, 0, 0}
SW_SUB    = {2, 1, 2, 1}
SW_BANDS  = {1, 1, 1, 4}
SW_BSPAN  = {0, 0, 0, 0.011}
SW_OMEGA  = {0.30, 0.45, 0.20, 0.12}    -- sweep rate, rev/s
SW_CENTRE = {0.04, -0.001, -0.001, 0.0}

SW_DC = {}
SW_ROWOFF = {}
SW_SHIFT = {}
for m = 1, 4 do
    SW_DC[m] = SW_OMEGA[m] / (60 * SW_COLS[m])
    pos = {}
    acc = 0
    for r2 = 0, SW_ROWS[m] - 1 do
        pos[r2 + 1] = acc
        acc = acc + SW_DR[m] * (1 + SW_GROWTH[m] * r2)
    end
    mean = 0
    for r2 = 1, SW_ROWS[m] do mean = mean + pos[r2] end
    mean = mean / SW_ROWS[m]
    SW_ROWOFF[m] = {}
    for r2 = 1, SW_ROWS[m] do SW_ROWOFF[m][r2] = pos[r2] - mean end
    SW_SHIFT[m] = {}
    for b = 0, SW_BANDS[m] - 1 do
        for s2 = 0, SW_SUB[m] - 1 do
            SW_SHIFT[m][#SW_SHIFT[m] + 1] = b * SW_BSPAN[m] + s2 * SW_DR[m] / SW_SUB[m]
        end
    end
end

function vec3(x, y, z) return {x = x, y = y, z = z} end
zeroVec = vec3(0, 0, 0)
function vec_add(a, b) return vec3(a.x + b.x, a.y + b.y, a.z + b.z) end
function vec_sub(a, b) return vec3(a.x - b.x, a.y - b.y, a.z - b.z) end
function vec_scale(v, s) return vec3(v.x * s, v.y * s, v.z * s) end
function vec_len(v) return m_sqrt(v.x * v.x + v.y * v.y + v.z * v.z) end
function clamp(x, a, b) return m_min(m_max(x, a), b) end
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

-- physical lattice: laser i sits at row/col offsets from the grid origin
laser = {}
for i = 1, 25 do
    row = m_floor((i - 1) / 5)
    col = (i - 1) % 5
    laser[i] = {
        off = vec3(
            GRID_OFF_X + LATTICE_X_SIGN * (col - 2) * LASER_SPACING,
            GRID_OFF_Y,
            GRID_OFF_Z + (2 - row) * LASER_SPACING
        ),
        bs_yaw = 0,
        bs_pitch = 0
    }
end

-- beam direction commanded for laser i under a given pattern state; shared
-- verbatim with lidar-beam-bus.lua
function commanded_beam(mode, cy, cp, sp, phase, step, i)
    if mode == MODE_PARK then return 0, 0 end
    idx = i - 1
    if mode >= MODE_SWEEP_AIR then
        mi = mode - MODE_SWEEP_AIR + 1
        csw = SW_COLS[mi]
        rsw = m_floor(idx / csw)
        ksw = idx % csw
        stab = SW_SHIFT[mi]
        by = cy + (ksw - (csw - 1) / 2) * SW_DC[mi]
        bp = cp + SW_ROWOFF[mi][rsw + 1] + stab[m_floor(step) % #stab + 1]
    else
        brow = m_floor(idx / 5)
        bcol = idx % 5
        by = cy + LATTICE_X_SIGN * (bcol - 2) * sp
        bp = cp + (2 - brow) * sp
        if mode == MODE_STAGGER then
            ph = m_floor(phase) % 4 + 1
            by = by + STAGGER_X[ph] * sp
            bp = bp + STAGGER_Y[ph] * sp
        end

    end
    return clamp(by, -LASER_CMD_TURNS, LASER_CMD_TURNS), clamp(bp, -LASER_CMD_TURNS, LASER_CMD_TURNS)
end

function beam_dir_local(by, bp)
    yr = by * TAU
    pr = bp * TAU
    cyw = m_cos(yr); syw = m_sin(yr)
    cpw = m_cos(pr); spw = m_sin(pr)
    return vec3(syw * cpw, cyw * cpw, spw)
end

HIST_N = 64
dist_hist = {}
dir_hist = {}
tick = 0

hits = {}
trk_gated = {}
gpx = {}
gpy = {}
gpz = {}

-- per-axis constant-acceleration KF, covariance as packed upper triangle
KDT = 1 / TICKS_PER_SEC
KDH = 0.5 * KDT * KDT
kfx = {}
kfP = {}

function kf_init(p)
    kfx = {{p.x, 0, 0}, {p.y, 0, 0}, {p.z, 0, 0}}
    kfP = {}
    for a2 = 1, 3 do kfP[a2] = {25, 0, 0, KF_P0V[trk_env], 0, KF_P0A[trk_env]} end
end

function kf_predict(q, rho)
    qq = q * q
    for a2 = 1, 3 do
        x2 = kfx[a2]
        P2 = kfP[a2]
        x2[1] = x2[1] + x2[2] * KDT + x2[3] * KDH
        x2[2] = x2[2] + x2[3] * KDT
        x2[3] = x2[3] * rho
        m11 = P2[1] + KDT * P2[2] + KDH * P2[3]
        m12 = P2[2] + KDT * P2[4] + KDH * P2[5]
        m13 = P2[3] + KDT * P2[5] + KDH * P2[6]
        m22 = P2[4] + KDT * P2[5]
        m23 = P2[5] + KDT * P2[6]
        m33 = P2[6]
        P2[1] = m11 + KDT * m12 + KDH * m13 + qq * KDH * KDH
        P2[2] = m12 + KDT * m13 + qq * KDH * KDT
        P2[3] = rho * m13 + qq * KDH
        P2[4] = m22 + KDT * m23 + qq * KDT * KDT
        P2[5] = rho * m23 + qq * KDT
        P2[6] = rho * rho * m33 + qq
    end
end

function kf_update(z1, z2, z3, r)
    kz = {z1, z2, z3}
    rr2 = r * r
    for a2 = 1, 3 do
        x2 = kfx[a2]
        P2 = kfP[a2]
        s2 = P2[1] + rr2
        k1 = P2[1] / s2
        k2 = P2[2] / s2
        k3 = P2[3] / s2
        inn = kz[a2] - x2[1]
        x2[1] = x2[1] + k1 * inn
        x2[2] = x2[2] + k2 * inn
        x2[3] = x2[3] + k3 * inn
        p11 = P2[1]
        p12 = P2[2]
        p13 = P2[3]
        P2[1] = p11 - k1 * p11
        P2[2] = p12 - k1 * p12
        P2[3] = p13 - k1 * p13
        P2[4] = P2[4] - k2 * p12
        P2[5] = P2[5] - k2 * p13
        P2[6] = P2[6] - k3 * p13
    end
end

function kf_clamp(vmax, amax)
    sv = m_sqrt(kfx[1][2] ^ 2 + kfx[2][2] ^ 2 + kfx[3][2] ^ 2)
    if sv > vmax then
        sc2 = vmax / sv
        kfx[1][2] = kfx[1][2] * sc2
        kfx[2][2] = kfx[2][2] * sc2
        kfx[3][2] = kfx[3][2] * sc2
    end
    sa = m_sqrt(kfx[1][3] ^ 2 + kfx[2][3] ^ 2 + kfx[3][3] ^ 2)
    if sa > amax then
        sc2 = amax / sa
        kfx[1][3] = kfx[1][3] * sc2
        kfx[2][3] = kfx[2][3] * sc2
        kfx[3][3] = kfx[3][3] * sc2
    end
end

-- Fuse the gated hits: score each hit by how many neighbours it has within
-- TRK_CLUSTER_M minus its distance from the estimate, then average the
-- winning cluster. Beats a plain centroid when some beams clip terrain.
function fuse_gated(gn, ex, ey, ez)
    if gn == 1 then return gpx[1], gpy[1], gpz[1], 1 end
    cl2 = TRK_CLUSTER_M * TRK_CLUSTER_M
    gsc2 = KF_GATE[trk_env] * KF_GATE[trk_env] + 1
    best_s = 1
    best_score = -1e18
    for s = 1, gn do
        cnt = 0
        for j = 1, gn do
            ddx = gpx[j] - gpx[s]; ddy = gpy[j] - gpy[s]; ddz = gpz[j] - gpz[s]
            if ddx * ddx + ddy * ddy + ddz * ddz <= cl2 then cnt = cnt + 1 end
        end
        sdx = gpx[s] - ex; sdy = gpy[s] - ey; sdz = gpz[s] - ez
        score = cnt - (sdx * sdx + sdy * sdy + sdz * sdz) / gsc2
        if score > best_score then best_score = score; best_s = s end
    end
    fx = 0; fy = 0; fz = 0; nf = 0
    for j = 1, gn do
        ddx = gpx[j] - gpx[best_s]; ddy = gpy[j] - gpy[best_s]; ddz = gpz[j] - gpz[best_s]
        if ddx * ddx + ddy * ddy + ddz * ddz <= cl2 then
            fx = fx + gpx[j]; fy = fy + gpy[j]; fz = fz + gpz[j]; nf = nf + 1
        end
    end
    return fx / nf, fy / nf, fz / nf, nf
end

bg = {}
for i = 1, 25 do bg[i] = 4000 end
acquired = false
acquire_prev = false
trk_env = 1
est = vec3(0, 0, 0)
est_vel = vec3(0, 0, 0)
est_miss = 0
cand = vec3(0, 0, 0)
cand_n = 0
cand_tick = -100000
sweep_az = 0

function start_track(p)
    acquired = true
    trk_env = mi_env
    kf_init(p)
    est = p
    est_vel = zeroVec
    est_miss = 0
    cand_n = 0

end

function drop_track()
    acquired = false
    est_vel = zeroVec
    cand_n = 0
end

function onTick()
    tick = tick + 1
    env = clamp(m_floor(input_number(32) + 0.5), 0, 3)
    mi_env = env + 1
    track_enabled = input_bool(3)
    auto_mode = input_bool(1)
    acquire_push = input_bool(2)

    grid_pos = vec3(input_number(26), input_number(28), input_number(27))
    axes_grid = axes_from_ypr(-input_number(31) * TAU, input_number(29) * TAU, input_number(30) * TAU)

    df = {}
    raw_valid_n = 0
    for i = 1, 25 do
        df[i] = input_number(i)
        if df[i] > DIST_VALID_MIN and df[i] < NO_HIT_MIN then raw_valid_n = raw_valid_n + 1 end
    end
    dist_hist[tick % HIST_N] = df
    -- pair this distance frame with the beam commands that produced it
    frame = dist_hist[(tick - POSE_SKEW) % HIST_N]
    sample_dir = dir_hist[(tick - POSE_SKEW - LOOP_TICKS) % HIST_N]

    -- reconstruct each beam's world hit point
    valid_n = 0
    sum = vec3(0, 0, 0)
    near_range = 0
    for i = 1, 25 do
        hits[i] = nil
        trk_gated[i] = false
        dist = frame and frame[i] or 0
        is_valid = dist > DIST_VALID_MIN and dist < NO_HIT_MIN
        if frame and sample_dir and is_valid then
            by, bp = commanded_beam(sample_dir.mode, sample_dir.cy, sample_dir.cp, sample_dir.sp,
                                    sample_dir.phase, sample_dir.step, i)
            dirw = vec_local_to_world(beam_dir_local(by + laser[i].bs_yaw, bp + laser[i].bs_pitch), axes_grid)
            orig = vec_add(grid_pos, vec_local_to_world(laser[i].off, axes_grid))
            hits[i] = vec_add(orig, vec_scale(dirw, dist))
            valid_n = valid_n + 1
            sum = vec_add(sum, hits[i])
            if near_range == 0 or dist < near_range then near_range = dist end
        end

    end
    meas = valid_n > 0 and vec_scale(sum, 1 / valid_n) or zeroVec

    dbg_spread = 0
    if valid_n > 0 then
        dbg_acc = 0
        for i = 1, 25 do
            if hits[i] then
                dvx = hits[i].x - meas.x
                dvy = hits[i].y - meas.y
                dvz = hits[i].z - meas.z
                dbg_acc = dbg_acc + dvx * dvx + dvy * dvy + dvz * dvz
            end
        end
        dbg_spread = m_sqrt(dbg_acc / valid_n)
    end
    dbg_bg_pass = 0
    dbg_gate_n = 0
    dbg_innov = 0

    if not track_enabled then
        drop_track()
    end

    if acquired then

        kf_predict(KF_Q[trk_env], KF_RHO[trk_env])
        est = vec3(kfx[1][1], kfx[2][1], kfx[3][1])

        -- gate hits against the prediction; background-map veto drops beams
        -- that are just seeing terrain at their usual range
        gn = 0
        for i = 1, 25 do
            if hits[i] and not (SURF_ZGATE and hits[i].z > KF_ZMAX[trk_env]) then

                glim = KF_GATE[trk_env]
                if hits[i].z < LOW_Z_ABS then glim = m_min(glim, KF_LOWGATE[trk_env]) end
                if vec_len(vec_sub(hits[i], est)) < glim then

                    if BG_VETO and frame[i] > bg[i] - BG_VETO_M then
                        dbg_bg_pass = dbg_bg_pass + 1
                    else
                        gn = gn + 1
                        gpx[gn] = hits[i].x
                        gpy[gn] = hits[i].y
                        gpz[gn] = hits[i].z
                        trk_gated[i] = true
                    end
                end
            end
        end
        if gn > 0 then

            if TRK_BLOB then
                zx, zy, zz, dbg_gate_n = fuse_gated(gn, est.x, est.y, est.z)
            else
                zx = 0; zy = 0; zz = 0
                for j = 1, gn do zx = zx + gpx[j]; zy = zy + gpy[j]; zz = zz + gpz[j] end
                zx = zx / gn; zy = zy / gn; zz = zz / gn
                dbg_gate_n = gn
            end

            trk_rng = vec_len(vec_sub(est, grid_pos))
            r_eff = m_max(KF_R[trk_env], trk_rng * KF_R_ANG)
            dbg_innov = m_sqrt((zx - est.x) ^ 2 + (zy - est.y) ^ 2 + (zz - est.z) ^ 2)
            kf_update(zx, zy, zz, r_eff)
            kf_clamp(KF_VMAX[trk_env], KF_AMAX[trk_env])
            est_miss = 0
        else
            dbg_gate_n = 0
            est_miss = est_miss + 1
            if est_miss > LOSS_TICKS then drop_track() end
        end
        est = vec3(kfx[1][1], kfx[2][1], kfx[3][1])
        est_vel = vec3(kfx[1][2], kfx[2][2], kfx[3][2])

        if acquired and vec_len(vec_sub(est, grid_pos)) < TRK_MIN_RANGE then drop_track() end
    elseif track_enabled and auto_mode then
        -- auto-acquisition: a hit well short of the background is a
        -- candidate; K_CONF hits near the same spot confirm it
        for i = 1, 25 do

            dist = frame and frame[i] or 0
            if hits[i] and dist < CAND_MAX_RANGE and dist < bg[i] - m_max(50, bg[i] * 0.08) then
                dbg_bg_pass = dbg_bg_pass + 1
                if cand_n > 0 and tick - cand_tick <= CAND_WINDOW
                        and vec_len(vec_sub(hits[i], cand)) < CAND_GATE_M then
                    cand = vec_add(cand, vec_scale(vec_sub(hits[i], cand), 0.4))
                    cand_n = cand_n + 1
                    cand_tick = tick
                elseif cand_n == 0 or tick - cand_tick > CAND_WINDOW then
                    cand = hits[i]
                    cand_n = 1
                    cand_tick = tick
                end
            end
        end
        if cand_n >= K_CONF[mi_env] then start_track(cand) end
    end

    -- manual acquire: nearest current hit; push again to drop
    if acquire_push and not acquire_prev and track_enabled then
        if acquired then
            drop_track()
        elseif not auto_mode then
            best_i = 0
            best_r = CAND_MAX_RANGE
            for i = 1, 25 do
                if hits[i] and frame[i] < best_r and frame[i] >= TRK_MIN_RANGE then
                    best_r = frame[i]
                    best_i = i
                end
            end
            if best_i > 0 then start_track(hits[best_i]) end
        end
    end
    acquire_prev = acquire_push

    -- background range map: rises fast, falls slowly, never learns from
    -- beams currently gated onto the target
    for i = 1, 25 do
        dist = frame and frame[i] or 0
        if dist > DIST_VALID_MIN and dist < NO_HIT_MIN then
            if dist >= bg[i] then
                bg[i] = bg[i] + (dist - bg[i]) * BG_ALPHA_UP
            elseif not trk_gated[i] then
                bg[i] = bg[i] + (dist - bg[i]) * BG_ALPHA_DN
            end
        elseif dist >= NO_HIT_MIN then
            bg[i] = bg[i] + (4000 - bg[i]) * BG_ALPHA_UP
        end
    end

    -- choose the beam pattern for this tick
    d = {mode = MODE_PARK, cy = 0, cp = 0, sp = 0, phase = 0, step = 0}
    want = zeroVec
    if track_enabled then
        if acquired then
            -- narrow the lattice onto the velocity-led estimate
            est_led = vec_add(est, vec_scale(est_vel, KF_CMDLEAD[trk_env] / TICKS_PER_SEC))
            rel = vec_sub(est_led, grid_pos)
            rng = m_max(vec_len(rel), 1)
            dl = vec_world_to_local(rel, axes_grid)
            d.mode = MODE_TRACK
            d.cy = m_atan(dl.x, dl.y) / TAU
            d.cp = m_atan(dl.z, m_max(m_sqrt(dl.x * dl.x + dl.y * dl.y), 1e-9)) / TAU
            d.sp = clamp(TRK_SPREAD_M / rng / TAU, 0.0006, 0.004)
            want = vec_scale(rel, 1 / rng)
        elseif auto_mode then
            d.mode = MODE_SWEEP_AIR + env
            sweep_az = sweep_az + SW_OMEGA[mi_env] / TICKS_PER_SEC
            if sweep_az >= 4096 then sweep_az = sweep_az - 4096 end
            d.step = m_floor(sweep_az) % #SW_SHIFT[mi_env]
            saz = (sweep_az % 1) * TAU
            sce = m_cos(SW_CENTRE[mi_env] * TAU)
            want = vec3(m_sin(saz) * sce, m_cos(saz) * sce, m_sin(SW_CENTRE[mi_env] * TAU))
        else

            d.mode = MODE_STAGGER
            d.sp = FAN_SPACING
            d.phase = m_floor(tick / STAGGER_DWELL) % 4
        end
    end
    if SCAN_MODE_OVERRIDE >= 0 then d.mode = m_floor(SCAN_MODE_OVERRIDE) end
    dir_hist[tick % HIST_N] = d

    output_number(1, remove_nan(want.x))
    output_number(2, remove_nan(want.y))
    output_number(3, remove_nan(want.z))
    output_number(4, d.mode)
    output_number(5, d.cy)
    output_number(6, d.cp)
    output_number(7, d.sp)
    output_number(8, d.phase)
    output_number(9, d.step)
    output_number(10, meas.x)
    output_number(11, meas.y)
    output_number(12, meas.z)
    output_number(13, valid_n)
    output_number(14, near_range)

    sol_live = acquired and est_miss <= EST_HOLD_TICKS
    est_out = sol_live and est or zeroVec
    output_number(15, est_out.x)
    output_number(16, est_out.y)
    output_number(17, est_out.z)
    output_number(18, sol_live and remove_nan(est_vel.x) or 0)
    output_number(19, sol_live and remove_nan(est_vel.y) or 0)
    output_number(20, sol_live and remove_nan(est_vel.z) or 0)
    output_number(21, acquired and clamp(1 - est_miss / LOSS_TICKS, 0, 1) or 0)

    output_number(23, track_enabled and (acquired and 3 or (auto_mode and 2 or 1)) or 0)
    output_number(24, raw_valid_n)
    output_number(25, remove_nan(dbg_spread))
    output_number(26, cand_n)
    output_number(27, dbg_bg_pass)
    output_number(28, dbg_gate_n)
    output_number(29, remove_nan(dbg_innov))
    output_number(30, acquired and remove_nan(m_sqrt((kfP[1][1] + kfP[2][1] + kfP[3][1]) / 3)) or 0)
    output_number(31, acquired and remove_nan(vec_len(vec_sub(est, grid_pos))) or 0)
    output_number(32, sample_dir and sample_dir.mode or -1)
    if CALIB_TAP then output_number(22, input_number(29)) end
    output_bool(1, valid_n > 0)
    output_bool(2, acquired)
    output_bool(3, track_enabled)
    output_bool(6, auto_mode)
    output_bool(7, acquire_push)
end
