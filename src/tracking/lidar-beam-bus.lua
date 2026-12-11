-- lidar-beam-bus.lua -- per-laser pivot commands from the pattern bus
--
-- The tracker broadcasts its beam pattern as 6 numbers (mode, centre yaw and
-- pitch, spread, phase, step) instead of 50 per-laser commands, which would
-- not fit a composite bus. This MC regenerates the identical per-laser
-- commands locally: commanded_beam and the sweep tables are copied verbatim
-- from lidar-tracker.lua and must stay in sync with it.
--
-- Two instances cover the lattice (BANK 1 = lasers 1-16, BANK 2 = 17-25).
-- NUMBER INPUTS: 4-9 pattern bus from the tracker.
-- NUMBER OUTPUTS: yaw/pitch pairs per laser, normalised to the pivot range.

input_number  = input.getNumber
output_number = output.setNumber

m_floor = math.floor
m_min = math.min
m_max = math.max

MODE_PARK = 0
MODE_FAN = 1
MODE_STAGGER = 2
MODE_TRACK = 3
MODE_SWEEP_AIR = 4
STAGGER_X = {0, 0.5, 0.5, 0}
STAGGER_Y = {0, 0.5, 0, 0.5}

BANK = 1
LASER_CMD_TURNS = 0.125

LATTICE_X_SIGN = -1

LASER_YAW_SIGN = -1
LASER_PITCH_SIGN = 1

-- sweep tables, identical to lidar-tracker.lua
SW_ROWS   = {5, 5, 25, 25}
SW_COLS   = {5, 5, 1, 1}
SW_DR     = {0.0015, 0.0003, 0.0004, 0.0005}
SW_GROWTH = {0.3, 0, 0, 0}
SW_SUB    = {2, 1, 2, 1}
SW_BANDS  = {1, 1, 1, 4}
SW_BSPAN  = {0, 0, 0, 0.011}
SW_OMEGA  = {0.30, 0.45, 0.20, 0.12}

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

first_laser = BANK == 2 and 17 or 1
last_laser = BANK == 2 and 25 or 16

function clamp(x, a, b) return m_min(m_max(x, a), b) end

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

function onTick()
    dmode = input_number(4)
    dcy = input_number(5)
    dcp = input_number(6)
    dsp = input_number(7)
    dphase = input_number(8)
    dstep = input_number(9)

    ch = 1
    for i = first_laser, last_laser do
        by, bp = commanded_beam(dmode, dcy, dcp, dsp, dphase, dstep, i)

        cmd_scale = LASER_CMD_TURNS > 0 and 1 / LASER_CMD_TURNS or 0
        output_number(ch, clamp(LASER_YAW_SIGN * by * cmd_scale, -1, 1))
        output_number(ch + 1, clamp(LASER_PITCH_SIGN * bp * cmd_scale, -1, 1))
        ch = ch + 2
    end
end
