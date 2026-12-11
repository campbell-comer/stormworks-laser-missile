-- guidance.lua -- laser-guided missile flight computer
--
-- One microcontroller. The onboard laser seeker (distance + gimbal bearing)
-- feeds a full 9-state extended Kalman filter over target position, velocity
-- and acceleration; the guidance law is tangential lead (proportional
-- navigation in direction form) flown through PID fin loops. A range fuse
-- detonates on approach.
--
-- The EKF measures in polar (range, azimuth, elevation) with the exact seeker
-- noise model: range error uniform at 2% of distance, bearing error uniform
-- at 0.002 turns, hence the /12 variances (width^2/12 for a uniform). An
-- adaptive process-noise controller servos the innovation magnitude toward
-- RESID_THR by sliding log10(phi), so the filter stiffens on clean track and
-- opens up when the residuals grow.
--
-- NUMBER INPUTS: 1 seeker distance, 2/3 seeker azimuth/elevation (turns),
-- 4/5 gimbal yaw/pitch (turns), 6/8/7 own position (x/z/y raw physics-sensor
-- order), 9-11 own pitch / roll / heading (turns).
-- BOOL INPUTS: 1 armed.
-- OUTPUTS: numbers 1/2 yaw/pitch fin, 3/4 seeker gimbal yaw/pitch commands;
-- bool 1 detonate.

IN  = input.getNumber
INB = input.getBool
ON  = output.setNumber
OB  = output.setBool

sin, cos, asin, atan, sqrt, abs, mn, mx, huge =
    math.sin, math.cos, math.asin, math.atan, math.sqrt, math.abs, math.min, math.max, math.huge
TAU = math.pi * 2

R_DIST_K   = 0.02         -- seeker noise widths: distance 2% of range,
R_ANG_K    = 0.002 * TAU  -- bearing 0.002 turns
RESID_THR  = 0.27         -- adaptive-Q target residual (normalised)
ALPHA_FADE = 1.01         -- covariance fading while tracking
GATE_LSIG  = 3.0          -- long-residual gate: sigma multiple + margin, capped
GATE_LMARG = 5.0
GATE_LCAP  = 80.0
GATE_SSIG  = 6.0          -- short-residual gate (a closer return may be the
GATE_SMARG = 5.0          -- true target occluding a background hit)
SUSPECT_H  = 30           -- ticks after a gate rejection during which the
AZ_INFLATE = 4.4          -- azimuth noise is inflated (gimbal may be slewing)
MAHA_GATE  = 6.0          -- Mahalanobis gate on the full 3D innovation
REINIT_N   = 45           -- consecutive rejections before re-initialising
VEL0_STD   = 1.0          -- initial state uncertainty (per tick units)
ACC0_STD   = 0.01
COAST_ADEC = 0.97         -- acceleration decay while coasting
COAST_VDEC = 1.0
MAXV       = 300 / 60     -- physical clamps on the state, per tick
MAXA       = 300 / 3600
INIT_WIN   = 40           -- samples buffered before initialisation; the track
                          -- starts on the median of the nearest cluster

PIV_SCALE  = 4            -- gimbal command gain
FOV_HALF   = 1 / 6

FIN_MAX    = 6.0
PID_P      = 2.0
PID_I      = 0.02
PID_D      = 1.2

FUSE_ARM   = 150          -- m: fuse logic active inside this range
FUSE_RAD   = 8            -- m: hard detonation radius

DROP_VCLAMP= 1.0          -- m/tick cap on target velocity used while coasting

SGN_AZ  = 1               -- mounting signs, the only place a sign lives
SGN_EL  = -1
SGN_GP  = 1
SGN_YAW = 1
SGN_PIT = 1

function vadd(a,b)   return {a[1]+b[1], a[2]+b[2], a[3]+b[3]} end
function vsub(a,b)   return {a[1]-b[1], a[2]-b[2], a[3]-b[3]} end
function vscale(a,s) return {a[1]*s, a[2]*s, a[3]*s} end
function vdot(a,b)   return a[1]*b[1] + a[2]*b[2] + a[3]*b[3] end
function vlen(a)     return sqrt(a[1]*a[1] + a[2]*a[2] + a[3]*a[3]) end
function vnorm(a)    return vscale(a, 1 / mx(vlen(a), 1e-9)) end
function clamp(x,lo,hi) return mx(lo, mn(hi, x)) end
function wrapPi(a)   return (a + math.pi) % TAU - math.pi end

-- small dense-matrix helpers (tables of rows)
function mmul(A, B, C, s)
    C = {}
    for i = 1, #A do C[i] = {}
        for j = 1, #B[1] do s = 0
            for k = 1, #A[1] do s = s + A[i][k] * B[k][j] end
            C[i][j] = s
        end
    end
    return C
end
function madd(A, B, C)
    C = {} for i = 1, #A do C[i] = {} for j = 1, #A[1] do C[i][j] = A[i][j] + B[i][j] end end return C
end
function mscale(A, x, C)
    C = {} for i = 1, #A do C[i] = {} for j = 1, #A[1] do C[i][j] = A[i][j] * x end end return C
end
function mT(A, C)
    C = {} for i = 1, #A[1] do C[i] = {} for j = 1, #A do C[i][j] = A[j][i] end end return C
end

function inv3(M, a, b, c, d, e, f, g, h, i, A, B, C, det)
    a, b, c, d, e, f, g, h, i = M[1][1],M[1][2],M[1][3],M[2][1],M[2][2],M[2][3],M[3][1],M[3][2],M[3][3]
    A, B, C = e*i - f*h, -(d*i - f*g), d*h - e*g
    det = a*A + b*B + c*C
    det = det ~= 0 and 1/det or 0
    return {
        {A*det, -(b*i - c*h)*det,  (b*f - c*e)*det},
        {B*det,  (a*i - c*g)*det, -(a*f - c*d)*det},
        {C*det, -(a*h - b*g)*det,  (a*e - b*d)*det}
    }
end

function buildAxes()
    yaw   = -IN(11) * TAU
    pitch =  IN(9)  * TAU
    roll  =  IN(10) * TAU
    cy, sy = cos(yaw),   sin(yaw)
    cp, sp = cos(pitch), sin(pitch)
    cr, sr = cos(roll),  sin(roll)
    RIGHT   = {cy*cr + sy*sp*sr, -sy*cr + cy*sp*sr, -cp*sr}
    FORWARD = {sy*cp,             cy*cp,             sp}
    UP      = {cy*sr - sy*cr*sp, -sy*sr - cy*cr*sp,  cr*cp}
end

function readSelf() return {IN(6), IN(8), IN(7)} end

function relToLocal(v) return {vdot(v, RIGHT), vdot(v, FORWARD), vdot(v, UP)} end

-- seeker bearing = laser bearing + gimbal angle, rotated to world
function seekerToWorld(dist, baz, bel, lb)
    baz = (IN(2) * SGN_AZ + IN(4)) * TAU
    bel = (IN(3) * SGN_EL + IN(5) * SGN_GP) * TAU
    lb  = {sin(baz)*cos(bel), cos(baz)*cos(bel), sin(bel)}
    LOSW = vadd(vadd(vscale(RIGHT, lb[1]), vscale(FORWARD, lb[2])), vscale(UP, lb[3]))
    return vadd(SELF, vscale(LOSW, dist))
end

function toPolar(L) return {vlen(L), atan(L[1], L[2]), asin(clamp(L[3] / vlen(L), -1, 1))} end

-- constant transition matrix: [1 1 .5; 0 1 1; 0 0 1] per axis
FMAT = {}
for i = 1, 9 do FMAT[i] = {} for j = 1, 9 do FMAT[i][j] = (i == j) and 1 or 0 end end
for k = 0, 2 do FMAT[3*k+1][3*k+2] = 1; FMAT[3*k+1][3*k+3] = 0.5; FMAT[3*k+2][3*k+3] = 1 end
QBLK = {{1/20, 1/8, 1/6}, {1/8, 1/3, 1/2}, {1/6, 1/2, 1}}

ekfOK   = false
initBuf = {}
coasting = 0
rejected = 0
suspect  = huge
lastYd, lastYy, lastYp, lastZd = 0, 0, 0, 0
haveLastY = false
errSum   = 0

function ekfBuildQ(phi, Q)
    Q = {}
    for i = 1, 9 do Q[i] = {} for j = 1, 9 do Q[i][j] = 0 end end
    for k = 0, 2 do for i = 1, 3 do for j = 1, 3 do Q[3*k+i][3*k+j] = QBLK[i][j] * phi end end end
    return Q
end

function ekfInit(worldPt, dist, posv)
    X = {} for i = 1, 9 do X[i] = {0} end
    X[1][1], X[4][1], X[7][1] = worldPt[1], worldPt[2], worldPt[3]
    posv = (dist * 0.02)^2 / 60
    P = {} for i = 1, 9 do P[i] = {} for j = 1, 9 do P[i][j] = 0 end end
    for k = 0, 2 do
        P[3*k+1][3*k+1] = posv
        P[3*k+2][3*k+2] = VEL0_STD^2
        P[3*k+3][3*k+3] = ACC0_STD^2
    end
    coasting, rejected, suspect, haveLastY, errSum = 0, 0, huge, false, 0
    ekfOK = true
end

function ekfPos() return {X[1][1], X[4][1], X[7][1]} end
function ekfVel() return {X[2][1], X[5][1], X[8][1]} end

function clampState(v, a, nv, na)
    v, a = ekfVel(), {X[3][1], X[6][1], X[9][1]}
    nv, na = vlen(v), vlen(a)
    if nv > MAXV then X[2][1],X[5][1],X[8][1] = v[1]*MAXV/nv, v[2]*MAXV/nv, v[3]*MAXV/nv end
    if na > MAXA then X[3][1],X[6][1],X[9][1] = a[1]*MAXA/na, a[2]*MAXA/na, a[3]*MAXA/na end
end

-- Adaptive process noise: integrate (RESID_THR - residual) and use it as an
-- exponent, phi = 10^-(10 + ctrl), with anti-windup on the integrator.
function adaptivePhi(resid, err, newSum, ctrl)
    if not haveLastY or coasting ~= 0 then return 1e-9 end
    resid = 100 * sqrt((TAU*lastYd/mx(lastZd,1)/10)^2 + lastYy^2 + lastYp^2)
    err = RESID_THR - resid
    newSum = errSum + err
    ctrl = 0.5 * newSum
    if ctrl > 3 or ctrl < -2.5 then newSum = errSum; ctrl = clamp(0.5*newSum, -2.5, 3) end
    errSum = newSum
    return 10 ^ -(10 + ctrl)
end

function ekfPredict(phi, fade)
    fade = coasting == 0 and ALPHA_FADE or 1
    X = mmul(FMAT, X)
    P = madd(mscale(mmul(mmul(FMAT, P), mT(FMAT)), fade), ekfBuildQ(phi))
    if coasting > 0 then
        X[3][1],X[6][1],X[9][1] = X[3][1]*COAST_ADEC, X[6][1]*COAST_ADEC, X[9][1]*COAST_ADEC
        X[2][1],X[5][1],X[8][1] = X[2][1]*COAST_VDEC, X[5][1]*COAST_VDEC, X[8][1]*COAST_VDEC
    end
    clampState()
end

-- polar measurement Jacobian at the predicted relative position
function measJac(L, x, y, z, r, rxy, Hl, H)
    x, y, z = L[1], L[2], L[3]
    r = vlen(L)
    rxy = sqrt(x*x + y*y) + 1e-9
    Hl = {
        {x/r, y/r, z/r},
        {y/(rxy*rxy), -x/(rxy*rxy), 0},
        {-x*z/(r*r*rxy), -y*z/(r*r*rxy), rxy/(r*r)}
    }
    H = {}
    for i = 1, 3 do H[i] = {Hl[i][1],0,0, Hl[i][2],0,0, Hl[i][3],0,0} end
    return H
end

function measR(dist, rd, ra, azr)
    rd = mx((dist*R_DIST_K)^2 / 12, 0.02)
    ra = (R_ANG_K)^2 / 12
    azr = suspect < SUSPECT_H and ra*AZ_INFLATE*AZ_INFLATE or ra
    return {{rd,0,0},{0,azr,0},{0,0,ra}}
end

function ekfUpdate(z, L, hx, y, H, R, S, sigd, Si, ycol, maha, K, KH, IKH)
    L  = vsub(ekfPos(), SELF)
    hx = toPolar(L)
    y  = {z[1]-hx[1], wrapPi(z[2]-hx[2]), wrapPi(z[3]-hx[3])}
    H  = measJac(L)
    R  = measR(z[1])
    S  = madd(mmul(mmul(H, P), mT(H)), R)
    sigd = sqrt(S[1][1]) + 1.2
    -- asymmetric range gates: a long return is likelier to be background
    if y[1] > mn(GATE_LSIG*sigd + GATE_LMARG, GATE_LCAP) then suspect = 0; return false end
    if y[1] < -(GATE_SSIG*sigd + GATE_SMARG) then suspect = 0; return false end
    Si = inv3(S)
    ycol = {{y[1]},{y[2]},{y[3]}}
    maha = mmul(mmul(mT(ycol), Si), ycol)[1][1]
    if maha > MAHA_GATE*MAHA_GATE*3 then return false end
    K  = mmul(mmul(P, mT(H)), Si)
    X  = madd(X, mmul(K, ycol))
    KH = mmul(K, H)
    IKH = {} for i = 1, 9 do IKH[i] = {} for j = 1, 9 do IKH[i][j] = (i==j and 1 or 0) - KH[i][j] end end
    P  = mmul(IKH, P)
    lastYd, lastYy, lastYp, lastZd, haveLastY = y[1], y[2], y[3], z[1], true
    return true
end

function ekfTick(dist, worldPt, dmin, cluster, pick, z)
    suspect = suspect + 1
    worldPt = (dist > 0.5 and dist < 3999) and seekerToWorld(dist) or nil

    -- initialisation: buffer INIT_WIN valid returns, cluster them by range
    -- near the minimum, start on the cluster median
    if not ekfOK then
        if worldPt then initBuf[#initBuf+1] = {dist, worldPt} end
        if #initBuf >= INIT_WIN then
            dmin = huge
            for i = 1, #initBuf do dmin = mn(dmin, initBuf[i][1]) end
            cluster = {}
            for i = 1, #initBuf do if initBuf[i][1] <= dmin*1.03 + 5 then cluster[#cluster+1] = initBuf[i] end end
            table.sort(cluster, function(a,b) return a[1] < b[1] end)
            pick = cluster[math.floor(#cluster/2) + 1]
            ekfInit(pick[2], pick[1])
            initBuf = {}
        end
        return
    end

    ekfPredict(adaptivePhi())
    if not worldPt then coasting = coasting + 1; return end

    z = toPolar(vsub(worldPt, SELF)); z[1] = dist
    if ekfUpdate(z) then
        coasting, rejected = 0, 0
    else
        coasting, rejected = coasting + 1, rejected + 1
        -- persistent rejection of CLOSER returns means the track wandered
        -- onto background; restart on the measurement
        if rejected > REINIT_N and dist <= vlen(vsub(ekfPos(), SELF)) + GATE_LMARG then
            ekfInit(worldPt, dist)
        end
    end
    clampState()
end

function projPlane(v, n) return vsub(v, vscale(n, vdot(v, n))) end

-- tangential lead: command the target's cross-LOS velocity, fill the rest of
-- the speed budget along the line of sight
function calcTang(rel, tvel, mvel, los, tTang, ort)
    los = vnorm(rel)
    if coasting > 0 and vlen(tvel) > DROP_VCLAMP then
        tvel = vscale(tvel, DROP_VCLAMP / vlen(tvel))
    end
    tTang = projPlane(tvel, los)
    ort   = sqrt(abs(mx(vlen(mvel), 0.5)^2 - vdot(tTang, tTang)))
    return vadd(tTang, vscale(los, ort))
end

pidE, pidI = {}, {}
function PID(setp, proc, kp, ki, kd, id, on, err, der, isum, out)
    pidE[id] = pidE[id] or 0
    pidI[id] = pidI[id] or 0
    err  = setp - proc
    der  = err - pidE[id]
    isum = clamp(pidI[id] + err, -1/mx(ki,1e-9), 1/mx(ki,1e-9))
    out  = kp*err + ki*isum + kd*der
    if not on then err, isum, out = 0, 0, 0 end
    pidE[id], pidI[id] = err, isum
    return clamp(out, -FIN_MAX, FIN_MAX)
end

misPrev, detonated = nil, false

function onTick()
    armed = INB(1)
    buildAxes()
    SELF = readSelf()
    misVel = misPrev and vsub(SELF, misPrev) or {0,0,0}
    misPrev = SELF

    ekfTick(IN(1), IN(2), IN(3))
    valid = ekfOK and coasting < REINIT_N

    yawFin, pitFin, gimY, gimP = 0, 0, 0, 0

    if valid then
        tgt  = ekfPos()
        tvel = ekfVel()
        rel  = vsub(tgt, SELF)
        rng  = vlen(rel)

        -- gimbal chases the filtered target, not the raw return
        loc  = relToLocal(rel)
        gimY = clamp(atan(loc[1], loc[2]) / TAU * PIV_SCALE, -1, 1)
        gimP = clamp(asin(clamp(loc[3]/vlen(loc), -1, 1)) / TAU * SGN_GP * PIV_SCALE, -1, 1)

        if armed then
            lead = calcTang(rel, tvel, misVel)
            leadL = relToLocal(lead)
            velL  = relToLocal(misVel)

            -- steer the VELOCITY vector onto the lead direction (not the nose)
            errYaw = atan(leadL[1], leadL[2]) - atan(velL[1], velL[2])
            errPit = asin(clamp(leadL[3]/vlen(leadL), -1, 1))
                   - asin(clamp(velL[3]/mx(vlen(velL),1e-6), -1, 1))
            yawFin = SGN_YAW * PID(0, -wrapPi(errYaw), PID_P, PID_I, PID_D, 1, true)
            pitFin = SGN_PIT * PID(0, -errPit,         PID_P, PID_I, PID_D, 2, true)
        end

        -- fuse: inside the hard radius, or opening while already close
        if rng < FUSE_ARM then
            if rng < FUSE_RAD or (vdot(vnorm(rel), vsub(tvel, misVel)) > 0 and rng < FUSE_ARM * 0.4) then
                detonated = true
            end
        end
    end

    ON(1, yawFin)
    ON(2, pitFin)
    ON(3, gimY)
    ON(4, gimP)
    OB(1, detonated)
end
