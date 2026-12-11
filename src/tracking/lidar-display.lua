-- lidar-display.lua -- tracker HUD and camera overlay
--
-- Touchscreen UI over the gimbal camera: projects the raw measurement and the
-- filtered track into the camera view, drives the camera pivot to follow the
-- track, and exposes the tracker's mode controls. The lock marker gains a
-- highlight ring when the designator confirms its laser is on the target.
--
-- NUMBER INPUTS: 1/3/2 camera position (raw physics-sensor order), 4-6 camera
-- pitch / roll / heading, 7-9 touch x / y / press, 10-12 raw measurement
-- centroid, 13 valid beam count, 15-20 filtered target position and velocity.
-- BOOL INPUTS: 1 env mode step button, 3/4 zoom out/in, 5 designator lock.
-- OUTPUTS: numbers 1/2 camera pivot commands, 3 zoom, 4 env mode; bools
-- 1 track enable, 2 auto mode, 3 manual mode, 4 acquire held.

INN = input.getNumber
INB = input.getBool
OUN = output.setNumber
OUB = output.setBool
pi2 = math.pi * 2

CAM_OFF_X = 0
CAM_OFF_Y = 0.75
CAM_OFF_Z = 0.25
EXTRAP_TICKS = 3          -- extra velocity lead on the drawn marker

ZOOM_RATE = 1.05
ZOOM_DEFAULT = 1
ZOOM_MIN = 0.29
ZOOM_MAX = 28
REF_HALF = math.pi / 180 * 35
PIV_MAX = 0.125
AIM_X = -1
AIM_Y = 1
LOCK_POS_ALPHA = 0.25     -- marker smoothing; the lead below compensates the
LOCK_VEL_ALPHA = 0.10     -- lag this filter introduces
LOCK_RESET_M = 30
LOCK_SCREEN_Y_DEADBAND = 1

MODE_NAMES = {"AIR", "SEA", "LAND", "STATIC"}
MODE_R = {80, 60, 220, 170}
MODE_G = {170, 170, 160, 170}
MODE_B = {255, 255, 60, 170}

UI_BG_R, UI_BG_G, UI_BG_B = 10, 12, 15
UI_FILL_R, UI_FILL_G, UI_FILL_B = 20, 25, 31
UI_DIM_R, UI_DIM_G, UI_DIM_B = 80, 92, 104
UI_TXT_R, UI_TXT_G, UI_TXT_B = 190, 202, 214
UI_ACC_R, UI_ACC_G, UI_ACC_B = 62, 205, 255
UI_GRN_R, UI_GRN_G, UI_GRN_B = 40, 220, 90
UI_RED_R, UI_RED_G, UI_RED_B = 235, 70, 50
UI_AMB_R, UI_AMB_G, UI_AMB_B = 255, 180, 40

function vec(x, y, z) return {x = x, y = y, z = z} end
function dot(a, b) return a.x * b.x + a.y * b.y + a.z * b.z end
function clamp(x, lo, hi) return x < lo and lo or (x > hi and hi or x) end
function isTouching(px, py, rx, ry, rw, rh) return px > rx and py > ry and px < rx + rw and py < ry + rh end

function toGlobal(v, ax)
    return vec(
        ax.right.x * v.x + ax.forward.x * v.y + ax.up.x * v.z,
        ax.right.y * v.x + ax.forward.y * v.y + ax.up.y * v.z,
        ax.right.z * v.x + ax.forward.z * v.y + ax.up.z * v.z
    )
end

-- rotate the camera axes by the pivot commanded this tick, so the projection
-- matches what the camera shows
function pivotAxes(ax, yawT, pitchT)
    cy, sy = math.cos(yawT * pi2), math.sin(yawT * pi2)
    cp, sp = math.cos(pitchT * pi2), math.sin(pitchT * pi2)
    f1 = vec(ax.forward.x * cy + ax.right.x * sy, ax.forward.y * cy + ax.right.y * sy, ax.forward.z * cy + ax.right.z * sy)
    r1 = vec(-ax.forward.x * sy + ax.right.x * cy, -ax.forward.y * sy + ax.right.y * cy, -ax.forward.z * sy + ax.right.z * cy)
    f2 = vec(f1.x * cp + ax.up.x * sp, f1.y * cp + ax.up.y * sp, f1.z * cp + ax.up.z * sp)
    u2 = vec(-f1.x * sp + ax.up.x * cp, -f1.y * sp + ax.up.y * cp, -f1.z * sp + ax.up.z * cp)
    return {forward = f2, right = r1, up = u2}
end

function axesFromYPR(yaw, pitch, roll)
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    return {
        forward = vec(sy * cp, cy * cp, sp),
        right   = vec(cy * cr + sy * sp * sr, -sy * cr + cy * sp * sr, -cp * sr),
        up      = vec(cy * sr - sy * cr * sp, -sy * sr - cy * cr * sp, cr * cp)
    }
end

function d2s(x)
    if x >= 10 then return string.format("%.0f", math.floor(x + 0.5)) end
    return string.format("%.1f", math.floor(x * 10 + 0.5) / 10)
end

trckOn = false
autoOn = false
acqHeld = false
estValid = false
wasPress = false
zoomX = ZOOM_DEFAULT
fovRad = REF_HALF
envMode = 0
modePushPrev = false
lockFilt = nil
lockSpeedF = 0
lockScreenX, lockScreenY = nil, nil
animT = 0

w, h = 160, 96
function startRect() return (w - 46) / 2, h - 34, 46, 14 end
function autoRect() return 3, h - 13, 32, 10 end
function acqRect() return (w - 32) / 2, h - 13, 32, 10 end
function stopRect() return w - 35, h - 13, 32, 10 end

function onTick()
    animT = animT + 1
    desigLock = INB(5)

    touchX = INN(7)
    touchY = INN(8)
    press = INN(9) >= 0.5
    tap = press and not wasPress
    wasPress = press

    if tap then
        if trckOn then
            ax, ay, aw2, ah2 = autoRect()
            sx2, sy2, sw2, sh2 = stopRect()
            if isTouching(touchX, touchY, ax, ay, aw2, ah2) then autoOn = not autoOn end
            if isTouching(touchX, touchY, sx2, sy2, sw2, sh2) then trckOn = false end
        else
            bx, by, bw2, bh2 = startRect()
            if isTouching(touchX, touchY, bx, by, bw2, bh2) then trckOn = true end
        end
    end

    qx, qy, qw2, qh2 = acqRect()
    acqHeld = trckOn and press and isTouching(touchX, touchY, qx, qy, qw2, qh2)

    modePush = INB(1)
    if modePush and not modePushPrev then envMode = (envMode + 1) % 4 end
    modePushPrev = modePush

    if INB(4) then zoomX = math.min(zoomX * ZOOM_RATE, ZOOM_MAX)
    elseif INB(3) then zoomX = math.max(zoomX / ZOOM_RATE, ZOOM_MIN) end
    zin = math.max(0, math.min(1, 1 - 2 * math.atan(math.tan(REF_HALF) / zoomX) * 180 / math.pi / (127 - 1.43)))
    fovRad = ((1 - zin) * 2.1893 + 0.025) / 2

    camPos = vec(INN(1), INN(3), INN(2))
    camAxes = axesFromYPR(-INN(6) * pi2, INN(4) * pi2, INN(5) * pi2)
    camWorldOff = toGlobal(vec(CAM_OFF_X, CAM_OFF_Y, CAM_OFF_Z), camAxes)
    camPos = vec(camPos.x + camWorldOff.x, camPos.y + camWorldOff.y, camPos.z + camWorldOff.z)

    est = vec(INN(15), INN(16), INN(17))
    estValid = trckOn and not (est.x == 0 and est.y == 0 and est.z == 0)
    estVel = vec(INN(18) / 60, INN(19) / 60, INN(20) / 60)
    meas = vec(INN(10), INN(11), INN(12))
    measValid = trckOn and INN(13) > 0 and not (meas.x == 0 and meas.y == 0 and meas.z == 0)

    -- smooth the drawn marker; jump-reset when the track moves discontinuously
    if estValid then
        if lockFilt == nil then
            lockFilt = est
            lockScreenX, lockScreenY = nil, nil
        else
            dx, dy, dz = est.x - lockFilt.x, est.y - lockFilt.y, est.z - lockFilt.z
            if dx * dx + dy * dy + dz * dz > LOCK_RESET_M * LOCK_RESET_M then
                lockFilt = est
                lockScreenX, lockScreenY = nil, nil
            else
                lockFilt = vec(lockFilt.x + LOCK_POS_ALPHA * dx, lockFilt.y + LOCK_POS_ALPHA * dy, lockFilt.z + LOCK_POS_ALPHA * dz)
            end
        end
        lockSpeedF = lockSpeedF + LOCK_VEL_ALPHA * ((estVel.x ^ 2 + estVel.y ^ 2 + estVel.z ^ 2) ^ .5 * 60 - lockSpeedF)
    else
        lockFilt = nil
        lockScreenX, lockScreenY = nil, nil
        lockSpeedF = 0
    end

    -- lead the marker to cancel the smoothing lag plus a few ticks
    boxPt = nil
    if lockFilt then
        lead = (1 - LOCK_POS_ALPHA) / LOCK_POS_ALPHA + EXTRAP_TICKS
        boxPt = vec(lockFilt.x + estVel.x * lead, lockFilt.y + estVel.y * lead, lockFilt.z + estVel.z * lead)
    end

    pvx, pvy = 0, 0
    if trckOn and boxPt then
        aimDir = vec(boxPt.x - camPos.x, boxPt.y - camPos.y, boxPt.z - camPos.z)
        af = dot(aimDir, camAxes.forward)
        ar = dot(aimDir, camAxes.right)
        au = dot(aimDir, camAxes.up)
        if af > 0 then
            pvx = clamp(math.atan(ar, af) / pi2, -PIV_MAX, PIV_MAX)
            pvy = clamp(math.atan(au, (af * af + ar * ar) ^ .5) / pi2, -PIV_MAX, PIV_MAX)
        end
    end
    camAxes = pivotAxes(camAxes, pvx, pvy)
    OUN(1, AIM_X * pvx / PIV_MAX)
    OUN(2, AIM_Y * pvy / PIV_MAX)
    OUN(3, zin)
    OUN(4, envMode)
    OUB(1, trckOn)
    OUB(2, autoOn)
    OUB(3, not autoOn)
    OUB(4, acqHeld)
end

function project(p)
    rel = vec(p.x - camPos.x, p.y - camPos.y, p.z - camPos.z)
    lx, ly, lz = dot(rel, camAxes.right), dot(rel, camAxes.forward), dot(rel, camAxes.up)
    if ly <= 0 then return 0, 0, false end
    return math.floor(w / 2 + (lx / ly) * (h / 2) / t + 0.5), math.floor(h / 2 - (lz / ly) * (h / 2) / t + 0.5),
        true, (lx * lx + ly * ly + lz * lz) ^ .5
end

function rotSquare(x, y, r, ang)
    px, py = x + r * math.cos(ang), y + r * math.sin(ang)
    for i = 1, 4 do
        a = ang + i * (math.pi / 2)
        nx, ny = x + r * math.cos(a), y + r * math.sin(a)
        screen.drawLine(px, py, nx, ny)
        px, py = nx, ny
    end
end

function drawMeasurementMarker(x, y)
    rotSquare(x, y, 4, 0.7854)
    screen.drawRectF(x, y, 1, 1)
end

-- hold the marker's screen y inside a deadband so the label does not shimmer
function stableLockScreen(x, y)
    if lockScreenX == nil or lockScreenY == nil then
        lockScreenX, lockScreenY = x, y
    else
        lockScreenX = x
        if math.abs(y - lockScreenY) > LOCK_SCREEN_Y_DEADBAND then lockScreenY = y end
    end
    return lockScreenX, lockScreenY
end

function drawButton(x, y, bw, bh, label, lit, r, g, b)
    hot = press and isTouching(touchX, touchY, x, y, bw, bh)
    if lit then screen.setColor(r * 0.16, g * 0.16, b * 0.16)
    else screen.setColor(UI_FILL_R, UI_FILL_G, UI_FILL_B) end
    if hot then screen.setColor(r * 0.3, g * 0.3, b * 0.3) end
    screen.drawRectF(x, y, bw, bh)
    if lit then screen.setColor(r, g, b) else screen.setColor(UI_DIM_R, UI_DIM_G, UI_DIM_B) end
    screen.drawRect(x, y, bw - 1, bh - 1)
    if lit then screen.setColor(r, g, b) else screen.setColor(UI_TXT_R, UI_TXT_G, UI_TXT_B) end
    screen.drawText(x + (bw - (#label * 5 - 1)) / 2, y + (bh - 4) / 2, label)
end

function cornerBrackets(m, len)
    screen.drawLine(m, m, m + len, m);             screen.drawLine(m, m, m, m + len)
    screen.drawLine(w - m - 1, m, w - m - 1 - len, m); screen.drawLine(w - m - 1, m, w - m - 1, m + len)
    screen.drawLine(m, h - m - 1, m + len, h - m - 1); screen.drawLine(m, h - m - 1, m, h - m - 1 - len)
    screen.drawLine(w - m - 1, h - m - 1, w - m - 1 - len, h - m - 1); screen.drawLine(w - m - 1, h - m - 1, w - m - 1, h - m - 1 - len)
end

function onDraw()
    w, h = screen.getWidth(), screen.getHeight()
    t = math.tan(fovRad)

    if not trckOn then

        screen.setColor(UI_BG_R, UI_BG_G, UI_BG_B)
        screen.drawRectF(0, 0, w, h)
        screen.setColor(UI_DIM_R * 0.6, UI_DIM_G * 0.6, UI_DIM_B * 0.6)
        cornerBrackets(3, 8)

        title = "LIDAR TRACKING V1"
        screen.setColor(UI_TXT_R, UI_TXT_G, UI_TXT_B)
        screen.drawText((w - (#title * 5 - 1)) / 2, 22, title)
        screen.setColor(UI_ACC_R, UI_ACC_G, UI_ACC_B)
        screen.drawLine(w / 2 - 44, 30, w / 2 + 44, 30)

        blink = 0.55 + 0.45 * math.sin(animT * 0.06)
        screen.setColor(UI_DIM_R * blink, UI_DIM_G * blink, UI_DIM_B * blink)
        sub = "STANDBY"
        screen.drawText((w - (#sub * 5 - 1)) / 2, 36, sub)

        bx, by, bw2, bh2 = startRect()
        drawButton(bx, by, bw2, bh2, "START", true, UI_GRN_R, UI_GRN_G, UI_GRN_B)
        return
    end

    barY = h - 16

    outOfView = false
    if boxPt then
        fsx, fsy, fon = project(boxPt)
        outOfView = not (fon and fsx >= 0 and fsx <= w and fsy >= 0 and fsy <= h)
    end

    if measValid then
        msx, msy, mon = project(meas)
        if mon then
            screen.setColor(UI_GRN_R, UI_GRN_G, UI_GRN_B)
            drawMeasurementMarker(msx, msy)
        end
    end

    if boxPt then
        sx, sy, on, rng = project(boxPt)
        if on then
            sx, sy = stableLockScreen(sx, sy)
            R = 7
            ang = animT * 0.05
            if desigLock then screen.setColor(255, 80, 30) else screen.setColor(215, 80, 60) end
            screen.drawCircle(sx, sy, R)
            rotSquare(sx, sy, R - 1, ang)
            screen.drawRectF(sx, sy, 1, 1)
            if desigLock then
                -- designator confirmed on target: highlight ring
                screen.setColor(UI_AMB_R, 175, 45)
                rotSquare(sx, sy, R - 1, -ang + 0.7854)
                screen.drawCircle(sx, sy, R + 2 + math.sin(animT * 0.16) * 0.8)
                for s = 0, 3 do
                    la = ang + s * (math.pi / 2)
                    ca, sa = math.cos(la), math.sin(la)
                    screen.drawLine(sx + ca * (R + 2), sy + sa * (R + 2), sx + ca * (R + 4), sy + sa * (R + 4))
                end
            end
            dist = d2s(rng) .. "m"
            spd = d2s(lockSpeedF) .. "m/s"
            screen.drawText(sx + 1 - 2.5 * #dist, sy + R + 2, dist)
            screen.drawText(sx + 1 - 2.5 * #spd, sy + R + 8, spd)
        else
            lockScreenX, lockScreenY = nil, nil
        end
    end

    mi = envMode + 1
    screen.setColor(MODE_R[mi], MODE_G[mi], MODE_B[mi])
    screen.drawText(2, 2, MODE_NAMES[mi])
    if autoOn then screen.setColor(UI_GRN_R, UI_GRN_G, UI_GRN_B); sm = "AUTO"
    else screen.setColor(UI_AMB_R, UI_AMB_G, UI_AMB_B); sm = "PNT" end
    screen.drawText(w - (#sm * 5 - 1) - 2, 2, sm)

    if not boxPt then
        blink = 0.55 + 0.45 * math.sin(animT * 0.1)
        screen.setColor(UI_AMB_R * blink, UI_AMB_G * blink, UI_AMB_B * 0.25 * blink)
        msg = autoOn and "SWEEPING" or "NO TRACK"
        screen.drawText((w - (#msg * 5 - 1)) / 2, h / 2 - 3, msg)
    end
    if outOfView then
        screen.setColor(255, 150, 0)
        screen.drawText((w - (11 * 5 - 1)) / 2, barY - 8, "OUT OF VIEW")
    end

    screen.setColor(UI_DIM_R * 0.5, UI_DIM_G * 0.5, UI_DIM_B * 0.5)
    screen.drawLine(0, barY, w, barY)
    ax, ay, aw2, ah2 = autoRect()
    drawButton(ax, ay, aw2, ah2, "AUTO", autoOn, UI_GRN_R, UI_GRN_G, UI_GRN_B)
    qx, qy, qw2, qh2 = acqRect()
    drawButton(qx, qy, qw2, qh2, "ACQ", estValid, UI_AMB_R, UI_AMB_G, UI_AMB_B)
    sx2, sy2, sw2, sh2 = stopRect()
    drawButton(sx2, sy2, sw2, sh2, "STOP", true, UI_RED_R, UI_RED_G, UI_RED_B)
end
