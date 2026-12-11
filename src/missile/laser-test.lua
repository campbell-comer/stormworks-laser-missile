-- laser-test.lua -- seeker bench-test microcontroller
--
-- Ground-truth rig for calibrating the seeker: given the seeker's raw
-- readings, the body pose, and the true target position, it computes the
-- exact distance / azimuth / elevation the seeker SHOULD read, so recorded
-- runs directly expose the seeker's noise law and any mounting-sign error.
--
-- INPUTS: 1-3 seeker distance / azimuth / elevation (passed through),
-- 4/6/5 body position (raw physics-sensor order), 10-12 body pitch / roll /
-- heading, 13/15/14 true target position, 16/17 extra pass-throughs.
-- OUTPUTS: 1-3 the raw seeker readings, 4-6 true distance / azimuth /
-- elevation, 7/8 pass-throughs.

IN = input.getNumber
OUT = output.setNumber

sin = math.sin
cos = math.cos
sqrt = math.sqrt
atan = math.atan

TAU = math.pi * 2

function onTick()

	for channel = 1, 3 do
		OUT(channel, IN(channel))
	end
	OUT(7, IN(16))
	OUT(8, IN(17))

	bodyX = IN(4)
	bodyY = IN(6)
	bodyZ = IN(5)

	targetX = IN(13)
	targetY = IN(15)
	targetZ = IN(14)

	toTargetX = targetX - bodyX
	toTargetY = targetY - bodyY
	toTargetZ = targetZ - bodyZ

	yaw = -IN(12) * TAU
	pitch = IN(10) * TAU
	roll = IN(11) * TAU

	cy = cos(yaw)
	sy = sin(yaw)
	cp = cos(pitch)
	sp = sin(pitch)
	cr = cos(roll)
	sr = sin(roll)

	right = toTargetX * (cy*cr + sy*sp*sr)
	      + toTargetY * (-sy*cr + cy*sp*sr)
	      + toTargetZ * (-cp*sr)
	forward = toTargetX * (sy*cp)
	        + toTargetY * (cy*cp)
	        + toTargetZ * sp
	up = toTargetX * (cy*sr - sy*cr*sp)
	   + toTargetY * (-sy*sr - cy*cr*sp)
	   + toTargetZ * (cr*cp)

	distance = sqrt(right*right + forward*forward + up*up)
	actualAzimuth = atan(right, forward) / TAU

	actualElevation = -atan(up, sqrt(right*right + forward*forward)) / TAU

	OUT(4, distance)
	OUT(5, actualAzimuth)
	OUT(6, actualElevation)
end
