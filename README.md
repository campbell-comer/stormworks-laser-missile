# stormworks-laser-missile

A laser-guided missile system for Stormworks: Build and Rescue, written
entirely in microcontroller Lua. A gimballed lattice of 25 laser distance
sensors works as a scanned lidar: sweep patterns find the target, a Kalman
filter tracks it, a designator turret keeps a laser on it, and the missile
rides the reflected spot in with its own onboard EKF.

Everything runs inside the game's constraints: one Lua script block per
microcontroller, 32 number + 32 bool channels per composite bus, 60 ticks per
second, and one tick of delay per logic block hop.

## System overview

```
GROUND RIG                                   MISSILE
25x laser ── lidar-tracker ── KF track       seeker (laser + gimbal)
   ^              │                                │
   │        6-number pattern bus                   v
lidar-beam-bus (x2)                           guidance ── 9-state EKF
   │              │                                │       + tangential lead
lidar-gimbal <────┘                                └── fins, gimbal, fuse
                  │
             designator ── laser on target, range cross-check
                  │
             lidar-display ── touchscreen HUD
```

## The tracker (`src/tracking/`)

`lidar-tracker.lua` turns the 5x5 laser lattice into a scanned lidar:

- **Beam patterns.** Environment modes (AIR / SEA / LAND / STATIC) select
  sweep geometry: rotating column fans with interleaved sub-tick pitch
  shifts for search, a tight range-scaled cluster once tracking. The lattice
  commands would not fit a composite bus per laser, so the tracker broadcasts
  the pattern as six numbers and `lidar-beam-bus.lua` regenerates identical
  per-laser commands on the other side of the bus.
- **Timing discipline.** A laser distance arrives five ticks after the beam
  command that produced it, so every distance frame is paired with the beam
  directions and pose from the right tick before hits are reconstructed in
  world space. Getting this wrong smears every hit by the target's motion.
- **Background map.** Each beam keeps a slow-learning background range. Hits
  near the background are terrain and are vetoed; hits well short of it are
  acquisition candidates. The map rises fast and falls slowly, and never
  learns from beams currently gated onto the target.
- **Tracking filter.** A per-axis constant-acceleration Kalman filter with
  per-environment tuning, cluster-based measurement fusion (the densest blob
  of gated hits wins, so beams clipping terrain do not drag the estimate),
  and velocity-led beam pointing.

`lidar-gimbal.lua` points the lattice with rate-braked proportional control.
`designator.lua` keeps the designation laser on the tracked target and proves
it is on target by comparing its own measured range against the expected
range. `lidar-display.lua` is the touchscreen HUD with camera-projected
markers.

## The missile (`src/missile/`)

`guidance.lua` runs a full 9-state extended Kalman filter (position, velocity,
acceleration per axis) on the seeker's polar measurements, using the seeker's
exact noise law: range error uniform at 2% of distance, bearing error uniform
at 0.002 turns. Process noise is adapted by a controller that servos the
innovation magnitude toward a setpoint by sliding the noise exponent.
Asymmetric range gates handle occlusion (a return shorter than predicted is
more likely the target in front of background than the reverse), and
persistent rejection of closer returns triggers re-initialisation.

The guidance law is tangential lead: command the target's cross-LOS velocity,
fill the remaining speed budget along the line of sight, and steer the
missile's velocity vector (not its nose) onto that direction through PID fin
loops. `laser-test.lua` is the bench rig that computes ground-truth seeker
angles for calibration; the noise law above was measured with it.

## Conventions

- World frame: X east, Y north, Z up, metres. The physics sensor reports
  x east / y up / z north, so scripts remap it on read.
- Angles at IO boundaries are turns (1.0 = 360 degrees); trig is in radians.
- Scripts use globals by design. The in-game limit is 8192 characters per
  script; deployment goes through an external minifier, so the sources stay
  readable and commented.

Each script's header documents its full I/O contract; the composite wiring
between microcontrollers follows those channel maps.

## Related

- [stormworks-sarh-missile](https://github.com/campbell-comer/stormworks-sarh-missile):
  the radar-homing sibling, with an 8-radar EKF ground tracker.
- [stormworks-lua-ballistics](https://github.com/campbell-comer/stormworks-lua-ballistics):
  ballistic fire control with discrete-drag projectile modelling.
