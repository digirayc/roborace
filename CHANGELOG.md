# Changelog

## 0.2.0

`v_min` and `v_max` now limit only the drive. The integrator no longer cuts `vx` to those limits, and a state is valid up to a speed of 100 m/s. Contact can push a car beyond a drive limit, and a spinning car is no longer braked harder than its tyres can.

The drive uses the same form as the steering rate: while the car drives forwards the commanded acceleration is at most `(v_max - vx)` per physics step, and never below zero. Reverse uses `v_min`. Parameter validation also requires `v_max` and `-v_min` of at most 50 m/s, and `width` and `length` of at least 0.15 m.

Trajectory bits change because the old clamp and the old hard cut of drive at the limit are gone.

Tracks, car-to-car contact, car-to-wall contact and a simultaneous race tick are part of this version. `rc_race_init` takes a track and contact parameters. A driver step writes contact and line-crossing events into a caller buffer of at least 4080 entries.
