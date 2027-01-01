# Vehicle physics

The core integrates a dynamic single-track (bicycle) model in the body frame. Every car carries its own parameter set. Nothing in the integrator is hard-coded to one car.

## Frames, symbols and units

World frame: `x` forward-east, `y` left, `yaw` counter-clockwise from the world `x` axis.

Body frame: `vx` along the car, `vy` to the left, `yaw_rate` counter-clockwise.

| Symbol | Meaning | Unit |
|---|---|---|
| `x, y` | centre-of-gravity position | m |
| `yaw` | heading | rad |
| `vx, vy` | body-frame velocity | m/s |
| `yaw_rate` | yaw rate | rad/s |
| `steering_angle` | front road-wheel angle | rad |
| `target_steering_angle` | commanded steer | rad |
| `target_acceleration` | commanded longitudinal acceleration | m/s² |
| `mu` | friction coefficient | 1 |
| `c_front, c_rear` | cornering stiffness coefficients | 1/rad |
| `lf, lr` | CG to front and rear axle | m |
| `h` | CG height | m |
| `mass` | mass | kg |
| `yaw_inertia` | yaw inertia | kg·m² |
| `a_max` | longitudinal acceleration cap | m/s² |
| `v_switch` | speed where drive force begins to fall | m/s |
| `v_min, v_max` | drive speed limits | m/s |
| `gravity` | gravitational acceleration | m/s² |

Physics step: 1 ms. Driver step: 20 ms. A command is held for 20 physics steps. Time is the integer tick times 1 ms.

Integrator: classical RK4 on the seven-state vector.

## Commands and actuators

Steering rate at each derivative evaluation:

```
rate = clamp((target_steering_angle - steering_angle) / 0.001, ±steering_rate_limit)
```

If the current angle is already on a limit and the rate would drive it further out, the rate is zero. After the RK4 step the angle is clamped to `±steering_angle_limit`.

A command drives when it has the same sign as `vx`. At `vx = 0`, a nonzero command is drive in that direction. A command brakes when it opposes `vx`.

Longitudinal command `ax_cmd`:

- The magnitude cap is `a_max`.
- While driving, and only while driving, if `|vx| > v_switch` the magnitude cap falls to `a_max * v_switch / |vx|`. That power limit applies in reverse as well as forward. Braking never uses it.
- While the car drives forwards, `ax_cmd` is at most `(v_max - vx) / 0.001` and never below zero. In reverse the same rule uses `v_min`. The car reaches the drive limit in one physics step and does not overshoot it. Beyond the limit the drive gives nothing. Braking still works. `v_min` and `v_max` limit only the drive. They do not clamp `vx` after integration, and a state whose `vx` lies outside those limits is valid.

A state is valid up to a speed `hypot(vx, vy)` of `RC_SPEED_MAX` (100 m/s). `rc_params_validate` requires `v_max` and `-v_min` of at most 50 m/s, and `width` and `length` of at least 0.15 m.

Commands that are non-finite, or whose targets lie outside the steering-angle or `a_max` limits, are rejected.

## Axle loads and force split

Wheelbase `L = lf + lr`. Load transfer uses the longitudinal acceleration `ax` that the limited tyres actually produce, not `ax_cmd`:

```
Fz_front = mass * gravity * lr / L - mass * ax * h / L
Fz_rear  = mass * gravity * lf / L + mass * ax * h / L
```

Each load is floored at zero.

The achieved `ax` is the closed form of the grip-limited demand:

- Rear drive, forward: when `L - mu * h > 0`, `ax` cannot exceed `mu * gravity * lf / (L - mu * h)`. When `L - mu * h <= 0`, rear grip grows faster than the demand, so grip is not the limit. The remaining limit is the front axle lifting.
- Rear drive, reverse: `ax` cannot go below `-mu * gravity * lf / (L + mu * h)`.
- Load-split braking: `|ax|` cannot exceed `mu * gravity`.

Longitudinal force split:

- Drive, including reverse drive and a nonzero command at `vx = 0`, is rear-wheel drive: the whole demand `mass * ax` goes to the rear axle.
- Braking splits that demand in proportion to the instantaneous axle loads.

Each axle then clips `|Fx|` to `mu * Fz`. Longitudinal acceleration at every speed, including standstill, comes from those limited tyre forces. Combined horizontal tyre acceleration stays within `mu * gravity`.

## Lateral force

```
Fy_max = sqrt(max((mu * Fz)^2 - Fx^2, 0))
Fy = 0                                 if Fy_max = 0
Fy = -Fy_max * tanh(mu * Fz * C * alpha / Fy_max)   otherwise
```

The small-slip slope is `mu * Fz * C`. The force saturates on the friction circle. One tyre model serves every speed.

Slip uses the axle velocity in that wheel’s frame. The rear axle frame is the body frame. The front axle velocity is rotated by the steering angle. Then

```
alpha = atan2(v_lat_wheel, max(abs(v_long_wheel), 0.5))
```

The floor `0.5` m/s is `RC_SLIP_V_MIN`. Above that speed the slip is the usual wheel-frame angle. Below it the tyre acts like a damper: the force goes smoothly to zero with the speed. Straight reverse has `alpha = 0`. `Fy` opposes axle sideways motion.

Front tyre forces rotate into the body frame by the steering angle. Rear forces are already in the body frame.

Accelerations use the tyre forces and the usual body-frame transport terms `vy * yaw_rate` and `-vx * yaw_rate`. At rest with a zero command every derivative is exactly zero, so the car stays exactly at rest. Combined horizontal tyre acceleration stays within `mu * gravity` at every speed.

## Parameter presets

Linear understeer gradient `K` uses the small-slip bicycle model. A positive `K` is understeer and has no critical speed. A negative `K` is oversteer; the critical speed is `sqrt(L / (-K / gravity))`.

A car that understeers forwards oversteers in reverse. The reverse critical speed uses the same linear model with the axle roles swapped.

`default` is the 1:10 set from f1tenth_gym. It understeers, `K = 0.0273` rad/g, and has no forward critical speed. In reverse it oversteers, with critical speed 10.9 m/s, above `|v_min| = 5`.

`touring` is heavier (6.20 kg), longer (wheelbase 0.400 m), understeer-biased (`c_front` 3.55, `c_rear` 6.10) and less powerful (`a_max` 6.40 m/s², `v_max` 16 m/s). The extra mass and length make it calmer. It understeers, `K = 0.123` rad/g, and has no forward critical speed. In reverse it oversteers, with critical speed 5.66 m/s, above `|v_min| = 4`.

`sprint` is lighter (2.90 kg), shorter (wheelbase 0.270 m), nearly neutral (`c_front` 5.50, `c_rear` 5.45) and more powerful (`a_max` 12.2 m/s², `v_max` 24 m/s). It is still the liveliest of the three. It oversteers slightly, `K = -0.00141` rad/g, with critical speed 43.3 m/s, above `v_max` and above reverse through `|v_min| = 6`. The validator does not reject an unstable stiffness pair.

All three sets pass the same parameter validator.

## Known limits

- The model is planar. There is no pitch, roll, tyre relaxation length or unsprung mass.
- Combined slip is a friction circle with longitudinal force applied first.
- Reverse uses the same wheel-frame slip angles and the same `RC_SLIP_V_MIN` floor.
- The race log is outside this document.

## Body rectangle

Contact uses a rectangle of `length` by `width`. Its centre is the midpoint between the axles, `(lf - lr) / 2` ahead of the centre of gravity. The state `x, y` stay at the centre of gravity.
