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
| `v_min, v_max` | longitudinal speed limits | m/s |
| `gravity` | gravitational acceleration | m/s² |

Physics step: 1 ms. Driver step: 20 ms. A command is held for 20 physics steps. Time is the integer tick times 1 ms.

Integrator: classical RK4 on the seven-state vector.

## Commands and actuators

Steering rate at each derivative evaluation:

```
rate = clamp((target_steering_angle - steering_angle) / 0.001, ±steering_rate_limit)
```

If the current angle is already on a limit and the rate would drive it further out, the rate is zero. After the RK4 step the angle is clamped to `±steering_angle_limit`.

Longitudinal command `ax_cmd`:

- If `|vx| > v_switch`, the positive cap is `a_max * v_switch / |vx|`.
- The negative cap is `-a_max`.
- If `vx <= v_min` and the command is not positive, `ax_cmd = 0`.
- If `vx >= v_max` and the command is not negative, `ax_cmd = 0`.

Commands that are non-finite, or whose targets lie outside the steering-angle or `a_max` limits, are rejected.

## Axle loads and force split

Wheelbase `L = lf + lr`. Load transfer uses the limited command `ax_cmd`:

```
Fz_front = mass * gravity * lr / L - mass * ax_cmd * h / L
Fz_rear  = mass * gravity * lf / L + mass * ax_cmd * h / L
```

Each load is floored at zero.

Longitudinal force split:

- Forward drive (`ax_cmd >= 0` and `vx >= 0`) is rear-wheel drive: the whole demand `mass * ax_cmd` goes to the rear axle.
- Braking and reverse drive split that demand in proportion to the instantaneous axle loads.

Each axle then clips `|Fx|` to `mu * Fz`.

## Lateral force

```
Fy_max = sqrt(max((mu * Fz)^2 - Fx^2, 0))
Fy = 0                                 if Fy_max = 0
Fy = -Fy_max * tanh(mu * Fz * C * alpha / Fy_max)   otherwise
```

The small-slip slope is `mu * Fz * C`. The force saturates on the friction circle.

Slip angles, defined for forward and reverse with `atan2`:

```
alpha_front = atan2(vy + lf * yaw_rate, vx) - steering_angle
alpha_rear  = atan2(vy - lr * yaw_rate, vx)
```

Front tyre forces rotate into the body frame by the steering angle. Rear forces are already in the body frame.

## Blend band

Let `speed = sqrt(vx^2 + vy^2)`.

- `speed <= 0.5` m/s: kinematic
- `speed >= 1.5` m/s: dynamic
- between: cubic smoothstep `t^2 (3 - 2t)` with `t = (speed - 0.5) / 1.0`

Kinematic targets:

```
yaw_rate_ks = vx / L * tan(steering_angle)
vy_ks = yaw_rate_ks * lr
vx_dot = ax_cmd
vy_dot = 20 * (vy_ks - vy)
yaw_accel = 20 * (yaw_rate_ks - yaw_rate)
```

The 20 1/s relaxation keeps standstill and reverse well behaved. At rest with a zero command every derivative is exactly zero, so the car stays exactly at rest.

Dynamic accelerations use the tyre forces and the usual body-frame transport terms `vy * yaw_rate` and `-vx * yaw_rate`.

The blended derivatives are the convex combination of the kinematic and dynamic values.

## Parameter presets

`default` is the 1:10 set from f1tenth_gym.

`touring` is heavier (6.20 kg), longer (wheelbase 0.400 m), understeer-biased (`c_front` 3.55, `c_rear` 6.10) and less powerful (`a_max` 6.40 m/s², `v_max` 16 m/s). The extra mass and length make it calmer.

`sprint` is lighter (2.90 kg), shorter (wheelbase 0.270 m), oversteer-biased (`c_front` 6.05, `c_rear` 4.35) and more powerful (`a_max` 12.2 m/s², `v_max` 24 m/s). The shorter wheelbase and rearward grip bias make it rotate more easily.

All three sets pass the same parameter validator.

## Known limits

- The model is planar. There is no pitch, roll, tyre relaxation length or unsprung mass.
- Load transfer uses `ax_cmd`, not the achieved acceleration.
- Combined slip is a friction circle with longitudinal force applied first.
- Reverse uses `atan2` slip angles and the same blend band on `speed`.
- Contact, tracks and the race log are outside this document.
