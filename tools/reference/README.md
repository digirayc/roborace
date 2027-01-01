# Reference fixtures

The vehicle reference is `vehicle_dynamics_st` from f1tenth_gym.

- Upstream: https://github.com/f1tenth/f1tenth_gym
- Commit: `4fdb9c7e6fb7c701290f4dc18377d07c1681724f`
- File: `gym/f110_gym/envs/dynamic_models.py`, copied here as `dynamic_models.py`
- Licence: MIT. See `F1TENTH_GYM_LICENSE`.

`generate_fixtures.py` is run by hand. It is not part of the build, the library, or CI. It needs only `numpy` and `numba`. Do not install the f1tenth_gym package.

The generator integrates the reference with classical RK4 at 1 ms. The reference command is steering velocity and acceleration. The generator converts the same target steering angle used by the core into a rate-limited steering velocity. Reference speed and slip angle are stored as `vx = v * cos(beta)` and `vy = v * sin(beta)`.
