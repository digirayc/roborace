/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint64_t rc_rng_state;

static void rc_rng_seed(uint64_t seed)
{
    rc_rng_state = seed ? seed : 0x9e3779b97f4a7c15ULL;
}

static uint64_t rc_rng_next(void)
{
    uint64_t x = rc_rng_state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rc_rng_state = x;
    return x * 0x2545f4914f6cdd1dULL;
}

static double rc_rng_unit(void)
{
    return (double)(rc_rng_next() >> 11) * (1.0 / 9007199254740992.0);
}

static double rc_rng_span(double lo, double hi)
{
    return lo + (hi - lo) * rc_rng_unit();
}

static rc_vehicle_state rc_zero_state(void)
{
    rc_vehicle_state s;
    memset(&s, 0, sizeof(s));
    return s;
}

static int rc_same_state(const rc_vehicle_state *a, const rc_vehicle_state *b)
{
    return a->x == b->x && a->y == b->y && a->yaw == b->yaw && a->vx == b->vx && a->vy == b->vy &&
           a->yaw_rate == b->yaw_rate && a->steering_angle == b->steering_angle;
}

static void rc_fail_seed(uint64_t seed, const char *name)
{
    fprintf(stderr, "property %s failed with seed %llu\n", name, (unsigned long long)seed);
}

typedef rc_status (*rc_preset_fn)(rc_vehicle_params *);

static const rc_preset_fn rc_presets[] = {rc_preset_default, rc_preset_touring, rc_preset_sprint};

static void test_rest(void)
{
    rc_vehicle_params params;
    rc_vehicle_state state = rc_zero_state();
    rc_command command;
    int i;
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    command.target_steering_angle = 0.0;
    command.target_acceleration = 0.0;
    for (i = 0; i < 2000; ++i) {
        rc_vehicle_state before = state;
        RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
        if (!rc_same_state(&before, &state) || !rc_same_state(&state, &(rc_vehicle_state){0})) {
            fprintf(stderr, "rest check failed at step %d\n", i);
            rc_test_fails += 1;
            return;
        }
    }
}

static rc_vehicle_state rc_mirror_state(rc_vehicle_state s)
{
    s.y = -s.y;
    s.yaw = -s.yaw;
    s.vy = -s.vy;
    s.yaw_rate = -s.yaw_rate;
    s.steering_angle = -s.steering_angle;
    return s;
}

static double rc_pick_speed(const rc_vehicle_params *params, int trial)
{
    switch (trial % 8) {
    case 0:
        return params->v_min;
    case 1:
        return params->v_max;
    case 2:
        return 0.0;
    case 3:
        return 0.5;
    case 4:
        return 1.0;
    case 5:
        return 1.5;
    case 6:
        return rc_rng_span(params->v_min, 0.0);
    default:
        return rc_rng_span(0.0, params->v_max);
    }
}

static void test_mirror_one(const rc_vehicle_params *params, uint64_t seed, const char *label)
{
    int trial;
    rc_rng_seed(seed);
    for (trial = 0; trial < 32; ++trial) {
        rc_vehicle_state left = rc_zero_state();
        rc_vehicle_state right;
        rc_command cmd_l;
        rc_command cmd_r;
        int step;
        left.vx = rc_pick_speed(params, trial);
        left.vy = rc_rng_span(-0.2, 0.2);
        left.yaw = rc_rng_span(-0.3, 0.3);
        left.yaw_rate = rc_rng_span(-0.2, 0.2);
        left.steering_angle = rc_rng_span(-0.1, 0.1);
        if (left.steering_angle > params->steering_angle_limit) {
            left.steering_angle = params->steering_angle_limit;
        }
        if (left.steering_angle < -params->steering_angle_limit) {
            left.steering_angle = -params->steering_angle_limit;
        }
        cmd_l.target_steering_angle =
            rc_rng_span(-params->steering_angle_limit, params->steering_angle_limit);
        cmd_l.target_acceleration = rc_rng_span(-params->a_max, params->a_max);
        right = rc_mirror_state(left);
        cmd_r.target_steering_angle = -cmd_l.target_steering_angle;
        cmd_r.target_acceleration = cmd_l.target_acceleration;
        for (step = 0; step < 400; ++step) {
            rc_vehicle_state mirrored;
            if (rc_vehicle_step(params, &cmd_l, &left) != RC_OK ||
                rc_vehicle_step(params, &cmd_r, &right) != RC_OK) {
                rc_fail_seed(seed, label);
                rc_test_fails += 1;
                return;
            }
            mirrored = rc_mirror_state(left);
            if (mirrored.x != right.x || mirrored.y != right.y || mirrored.yaw != right.yaw ||
                mirrored.vx != right.vx || mirrored.vy != right.vy ||
                mirrored.yaw_rate != right.yaw_rate ||
                mirrored.steering_angle != right.steering_angle) {
                rc_fail_seed(seed, label);
                fprintf(stderr, "trial %d step %d vx %a\n", trial, step, left.vx);
                rc_test_fails += 1;
                return;
            }
        }
    }
}

static void test_friction_one(const rc_vehicle_params *params, uint64_t seed, const char *label)
{
    int trial;
    rc_rng_seed(seed);
    for (trial = 0; trial < 400; ++trial) {
        rc_vehicle_state state = rc_zero_state();
        rc_command command;
        rc_vehicle_forces forces;
        double lim_f;
        double lim_r;
        double n_f;
        double n_r;
        state.vx = rc_pick_speed(params, trial);
        state.vy = rc_rng_span(-1.0, 1.0);
        state.yaw_rate = rc_rng_span(-1.5, 1.5);
        state.steering_angle =
            rc_rng_span(-params->steering_angle_limit, params->steering_angle_limit);
        command.target_steering_angle =
            rc_rng_span(-params->steering_angle_limit, params->steering_angle_limit);
        command.target_acceleration = rc_rng_span(-params->a_max, params->a_max);
        if (rc_vehicle_eval(params, &state, &command, &forces) != RC_OK) {
            rc_fail_seed(seed, label);
            rc_test_fails += 1;
            return;
        }
        lim_f = params->mu * forces.front.fz;
        lim_r = params->mu * forces.rear.fz;
        n_f = hypot(forces.front.fx, forces.front.fy);
        n_r = hypot(forces.rear.fx, forces.rear.fy);
        if (n_f > lim_f * (1.0 + 1e-12) || n_r > lim_r * (1.0 + 1e-12)) {
            rc_fail_seed(seed, label);
            fprintf(stderr, "trial %d front %a / %a rear %a / %a\n", trial, n_f, lim_f, n_r, lim_r);
            rc_test_fails += 1;
            return;
        }
    }
}

static void test_all_presets_properties(void)
{
    int i;
    for (i = 0; i < 3; ++i) {
        rc_vehicle_params params;
        rc_vehicle_params low;
        RC_CHECK_STATUS(rc_presets[i](&params), RC_OK);
        test_mirror_one(&params, (uint64_t)0xC0FFEE1234ULL + (uint64_t)i, "mirror");
        test_friction_one(&params, (uint64_t)0xC0FFEE5678ULL + (uint64_t)i, "friction");
        low = params;
        low.mu = 0.2;
        RC_CHECK_STATUS(rc_params_validate(&low), RC_OK);
        test_mirror_one(&low, (uint64_t)0xC0FFEE9ABCULL + (uint64_t)i, "mirror-low-grip");
        test_friction_one(&low, (uint64_t)0xC0FFEDEF0ULL + (uint64_t)i, "friction-low-grip");
    }
}

static void test_straight_reverse(void)
{
    int i;
    for (i = 0; i < 3; ++i) {
        rc_vehicle_params params;
        rc_vehicle_state state = rc_zero_state();
        rc_command command;
        rc_vehicle_forces forces;
        int step;
        RC_CHECK_STATUS(rc_presets[i](&params), RC_OK);
        state.vx = -3.0;
        command.target_steering_angle = 0.0;
        command.target_acceleration = 0.0;
        RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);
        RC_CHECK(fabs(forces.front.fy) < 1.0);
        RC_CHECK(fabs(forces.rear.fy) < 1.0);
        RC_CHECK(fabs(forces.ay) < 0.5);
        for (step = 0; step < 500; ++step) {
            RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
        }
        if (fabs(state.y) > 1e-9 || fabs(state.yaw) > 1e-9 || fabs(state.vy) > 1e-9 ||
            fabs(state.yaw_rate) > 1e-9) {
            fprintf(stderr, "straight reverse preset %d y=%a yaw=%a vy=%a r=%a\n", i, state.y,
                    state.yaw, state.vy, state.yaw_rate);
            rc_test_fails += 1;
        }
        RC_CHECK(state.vx < 0.0);
    }
}

static void test_reverse_steer_mirror(void)
{
    int i;
    for (i = 0; i < 3; ++i) {
        rc_vehicle_params params;
        rc_vehicle_state left = rc_zero_state();
        rc_vehicle_state right = rc_zero_state();
        rc_command cmd_l;
        rc_command cmd_r;
        rc_vehicle_state mirrored;
        int step;
        RC_CHECK_STATUS(rc_presets[i](&params), RC_OK);
        left.vx = -3.0;
        left.steering_angle = 0.05;
        right.vx = -3.0;
        right.steering_angle = -0.05;
        cmd_l.target_steering_angle = 0.05;
        cmd_l.target_acceleration = -1.0;
        cmd_r.target_steering_angle = -0.05;
        cmd_r.target_acceleration = -1.0;
        for (step = 0; step < 500; ++step) {
            RC_CHECK_STATUS(rc_vehicle_step(&params, &cmd_l, &left), RC_OK);
            RC_CHECK_STATUS(rc_vehicle_step(&params, &cmd_r, &right), RC_OK);
        }
        RC_CHECK(fabs(left.y) > 1e-4);
        RC_CHECK(left.y * right.y < 0.0);
        mirrored = rc_mirror_state(left);
        if (mirrored.x != right.x || mirrored.y != right.y || mirrored.yaw != right.yaw ||
            mirrored.vx != right.vx || mirrored.vy != right.vy ||
            mirrored.yaw_rate != right.yaw_rate || mirrored.steering_angle != right.steering_angle) {
            fprintf(stderr, "reverse mirror preset %d left y=%a right y=%a\n", i, left.y, right.y);
            rc_test_fails += 1;
        }
    }
}

static void test_force_continuity(void)
{
    rc_vehicle_params params;
    rc_vehicle_state state = rc_zero_state();
    rc_command command;
    rc_vehicle_forces a;
    rc_vehicle_forces b;
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    command.target_steering_angle = 0.0;
    command.target_acceleration = 0.0;

    state.vx = -3.0;
    state.vy = 0.0;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &a), RC_OK);
    state.vy = -1e-9;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &b), RC_OK);
    RC_CHECK(fabs(a.front.fy - b.front.fy) < 1.0);
    RC_CHECK(fabs(a.rear.fy - b.rear.fy) < 1.0);
    RC_CHECK(fabs(a.ay - b.ay) < 0.5);

    state.vx = 0.0;
    state.vy = 0.2;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &a), RC_OK);
    state.vx = 1e-9;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &b), RC_OK);
    RC_CHECK(fabs(a.ay - b.ay) < 0.5);
    state.vx = -1e-9;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &b), RC_OK);
    RC_CHECK(fabs(a.ay - b.ay) < 0.5);

    state.vx = 2.0;
    state.vy = 0.0;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &a), RC_OK);
    state.vy = 1e-9;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &b), RC_OK);
    RC_CHECK(fabs(a.ay - b.ay) < 0.5);
}

static void test_accel_limits(void)
{
    rc_vehicle_params params;
    rc_vehicle_state state = rc_zero_state();
    rc_command command;
    rc_vehicle_forces forces;
    double limit;

    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    command.target_steering_angle = 0.0;
    command.target_acceleration = params.a_max;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);
    printf("ACCEL default_start ax=%g fx_r=%g\n", forces.ax, forces.rear.fx);
    RC_CHECK(forces.ax < 8.0);
    RC_CHECK(forces.ax > 6.0);
    RC_CHECK(hypot(forces.ax, forces.ay) <= params.mu * params.gravity + 1e-9);

    params.mu = 0.2;
    command.target_acceleration = params.a_max;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);
    printf("ACCEL lowgrip_start ax=%g\n", forces.ax);
    RC_CHECK(forces.ax < 1.1);
    RC_CHECK(forces.ax > 0.9);
    RC_CHECK(hypot(forces.ax, forces.ay) <= params.mu * params.gravity + 1e-9);

    state.vx = 0.45;
    command.target_acceleration = -params.a_max;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);
    limit = params.mu * params.gravity;
    printf("ACCEL lowgrip_brake ax=%g limit=%g\n", forces.ax, limit);
    RC_CHECK(fabs(forces.ax) <= limit + 1e-9);
    RC_CHECK(hypot(forces.ax, forces.ay) <= limit + 1e-9);
}

static void test_stability_one(const rc_vehicle_params *params, double vx0)
{
    rc_vehicle_state state = rc_zero_state();
    rc_command command;
    int step;
    state.vx = vx0;
    command.target_steering_angle = 0.01;
    command.target_acceleration = 0.0;
    for (step = 0; step < 100; ++step) {
        RC_CHECK_STATUS(rc_vehicle_step(params, &command, &state), RC_OK);
    }
    command.target_steering_angle = 0.0;
    for (step = 0; step < 2000; ++step) {
        RC_CHECK_STATUS(rc_vehicle_step(params, &command, &state), RC_OK);
    }
    if (fabs(state.yaw_rate) > 0.5 || fabs(state.yaw) > 1.0 || state.vx * vx0 <= 0.0) {
        fprintf(stderr, "stability vx0=%a yaw=%a yaw_rate=%a vx=%a\n", vx0, state.yaw, state.yaw_rate,
                state.vx);
        rc_test_fails += 1;
    }
}

static void test_stability(void)
{
    int i;
    for (i = 0; i < 3; ++i) {
        rc_vehicle_params params;
        RC_CHECK_STATUS(rc_presets[i](&params), RC_OK);
        test_stability_one(&params, 2.0);
        test_stability_one(&params, 0.5 * (params.v_switch + params.v_max));
        test_stability_one(&params, params.v_max);
        test_stability_one(&params, -2.0);
        test_stability_one(&params, params.v_min);
        if (i == 2) {
            test_stability_one(&params, 8.0);
        }
    }
}

static double rc_kinetic(const rc_vehicle_params *params, const rc_vehicle_state *state)
{
    return 0.5 * params->mass * (state->vx * state->vx + state->vy * state->vy) +
           0.5 * params->yaw_inertia * state->yaw_rate * state->yaw_rate;
}

static void rc_pick_combined_state(const rc_vehicle_params *params,
                                 int trial,
                                 rc_vehicle_state *state)
{
    if ((trial % 2) == 0) {
        state->vx = rc_rng_span(-0.8, 0.8);
        state->vy = rc_rng_span(-0.6, 0.6);
    } else if ((trial % 4) == 1) {
        state->vx = rc_rng_span(params->v_min, 0.0);
        state->vy = rc_rng_span(-1.5, 1.5);
    } else {
        state->vx = rc_rng_span(0.0, params->v_max);
        state->vy = rc_rng_span(-1.5, 1.5);
    }
    if (state->vx < params->v_min) {
        state->vx = params->v_min;
    }
    if (state->vx > params->v_max) {
        state->vx = params->v_max;
    }
}

static void test_combined_grip_one(const rc_vehicle_params *params, uint64_t seed, const char *label)
{
    int trial;
    int below = 0;
    const int trials = 2000;
    rc_rng_seed(seed);
    for (trial = 0; trial < trials; ++trial) {
        rc_vehicle_state state = rc_zero_state();
        rc_command command;
        rc_vehicle_forces forces;
        double speed;
        double limit = params->mu * params->gravity;
        rc_pick_combined_state(params, trial, &state);
        state.yaw_rate = rc_rng_span(-2.0, 2.0);
        state.steering_angle =
            rc_rng_span(-params->steering_angle_limit, params->steering_angle_limit);
        command.target_steering_angle =
            rc_rng_span(-params->steering_angle_limit, params->steering_angle_limit);
        command.target_acceleration = rc_rng_span(-params->a_max, params->a_max);
        speed = hypot(state.vx, state.vy);
        if (speed < 1.5) {
            below += 1;
        }
        if (rc_vehicle_eval(params, &state, &command, &forces) != RC_OK) {
            rc_fail_seed(seed, label);
            rc_test_fails += 1;
            return;
        }
        if (hypot(forces.ax, forces.ay) > limit * (1.0 + 1e-12)) {
            rc_fail_seed(seed, label);
            fprintf(stderr, "trial %d speed %a hypot %a limit %a\n", trial, speed,
                    hypot(forces.ax, forces.ay), limit);
            rc_test_fails += 1;
            return;
        }
    }
    if (below < trials / 2) {
        rc_fail_seed(seed, label);
        fprintf(stderr, "combined grip had only %d states below 1.5 m/s\n", below);
        rc_test_fails += 1;
    }
}

static void test_energy_one(const rc_vehicle_params *params, uint64_t seed, const char *label)
{
    int run;
    rc_rng_seed(seed);
    for (run = 0; run < 8; ++run) {
        rc_vehicle_state state = rc_zero_state();
        rc_command command;
        int step;
        state.vx = rc_rng_span(params->v_min, params->v_max);
        state.vy = rc_rng_span(-1.0, 1.0);
        state.yaw = rc_rng_span(-0.4, 0.4);
        state.yaw_rate = rc_rng_span(-1.5, 1.5);
        state.steering_angle =
            rc_rng_span(-params->steering_angle_limit, params->steering_angle_limit);
        command.target_steering_angle =
            rc_rng_span(-params->steering_angle_limit, params->steering_angle_limit);
        command.target_acceleration = 0.0;
        for (step = 0; step < 1000; ++step) {
            double before = rc_kinetic(params, &state);
            double after;
            double slack;
            if (rc_vehicle_step(params, &command, &state) != RC_OK) {
                rc_fail_seed(seed, label);
                rc_test_fails += 1;
                return;
            }
            after = rc_kinetic(params, &state);
            slack = 1e-12 * (1.0 + before);
            if (after > before + slack) {
                rc_fail_seed(seed, label);
                fprintf(stderr, "run %d step %d energy %a -> %a\n", run, step, before, after);
                rc_test_fails += 1;
                return;
            }
        }
    }
}

static void test_standstill_force_one(const rc_vehicle_params *params, uint64_t seed, const char *label)
{
    rc_vehicle_state slow = rc_zero_state();
    rc_vehicle_state tiny = rc_zero_state();
    rc_command command;
    rc_vehicle_forces forces_slow;
    rc_vehicle_forces forces_tiny;
    double n_slow;
    double n_tiny;
    slow.vx = 0.1;
    slow.steering_angle = 0.2;
    tiny.vx = 1e-9;
    tiny.steering_angle = 0.2;
    command.target_steering_angle = 0.2;
    command.target_acceleration = 0.0;
    if (rc_vehicle_eval(params, &slow, &command, &forces_slow) != RC_OK ||
        rc_vehicle_eval(params, &tiny, &command, &forces_tiny) != RC_OK) {
        rc_fail_seed(seed, label);
        rc_test_fails += 1;
        return;
    }
    n_slow = hypot(forces_slow.front.fx, forces_slow.front.fy) +
             hypot(forces_slow.rear.fx, forces_slow.rear.fy);
    n_tiny = hypot(forces_tiny.front.fx, forces_tiny.front.fy) +
             hypot(forces_tiny.rear.fx, forces_tiny.rear.fy);
    if (!(n_slow > 0.1) || !(n_tiny < 1e-6) || !(n_tiny < 0.01 * n_slow)) {
        rc_fail_seed(seed, label);
        fprintf(stderr, "standstill force slow %a tiny %a front_fy %a\n", n_slow, n_tiny,
                forces_tiny.front.fy);
        rc_test_fails += 1;
    }
}

static void test_low_speed_yaw_one(const rc_vehicle_params *params, double vx0)
{
    rc_vehicle_state state = rc_zero_state();
    rc_command command;
    double wheelbase = params->lf + params->lr;
    double expected;
    double err;
    int step;
    state.vx = vx0;
    state.steering_angle = 0.2;
    command.target_steering_angle = 0.2;
    command.target_acceleration = 0.0;
    for (step = 0; step < 4000; ++step) {
        RC_CHECK_STATUS(rc_vehicle_step(params, &command, &state), RC_OK);
    }
    expected = state.vx * tan(0.2) / wheelbase;
    err = fabs(state.yaw_rate - expected);
    if (!(fabs(expected) > 1e-6) || err > 0.02 * fabs(expected)) {
        fprintf(stderr, "low-speed yaw vx0=%a vx=%a yaw_rate=%a expected=%a\n", vx0, state.vx,
                state.yaw_rate, expected);
        rc_test_fails += 1;
    }
}

static void test_review2_properties(void)
{
    int i;
    for (i = 0; i < 3; ++i) {
        rc_vehicle_params params;
        rc_vehicle_params low;
        RC_CHECK_STATUS(rc_presets[i](&params), RC_OK);
        test_combined_grip_one(&params, (uint64_t)0xA11CE001ULL + (uint64_t)i, "combined-grip");
        test_energy_one(&params, (uint64_t)0xA11CE101ULL + (uint64_t)i, "energy");
        test_standstill_force_one(&params, (uint64_t)0xA11CE201ULL + (uint64_t)i, "standstill-force");
        test_low_speed_yaw_one(&params, 0.5);
        test_low_speed_yaw_one(&params, 0.25);
        test_low_speed_yaw_one(&params, -0.5);
        test_low_speed_yaw_one(&params, -0.25);
        low = params;
        low.mu = 0.2;
        RC_CHECK_STATUS(rc_params_validate(&low), RC_OK);
        test_combined_grip_one(&low, (uint64_t)0xA11CE301ULL + (uint64_t)i, "combined-grip-low");
        test_energy_one(&low, (uint64_t)0xA11CE401ULL + (uint64_t)i, "energy-low");
        test_standstill_force_one(&low, (uint64_t)0xA11CE501ULL + (uint64_t)i,
                                  "standstill-force-low");
    }
}

static void test_tall_car_drive(void)
{
    rc_vehicle_params params;
    rc_vehicle_state state = rc_zero_state();
    rc_command command;
    rc_vehicle_forces forces;
    double boundary;
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    command.target_steering_angle = 0.0;
    command.target_acceleration = 5.0;
    boundary = (params.lf + params.lr) / params.mu;

    params.h = 0.31;
    RC_CHECK_STATUS(rc_params_validate(&params), RC_OK);
    RC_CHECK(params.h < boundary);
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);
    printf("TALL h=0.31 ax=%g boundary=%g\n", forces.ax, boundary);
    RC_CHECK(forces.ax > 4.9);
    RC_CHECK(forces.ax < 5.1);

    params.h = 0.32;
    RC_CHECK_STATUS(rc_params_validate(&params), RC_OK);
    RC_CHECK(params.h > boundary);
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);
    printf("TALL h=0.32 ax=%g\n", forces.ax);
    RC_CHECK(forces.ax > 4.9);
    RC_CHECK(forces.ax < 5.1);
}

static void test_speed_limits_one(const rc_vehicle_params *params, const char *label)
{
    rc_vehicle_state state = rc_zero_state();
    rc_command command;
    double prev_speed;
    double limit = params->mu * params->gravity;
    int step;
    int reached_max = 0;
    int reached_min = 0;

    state.vx = 15.0;
    state.yaw_rate = 8.0;
    command.target_steering_angle = 0.0;
    command.target_acceleration = 0.0;
    prev_speed = hypot(state.vx, state.vy);
    for (step = 0; step < 2000; ++step) {
        double speed;
        double drop;
        if (rc_vehicle_step(params, &command, &state) != RC_OK) {
            fprintf(stderr, "%s spin step failed at %d\n", label, step);
            rc_test_fails += 1;
            return;
        }
        speed = hypot(state.vx, state.vy);
        drop = (prev_speed - speed) / RC_PHYSICS_DT;
        if (drop > limit + 1e-9) {
            fprintf(stderr, "%s spin drop %a exceeds mu*g %a at step %d\n", label, drop, limit,
                    step);
            rc_test_fails += 1;
            return;
        }
        prev_speed = speed;
    }

    state = rc_zero_state();
    command.target_acceleration = params->a_max;
    for (step = 0; step < 20000; ++step) {
        if (rc_vehicle_step(params, &command, &state) != RC_OK) {
            fprintf(stderr, "%s throttle step failed at %d\n", label, step);
            rc_test_fails += 1;
            return;
        }
        if (state.vx > params->v_max) {
            fprintf(stderr, "%s vx %a exceeded v_max %a\n", label, state.vx, params->v_max);
            rc_test_fails += 1;
            return;
        }
        if (state.vx == params->v_max) {
            reached_max = 1;
        }
    }
    if (!reached_max) {
        fprintf(stderr, "%s never reached v_max, vx=%a\n", label, state.vx);
        rc_test_fails += 1;
    }

    state = rc_zero_state();
    command.target_acceleration = -params->a_max;
    for (step = 0; step < 20000; ++step) {
        if (rc_vehicle_step(params, &command, &state) != RC_OK) {
            fprintf(stderr, "%s reverse step failed at %d\n", label, step);
            rc_test_fails += 1;
            return;
        }
        if (state.vx < params->v_min) {
            fprintf(stderr, "%s vx %a exceeded v_min %a\n", label, state.vx, params->v_min);
            rc_test_fails += 1;
            return;
        }
        if (state.vx == params->v_min) {
            reached_min = 1;
        }
    }
    if (!reached_min) {
        fprintf(stderr, "%s never reached v_min, vx=%a\n", label, state.vx);
        rc_test_fails += 1;
    }

    state = rc_zero_state();
    state.vx = 1.5 * params->v_max;
    command.target_acceleration = params->a_max;
    prev_speed = state.vx;
    if (rc_vehicle_step(params, &command, &state) != RC_OK) {
        fprintf(stderr, "%s 1.5 v_max rejected\n", label);
        rc_test_fails += 1;
        return;
    }
    if (state.vx > prev_speed) {
        fprintf(stderr, "%s drive increased overspeed vx=%a\n", label, state.vx);
        rc_test_fails += 1;
    }
    command.target_acceleration = -params->a_max;
    for (step = 0; step < 500; ++step) {
        if (rc_vehicle_step(params, &command, &state) != RC_OK) {
            fprintf(stderr, "%s overspeed forward step failed\n", label);
            rc_test_fails += 1;
            return;
        }
    }
    if (!(state.vx < prev_speed)) {
        fprintf(stderr, "%s overspeed forward did not slow, vx=%a\n", label, state.vx);
        rc_test_fails += 1;
    }

    state = rc_zero_state();
    state.vx = 1.5 * params->v_min;
    command.target_acceleration = -params->a_max;
    prev_speed = state.vx;
    if (rc_vehicle_step(params, &command, &state) != RC_OK) {
        fprintf(stderr, "%s 1.5 v_min rejected\n", label);
        rc_test_fails += 1;
        return;
    }
    if (state.vx < prev_speed) {
        fprintf(stderr, "%s drive increased reverse overspeed vx=%a\n", label, state.vx);
        rc_test_fails += 1;
    }
    command.target_acceleration = params->a_max;
    for (step = 0; step < 500; ++step) {
        if (rc_vehicle_step(params, &command, &state) != RC_OK) {
            fprintf(stderr, "%s overspeed reverse step failed\n", label);
            rc_test_fails += 1;
            return;
        }
    }
    if (!(state.vx > prev_speed)) {
        fprintf(stderr, "%s overspeed reverse did not slow, vx=%a\n", label, state.vx);
        rc_test_fails += 1;
    }
}

static void test_speed_limits(void)
{
    int i;
    for (i = 0; i < 3; ++i) {
        rc_vehicle_params params;
        RC_CHECK_STATUS(rc_presets[i](&params), RC_OK);
        test_speed_limits_one(&params, i == 0 ? "default" : (i == 1 ? "touring" : "sprint"));
    }
}

static void test_nonfinite(void)
{
    rc_vehicle_params params;
    rc_vehicle_state state = rc_zero_state();
    rc_command command;
    const double bad[] = {nan(""), HUGE_VAL, -HUGE_VAL};
    int i;
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    for (i = 0; i < 3; ++i) {
        command.target_steering_angle = bad[i];
        command.target_acceleration = 0.0;
        RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_NONFINITE);
        command.target_steering_angle = 0.0;
        command.target_acceleration = bad[i];
        RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_NONFINITE);
        RC_CHECK(state.x == 0.0 && state.vx == 0.0);
    }
}

int main(void)
{
    test_rest();
    test_all_presets_properties();
    test_straight_reverse();
    test_reverse_steer_mirror();
    test_force_continuity();
    test_accel_limits();
    test_stability();
    test_review2_properties();
    test_tall_car_drive();
    test_speed_limits();
    test_nonfinite();
    return rc_test_end();
}
