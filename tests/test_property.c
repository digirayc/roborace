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

static void test_mirror(uint64_t seed)
{
    rc_vehicle_params params;
    int trial;
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    rc_rng_seed(seed);
    for (trial = 0; trial < 32; ++trial) {
        rc_vehicle_state left = rc_zero_state();
        rc_vehicle_state right;
        rc_command cmd_l;
        rc_command cmd_r;
        int step;
        left.vx = rc_rng_span(2.0, 8.0);
        left.vy = rc_rng_span(-0.2, 0.2);
        left.yaw = rc_rng_span(-0.3, 0.3);
        left.yaw_rate = rc_rng_span(-0.2, 0.2);
        left.steering_angle = rc_rng_span(-0.1, 0.1);
        cmd_l.target_steering_angle = rc_rng_span(-params.steering_angle_limit, params.steering_angle_limit);
        cmd_l.target_acceleration = rc_rng_span(-params.a_max, params.a_max);
        right = rc_mirror_state(left);
        cmd_r.target_steering_angle = -cmd_l.target_steering_angle;
        cmd_r.target_acceleration = cmd_l.target_acceleration;
        for (step = 0; step < 400; ++step) {
            rc_vehicle_state mirrored;
            if (rc_vehicle_step(&params, &cmd_l, &left) != RC_OK ||
                rc_vehicle_step(&params, &cmd_r, &right) != RC_OK) {
                rc_fail_seed(seed, "mirror");
                rc_test_fails += 1;
                return;
            }
            mirrored = rc_mirror_state(left);
            if (mirrored.x != right.x || mirrored.y != right.y || mirrored.yaw != right.yaw ||
                mirrored.vx != right.vx || mirrored.vy != right.vy ||
                mirrored.yaw_rate != right.yaw_rate ||
                mirrored.steering_angle != right.steering_angle) {
                rc_fail_seed(seed, "mirror");
                fprintf(stderr, "trial %d step %d\n", trial, step);
                rc_test_fails += 1;
                return;
            }
        }
    }
}

static void test_friction(uint64_t seed)
{
    rc_vehicle_params params;
    int trial;
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    rc_rng_seed(seed);
    for (trial = 0; trial < 400; ++trial) {
        rc_vehicle_state state = rc_zero_state();
        rc_command command;
        rc_vehicle_forces forces;
        double lim_f;
        double lim_r;
        double n_f;
        double n_r;
        state.vx = rc_rng_span(2.0, 12.0);
        state.vy = rc_rng_span(-1.0, 1.0);
        state.yaw_rate = rc_rng_span(-1.5, 1.5);
        state.steering_angle = rc_rng_span(-params.steering_angle_limit, params.steering_angle_limit);
        command.target_steering_angle =
            rc_rng_span(-params.steering_angle_limit, params.steering_angle_limit);
        command.target_acceleration = rc_rng_span(-params.a_max, params.a_max);
        if (rc_vehicle_eval(&params, &state, &command, &forces) != RC_OK) {
            rc_fail_seed(seed, "friction");
            rc_test_fails += 1;
            return;
        }
        lim_f = params.mu * forces.front.fz;
        lim_r = params.mu * forces.rear.fz;
        n_f = hypot(forces.front.fx, forces.front.fy);
        n_r = hypot(forces.rear.fx, forces.rear.fy);
        if (n_f > lim_f || n_r > lim_r) {
            rc_fail_seed(seed, "friction");
            fprintf(stderr, "trial %d front %a / %a rear %a / %a\n", trial, n_f, lim_f, n_r, lim_r);
            rc_test_fails += 1;
            return;
        }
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
    const uint64_t seed_mirror = 0xC0FFEE1234ULL;
    const uint64_t seed_friction = 0xC0FFEE5678ULL;
    test_rest();
    test_mirror(seed_mirror);
    test_friction(seed_friction);
    test_nonfinite();
    return rc_test_end();
}
