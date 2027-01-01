/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint64_t bits_of(double x)
{
    uint64_t bits = 0;
    memcpy(&bits, &x, sizeof(bits));
    return bits;
}

static int read_goldens(const char *path, uint64_t out[7])
{
    FILE *fp = fopen(path, "r");
    int i;
    if (fp == NULL) {
        return 0;
    }
    for (i = 0; i < 7; ++i) {
        unsigned long long v = 0;
        if (fscanf(fp, "%llx", &v) != 1) {
            fclose(fp);
            return 0;
        }
        out[i] = (uint64_t)v;
    }
    fclose(fp);
    return 1;
}

static void command_at(const rc_vehicle_params *params, int step, rc_command *command)
{
    if (step < 1500) {
        command->target_steering_angle = 0.0;
        command->target_acceleration = params->a_max;
    } else if (step < 2200) {
        command->target_steering_angle = params->steering_angle_limit;
        command->target_acceleration = params->a_max;
    } else if (step < 3200) {
        command->target_steering_angle = -params->steering_angle_limit;
        command->target_acceleration = -params->a_max;
    } else if (step < 4200) {
        command->target_steering_angle = 0.0;
        command->target_acceleration = -params->a_max;
    } else {
        command->target_steering_angle = 0.5 * params->steering_angle_limit;
        command->target_acceleration = -0.5 * params->a_max;
    }
}

static void run_preset(const char *golden_a,
                       const char *golden_b,
                       rc_status (*preset)(rc_vehicle_params *))
{
    rc_vehicle_params params;
    rc_vehicle_state state;
    rc_command command;
    uint64_t expect[7];
    uint64_t got[7];
    int step;
    const char *path = golden_a;
    int i;
    int saw_above_switch = 0;
    int saw_reverse = 0;
    int saw_limit_steer = 0;

    RC_CHECK_STATUS(preset(&params), RC_OK);
    if (!read_goldens(golden_a, expect)) {
        path = golden_b;
        RC_CHECK(read_goldens(golden_b, expect));
    }
    memset(&state, 0, sizeof(state));
    for (step = 0; step < 5000; ++step) {
        command_at(&params, step, &command);
        if (state.vx > params.v_switch) {
            saw_above_switch = 1;
        }
        if (state.vx < 0.0) {
            saw_reverse = 1;
        }
        if (fabs(state.steering_angle) >= 0.99 * params.steering_angle_limit) {
            saw_limit_steer = 1;
        }
        RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
    }
    RC_CHECK(saw_above_switch);
    RC_CHECK(saw_limit_steer);
    RC_CHECK(saw_reverse);
    got[0] = bits_of(state.x);
    got[1] = bits_of(state.y);
    got[2] = bits_of(state.yaw);
    got[3] = bits_of(state.vx);
    got[4] = bits_of(state.vy);
    got[5] = bits_of(state.yaw_rate);
    got[6] = bits_of(state.steering_angle);
    for (i = 0; i < 7; ++i) {
        if (got[i] != expect[i]) {
            fprintf(stderr, "%s field %d got %016llx expected %016llx\n", path, i,
                    (unsigned long long)got[i], (unsigned long long)expect[i]);
            rc_test_fails += 1;
        }
    }
}

int main(void)
{
    run_preset("tests/goldens/default.bits", "../tests/goldens/default.bits", rc_preset_default);
    run_preset("tests/goldens/touring.bits", "../tests/goldens/touring.bits", rc_preset_touring);
    run_preset("tests/goldens/sprint.bits", "../tests/goldens/sprint.bits", rc_preset_sprint);
    return rc_test_end();
}
