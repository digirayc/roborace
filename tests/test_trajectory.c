/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"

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

    RC_CHECK_STATUS(preset(&params), RC_OK);
    if (!read_goldens(golden_a, expect)) {
        path = golden_b;
        RC_CHECK(read_goldens(golden_b, expect));
    }
    memset(&state, 0, sizeof(state));
    state.vx = 3.0;
    for (step = 0; step < 2500; ++step) {
        command.target_steering_angle =
            0.12 * ((step / 250) % 2 == 0 ? 1.0 : -1.0);
        command.target_acceleration = (step < 800) ? 2.0 : -1.0;
        if (command.target_steering_angle > params.steering_angle_limit) {
            command.target_steering_angle = params.steering_angle_limit;
        }
        if (command.target_steering_angle < -params.steering_angle_limit) {
            command.target_steering_angle = -params.steering_angle_limit;
        }
        if (command.target_acceleration > params.a_max) {
            command.target_acceleration = params.a_max;
        }
        RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
    }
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
