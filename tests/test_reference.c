/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int rc_read_summary(const char *name,
                           double *distance,
                           double *final_x,
                           double *final_y,
                           double *steady_yaw,
                           double *ay_max,
                           double *grip_max)
{
    FILE *fp = fopen("tests/fixtures/reference_summary.txt", "r");
    char line[512];
    if (fp == NULL) {
        fp = fopen("../tests/fixtures/reference_summary.txt", "r");
    }
    if (fp == NULL) {
        fprintf(stderr, "cannot open reference_summary.txt\n");
        return 0;
    }
    while (fgets(line, sizeof(line), fp) != NULL) {
        char got[64];
        int steps = 0;
        double fyaw = 0.0;
        double fv = 0.0;
        double fyawr = 0.0;
        if (sscanf(line, "%63s %d %lf %lf %lf %lf %lf %lf %lf %lf %lf", got, &steps, distance,
                   final_x, final_y, &fyaw, &fv, &fyawr, steady_yaw, ay_max, grip_max) == 11) {
            if (strcmp(got, name) == 0) {
                fclose(fp);
                return 1;
            }
        }
    }
    fclose(fp);
    return 0;
}

static rc_status rc_run_ours(double vx0,
                             int steps,
                             double (*steer_fn)(int),
                             double accel,
                             rc_vehicle_state *final_out,
                             double *distance_out,
                             double *steady_yaw_out,
                             double *ay_max_out)
{
    rc_vehicle_params params;
    rc_vehicle_state state;
    rc_command command;
    rc_vehicle_forces forces;
    double distance = 0.0;
    double yaw_sum = 0.0;
    int yaw_n = 0;
    int i;
    rc_status st = rc_preset_default(&params);
    if (st != RC_OK) {
        return st;
    }
    memset(&state, 0, sizeof(state));
    state.vx = vx0;
    for (i = 0; i < steps; ++i) {
        double speed = hypot(state.vx, state.vy);
        command.target_steering_angle = steer_fn(i);
        command.target_acceleration = accel;
        st = rc_vehicle_eval(&params, &state, &command, &forces);
        if (st != RC_OK) {
            return st;
        }
        if (fabs(forces.ay) > *ay_max_out) {
            *ay_max_out = fabs(forces.ay);
        }
        if (i >= steps - 500) {
            yaw_sum += state.yaw_rate;
            yaw_n += 1;
        }
        distance += speed * RC_PHYSICS_DT;
        st = rc_vehicle_step(&params, &command, &state);
        if (st != RC_OK) {
            return st;
        }
    }
    *final_out = state;
    *distance_out = distance;
    *steady_yaw_out = (yaw_n > 0) ? (yaw_sum / (double)yaw_n) : 0.0;
    return RC_OK;
}

static double steer_zero(int i)
{
    (void)i;
    return 0.0;
}
static double steer_left(int i)
{
    (void)i;
    return 0.03;
}
static double steer_right(int i)
{
    (void)i;
    return -0.03;
}
static double steer_slalom(int i)
{
    return 0.025 * sin(2.0 * 3.14159265358979323846 * (double)i * RC_PHYSICS_DT / 1.0);
}
static double steer_grip(int i)
{
    (void)i;
    return 0.40;
}

static void check_scenario(const char *name,
                           double vx0,
                           int steps,
                           double (*steer_fn)(int),
                           double accel,
                           int check_yaw)
{
    double ref_dist = 0.0;
    double ref_x = 0.0;
    double ref_y = 0.0;
    double ref_yaw = 0.0;
    double ref_ay = 0.0;
    double ref_grip = 0.0;
    rc_vehicle_state ours;
    double our_dist = 0.0;
    double our_yaw = 0.0;
    double our_ay = 0.0;
    double pos_err;
    double yaw_err;

    RC_CHECK(rc_read_summary(name, &ref_dist, &ref_x, &ref_y, &ref_yaw, &ref_ay, &ref_grip));
    RC_CHECK(ref_grip < 0.30);
    RC_CHECK_STATUS(rc_run_ours(vx0, steps, steer_fn, accel, &ours, &our_dist, &our_yaw, &our_ay),
                    RC_OK);
    pos_err = hypot(ours.x - ref_x, ours.y - ref_y);
    RC_CHECK(pos_err < 0.05 * ref_dist);
    if (check_yaw) {
        yaw_err = fabs(our_yaw - ref_yaw);
        RC_CHECK(yaw_err <= 0.05 * fabs(ref_yaw) || (fabs(ref_yaw) < 1e-9 && yaw_err < 1e-6));
    }
    printf("REF %s pos_err=%g dist=%g our_yaw=%g ref_yaw=%g grip=%g\n", name, pos_err, ref_dist,
           our_yaw, ref_yaw, ref_grip);
}

int main(void)
{
    rc_vehicle_params params;
    rc_vehicle_state state;
    double our_dist = 0.0;
    double our_yaw = 0.0;
    double our_ay = 0.0;
    double ref_dist = 0.0;
    double ref_x = 0.0;
    double ref_y = 0.0;
    double ref_yaw = 0.0;
    double ref_ay = 0.0;
    double ref_grip = 0.0;
    double limit;

    check_scenario("accel", 2.0, 2000, steer_zero, 3.0, 0);
    check_scenario("brake", 8.0, 1500, steer_zero, -3.0, 0);
    check_scenario("turn_left", 5.0, 3000, steer_left, 0.0, 1);
    check_scenario("turn_right", 5.0, 3000, steer_right, 0.0, 1);
    check_scenario("slalom", 5.0, 3000, steer_slalom, 0.0, 1);

    RC_CHECK(rc_read_summary("grip_limit", &ref_dist, &ref_x, &ref_y, &ref_yaw, &ref_ay, &ref_grip));
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    RC_CHECK_STATUS(rc_run_ours(6.0, 2000, steer_grip, 0.0, &state, &our_dist, &our_yaw, &our_ay),
                    RC_OK);
    limit = params.mu * params.gravity;
    printf("GRIP our_ay_max=%g ref_ay_max=%g limit=%g\n", our_ay, ref_ay, limit);
    RC_CHECK(our_ay <= limit);
    RC_CHECK(ref_ay > limit);

    return rc_test_end();
}
