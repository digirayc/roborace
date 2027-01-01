/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

#include "rcm_math.h"

#include <float.h>

int rc_isfinite(double x)
{
    return (x == x) && (x <= DBL_MAX) && (x >= -DBL_MAX);
}

int rc_state_finite(const rc_vehicle_state *state)
{
    return rc_isfinite(state->x) && rc_isfinite(state->y) && rc_isfinite(state->yaw) &&
           rc_isfinite(state->vx) && rc_isfinite(state->vy) && rc_isfinite(state->yaw_rate) &&
           rc_isfinite(state->steering_angle);
}

int rc_command_finite(const rc_command *command)
{
    return rc_isfinite(command->target_steering_angle) &&
           rc_isfinite(command->target_acceleration);
}

uint64_t rc_double_bits(double x)
{
    uint64_t bits = 0;
    /* memcpy is required for IEEE bit extraction. Annex K memcpy_s is not available here. */
    memcpy(&bits, &x, sizeof(bits)); /* NOLINT(clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling) */
    return bits;
}

double rc_clamp(double x, double lo, double hi)
{
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

double rc_abs(double x)
{
    return (x < 0.0) ? -x : x;
}

double rc_hypot(double x, double y)
{
    return rcm_sqrt(x * x + y * y);
}

double rc_dot(double ax, double ay, double bx, double by)
{
    return ax * bx + ay * by;
}

double rc_cross(double ax, double ay, double bx, double by)
{
    return ax * by - ay * bx;
}

int rc_next_index(int i, int n) /* NOLINT(bugprone-easily-swappable-parameters) */
{
    int j = i + 1;
    if (j == n) {
        return 0;
    }
    return j;
}

int rc_prev_index(int i, int n) /* NOLINT(bugprone-easily-swappable-parameters) */
{
    if (i == 0) {
        return n - 1;
    }
    return i - 1;
}

static int rc_params_finite(const rc_vehicle_params *p)
{
    return rc_isfinite(p->mu) && rc_isfinite(p->c_front) && rc_isfinite(p->c_rear) &&
           rc_isfinite(p->lf) && rc_isfinite(p->lr) && rc_isfinite(p->h) &&
           rc_isfinite(p->mass) && rc_isfinite(p->yaw_inertia) &&
           rc_isfinite(p->steering_angle_limit) && rc_isfinite(p->steering_rate_limit) &&
           rc_isfinite(p->v_switch) && rc_isfinite(p->a_max) && rc_isfinite(p->v_min) &&
           rc_isfinite(p->v_max) && rc_isfinite(p->width) && rc_isfinite(p->length) &&
           rc_isfinite(p->gravity);
}

rc_status rc_params_validate(const rc_vehicle_params *params)
{
    if (params == NULL) {
        return RC_ERR_NULL;
    }
    if (!rc_params_finite(params)) {
        return RC_ERR_NONFINITE;
    }
    if (params->mu <= 0.0 || params->c_front <= 0.0 || params->c_rear <= 0.0 ||
        params->lf <= 0.0 || params->lr <= 0.0 || params->h < 0.0 || params->mass <= 0.0 ||
        params->yaw_inertia <= 0.0 || params->steering_angle_limit <= 0.0 ||
        params->steering_angle_limit >= 1.5 || params->steering_rate_limit <= 0.0 ||
        params->v_switch <= 0.0 || params->a_max <= 0.0 || params->v_min >= 0.0 ||
        params->v_max <= 0.0 || params->v_min >= params->v_max ||
        params->v_max > RC_DRIVE_SPEED_LIMIT_MAX ||
        -params->v_min > RC_DRIVE_SPEED_LIMIT_MAX || params->width < RC_CAR_SIZE_MIN ||
        params->length < RC_CAR_SIZE_MIN || params->gravity <= 0.0) {
        return RC_ERR_PARAMS;
    }
    if (params->lf + params->lr > params->length) {
        return RC_ERR_PARAMS;
    }
    return RC_OK;
}

rc_status rc_params_validate_state(const rc_vehicle_params *params,
                                   const rc_vehicle_state *state)
{
    rc_status st = rc_params_validate(params);
    if (st != RC_OK) {
        return st;
    }
    if (state == NULL) {
        return RC_ERR_NULL;
    }
    if (!rc_state_finite(state)) {
        return RC_ERR_NONFINITE;
    }
    if (rc_hypot(state->vx, state->vy) > RC_SPEED_MAX) {
        return RC_ERR_STATE;
    }
    if (rc_abs(state->steering_angle) > params->steering_angle_limit) {
        return RC_ERR_STATE;
    }
    return RC_OK;
}

rc_status rc_validate_command(const rc_vehicle_params *params, const rc_command *command)
{
    if (command == NULL) {
        return RC_ERR_NULL;
    }
    if (!rc_command_finite(command)) {
        return RC_ERR_NONFINITE;
    }
    if (rc_abs(command->target_steering_angle) > params->steering_angle_limit) {
        return RC_ERR_RANGE;
    }
    if (rc_abs(command->target_acceleration) > params->a_max) {
        return RC_ERR_RANGE;
    }
    return RC_OK;
}

rc_status rc_preset_default(rc_vehicle_params *out)
{
    if (out == NULL) {
        return RC_ERR_NULL;
    }
    out->mu = 1.0489;
    out->c_front = 4.718;
    out->c_rear = 5.4562;
    out->lf = 0.15875;
    out->lr = 0.17145;
    out->h = 0.074;
    out->mass = 3.74;
    out->yaw_inertia = 0.04712;
    out->steering_angle_limit = 0.4189;
    out->steering_rate_limit = 3.2;
    out->v_switch = 7.319;
    out->a_max = 9.51;
    out->v_min = -5.0;
    out->v_max = 20.0;
    out->width = 0.31;
    out->length = 0.58;
    out->gravity = 9.81;
    return RC_OK;
}

rc_status rc_preset_touring(rc_vehicle_params *out)
{
    if (out == NULL) {
        return RC_ERR_NULL;
    }
    /* Heavier, longer wheelbase, understeer-biased, less power. */
    out->mu = 0.96;
    out->c_front = 3.55;
    out->c_rear = 6.10;
    out->lf = 0.190;
    out->lr = 0.210;
    out->h = 0.082;
    out->mass = 6.20;
    out->yaw_inertia = 0.112;
    out->steering_angle_limit = 0.38;
    out->steering_rate_limit = 2.4;
    out->v_switch = 6.0;
    out->a_max = 6.40;
    out->v_min = -4.0;
    out->v_max = 16.0;
    out->width = 0.34;
    out->length = 0.70;
    out->gravity = 9.81;
    return RC_OK;
}

rc_status rc_preset_sprint(rc_vehicle_params *out)
{
    if (out == NULL) {
        return RC_ERR_NULL;
    }
    /* Lighter, shorter wheelbase, nearly neutral and still the liveliest preset. */
    out->mu = 1.18;
    out->c_front = 5.50;
    out->c_rear = 5.45;
    out->lf = 0.128;
    out->lr = 0.142;
    out->h = 0.062;
    out->mass = 2.90;
    out->yaw_inertia = 0.0285;
    out->steering_angle_limit = 0.45;
    out->steering_rate_limit = 3.8;
    out->v_switch = 8.4;
    out->a_max = 12.2;
    out->v_min = -6.0;
    out->v_max = 24.0;
    out->width = 0.28;
    out->length = 0.50;
    out->gravity = 9.81;
    return RC_OK;
}

const char *rc_core_version(void)
{
    return "0.2.0";
}
