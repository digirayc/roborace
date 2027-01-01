/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

#include "rcm_math.h"

static const double RC_BLEND_LO = 0.5;
static const double RC_BLEND_HI = 1.5;
static const double RC_KS_RELAX = 20.0;

static double rc_speed(const rc_vehicle_state *state)
{
    return rcm_sqrt(rc_length_sq(state->vx, state->vy));
}

static double rc_blend_weight(double speed)
{
    if (speed <= RC_BLEND_LO) {
        return 0.0;
    }
    if (speed >= RC_BLEND_HI) {
        return 1.0;
    }
    {
        double t = (speed - RC_BLEND_LO) / (RC_BLEND_HI - RC_BLEND_LO);
        return t * t * (3.0 - 2.0 * t);
    }
}

static int rc_command_drives(double vx, double accel)
{
    if (accel == 0.0) {
        return 0;
    }
    if (vx == 0.0) {
        return 1;
    }
    return (vx > 0.0 && accel > 0.0) || (vx < 0.0 && accel < 0.0);
}

static int rc_command_brakes(double vx, double accel)
{
    return (vx != 0.0) && (accel != 0.0) && !rc_command_drives(vx, accel);
}

static double rc_limit_accel(const rc_vehicle_params *params,
                             const rc_vehicle_state *state,
                             double accel)
{
    double speed = rc_abs(state->vx);

    if ((state->vx <= params->v_min && accel <= 0.0) ||
        (state->vx >= params->v_max && accel >= 0.0)) {
        return 0.0;
    }
    if (accel < -params->a_max) {
        accel = -params->a_max;
    }
    if (accel > params->a_max) {
        accel = params->a_max;
    }
    if (rc_command_drives(state->vx, accel) && speed > params->v_switch) {
        double drive_cap = params->a_max * params->v_switch / speed;
        if (accel > drive_cap) {
            accel = drive_cap;
        }
        if (accel < -drive_cap) {
            accel = -drive_cap;
        }
    }
    return accel;
}

static double rc_steering_rate(const rc_vehicle_params *params,
                               const rc_vehicle_state *state,
                               const rc_command *command)
{
    double err = command->target_steering_angle - state->steering_angle;
    double rate = err / RC_PHYSICS_DT;
    rate = rc_clamp(rate, -params->steering_rate_limit, params->steering_rate_limit);
    if (state->steering_angle >= params->steering_angle_limit && rate > 0.0) {
        return 0.0;
    }
    if (state->steering_angle <= -params->steering_angle_limit && rate < 0.0) {
        return 0.0;
    }
    return rate;
}

static double rc_keep_axle_load(const rc_vehicle_params *params, double ax)
{
    if (params->h <= 0.0) {
        return ax;
    }
    if (ax > params->gravity * params->lr / params->h) {
        ax = params->gravity * params->lr / params->h;
    }
    if (ax < -params->gravity * params->lf / params->h) {
        ax = -params->gravity * params->lf / params->h;
    }
    return ax;
}

static double rc_achieved_long_accel(const rc_vehicle_params *params,
                                     const rc_vehicle_state *state,
                                     double ax_cmd)
{
    double wheelbase = params->lf + params->lr;
    double ax = ax_cmd;
    double grip;

    if (ax_cmd == 0.0) {
        return 0.0;
    }
    if (rc_command_drives(state->vx, ax_cmd)) {
        if (ax_cmd > 0.0) {
            double den = wheelbase - params->mu * params->h;
            grip = (den > 0.0) ? (params->mu * params->gravity * params->lf / den) : 0.0;
            if (ax > grip) {
                ax = grip;
            }
        } else {
            double den = wheelbase + params->mu * params->h;
            grip = -params->mu * params->gravity * params->lf / den;
            if (ax < grip) {
                ax = grip;
            }
        }
    } else if (rc_command_brakes(state->vx, ax_cmd)) {
        grip = params->mu * params->gravity;
        if (ax > grip) {
            ax = grip;
        }
        if (ax < -grip) {
            ax = -grip;
        }
    }
    return rc_keep_axle_load(params, ax);
}

static void rc_axle_loads(const rc_vehicle_params *params,
                          double ax,
                          rc_vehicle_forces *forces)
{
    double wheelbase = params->lf + params->lr;
    double load_transfer = params->mass * ax * params->h / wheelbase;
    forces->front.fz = params->mass * params->gravity * params->lr / wheelbase - load_transfer;
    forces->rear.fz = params->mass * params->gravity * params->lf / wheelbase + load_transfer;
    if (forces->front.fz < 0.0) {
        forces->front.fz = 0.0;
    }
    if (forces->rear.fz < 0.0) {
        forces->rear.fz = 0.0;
    }
}

static void rc_split_fx(const rc_vehicle_params *params,
                        const rc_vehicle_state *state,
                        double ax,
                        rc_vehicle_forces *forces)
{
    double demand = params->mass * ax;
    double load_sum = forces->front.fz + forces->rear.fz;

    if (rc_command_drives(state->vx, ax)) {
        forces->front.fx = 0.0;
        forces->rear.fx = demand;
    } else if (rc_command_brakes(state->vx, ax) && load_sum > 0.0) {
        forces->front.fx = demand * (forces->front.fz / load_sum);
        forces->rear.fx = demand * (forces->rear.fz / load_sum);
    } else {
        forces->front.fx = 0.0;
        forces->rear.fx = 0.0;
    }
}

static double rc_limit_fx(double fx, double fz, double mu)
{
    double cap = mu * fz;
    return rc_clamp(fx, -cap, cap);
}

static double rc_slip_angle(double v_lat, double v_long)
{
    return rcm_atan2(v_lat, rc_abs(v_long));
}

static void rc_apply_lateral(rc_axle_force *axle, double mu, double stiffness, double slip)
{
    double grip = mu * axle->fz;
    double remain = grip * grip - axle->fx * axle->fx;

    axle->fy_max = 0.0;
    axle->fy = 0.0;
    if (remain > 0.0) {
        axle->fy_max = rcm_sqrt(remain);
    }
    if (axle->fy_max == 0.0) {
        return;
    }
    axle->fy = -axle->fy_max * rcm_tanh(mu * axle->fz * stiffness * slip / axle->fy_max);
}

static void rc_zero_forces(rc_vehicle_forces *forces)
{
    *forces = (rc_vehicle_forces){0};
}

void rc_deriv(const rc_vehicle_params *params,
              const rc_vehicle_state *state,
              const rc_command *command,
              rc_vehicle_state *deriv_out,
              rc_vehicle_forces *forces_out)
{
    rc_vehicle_forces forces;
    double ax_cmd;
    double ax_tyre;
    double steer_rate;
    double speed;
    double blend;
    double wheelbase = params->lf + params->lr;
    double cos_yaw = rcm_cos(state->yaw);
    double sin_yaw = rcm_sin(state->yaw);
    double cos_delta = rcm_cos(state->steering_angle);
    double sin_delta = rcm_sin(state->steering_angle);
    double vy_dot_ks;
    double yaw_accel_ks;
    double vx_dot_dyn;
    double vy_dot_dyn;
    double yaw_accel_dyn;
    double fx_body_f;
    double fy_body_f;
    double v_long_f;
    double v_lat_f;
    double v_long_wheel;
    double v_lat_wheel;
    double alpha_f;
    double alpha_r;

    rc_zero_forces(&forces);
    ax_cmd = rc_limit_accel(params, state, command->target_acceleration);
    steer_rate = rc_steering_rate(params, state, command);
    speed = rc_speed(state);
    blend = rc_blend_weight(speed);
    ax_tyre = rc_achieved_long_accel(params, state, ax_cmd);
    rc_axle_loads(params, ax_tyre, &forces);
    rc_split_fx(params, state, ax_tyre, &forces);
    forces.front.fx = rc_limit_fx(forces.front.fx, forces.front.fz, params->mu);
    forces.rear.fx = rc_limit_fx(forces.rear.fx, forces.rear.fz, params->mu);

    {
        double tan_delta = rcm_tan(state->steering_angle);
        double yaw_rate_ks = state->vx * tan_delta / wheelbase;
        double vy_ks = yaw_rate_ks * params->lr;
        vy_dot_ks = RC_KS_RELAX * (vy_ks - state->vy);
        yaw_accel_ks = RC_KS_RELAX * (yaw_rate_ks - state->yaw_rate);
    }

    v_long_f = state->vx;
    v_lat_f = state->vy + params->lf * state->yaw_rate;
    v_long_wheel = v_long_f * cos_delta + v_lat_f * sin_delta;
    v_lat_wheel = -v_long_f * sin_delta + v_lat_f * cos_delta;
    alpha_f = rc_slip_angle(v_lat_wheel, v_long_wheel);
    alpha_r = rc_slip_angle(state->vy - params->lr * state->yaw_rate, state->vx);
    rc_apply_lateral(&forces.front, params->mu, params->c_front, alpha_f);
    rc_apply_lateral(&forces.rear, params->mu, params->c_rear, alpha_r);
    fx_body_f = forces.front.fx * cos_delta - forces.front.fy * sin_delta;
    fy_body_f = forces.front.fx * sin_delta + forces.front.fy * cos_delta;
    vx_dot_dyn = (fx_body_f + forces.rear.fx) / params->mass + state->vy * state->yaw_rate;
    vy_dot_dyn = (fy_body_f + forces.rear.fy) / params->mass - state->vx * state->yaw_rate;
    yaw_accel_dyn = (params->lf * fy_body_f - params->lr * forces.rear.fy) / params->yaw_inertia;

    forces.steering_rate = steer_rate;
    forces.blend = blend;
    forces.ax_cmd = ax_cmd;
    forces.ax = (fx_body_f + forces.rear.fx) / params->mass;
    forces.ay = (1.0 - blend) * vy_dot_ks + blend * (vy_dot_dyn + state->vx * state->yaw_rate);
    forces.yaw_accel = (1.0 - blend) * yaw_accel_ks + blend * yaw_accel_dyn;

    deriv_out->x = state->vx * cos_yaw - state->vy * sin_yaw;
    deriv_out->y = state->vx * sin_yaw + state->vy * cos_yaw;
    deriv_out->yaw = state->yaw_rate;
    deriv_out->vx = vx_dot_dyn;
    deriv_out->vy = (1.0 - blend) * vy_dot_ks + blend * vy_dot_dyn;
    deriv_out->yaw_rate = forces.yaw_accel;
    deriv_out->steering_angle = steer_rate;

    if (forces_out != NULL) {
        *forces_out = forces;
    }
}

rc_status rc_vehicle_eval(const rc_vehicle_params *params,
                          const rc_vehicle_state *state,
                          const rc_command *command,
                          rc_vehicle_forces *forces_out)
{
    rc_vehicle_state deriv;
    rc_status st = rc_params_validate_state(params, state);
    if (st != RC_OK) {
        return st;
    }
    if (forces_out == NULL) {
        return RC_ERR_NULL;
    }
    st = rc_validate_command(params, command);
    if (st != RC_OK) {
        return st;
    }
    rc_deriv(params, state, command, &deriv, forces_out);
    return RC_OK;
}

static void rc_state_axpy(rc_vehicle_state *out,
                          const rc_vehicle_state *base,
                          const rc_vehicle_state *deriv,
                          double scale)
{
    out->x = base->x + scale * deriv->x;
    out->y = base->y + scale * deriv->y;
    out->yaw = base->yaw + scale * deriv->yaw;
    out->vx = base->vx + scale * deriv->vx;
    out->vy = base->vy + scale * deriv->vy;
    out->yaw_rate = base->yaw_rate + scale * deriv->yaw_rate;
    out->steering_angle = base->steering_angle + scale * deriv->steering_angle;
}

rc_status rc_vehicle_step(const rc_vehicle_params *params,
                          const rc_command *command,
                          rc_vehicle_state *state)
{
    rc_vehicle_state k1;
    rc_vehicle_state k2;
    rc_vehicle_state k3;
    rc_vehicle_state k4;
    rc_vehicle_state tmp;
    rc_vehicle_state next;
    rc_status st;
    double dt = RC_PHYSICS_DT;

    st = rc_params_validate_state(params, state);
    if (st != RC_OK) {
        return st;
    }
    st = rc_validate_command(params, command);
    if (st != RC_OK) {
        return st;
    }

    rc_deriv(params, state, command, &k1, NULL);
    rc_state_axpy(&tmp, state, &k1, 0.5 * dt);
    rc_deriv(params, &tmp, command, &k2, NULL);
    rc_state_axpy(&tmp, state, &k2, 0.5 * dt);
    rc_deriv(params, &tmp, command, &k3, NULL);
    rc_state_axpy(&tmp, state, &k3, dt);
    rc_deriv(params, &tmp, command, &k4, NULL);

    next.x = state->x + (dt / 6.0) * (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x);
    next.y = state->y + (dt / 6.0) * (k1.y + 2.0 * k2.y + 2.0 * k3.y + k4.y);
    next.yaw = state->yaw + (dt / 6.0) * (k1.yaw + 2.0 * k2.yaw + 2.0 * k3.yaw + k4.yaw);
    next.vx = state->vx + (dt / 6.0) * (k1.vx + 2.0 * k2.vx + 2.0 * k3.vx + k4.vx);
    next.vy = state->vy + (dt / 6.0) * (k1.vy + 2.0 * k2.vy + 2.0 * k3.vy + k4.vy);
    next.yaw_rate =
        state->yaw_rate +
        (dt / 6.0) * (k1.yaw_rate + 2.0 * k2.yaw_rate + 2.0 * k3.yaw_rate + k4.yaw_rate);
    next.steering_angle =
        state->steering_angle +
        (dt / 6.0) * (k1.steering_angle + 2.0 * k2.steering_angle + 2.0 * k3.steering_angle +
                      k4.steering_angle);

    next.steering_angle =
        rc_clamp(next.steering_angle, -params->steering_angle_limit, params->steering_angle_limit);
    if (next.vx > params->v_max) {
        next.vx = params->v_max;
    }
    if (next.vx < params->v_min) {
        next.vx = params->v_min;
    }

    if (!rc_state_finite(&next)) {
        return RC_ERR_STATE;
    }
    *state = next;
    return RC_OK;
}
