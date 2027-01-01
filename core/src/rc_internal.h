/* SPDX-License-Identifier: MIT */
#ifndef RC_INTERNAL_H
#define RC_INTERNAL_H

#include "race_core.h"

#include <stdint.h>
#include <string.h>

int rc_isfinite(double x);
int rc_state_finite(const rc_vehicle_state *state);
int rc_command_finite(const rc_command *command);
uint64_t rc_double_bits(double x);
double rc_clamp(double x, double lo, double hi);
double rc_abs(double x);
double rc_hypot(double x, double y);
double rc_dot(double ax, double ay, double bx, double by);
double rc_cross(double ax, double ay, double bx, double by);
int rc_next_index(int i, int n);
int rc_prev_index(int i, int n);

rc_status rc_params_validate_state(const rc_vehicle_params *params,
                                   const rc_vehicle_state *state);
rc_status rc_validate_command(const rc_vehicle_params *params,
                              const rc_command *command);

void rc_deriv(const rc_vehicle_params *params,
              const rc_vehicle_state *state,
              const rc_command *command,
              rc_vehicle_state *deriv_out,
              rc_vehicle_forces *forces_out);

typedef struct rc_body {
    double cx;
    double cy;
    double yaw;
    double fx;
    double fy;
    double lx;
    double ly;
    double half_l;
    double half_w;
    double corner_x[4];
    double corner_y[4];
} rc_body;

typedef struct rc_manifold_point {
    double x;
    double y;
    double depth;
} rc_manifold_point;

typedef struct rc_manifold {
    int car_a;
    int car_b;
    int wall_side;
    int wall_seg;
    int count;
    double nx;
    double ny;
    rc_manifold_point point[2];
} rc_manifold;

void rc_body_build(const rc_vehicle_params *params, const rc_vehicle_state *state, rc_body *body);
int rc_detect_car_car(const rc_body *a, const rc_body *b, rc_manifold *out);
int rc_detect_car_wall(const rc_track *track, const rc_body *body, int skip, rc_manifold *out,
                       int cap);
void rc_contact_to_world(rc_vehicle_state *state, double *wx, double *wy);
void rc_contact_to_body(rc_vehicle_state *state, double wx, double wy);
enum { RC_MAX_WALL_EVENTS = 48 };

typedef struct rc_impulse_log {
    double pair_jn[RC_MAX_CARS][RC_MAX_CARS];
    double pair_ix[RC_MAX_CARS][RC_MAX_CARS];
    double pair_iy[RC_MAX_CARS][RC_MAX_CARS];
    double pair_wx[RC_MAX_CARS][RC_MAX_CARS];
    double pair_wy[RC_MAX_CARS][RC_MAX_CARS];
    int wall_count;
    int wall_car[RC_MAX_WALL_EVENTS];
    int wall_side[RC_MAX_WALL_EVENTS];
    int wall_seg[RC_MAX_WALL_EVENTS];
    double wall_jn[RC_MAX_WALL_EVENTS];
    double wall_ix[RC_MAX_WALL_EVENTS];
    double wall_iy[RC_MAX_WALL_EVENTS];
    double wall_wx[RC_MAX_WALL_EVENTS];
    double wall_wy[RC_MAX_WALL_EVENTS];
} rc_impulse_log;

int rc_contact_solve_velocity(const rc_vehicle_params *params,
                              rc_vehicle_state *states,
                              int car_count,
                              const rc_track *track,
                              const rc_contact_params *contact,
                              int *rounds_out,
                              rc_impulse_log *log);
void rc_front_middle(const rc_vehicle_params *params,
                     const rc_vehicle_state *state,
                     double *x,
                     double *y);
rc_status rc_race_tick_events(rc_race *race, rc_event *events, int event_cap, int *event_count);
int rc_contact_solve_position(const rc_vehicle_params *params,
                              rc_vehicle_state *states,
                              int car_count,
                              const rc_track *track,
                              int *passes_out);
rc_status rc_race_tick(rc_race *race);
double rc_contact_max_depth(const rc_vehicle_params *params,
                            const rc_vehicle_state *states,
                            int car_count,
                            const rc_track *track);

#endif /* RC_INTERNAL_H */
