/* SPDX-License-Identifier: MIT */
#ifndef RC_INTERNAL_H
#define RC_INTERNAL_H

#include "race_core.h"

#include <stdint.h>
#include <string.h>

#if defined(__GNUC__) || defined(__clang__)
#define RC_INLINE static inline __attribute__((always_inline))
#else
#define RC_INLINE static inline
#endif

int rc_isfinite(double x);
int rc_state_finite(const rc_vehicle_state *state);
int rc_command_finite(const rc_command *command);
uint64_t rc_double_bits(double x);
double rc_clamp(double x, double lo, double hi);
RC_INLINE double rc_abs(double x)
{
    return (x < 0.0) ? -x : x;
}

double rc_hypot(double x, double y);

RC_INLINE double rc_dot(double ax, double ay, double bx, double by)
{
    return ax * bx + ay * by;
}

RC_INLINE double rc_cross(double ax, double ay, double bx, double by)
{
    return ax * by - ay * bx;
}

RC_INLINE int rc_next_index(int i, int n)
{
    int j = i + 1;
    if (j == n) {
        return 0;
    }
    return j;
}

RC_INLINE int rc_prev_index(int i, int n)
{
    if (i == 0) {
        return n - 1;
    }
    return i - 1;
}

typedef struct rc_vec2 {
    double x;
    double y;
} rc_vec2;

RC_INLINE rc_vec2 rc_vec(double x, double y)
{
    rc_vec2 v;
    v.x = x;
    v.y = y;
    return v;
}

RC_INLINE rc_vec2 rc_vec_add(rc_vec2 a, rc_vec2 b)
{
    return rc_vec(a.x + b.x, a.y + b.y);
}

RC_INLINE rc_vec2 rc_vec_sub(rc_vec2 a, rc_vec2 b)
{
    return rc_vec(a.x - b.x, a.y - b.y);
}

RC_INLINE rc_vec2 rc_vec_scale(rc_vec2 a, double s)
{
    return rc_vec(a.x * s, a.y * s);
}

RC_INLINE double rc_vec_dot(rc_vec2 a, rc_vec2 b)
{
    return a.x * b.x + a.y * b.y;
}

RC_INLINE double rc_vec_cross(rc_vec2 a, rc_vec2 b)
{
    return a.x * b.y - a.y * b.x;
}

RC_INLINE double rc_vec_len(rc_vec2 a)
{
    return rc_hypot(a.x, a.y);
}

rc_status rc_params_validate_state(const rc_vehicle_params *params,
                                   const rc_vehicle_state *state);
rc_status rc_validate_command(const rc_vehicle_params *params,
                              const rc_command *command);

void rc_deriv(const rc_vehicle_params *params,
              const rc_vehicle_state *state,
              const rc_command *command,
              rc_vehicle_state *deriv_out,
              rc_vehicle_forces *forces_out);

typedef struct rc_wall_ref {
    int side;
    int index;
} rc_wall_ref;

RC_INLINE int rc_boxes_overlap(rc_wall_box a, rc_wall_box b)
{
    return a.min_x <= b.max_x && b.min_x <= a.max_x && a.min_y <= b.max_y && b.min_y <= a.max_y;
}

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
int rc_wall_solid_side(const rc_track *track, rc_wall_ref ref, int end, rc_vec2 p, rc_vec2 q);
int rc_wall_point_solid(const rc_track *track, rc_vec2 p);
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

void rc_contact_solve_velocity(const rc_vehicle_params *params,
                               rc_vehicle_state *states,
                               int car_count,
                               const rc_track *track,
                               const rc_contact_params *contact,
                               int *rounds_out,
                               rc_impulse_log *log);
rc_vec2 rc_front_middle(const rc_vehicle_params *params, const rc_vehicle_state *state);
rc_status rc_race_tick_events(rc_race *race, rc_event *events, int event_cap, int *event_count);
void rc_contact_solve_position(const rc_vehicle_params *params,
                               rc_vehicle_state *states,
                               int car_count,
                               const rc_track *track,
                               int *passes_out);
typedef struct rc_solve_stats {
    int rounds;
    int passes;
} rc_solve_stats;

void rc_contact_resolve(const rc_vehicle_params *params,
                        rc_vehicle_state *states,
                        int car_count,
                        const rc_track *track,
                        const rc_contact_params *contact,
                        rc_impulse_log *log,
                        rc_solve_stats *stats);
rc_status rc_race_tick(rc_race *race);
double rc_contact_max_depth(const rc_vehicle_params *params,
                            const rc_vehicle_state *states,
                            int car_count,
                            const rc_track *track);

#endif /* RC_INTERNAL_H */
