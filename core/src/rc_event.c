/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

#include "rcm_math.h"

void rc_front_middle(const rc_vehicle_params *params,
                     const rc_vehicle_state *state,
                     double *x,
                     double *y)
{
    double dist = 0.5 * (params->lf - params->lr) + 0.5 * params->length;
    *x = state->x + dist * rcm_cos(state->yaw);
    *y = state->y + dist * rcm_sin(state->yaw);
}

static void rc_event_clear(rc_event *event)
{
    memset(event, 0, sizeof(*event)); /* NOLINT(clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling): clears one event of known size; Annex K is unavailable */
}

static int rc_push_event(rc_event *events, int event_cap, int *count, const rc_event *event)
{
    if (events == NULL) {
        *count += 1;
        return 1;
    }
    if (*count >= event_cap) {
        return 0;
    }
    events[*count] = *event;
    *count += 1;
    return 1;
}

static int rc_emit_contacts(const rc_impulse_log *log,
                            int tick,
                            rc_event *events,
                            int event_cap,
                            int *count)
{
    int i;
    int j;
    for (i = 0; i < RC_MAX_CARS; ++i) {
        for (j = i + 1; j < RC_MAX_CARS; ++j) {
            double impulse = rc_hypot(log->pair_ix[i][j], log->pair_iy[i][j]);
            if (impulse > 0.0 && log->pair_jn[i][j] > 0.0) {
                rc_event event;
                rc_event_clear(&event);
                event.type = RC_EVENT_CAR_CONTACT;
                event.tick = tick;
                event.fraction = 1.0;
                event.car_a = i;
                event.car_b = j;
                event.impulse = impulse;
                event.x = log->pair_wx[i][j] / log->pair_jn[i][j];
                event.y = log->pair_wy[i][j] / log->pair_jn[i][j];
                if (!rc_push_event(events, event_cap, count, &event)) {
                    return 0;
                }
            }
        }
    }
    {
        int order[RC_MAX_WALL_EVENTS];
        int n = log->wall_count;
        for (i = 0; i < n; ++i) {
            order[i] = i;
        }
        for (i = 1; i < n; ++i) {
            int key = order[i];
            int slot = i;
            while (slot > 0) {
                int prev = order[slot - 1];
                int after = 0;
                if (log->wall_car[prev] > log->wall_car[key] ||
                    (log->wall_car[prev] == log->wall_car[key] &&
                     log->wall_side[prev] > log->wall_side[key]) ||
                    (log->wall_car[prev] == log->wall_car[key] &&
                     log->wall_side[prev] == log->wall_side[key] &&
                     log->wall_seg[prev] > log->wall_seg[key])) {
                    after = 1;
                }
                if (!after) {
                    break;
                }
                order[slot] = prev;
                slot -= 1;
            }
            order[slot] = key;
        }
        for (i = 0; i < n; ++i) {
            int k = order[i];
            double impulse = rc_hypot(log->wall_ix[k], log->wall_iy[k]);
            if (impulse > 0.0 && log->wall_jn[k] > 0.0) {
                rc_event event;
                rc_event_clear(&event);
                event.type = RC_EVENT_WALL_CONTACT;
                event.tick = tick;
                event.fraction = 1.0;
                event.car_a = log->wall_car[k];
                event.wall_side = log->wall_side[k];
                event.wall_seg = log->wall_seg[k];
                event.impulse = impulse;
                event.x = log->wall_wx[k] / log->wall_jn[k];
                event.y = log->wall_wy[k] / log->wall_jn[k];
                if (!rc_push_event(events, event_cap, count, &event)) {
                    return 0;
                }
            }
        }
    }
    return 1;
}

static int rc_line_cross(const rc_track *track,
                         int line_index,
                         rc_vec2 from,
                         rc_vec2 to,
                         double *fraction_out,
                         rc_vec2 *hit_out,
                         int *direction_out)
{
    int point = track->line[line_index];
    rc_vec2 dir = rc_vec(track->dir_x[point], track->dir_y[point]);
    rc_vec2 origin = rc_vec(track->point[point].x, track->point[point].y);
    double side0 = rc_vec_dot(rc_vec_sub(from, origin), dir);
    double side1 = rc_vec_dot(rc_vec_sub(to, origin), dir);
    double t;
    rc_vec2 hit;
    rc_vec2 across;
    double len;
    double u;
    int direction;

    if (side0 < 0.0 && side1 >= 0.0) {
        direction = 1;
    } else if (side0 >= 0.0 && side1 < 0.0) {
        direction = -1;
    } else {
        return 0;
    }
    if (side0 == side1) {
        t = 0.0;
    } else {
        t = -side0 / (side1 - side0);
    }
    if (t < 0.0) {
        t = 0.0;
    }
    if (t > 1.0) {
        t = 1.0;
    }
    hit = rc_vec_add(from, rc_vec_scale(rc_vec_sub(to, from), t));
    across = rc_vec(track->left_x[point] - track->right_x[point],
                    track->left_y[point] - track->right_y[point]);
    len = rc_vec_len(across);
    if (!(len > 0.0)) {
        return 0;
    }
    u = rc_vec_dot(rc_vec_sub(hit, rc_vec(track->right_x[point], track->right_y[point])),
                   rc_vec_scale(across, 1.0 / len));
    if (u < -RC_CONTACT_DEPTH_MAX || u > len + RC_CONTACT_DEPTH_MAX) {
        return 0;
    }
    *fraction_out = t;
    *hit_out = hit;
    *direction_out = direction;
    return 1;
}

static int rc_emit_lines(const rc_race *race,
                         const rc_vehicle_state *after,
                         int tick,
                         rc_event *events,
                         int event_cap,
                         int *count)
{
    int car;
    for (car = 0; car < race->car_count; ++car) {
        double x1;
        double y1;
        int line;
        rc_front_middle(&race->params[car], &after[car], &x1, &y1);
        for (line = 0; line < race->track->line_count; ++line) {
            double fraction;
            rc_vec2 hit;
            int direction;
            if (rc_line_cross(race->track, line, rc_vec(race->front_x[car], race->front_y[car]),
                              rc_vec(x1, y1), &fraction, &hit, &direction)) {
                rc_event event;
                rc_event_clear(&event);
                event.type = RC_EVENT_LINE_CROSSED;
                event.tick = tick;
                event.fraction = fraction;
                event.car_a = car;
                event.line = line;
                event.direction = direction;
                event.x = hit.x;
                event.y = hit.y;
                if (!rc_push_event(events, event_cap, count, &event)) {
                    return 0;
                }
            }
        }
    }
    return 1;
}

rc_status rc_race_tick_events(rc_race *race, rc_event *events, int event_cap, int *event_count)
{
    rc_vehicle_state staged[RC_MAX_CARS];
    rc_impulse_log log;
    int car;
    int tick = race->tick;
    int produced = 0;

    if (race->tick < 0) {
        return RC_ERR_STATE;
    }
    if (race->tick > 2147483646) {
        return RC_ERR_RANGE;
    }
    for (car = 0; car < race->car_count; ++car) {
        staged[car] = race->state[car];
        {
            rc_status st = rc_vehicle_step(&race->params[car], &race->command[car], &staged[car]);
            if (st != RC_OK) {
                return st;
            }
        }
    }
    rc_contact_resolve(race->params, staged, race->car_count, race->track, &race->contact, &log);
    for (car = 0; car < race->car_count; ++car) {
        if (!rc_state_finite(&staged[car])) {
            return RC_ERR_STATE;
        }
        if (rc_hypot(staged[car].vx, staged[car].vy) > RC_SPEED_MAX) {
            return RC_ERR_STATE;
        }
    }
    if (event_count != NULL) {
        produced = *event_count;
    }
    if (!rc_emit_contacts(&log, tick, events, event_cap, &produced) ||
        !rc_emit_lines(race, staged, tick, events, event_cap, &produced)) {
        return RC_ERR_BUFFER;
    }
    for (car = 0; car < race->car_count; ++car) {
        race->state[car] = staged[car];
        rc_front_middle(&race->params[car], &race->state[car], &race->front_x[car],
                        &race->front_y[car]);
    }
    race->tick += 1;
    if (event_count != NULL) {
        *event_count = produced;
    }
    return RC_OK;
}

rc_status rc_race_tick(rc_race *race)
{
    return rc_race_tick_events(race, NULL, 0, NULL);
}
