/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

static int rc_start_pose_ok(const rc_track *track,
                            const rc_vehicle_params *params,
                            const rc_vehicle_state *states,
                            int car_count)
{
    int i;
    int j;
    rc_body bodies[RC_MAX_CARS];

    for (i = 0; i < car_count; ++i) {
        int seg;
        double s;
        double off;
        rc_manifold wall[8];
        if (rc_track_locate(track, states[i].x, states[i].y, &seg, &s, &off) != RC_OK) {
            return 0;
        }
        rc_body_build(&params[i], &states[i], &bodies[i]);
        if (rc_detect_car_wall(track, &bodies[i], 1, wall, 8) > 0) {
            return 0;
        }
    }
    for (i = 0; i < car_count; ++i) {
        for (j = i + 1; j < car_count; ++j) {
            rc_manifold man;
            if (rc_detect_car_car(&bodies[i], &bodies[j], &man)) {
                return 0;
            }
        }
    }
    return 1;
}

rc_status rc_race_init(rc_race *race,
                       const rc_vehicle_params *params,
                       int param_count,
                       const rc_vehicle_state *states,
                       int state_count,
                       const rc_track *track,
                       const rc_contact_params *contact)
{
    rc_status st;
    int i;

    if (race == NULL || params == NULL || states == NULL || track == NULL || contact == NULL) {
        return RC_ERR_NULL;
    }
    if (param_count != state_count) {
        return RC_ERR_COUNT;
    }
    if (param_count < 1 || param_count > RC_MAX_CARS) {
        return RC_ERR_RANGE;
    }
    st = rc_selftest();
    if (st != RC_OK) {
        return st;
    }
    st = rc_contact_validate(contact);
    if (st != RC_OK) {
        return st;
    }
    if (track->point_count < RC_TRACK_MIN_POINTS || track->point_count > RC_TRACK_MAX_POINTS) {
        return RC_ERR_TRACK;
    }

    for (i = 0; i < param_count; ++i) {
        st = rc_params_validate_state(&params[i], &states[i]);
        if (st != RC_OK) {
            return st;
        }
    }
    if (!rc_start_pose_ok(track, params, states, param_count)) {
        return RC_ERR_STATE;
    }

    *race = (rc_race){0};
    race->car_count = param_count;
    race->tick = 0;
    race->track = track;
    race->contact = *contact;
    for (i = 0; i < param_count; ++i) {
        race->params[i] = params[i];
        race->state[i] = states[i];
        race->command[i].target_steering_angle = 0.0;
        race->command[i].target_acceleration = 0.0;
    }
    return RC_OK;
}

rc_status rc_race_set_commands(rc_race *race, const rc_command *commands, int command_count)
{
    int i;
    rc_command staged[RC_MAX_CARS];

    if (race == NULL || commands == NULL) {
        return RC_ERR_NULL;
    }
    if (command_count != race->car_count) {
        return RC_ERR_COUNT;
    }
    if (race->car_count < 1 || race->car_count > RC_MAX_CARS) {
        return RC_ERR_RANGE;
    }
    for (i = 0; i < command_count; ++i) {
        rc_status st = rc_validate_command(&race->params[i], &commands[i]);
        if (st != RC_OK) {
            return st;
        }
        staged[i] = commands[i];
    }
    for (i = 0; i < command_count; ++i) {
        race->command[i] = staged[i];
    }
    return RC_OK;
}

rc_status rc_race_tick(rc_race *race)
{
    rc_vehicle_state staged[RC_MAX_CARS];
    int car;
    int rounds = 0;
    int passes = 0;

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
    rc_contact_solve_velocity(race->params, staged, race->car_count, race->track, &race->contact,
                              &rounds);
    rc_contact_solve_position(race->params, staged, race->car_count, race->track, &passes);
    for (car = 0; car < race->car_count; ++car) {
        if (!rc_state_finite(&staged[car])) {
            return RC_ERR_STATE;
        }
        if (rc_hypot(staged[car].vx, staged[car].vy) > RC_SPEED_MAX) {
            return RC_ERR_STATE;
        }
    }
    for (car = 0; car < race->car_count; ++car) {
        race->state[car] = staged[car];
    }
    race->tick += 1;
    (void)rounds;
    (void)passes;
    return RC_OK;
}

rc_status rc_race_step(rc_race *race)
{
    rc_race staged;
    int step;

    if (race == NULL) {
        return RC_ERR_NULL;
    }
    if (race->car_count < 1 || race->car_count > RC_MAX_CARS) {
        return RC_ERR_RANGE;
    }
    if (race->tick < 0) {
        return RC_ERR_STATE;
    }
    if (race->tick > 2147483647 - RC_PHYSICS_STEPS_PER_DRIVER) {
        return RC_ERR_RANGE;
    }
    if (race->track == NULL) {
        return RC_ERR_STATE;
    }

    staged = *race;
    for (step = 0; step < RC_PHYSICS_STEPS_PER_DRIVER; ++step) {
        rc_status st = rc_race_tick(&staged);
        if (st != RC_OK) {
            return st;
        }
    }
    *race = staged;
    return RC_OK;
}
