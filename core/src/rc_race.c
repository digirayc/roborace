/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

rc_status rc_race_init(rc_race *race,
                       const rc_vehicle_params *params,
                       int param_count,
                       const rc_vehicle_state *states,
                       int state_count)
{
    rc_status st;
    int i;

    if (race == NULL || params == NULL || states == NULL) {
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

    for (i = 0; i < param_count; ++i) {
        st = rc_params_validate_state(&params[i], &states[i]);
        if (st != RC_OK) {
            return st;
        }
    }

    *race = (rc_race){0};
    race->car_count = param_count;
    race->tick = 0;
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

rc_status rc_race_step(rc_race *race)
{
    int car;
    int step;
    rc_vehicle_state staged[RC_MAX_CARS];
    int next_tick;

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

    for (car = 0; car < race->car_count; ++car) {
        staged[car] = race->state[car];
        for (step = 0; step < RC_PHYSICS_STEPS_PER_DRIVER; ++step) {
            rc_status st = rc_vehicle_step(&race->params[car], &race->command[car], &staged[car]);
            if (st != RC_OK) {
                return st;
            }
        }
    }

    next_tick = race->tick + RC_PHYSICS_STEPS_PER_DRIVER;
    for (car = 0; car < race->car_count; ++car) {
        race->state[car] = staged[car];
    }
    race->tick = next_tick;
    return RC_OK;
}
