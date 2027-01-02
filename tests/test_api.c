/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"
#include "track_fixture.h"

#include <math.h>
#include <string.h>

static rc_vehicle_state rc_zero_state(void)
{
    rc_vehicle_state s;
    memset(&s, 0, sizeof(s));
    return s;
}

int main(void)
{
    rc_vehicle_params params;
    rc_vehicle_params bad;
    rc_vehicle_state state = rc_zero_state();
    rc_vehicle_state states[2];
    rc_vehicle_params plist[2];
    rc_command command;
    rc_command commands[2];
    rc_vehicle_forces forces;
    rc_race race;
    rc_vehicle_state before;
    static rc_track track;
    rc_contact_params contact;

    RC_CHECK_STATUS(rc_preset_default(NULL), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_preset_touring(NULL), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_preset_sprint(NULL), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    RC_CHECK_STATUS(rc_params_validate(NULL), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_params_validate(&params), RC_OK);

    bad = params;
    bad.mass = 0.0;
    RC_CHECK_STATUS(rc_params_validate(&bad), RC_ERR_PARAMS);
    bad = params;
    bad.mu = nan("");
    RC_CHECK_STATUS(rc_params_validate(&bad), RC_ERR_NONFINITE);
    bad = params;
    bad.lf = 0.4;
    bad.lr = 0.4;
    RC_CHECK_STATUS(rc_params_validate(&bad), RC_ERR_PARAMS);
    bad = params;
    bad.v_max = RC_DRIVE_SPEED_LIMIT_MAX + 0.1;
    RC_CHECK_STATUS(rc_params_validate(&bad), RC_ERR_PARAMS);
    bad = params;
    bad.v_min = -(RC_DRIVE_SPEED_LIMIT_MAX + 0.1);
    RC_CHECK_STATUS(rc_params_validate(&bad), RC_ERR_PARAMS);
    bad = params;
    bad.width = RC_CAR_SIZE_MIN - 0.01;
    RC_CHECK_STATUS(rc_params_validate(&bad), RC_ERR_PARAMS);
    bad = params;
    bad.length = RC_CAR_SIZE_MIN - 0.01;
    RC_CHECK_STATUS(rc_params_validate(&bad), RC_ERR_PARAMS);

    command.target_steering_angle = 0.0;
    command.target_acceleration = 0.0;
    RC_CHECK_STATUS(rc_vehicle_eval(NULL, &state, &command, &forces), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_vehicle_eval(&params, NULL, &command, &forces), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, NULL, &forces), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, NULL), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);

    command.target_steering_angle = params.steering_angle_limit + 0.01;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_RANGE);
    command.target_steering_angle = 0.0;
    command.target_acceleration = params.a_max + 0.01;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_RANGE);
    command.target_acceleration = 0.0;
    command.target_steering_angle = nan("");
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_NONFINITE);
    command.target_steering_angle = 0.0;
    command.target_acceleration = HUGE_VAL;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_NONFINITE);

    before = state;
    command.target_acceleration = 1.0;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
    RC_CHECK(state.vx > before.vx);

    state = rc_zero_state();
    state.vx = RC_SPEED_MAX + 1.0;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_STATE);
    state = rc_zero_state();
    state.vx = params.v_max + 1.0;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
    state = rc_zero_state();
    state.steering_angle = params.steering_angle_limit + 0.01;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_STATE);
    state = rc_zero_state();
    state.x = nan("");
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_ERR_NONFINITE);

    RC_CHECK_STATUS(rc_preset_default(&plist[0]), RC_OK);
    RC_CHECK_STATUS(rc_preset_touring(&plist[1]), RC_OK);
    RC_CHECK(rc_fixture_load_track("tracks/oval.json", &track));
    RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
    states[0] = rc_fixture_pose(2.0, 0.0, 0.0);
    states[1] = rc_fixture_pose(4.0, 0.0, 0.0);
    RC_CHECK_STATUS(rc_race_init(NULL, plist, 2, states, 2, &track, &contact), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_race_init(&race, NULL, 2, states, 2, &track, &contact), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 2, NULL, 2, &track, &contact), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 2, states, 2, NULL, &contact), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 2, states, 2, &track, NULL), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 2, states, 1, &track, &contact), RC_ERR_COUNT);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 0, states, 0, &track, &contact), RC_ERR_RANGE);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 9, states, 9, &track, &contact), RC_ERR_RANGE);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 2, states, 2, &track, &contact), RC_OK);
    RC_CHECK(race.car_count == 2);
    RC_CHECK(race.tick == 0);
    states[1] = rc_fixture_pose(2.2, 0.0, 0.0);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 2, states, 2, &track, &contact), RC_ERR_STATE);
    states[1] = rc_fixture_pose(4.0, 0.0, 0.0);
    states[0] = rc_fixture_pose(2.0, 1.2, 0.0);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 2, states, 2, &track, &contact), RC_ERR_STATE);
    states[0] = rc_fixture_pose(2.0, 0.0, 0.0);
    RC_CHECK_STATUS(rc_race_init(&race, plist, 2, states, 2, &track, &contact), RC_OK);

    commands[0].target_steering_angle = 0.1;
    commands[0].target_acceleration = 1.0;
    commands[1].target_steering_angle = -0.1;
    commands[1].target_acceleration = 1.0;
    RC_CHECK_STATUS(rc_race_set_commands(NULL, commands, 2), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_race_set_commands(&race, NULL, 2), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 1), RC_ERR_COUNT);
    commands[0].target_acceleration = nan("");
    RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 2), RC_ERR_NONFINITE);
    RC_CHECK(race.command[0].target_acceleration == 0.0);
    commands[0].target_acceleration = 1.0;
    RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 2), RC_OK);
    {
        static rc_event events[RC_MAX_EVENTS_PER_DRIVER_STEP];
        int event_count = 0;
        RC_CHECK_STATUS(rc_race_step(NULL, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_ERR_NULL);
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP - 1, &event_count),
                        RC_ERR_BUFFER);
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_OK);
        RC_CHECK(race.tick == RC_PHYSICS_STEPS_PER_DRIVER);
        RC_CHECK(race.state[0].vx > 0.0);
        RC_CHECK(race.state[1].vx > 0.0);

        race.car_count = 0;
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_ERR_RANGE);
        race.car_count = 2;
        race.tick = -1;
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_ERR_STATE);
        race.tick = 2147483647 - RC_PHYSICS_STEPS_PER_DRIVER + 1;
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_ERR_RANGE);
    }

    RC_CHECK_STATUS(rc_preset_touring(&params), RC_OK);
    RC_CHECK_STATUS(rc_params_validate(&params), RC_OK);
    RC_CHECK_STATUS(rc_preset_sprint(&params), RC_OK);
    RC_CHECK_STATUS(rc_params_validate(&params), RC_OK);

    command.target_steering_angle = 0.0;
    command.target_acceleration = 0.0;
    state = rc_zero_state();
    state.vx = params.v_max;
    command.target_acceleration = 1.0;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
    RC_CHECK(state.vx == params.v_max);
    state = rc_zero_state();
    state.vx = params.v_min;
    command.target_acceleration = -1.0;
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
    RC_CHECK(state.vx == params.v_min);
    state = rc_zero_state();
    state.vx = -2.0;
    command.target_acceleration = -1.0;
    command.target_steering_angle = 0.1;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);
    RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &state), RC_OK);
    state = rc_zero_state();
    state.vx = 4.0;
    state.steering_angle = params.steering_angle_limit;
    command.target_steering_angle = params.steering_angle_limit;
    command.target_acceleration = 0.0;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);
    RC_CHECK(forces.steering_rate == 0.0);
    command.target_acceleration = params.a_max;
    state.vx = params.v_switch + 1.0;
    RC_CHECK_STATUS(rc_vehicle_eval(&params, &state, &command, &forces), RC_OK);

    return rc_test_end();
}
