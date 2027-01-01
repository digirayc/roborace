/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"
#include "rc_internal.h"
#include "track_fixture.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int rc_side_of_line(const rc_track *track, int line, double x, double y)
{
    int point = track->line[line];
    double side = (x - track->point[point].x) * track->dir_x[point] +
                  (y - track->point[point].y) * track->dir_y[point];
    return (side >= 0.0) ? 1 : -1;
}

int main(void)
{
    static rc_track track;
    static rc_event events[RC_MAX_EVENTS_PER_DRIVER_STEP];
    rc_vehicle_params params;
    rc_contact_params contact;
    rc_race race;
    rc_vehicle_state state;
    rc_command command;
    int event_count = 0;
    int step;
    int sum = 0;
    int crossings = 0;
    int last_dir = 0;
    int start_side;
    int end_side;
    double front_x;
    double front_y;

    RC_CHECK(rc_fixture_load_track("tracks/oval.json", &track));
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);

    /* constant-speed crossing */
    state = rc_fixture_pose(4.2, 0.0, 0.0);
    state.vx = 5.0;
    RC_CHECK_STATUS(rc_race_init(&race, &params, 1, &state, 1, &track, &contact), RC_OK);
    command.target_steering_angle = 0.0;
    command.target_acceleration = 0.0;
    RC_CHECK_STATUS(rc_race_set_commands(&race, &command, 1), RC_OK);
    rc_front_middle(&params, &race.state[0], &front_x, &front_y);
    start_side = rc_side_of_line(&track, 0, front_x, front_y);
    {
        double start_front = front_x;
    for (step = 0; step < 8; ++step) {
        int i;
        double before_x = race.front_x[0];
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_OK);
        for (i = 0; i < event_count; ++i) {
            if (events[i].type == RC_EVENT_LINE_CROSSED) {
                double travelled = 5.0 - start_front;
                double time = travelled / 5.0;
                double event_time = ((double)events[i].tick + events[i].fraction) * RC_PHYSICS_DT;
                RC_CHECK(events[i].direction == 1);
                RC_CHECK(events[i].line == 0);
                RC_CHECK(events[i].car_a == 0);
                RC_CHECK(fabs(event_time - time) < 1e-9);
                RC_CHECK(fabs(events[i].x - 5.0) < 1e-9);
                RC_CHECK(fabs(events[i].y) < 1e-9);
                crossings += 1;
                (void)before_x;
            }
        }
    }
    RC_CHECK(crossings == 1);
    }

    /* back and forth over the line */
    state = rc_fixture_pose(4.4, 0.0, 0.0);
    state.vx = 4.0;
    RC_CHECK_STATUS(rc_race_init(&race, &params, 1, &state, 1, &track, &contact), RC_OK);
    rc_front_middle(&params, &race.state[0], &front_x, &front_y);
    start_side = rc_side_of_line(&track, 0, front_x, front_y);
    sum = 0;
    crossings = 0;
    last_dir = 0;
    for (step = 0; step < 160; ++step) {
        int i;
        if (step < 20) {
            command.target_acceleration = 2.0;
        } else if (step < 100) {
            command.target_acceleration = -params.a_max;
        } else {
            command.target_acceleration = params.a_max;
        }
        command.target_steering_angle = 0.0;
        RC_CHECK_STATUS(rc_race_set_commands(&race, &command, 1), RC_OK);
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_OK);
        for (i = 0; i < event_count; ++i) {
            if (events[i].type != RC_EVENT_LINE_CROSSED) {
                continue;
            }
            if (last_dir != 0) {
                RC_CHECK(events[i].direction == -last_dir);
            }
            last_dir = events[i].direction;
            sum += events[i].direction;
            crossings += 1;
            RC_CHECK(events[i].car_b == 0);
            RC_CHECK(events[i].wall_side == 0);
            RC_CHECK(events[i].impulse == 0.0);
        }
    }
    rc_front_middle(&params, &race.state[0], &front_x, &front_y);
    end_side = rc_side_of_line(&track, 0, front_x, front_y);
    RC_CHECK(crossings >= 2);
    RC_CHECK(sum == (end_side - start_side) / 2);

    /* frontal impact impulse */
    {
        rc_vehicle_params pair[2];
        rc_vehicle_state states[2];
        rc_command commands[2];
        rc_contact_params hit;
        int tick;
        int found = 0;
        pair[0] = params;
        pair[1] = params;
        states[0] = rc_fixture_pose(2.0, 0.0, 0.0);
        states[1] = rc_fixture_pose(2.0 + params.length + 0.002, 0.0, 3.141592653589793);
        states[0].vx = 3.0;
        states[1].vx = 3.0;
        RC_CHECK_STATUS(rc_contact_defaults(&hit), RC_OK);
        hit.car_friction = 0.0;
        hit.car_restitution = 0.0;
        RC_CHECK_STATUS(rc_race_init(&race, pair, 2, states, 2, &track, &hit), RC_OK);
        commands[0].target_steering_angle = 0.0;
        commands[0].target_acceleration = 0.0;
        commands[1] = commands[0];
        RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 2), RC_OK);
        for (tick = 0; tick < 20 && !found; ++tick) {
            rc_vehicle_state before[2];
            double expect;
            int n = 0;
            before[0] = race.state[0];
            before[1] = race.state[1];
            RC_CHECK_STATUS(rc_vehicle_step(&pair[0], &commands[0], &before[0]), RC_OK);
            RC_CHECK_STATUS(rc_vehicle_step(&pair[1], &commands[1], &before[1]), RC_OK);
            expect = 0.5 * params.mass * (before[0].vx + before[1].vx);
            RC_CHECK_STATUS(rc_race_tick_events(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &n),
                            RC_OK);
            if (n > 0 && events[0].type == RC_EVENT_CAR_CONTACT) {
                RC_CHECK(events[0].car_a == 0);
                RC_CHECK(events[0].car_b == 1);
                RC_CHECK(events[0].fraction == 1.0);
                RC_CHECK(events[0].wall_side == 0);
                RC_CHECK(events[0].line == 0);
                RC_CHECK(events[0].direction == 0);
                RC_CHECK(events[0].tick == tick);
                RC_CHECK(fabs(events[0].impulse - expect) <= params.mass * RC_APPROACH_STOP);
                found = 1;
            }
        }
        RC_CHECK(found);
        RC_CHECK(fabs(race.state[0].vx) < 1e-6);
        RC_CHECK(fabs(race.state[1].vx) < 1e-6);
    }

    {
        int i;
        rc_vehicle_params pair[2];
        rc_vehicle_state states[2];
        rc_command commands[2];
        pair[0] = params;
        pair[1] = params;
        states[0] = rc_fixture_pose(2.0, 0.0, 0.0);
        states[1] = rc_fixture_pose(2.0 + params.length + 0.01, 0.0, 3.141592653589793);
        states[0].vx = 2.0;
        states[1].vx = 2.0;
        RC_CHECK_STATUS(rc_race_init(&race, pair, 2, states, 2, &track, &contact), RC_OK);
        commands[0].target_steering_angle = 0.0;
        commands[0].target_acceleration = 0.0;
        commands[1] = commands[0];
        RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 2), RC_OK);
        RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count),
                        RC_OK);
        for (i = 1; i < event_count; ++i) {
            RC_CHECK(events[i].tick > events[i - 1].tick ||
                     (events[i].tick == events[i - 1].tick && events[i].type >= events[i - 1].type));
        }
    }

    RC_CHECK_STATUS(rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP - 1, &event_count),
                    RC_ERR_BUFFER);
    {
        rc_track_point bad[8];
        int lines[1] = {0};
        static rc_track broken;
        int i;
        for (i = 0; i < 8; ++i) {
            bad[i].x = (double)i;
            bad[i].y = 0.0;
            bad[i].left = 1.0;
            bad[i].right = 1.0;
        }
        RC_CHECK_STATUS(rc_track_build(&broken, bad, 8, lines, 1), RC_ERR_TRACK);
    }

    return rc_test_end();
}
