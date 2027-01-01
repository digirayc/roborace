/* SPDX-License-Identifier: MIT */
#include "race_core.h"

int main()
{
    static rc_track track{};
    rc_track_point points[8] = {{0.0, 0.0, 1.0, 1.0}, {5.0, 0.0, 1.0, 1.0}, {10.0, 0.0, 1.0, 1.0},
                                {10.0, 3.0, 1.0, 1.0}, {10.0, 6.0, 1.0, 1.0}, {5.0, 6.0, 1.0, 1.0},
                                {0.0, 6.0, 1.0, 1.0}, {0.0, 3.0, 1.0, 1.0}};
    int lines[1] = {0};
    rc_vehicle_params params{};
    rc_vehicle_state state{};
    rc_command command{};
    rc_contact_params contact{};
    rc_race race{};
    if (rc_preset_default(&params) != RC_OK) {
        return 1;
    }
    if (rc_params_validate(&params) != RC_OK) {
        return 1;
    }
    if (rc_selftest() != RC_OK) {
        return 1;
    }
    if (rc_track_build(&track, points, 8, lines, 1) != RC_OK) {
        return 1;
    }
    if (rc_contact_defaults(&contact) != RC_OK) {
        return 1;
    }
    state.x = 2.0;
    state.y = 0.0;
    if (rc_race_init(&race, &params, 1, &state, 1, &track, &contact) != RC_OK) {
        return 1;
    }
    command.target_acceleration = 1.0;
    if (rc_race_set_commands(&race, &command, 1) != RC_OK) {
        return 1;
    }
    {
        static rc_event events[RC_MAX_EVENTS_PER_DRIVER_STEP];
        int event_count = 0;
        if (rc_race_step(&race, events, RC_MAX_EVENTS_PER_DRIVER_STEP, &event_count) != RC_OK) {
            return 1;
        }
    }
    return rc_core_version()[0] == '\0' ? 1 : 0;
}
