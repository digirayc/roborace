/* SPDX-License-Identifier: MIT */
#include "race_core.h"

int main()
{
    rc_vehicle_params params{};
    rc_vehicle_state state{};
    rc_command command{};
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
    if (rc_race_init(&race, &params, 1, &state, 1) != RC_OK) {
        return 1;
    }
    command.target_acceleration = 1.0;
    if (rc_race_set_commands(&race, &command, 1) != RC_OK) {
        return 1;
    }
    if (rc_race_step(&race) != RC_OK) {
        return 1;
    }
    return rc_core_version()[0] == '\0' ? 1 : 0;
}
