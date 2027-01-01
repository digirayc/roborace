/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"

#include <string.h>

int main(void)
{
    rc_vehicle_params params;
    rc_vehicle_state state;
    rc_race race;

    memset(&state, 0, sizeof(state));
    RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
    RC_CHECK_STATUS(rc_selftest(), RC_ERR_SELFTEST);
    RC_CHECK_STATUS(rc_race_init(&race, &params, 1, &state, 1), RC_ERR_SELFTEST);
    return rc_test_end();
}
