/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"

int main(void)
{
    RC_CHECK_STATUS(rc_selftest(), RC_OK);
    RC_CHECK(rc_core_version() != NULL);
    RC_CHECK(rc_core_version()[0] != '\0');
    return rc_test_end();
}
