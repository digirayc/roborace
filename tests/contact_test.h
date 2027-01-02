/* SPDX-License-Identifier: MIT */
#ifndef RC_CONTACT_TEST_H
#define RC_CONTACT_TEST_H

#include "harness.h"
#include "race_core.h"
#include "rc_internal.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static uint64_t rc_rng_state;

static void rc_rng_seed(uint64_t seed)
{
    rc_rng_state = seed ? seed : 0x9e3779b97f4a7c15ULL;
}

static uint64_t rc_rng_next(void)
{
    uint64_t x = rc_rng_state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rc_rng_state = x;
    return x * 0x2545f4914f6cdd1dULL;
}

static double rc_rng_span(double lo, double hi)
{
    return lo + (hi - lo) * ((double)(rc_rng_next() >> 11) * (1.0 / 9007199254740992.0));
}

static void rc_fail_seed(const char *what, uint64_t seed, int trial)
{
    fprintf(stderr, "%s trial %d seed %llu\n", what, trial, (unsigned long long)seed);
}

#endif /* RC_CONTACT_TEST_H */
