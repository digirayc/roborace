/* SPDX-License-Identifier: MIT */
#ifndef RC_TEST_HARNESS_H
#define RC_TEST_HARNESS_H

#include <stdio.h>
#include <stdlib.h>

static int rc_test_fails = 0;

#define RC_CHECK(cond)                                                                             \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                         \
            rc_test_fails += 1;                                                                    \
        }                                                                                          \
    } while (0)

#define RC_CHECK_STATUS(expr, expected)                                                            \
    do {                                                                                           \
        rc_status rc_st_ = (expr);                                                                 \
        if (rc_st_ != (expected)) {                                                                \
            fprintf(stderr, "FAIL %s:%d: %s -> %d, expected %d\n", __FILE__, __LINE__, #expr,      \
                    (int)rc_st_, (int)(expected));                                                 \
            rc_test_fails += 1;                                                                    \
        }                                                                                          \
    } while (0)

static int rc_test_end(void)
{
    if (rc_test_fails != 0) {
        fprintf(stderr, "%d check(s) failed\n", rc_test_fails);
        return 1;
    }
    return 0;
}

#endif /* RC_TEST_HARNESS_H */
