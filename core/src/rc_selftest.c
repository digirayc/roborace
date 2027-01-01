/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

#include "rcm_math.h"

#include <float.h>

_Static_assert(FLT_EVAL_METHOD == 0, "FLT_EVAL_METHOD must be 0");
_Static_assert(sizeof(double) == 8, "double must be 8 bytes");
_Static_assert(DBL_MANT_DIG == 53, "double must be IEEE-754 binary64");
_Static_assert(DBL_MAX_EXP == 1024, "double must be IEEE-754 binary64");

/*
 * Bit patterns produced by a conforming binary64 build with contraction off.
 *
 * The FMA and rounding values were taken from the expressions below compiled
 * with -ffp-contract=off -fno-fast-math. Separately rounded,
 * (1 + 2^-27) * (1 - 2^-27) + (-1) is +0. The same operands fused give -2^-54.
 * 1 + 2^-53 rounds to 1.0. The math bits are the vendored results at the
 * arguments used here. CI checks every conforming configuration against these
 * constants, and a separate contract-fast build must make rc_selftest fail.
 */
static const uint64_t RC_BITS_FMA_EXPR = 0x0000000000000000ULL;
static const uint64_t RC_BITS_ROUND = 0x3ff0000000000000ULL;
static const uint64_t RC_BITS_SIN = 0x3fe49d6e694619b8ULL;
static const uint64_t RC_BITS_COS = 0x3fe87996529f9d93ULL;
static const uint64_t RC_BITS_TAN = 0x3feaf406c2fc78aeULL;
static const uint64_t RC_BITS_ATAN = 0x3fe38b112d7bd4adULL;
static const uint64_t RC_BITS_ATAN2 = 0x3ff0d38f2c5ba09eULL;
static const uint64_t RC_BITS_TANH = 0x3fe356fb17af2e92ULL;
static const uint64_t RC_BITS_SQRT = 0x3ff6a09e667f3bcdULL;
static const uint64_t RC_BITS_FABS = 0x3ff8000000000000ULL;
static const uint64_t RC_BITS_COPYSIGN = 0xbff0000000000000ULL;
static const uint64_t RC_BITS_FLOOR = 0xc000000000000000ULL;
static const uint64_t RC_BITS_SCALBN = 0x4024000000000000ULL;
static const uint64_t RC_BITS_EXPM1 = 0x3ffb7e151628aed2ULL;

static int rc_check_bits(double value, uint64_t expected)
{
    return rc_double_bits(value) == expected;
}

static double rc_fma_sensitive_expr(void)
{
    /* Volatile operands stop the compiler folding the constants. */
    volatile double one = 1.0;
    volatile double eps = 7.450580596923828125e-9; /* 2^-27 */
    volatile double plus = one + eps;
    volatile double minus = one - eps;
    volatile double neg_one = -1.0;
    return plus * minus + neg_one;
}

static double rc_round_sensitive_expr(void)
{
    volatile double one = 1.0;
    volatile double half_ulp = 1.1102230246251565e-16; /* 2^-53 */
    return one + half_ulp;
}

rc_status rc_selftest(void)
{
    if (!rc_check_bits(rc_fma_sensitive_expr(), RC_BITS_FMA_EXPR)) {
        return RC_ERR_SELFTEST;
    }
    if (!rc_check_bits(rc_round_sensitive_expr(), RC_BITS_ROUND)) {
        return RC_ERR_SELFTEST;
    }
    if (!rc_check_bits(rcm_sin(0.7), RC_BITS_SIN) ||
        !rc_check_bits(rcm_cos(0.7), RC_BITS_COS) ||
        !rc_check_bits(rcm_tan(0.7), RC_BITS_TAN) ||
        !rc_check_bits(rcm_atan(0.7), RC_BITS_ATAN) ||
        !rc_check_bits(rcm_atan2(0.7, 0.4), RC_BITS_ATAN2) ||
        !rc_check_bits(rcm_tanh(0.7), RC_BITS_TANH) ||
        !rc_check_bits(rcm_sqrt(2.0), RC_BITS_SQRT) ||
        !rc_check_bits(rcm_fabs(-1.5), RC_BITS_FABS) ||
        !rc_check_bits(rcm_copysign(1.0, -2.0), RC_BITS_COPYSIGN) ||
        !rc_check_bits(rcm_floor(-1.2), RC_BITS_FLOOR) ||
        !rc_check_bits(rcm_scalbn(1.25, 3), RC_BITS_SCALBN) ||
        !rc_check_bits(rcm_expm1(1.0), RC_BITS_EXPM1)) {
        return RC_ERR_SELFTEST;
    }
    return RC_OK;
}
