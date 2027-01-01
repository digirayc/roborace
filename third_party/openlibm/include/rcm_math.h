/* SPDX-License-Identifier: MIT */
/* Declarations for vendored openlibm functions renamed with the rcm_ prefix. */
#ifndef RCM_MATH_H
#define RCM_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

double rcm_sin(double x);
double rcm_cos(double x);
double rcm_tan(double x);
double rcm_atan(double x);
double rcm_atan2(double y, double x);
double rcm_tanh(double x);
double rcm_sqrt(double x);
double rcm_fabs(double x);
double rcm_copysign(double x, double y);
double rcm_floor(double x);
double rcm_scalbn(double x, int n);
double rcm_exp(double x);
double rcm_expm1(double x);

#ifdef __cplusplus
}
#endif

#endif /* RCM_MATH_H */
