/* SPDX-License-Identifier: MIT */
#ifndef RC_INTERNAL_H
#define RC_INTERNAL_H

#include "race_core.h"

#include <stdint.h>
#include <string.h>

int rc_isfinite(double x);
int rc_state_finite(const rc_vehicle_state *state);
int rc_command_finite(const rc_command *command);
uint64_t rc_double_bits(double x);
double rc_clamp(double x, double lo, double hi);
double rc_abs(double x);
double rc_hypot(double x, double y);
double rc_dot(double ax, double ay, double bx, double by);
double rc_cross(double ax, double ay, double bx, double by);
int rc_next_index(int i, int n);
int rc_prev_index(int i, int n);

rc_status rc_params_validate_state(const rc_vehicle_params *params,
                                   const rc_vehicle_state *state);
rc_status rc_validate_command(const rc_vehicle_params *params,
                              const rc_command *command);

void rc_deriv(const rc_vehicle_params *params,
              const rc_vehicle_state *state,
              const rc_command *command,
              rc_vehicle_state *deriv_out,
              rc_vehicle_forces *forces_out);

#endif /* RC_INTERNAL_H */
