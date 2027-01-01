/* SPDX-License-Identifier: MIT */
#ifndef RACE_CORE_H
#define RACE_CORE_H

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__GNUC__) || defined(__clang__)
#define RC_API __attribute__((visibility("default")))
#define RC_NODISCARD __attribute__((warn_unused_result))
#else
#define RC_API
#define RC_NODISCARD
#endif

enum {
    RC_MAX_CARS = 8,
    RC_PHYSICS_STEPS_PER_DRIVER = 20
};

#define RC_PHYSICS_DT 0.001
#define RC_DRIVER_DT 0.020
#define RC_SPEED_MAX 100.0
#define RC_DRIVE_SPEED_LIMIT_MAX 50.0
#define RC_CAR_SIZE_MIN 0.15

typedef enum rc_status {
    RC_OK = 0,
    RC_ERR_NULL = 1,
    RC_ERR_NONFINITE = 2,
    RC_ERR_RANGE = 3,
    RC_ERR_PARAMS = 4,
    RC_ERR_SELFTEST = 5,
    RC_ERR_STATE = 6,
    RC_ERR_COUNT = 7
} rc_status;

typedef struct rc_vehicle_params {
    double mu;
    double c_front;
    double c_rear;
    double lf;
    double lr;
    double h;
    double mass;
    double yaw_inertia;
    double steering_angle_limit;
    double steering_rate_limit;
    double v_switch;
    double a_max;
    double v_min;
    double v_max;
    double width;
    double length;
    double gravity;
} rc_vehicle_params;

typedef struct rc_vehicle_state {
    double x;
    double y;
    double yaw;
    double vx;
    double vy;
    double yaw_rate;
    double steering_angle;
} rc_vehicle_state;

typedef struct rc_command {
    double target_steering_angle;
    double target_acceleration;
} rc_command;

typedef struct rc_axle_force {
    double fx;
    double fy;
    double fz;
    double fy_max;
} rc_axle_force;

typedef struct rc_vehicle_forces {
    rc_axle_force front;
    rc_axle_force rear;
    double ax;
    double ay;
    double yaw_accel;
    double steering_rate;
    double ax_cmd;
} rc_vehicle_forces;

typedef struct rc_race {
    int car_count;
    int tick;
    rc_vehicle_params params[RC_MAX_CARS];
    rc_vehicle_state state[RC_MAX_CARS];
    rc_command command[RC_MAX_CARS];
} rc_race;

RC_API RC_NODISCARD rc_status rc_selftest(void);
RC_API const char *rc_core_version(void);

RC_API RC_NODISCARD rc_status rc_params_validate(const rc_vehicle_params *params);
RC_API RC_NODISCARD rc_status rc_preset_default(rc_vehicle_params *out);
RC_API RC_NODISCARD rc_status rc_preset_touring(rc_vehicle_params *out);
RC_API RC_NODISCARD rc_status rc_preset_sprint(rc_vehicle_params *out);

RC_API RC_NODISCARD rc_status rc_vehicle_eval(const rc_vehicle_params *params,
                                             const rc_vehicle_state *state,
                                             const rc_command *command,
                                             rc_vehicle_forces *forces_out);

RC_API RC_NODISCARD rc_status rc_vehicle_step(const rc_vehicle_params *params,
                                             const rc_command *command,
                                             rc_vehicle_state *state);

RC_API RC_NODISCARD rc_status rc_race_init(rc_race *race,
                                          const rc_vehicle_params *params,
                                          int param_count,
                                          const rc_vehicle_state *states,
                                          int state_count);

RC_API RC_NODISCARD rc_status rc_race_set_commands(rc_race *race,
                                                  const rc_command *commands,
                                                  int command_count);

RC_API RC_NODISCARD rc_status rc_race_step(rc_race *race);

#ifdef __cplusplus
}
#endif

#endif /* RACE_CORE_H */
