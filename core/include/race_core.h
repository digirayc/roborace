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
    RC_PHYSICS_STEPS_PER_DRIVER = 20,
    RC_MAX_EVENTS_PER_DRIVER_STEP = 4080
};

#define RC_PHYSICS_DT 0.001
#define RC_DRIVER_DT 0.020
#define RC_SPEED_MAX 100.0
#define RC_DRIVE_SPEED_LIMIT_MAX 50.0
#define RC_CAR_SIZE_MIN 0.15
#define RC_CONTACT_SLOP 0.0005
#define RC_CONTACT_DEPTH_MAX 0.010
#define RC_RESTITUTION_SPEED 0.1
#define RC_VEL_SOLVE_MAX 1024
#define RC_POS_SOLVE_MAX 1024
#define RC_APPROACH_STOP 1.0e-6
#define RC_APPROACH_TIE 1.0e-12
#define RC_WALL_COSINE_MIN 0.5
#define RC_TRACK_GROUP 16

typedef enum rc_status {
    RC_OK = 0,
    RC_ERR_NULL = 1,
    RC_ERR_NONFINITE = 2,
    RC_ERR_RANGE = 3,
    RC_ERR_PARAMS = 4,
    RC_ERR_SELFTEST = 5,
    RC_ERR_STATE = 6,
    RC_ERR_COUNT = 7,
    RC_ERR_TRACK = 8,
    RC_ERR_BUFFER = 9
} rc_status;

enum {
    RC_TRACK_MIN_POINTS = 8,
    RC_TRACK_MAX_POINTS = 4096,
    RC_TRACK_MAX_LINES = 16,
    RC_TRACK_MAX_GROUPS = (RC_TRACK_MAX_POINTS + RC_TRACK_GROUP - 1) / RC_TRACK_GROUP
};

#define RC_TRACK_COORD_MAX 10000.0
#define RC_TRACK_WIDTH_MAX 100.0
#define RC_TRACK_CENTRE_SEG_MIN 0.05
#define RC_TRACK_WALL_SEG_MIN 0.001
#define RC_TRACK_SOLID_MIN 0.2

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

typedef struct rc_track_point {
    double x;
    double y;
    double left;
    double right;
} rc_track_point;

/*
 * Axis-aligned box of one group of neighbouring wall segments.
 */
typedef struct rc_wall_box {
    double min_x;
    double min_y;
    double max_x;
    double max_y;
} rc_wall_box;

/*
 * Built track storage. The caller owns it. rc_track_build fills it.
 * A race only reads the track: it must outlive every race that uses it and
 * must not change while those races run.
 *
 * On error, rc_track_build may change the storage and then sets point_count
 * to 0, so that rc_race_init and rc_track_locate reject it.
 */
typedef struct rc_track {
    int point_count;
    int line_count;
    int group_count;
    double length;
    rc_track_point point[RC_TRACK_MAX_POINTS];
    int line[RC_TRACK_MAX_LINES];
    double left_x[RC_TRACK_MAX_POINTS];
    double left_y[RC_TRACK_MAX_POINTS];
    double right_x[RC_TRACK_MAX_POINTS];
    double right_y[RC_TRACK_MAX_POINTS];
    double dir_x[RC_TRACK_MAX_POINTS];
    double dir_y[RC_TRACK_MAX_POINTS];
    double nrm_x[RC_TRACK_MAX_POINTS];
    double nrm_y[RC_TRACK_MAX_POINTS];
    double seg_len[RC_TRACK_MAX_POINTS];
    double s[RC_TRACK_MAX_POINTS];
    rc_wall_box left_box[RC_TRACK_MAX_GROUPS];
    rc_wall_box right_box[RC_TRACK_MAX_GROUPS];
    double left_dx[RC_TRACK_MAX_POINTS];
    double left_dy[RC_TRACK_MAX_POINTS];
    double left_len2[RC_TRACK_MAX_POINTS];
    double right_dx[RC_TRACK_MAX_POINTS];
    double right_dy[RC_TRACK_MAX_POINTS];
    double right_len2[RC_TRACK_MAX_POINTS];
} rc_track;

typedef struct rc_contact_params {
    double car_restitution;
    double car_friction;
    double wall_restitution;
    double wall_friction;
} rc_contact_params;

typedef enum rc_event_type {
    RC_EVENT_CAR_CONTACT = 1,
    RC_EVENT_WALL_CONTACT = 2,
    RC_EVENT_LINE_CROSSED = 3
} rc_event_type;

/*
 * Flat event. Fields that a type does not use are zero.
 * Contact fraction is 1. Line fraction is in [0, 1].
 * Time is (tick + fraction) * RC_PHYSICS_DT.
 */
typedef struct rc_event {
    int type;
    int tick;
    double fraction;
    int car_a;
    int car_b;
    int wall_side;
    int wall_seg;
    int line;
    int direction;
    double impulse;
    double x;
    double y;
} rc_event;

/*
 * A race reads the track and never writes it. The track must outlive the race
 * and must not change while the race runs.
 */
typedef struct rc_race {
    int car_count;
    int tick;
    const rc_track *track;
    rc_contact_params contact;
    rc_vehicle_params params[RC_MAX_CARS];
    rc_vehicle_state state[RC_MAX_CARS];
    rc_command command[RC_MAX_CARS];
    double front_x[RC_MAX_CARS];
    double front_y[RC_MAX_CARS];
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

RC_API RC_NODISCARD rc_status rc_track_build(rc_track *track,
                                           const rc_track_point *points,
                                           int point_count,
                                           const int *lines,
                                           int line_count);

RC_API RC_NODISCARD rc_status rc_track_locate(const rc_track *track,
                                             double x,
                                             double y,
                                             int *segment_out,
                                             double *distance_out,
                                             double *offset_out);

RC_API RC_NODISCARD rc_status rc_contact_defaults(rc_contact_params *out);
RC_API RC_NODISCARD rc_status rc_contact_validate(const rc_contact_params *params);

/*
 * Start a race. Rejects a pose that is off the track or that touches a wall
 * or another car. On error the race is unchanged.
 */
RC_API RC_NODISCARD rc_status rc_race_init(rc_race *race,
                                          const rc_vehicle_params *params,
                                          int param_count,
                                          const rc_vehicle_state *states,
                                          int state_count,
                                          const rc_track *track,
                                          const rc_contact_params *contact);

RC_API RC_NODISCARD rc_status rc_race_set_commands(rc_race *race,
                                                  const rc_command *commands,
                                                  int command_count);

/*
 * Advance 20 physics ticks. event_cap must be at least
 * RC_MAX_EVENTS_PER_DRIVER_STEP. Events are written into the caller's buffer.
 * On error the race and *event_count are unchanged. The event buffer may
 * change. The scratch race copy used inside the call is not visible to the
 * caller.
 */
RC_API RC_NODISCARD rc_status rc_race_step(rc_race *race,
                                          rc_event *events,
                                          int event_cap,
                                          int *event_count);

#ifdef __cplusplus
}
#endif

#endif /* RACE_CORE_H */
