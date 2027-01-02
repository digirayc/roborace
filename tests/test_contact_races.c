/* SPDX-License-Identifier: MIT */
#include "contact_test.h"
#include "track_fixture.h"

static double rc_energy(const rc_vehicle_params *params, const rc_vehicle_state *states, int n)
{
    int i;
    double e = 0.0;
    for (i = 0; i < n; ++i) {
        e += 0.5 * params[i].mass * (states[i].vx * states[i].vx + states[i].vy * states[i].vy) +
             0.5 * params[i].yaw_inertia * states[i].yaw_rate * states[i].yaw_rate;
    }
    return e;
}

static rc_vehicle_state rc_place_on_track(const rc_track *track, int index, double lat, double dyaw)
{
    rc_vehicle_state s;
    int i = index % track->point_count;
    memset(&s, 0, sizeof(s));
    s.x = track->point[i].x + lat * track->nrm_x[i];
    s.y = track->point[i].y + lat * track->nrm_y[i];
    s.yaw = atan2(track->dir_y[i], track->dir_x[i]) + dyaw;
    return s;
}

static int rc_commit_solved(rc_race *race, const rc_vehicle_state *staged, int n)
{
    int i;
    for (i = 0; i < n; ++i) {
        if (!rc_state_finite(&staged[i]) || rc_hypot(staged[i].vx, staged[i].vy) > RC_SPEED_MAX) {
            return 0;
        }
        race->state[i] = staged[i];
        {
            rc_vec2 front = rc_front_middle(&race->params[i], &race->state[i]);
            race->front_x[i] = front.x;
            race->front_y[i] = front.y;
        }
    }
    race->tick += 1;
    return 1;
}

static int rc_has_car_contact(const rc_vehicle_params *params, const rc_vehicle_state *states, int n)
{
    rc_body bodies[RC_MAX_CARS];
    int i;
    int j;
    for (i = 0; i < n; ++i) {
        rc_body_build(&params[i], &states[i], &bodies[i]);
    }
    for (i = 0; i < n; ++i) {
        for (j = i + 1; j < n; ++j) {
            rc_manifold man;
            if (rc_detect_car_car(&bodies[i], &bodies[j], &man)) {
                return 1;
            }
        }
    }
    return 0;
}

static rc_vehicle_state rc_place_at_s(const rc_track *track, double s, double lat, double dyaw)
{
    rc_vehicle_state state;
    int i;
    double length = track->length;
    memset(&state, 0, sizeof(state));
    while (s < 0.0) {
        s += length;
    }
    while (s >= length) {
        s -= length;
    }
    for (i = 0; i < track->point_count; ++i) {
        int next = (i + 1) % track->point_count;
        double s1 = (next == 0) ? length : track->s[next];
        if (s >= track->s[i] && s < s1) {
            double u = (s1 > track->s[i]) ? (s - track->s[i]) / (s1 - track->s[i]) : 0.0;
            double dx = track->point[next].x - track->point[i].x;
            double dy = track->point[next].y - track->point[i].y;
            state.x = track->point[i].x + u * dx + lat * track->nrm_x[i];
            state.y = track->point[i].y + u * dy + lat * track->nrm_y[i];
            state.yaw = atan2(track->dir_y[i], track->dir_x[i]) + dyaw;
            return state;
        }
    }
    return rc_place_on_track(track, 0, lat, dyaw);
}

static int rc_span_ok(const rc_vehicle_state *states, int n)
{
    int i;
    int j;
    for (i = 0; i < n; ++i) {
        for (j = i + 1; j < n; ++j) {
            if (hypot(states[i].x - states[j].x, states[i].y - states[j].y) > 6.0) {
                return 0;
            }
        }
    }
    return 1;
}

int main(void)
{
    rc_contact_params contact;
    static rc_track track;

    RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
    RC_CHECK(rc_fixture_load_track("tracks/oval.json", &track));

    {
        rc_race race;
        rc_vehicle_params params;
        rc_vehicle_state state = rc_fixture_pose(2.0, 0.0, 0.0);
        rc_vehicle_state alone;
        rc_command command;
        int step;
        RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
        RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
        RC_CHECK_STATUS(rc_race_init(&race, &params, 1, &state, 1, &track, &contact), RC_OK);
        command.target_steering_angle = 0.1;
        command.target_acceleration = 1.0;
        RC_CHECK_STATUS(rc_race_set_commands(&race, &command, 1), RC_OK);
        alone = state;
        for (step = 0; step < 20; ++step) {
            RC_CHECK_STATUS(rc_race_tick(&race), RC_OK);
            RC_CHECK_STATUS(rc_vehicle_step(&params, &command, &alone), RC_OK);
            if (race.state[0].x != alone.x || race.state[0].y != alone.y ||
                race.state[0].yaw != alone.yaw || race.state[0].vx != alone.vx ||
                race.state[0].vy != alone.vy || race.state[0].yaw_rate != alone.yaw_rate ||
                race.state[0].steering_angle != alone.steering_angle) {
                fprintf(stderr, "untouched bits diverged at step %d\n", step);
                return 1;
            }
        }
    }

    {
        const char *paths[2] = {"tracks/oval.json", "tracks/course.json"};
        int counts[4] = {1, 2, 4, 8};
        int contact_ticks[4] = {0, 0, 0, 0};
        int pi;
        int ci;
        int seed_i;
        double worst = 0.0;
        int max_rounds = 0;
        int max_passes = 0;
        uint64_t race_seed = 0xA11CEB12ULL;
        for (pi = 0; pi < 2; ++pi) {
            static rc_track race_track;
            RC_CHECK(rc_fixture_load_track(paths[pi], &race_track));
            for (ci = 0; ci < 4; ++ci) {
              for (seed_i = 0; seed_i < 5; ++seed_i) {
                rc_race race;
                rc_vehicle_params params[RC_MAX_CARS];
                rc_vehicle_state states[RC_MAX_CARS];
                rc_command commands[RC_MAX_CARS];
                rc_contact_params race_contact;
                int n = counts[ci];
                int i;
                int step;
                int placed = 0;
                int attempt;
                uint64_t one_seed = race_seed ^ (uint64_t)(1 + pi * 40 + ci * 5 + seed_i);
                rc_rng_seed(one_seed);
                RC_CHECK_STATUS(rc_contact_defaults(&race_contact), RC_OK);
                for (attempt = 0; attempt < 200 && !placed; ++attempt) {
                    int base = (int)(rc_rng_next() % (uint64_t)race_track.point_count);
                    double s0 = race_track.s[base];
                    for (i = 0; i < n; ++i) {
                        int idx;
                        double lat = rc_rng_span(-0.35, 0.35);
                        RC_CHECK_STATUS(rc_preset_default(&params[i]), RC_OK);
                        if ((i % 3) == 1) {
                            RC_CHECK_STATUS(rc_preset_touring(&params[i]), RC_OK);
                        } else if ((i % 3) == 2) {
                            RC_CHECK_STATUS(rc_preset_sprint(&params[i]), RC_OK);
                        }
                        params[i].mass *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
                        params[i].yaw_inertia *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
                        if (n == 1) {
                            idx = (i * race_track.point_count) / n + (int)(rc_rng_next() % 5);
                            states[i] = rc_place_on_track(&race_track, idx, lat, rc_rng_span(-0.15, 0.15));
                        } else {
                            states[i] = rc_place_at_s(&race_track, s0 + 0.72 * (double)i, lat,
                                                      rc_rng_span(-0.15, 0.15));
                        }
                        states[i].vx = rc_rng_span(1.0, 8.0);
                        commands[i].target_steering_angle = rc_rng_span(-0.12, 0.12);
                        commands[i].target_acceleration = rc_rng_span(-1.0, 4.0);
                    }
                    if (n > 1 && !rc_span_ok(states, n)) {
                        continue;
                    }
                    placed = rc_race_init(&race, params, n, states, n, &race_track, &race_contact) ==
                             RC_OK;
                }
                if (!placed) {
                    rc_fail_seed("race place", one_seed, pi * 4 + ci);
                    return 1;
                }
                RC_CHECK_STATUS(rc_race_set_commands(&race, commands, n), RC_OK);
                for (step = 0; step < 3000; ++step) {
                    if (step > 0 && (step % 200) == 0) {
                        for (i = 0; i < n; ++i) {
                            commands[i].target_steering_angle = rc_rng_span(-0.12, 0.12);
                            commands[i].target_acceleration = rc_rng_span(-1.0, 4.0);
                        }
                        RC_CHECK_STATUS(rc_race_set_commands(&race, commands, n), RC_OK);
                    }
                    rc_vehicle_state staged[RC_MAX_CARS];
                    double depth;
                    double e0;
                    double e1;
                    rc_solve_stats stats;
                    stats.rounds = 0;
                    stats.passes = 0;
                    for (i = 0; i < n; ++i) {
                        staged[i] = race.state[i];
                        RC_CHECK_STATUS(rc_vehicle_step(&params[i], &commands[i], &staged[i]), RC_OK);
                    }
                    e0 = rc_energy(params, staged, n);
                    if (n > 1 && rc_has_car_contact(params, staged, n)) {
                        contact_ticks[ci] += 1;
                    }
                    rc_contact_resolve(params, staged, n, &race_track, &race_contact, NULL, &stats);
                    e1 = rc_energy(params, staged, n);
                    if (e1 > e0 + 1e-12 * (1.0 + e0)) {
                        rc_fail_seed("race energy", race_seed, step);
                        return 1;
                    }
                    if (stats.rounds > max_rounds) {
                        max_rounds = stats.rounds;
                    }
                    if (stats.passes > max_passes) {
                        max_passes = stats.passes;
                    }
                    RC_CHECK(rc_commit_solved(&race, staged, n));
                    depth = rc_contact_max_depth(params, race.state, n, &race_track);
                    if (depth > worst) {
                        worst = depth;
                    }
                    RC_CHECK(depth <= RC_CONTACT_DEPTH_MAX);
                    for (i = 0; i < n; ++i) {
                        int seg;
                        double s;
                        double off;
                        if (rc_track_locate(&race_track, race.state[i].x, race.state[i].y, &seg, &s,
                                            &off) != RC_OK) {
                            rc_fail_seed("race off track", race_seed, step);
                            fprintf(stderr, "car %d x %g y %g\n", i, race.state[i].x, race.state[i].y);
                            return 1;
                        }
                    }
                }
              }
            }
        }
        printf("LARGEST_DEPTH %a\n", worst);
        printf("RACE_ROUNDS %d RACE_PASSES %d\n", max_rounds, max_passes);
        printf("CAR_CONTACT_TICKS 2 %d\n", contact_ticks[1]);
        printf("CAR_CONTACT_TICKS 4 %d\n", contact_ticks[2]);
        printf("CAR_CONTACT_TICKS 8 %d\n", contact_ticks[3]);
        RC_CHECK(worst > 0.0);
        RC_CHECK(contact_ticks[1] >= 500);
        RC_CHECK(contact_ticks[2] >= 500);
        RC_CHECK(contact_ticks[3] >= 500);
    }

    {
        rc_race together;
        rc_race alone;
        rc_vehicle_params params[3];
        rc_vehicle_state states[3];
        rc_vehicle_state solo;
        rc_command commands[3];
        rc_command solo_command;
        int i;
        int step;
        for (i = 0; i < 3; ++i) {
            RC_CHECK_STATUS(rc_preset_default(&params[i]), RC_OK);
        }
        RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
        states[0] = rc_fixture_pose(2.0, 0.0, 0.0);
        states[1] = rc_fixture_pose(2.0 + params[0].length + 0.04, 0.0, 3.141592653589793);
        states[0].vx = 4.0;
        states[1].vx = 4.0;
        states[2] = rc_place_on_track(&track, 50, 0.0, 0.0);
        states[2].vx = 3.0;
        solo = states[2];
        RC_CHECK_STATUS(rc_race_init(&together, params, 3, states, 3, &track, &contact), RC_OK);
        RC_CHECK_STATUS(rc_race_init(&alone, &params[2], 1, &solo, 1, &track, &contact), RC_OK);
        for (i = 0; i < 3; ++i) {
            commands[i].target_steering_angle = 0.05;
            commands[i].target_acceleration = 0.5;
        }
        solo_command = commands[2];
        RC_CHECK_STATUS(rc_race_set_commands(&together, commands, 3), RC_OK);
        RC_CHECK_STATUS(rc_race_set_commands(&alone, &solo_command, 1), RC_OK);
        for (step = 0; step < 80; ++step) {
            RC_CHECK_STATUS(rc_race_tick(&together), RC_OK);
            RC_CHECK_STATUS(rc_race_tick(&alone), RC_OK);
            if (together.state[2].x != alone.state[0].x || together.state[2].y != alone.state[0].y ||
                together.state[2].yaw != alone.state[0].yaw ||
                together.state[2].vx != alone.state[0].vx ||
                together.state[2].vy != alone.state[0].vy ||
                together.state[2].yaw_rate != alone.state[0].yaw_rate ||
                together.state[2].steering_angle != alone.state[0].steering_angle) {
                fprintf(stderr, "alone car diverged at step %d\n", step);
                return 1;
            }
        }
        RC_CHECK(together.state[0].x != states[0].x);
    }

    return rc_test_end();
}
