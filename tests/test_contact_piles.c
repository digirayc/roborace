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

int main(void)
{
    rc_contact_params contact;
    static rc_track track;
    int pile_i;
    int max_rounds = 0;
    int max_passes = 0;
    double worst = 0.0;
    uint64_t pile_seed = 0xBEEF24ULL;

    RC_CHECK(rc_fixture_load_track("tracks/oval.json", &track));
    RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
    for (pile_i = 0; pile_i < 20; ++pile_i) {
        rc_race race;
        rc_vehicle_params params[8];
        rc_vehicle_state states[8];
        rc_command commands[8];
        rc_contact_params pile;
        int i;
        int step;
        int placed = 0;
        int attempt;
        uint64_t one_seed = pile_seed ^ (uint64_t)(pile_i + 1);
        rc_rng_seed(one_seed);
        RC_CHECK_STATUS(rc_contact_defaults(&pile), RC_OK);
        for (attempt = 0; attempt < 200 && !placed; ++attempt) {
            double cx = 2.0 + rc_rng_span(0.0, 1.5);
            double cy = rc_rng_span(-0.15, 0.15);
            for (i = 0; i < 8; ++i) {
                double angle = (double)i * 0.7853981633974483 + rc_rng_span(-0.1, 0.1);
                double radius = 0.88 + rc_rng_span(0.0, 0.08);
                RC_CHECK_STATUS(rc_preset_default(&params[i]), RC_OK);
                params[i].mass *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
                params[i].yaw_inertia *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
                states[i] = rc_fixture_pose(cx + radius * cos(angle), cy + radius * sin(angle),
                                            angle + 3.141592653589793);
                states[i].vx = 4.0 + 20.0 * rc_rng_span(0.0, 1.0);
                commands[i].target_steering_angle = 0.0;
                commands[i].target_acceleration = 0.0;
            }
            placed = rc_race_init(&race, params, 8, states, 8, &track, &pile) == RC_OK;
        }
        if (!placed) {
            rc_fail_seed("pile init", one_seed, pile_i);
            return 1;
        }
        RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 8), RC_OK);
        for (step = 0; step < 1000; ++step) {
            rc_vehicle_state before[8];
            rc_solve_stats stats;
            double depth;
            double e0;
            double e1;
            stats.rounds = 0;
            stats.passes = 0;
            for (i = 0; i < 8; ++i) {
                before[i] = race.state[i];
                RC_CHECK_STATUS(rc_vehicle_step(&params[i], &commands[i], &before[i]), RC_OK);
            }
            e0 = rc_energy(params, before, 8);
            rc_contact_resolve(params, before, 8, &track, &pile, NULL, &stats);
            e1 = rc_energy(params, before, 8);
            if (e1 > e0 + 1e-12 * (1.0 + e0)) {
                rc_fail_seed("pile energy", pile_seed, step);
                return 1;
            }
            RC_CHECK(rc_commit_solved(&race, before, 8));
            if (stats.rounds > max_rounds) {
                max_rounds = stats.rounds;
            }
            if (stats.passes > max_passes) {
                max_passes = stats.passes;
            }
            depth = rc_contact_max_depth(params, race.state, 8, &track);
            if (depth > worst) {
                worst = depth;
            }
            RC_CHECK(depth <= RC_CONTACT_DEPTH_MAX);
            for (i = 0; i < 8; ++i) {
                int seg;
                double s;
                double off;
                if (rc_track_locate(&track, race.state[i].x, race.state[i].y, &seg, &s, &off) != RC_OK) {
                    rc_fail_seed("pile off track", pile_seed, step);
                    return 1;
                }
            }
        }
    }
    printf("PILE_DEPTH %a ROUNDS %d PASSES %d\n", worst, max_rounds, max_passes);
    RC_CHECK(worst > 0.0);
    return rc_test_end();
}
