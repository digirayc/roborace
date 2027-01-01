/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"
#include "rc_internal.h"
#include "track_fixture.h"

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

static void rc_momentum(const rc_vehicle_params *params,
                        const rc_vehicle_state *states,
                        int n,
                        double *px,
                        double *py,
                        double *lz)
{
    int i;
    *px = 0.0;
    *py = 0.0;
    *lz = 0.0;
    for (i = 0; i < n; ++i) {
        double wx;
        double wy;
        rc_vehicle_state s = states[i];
        rc_contact_to_world(&s, &wx, &wy);
        *px += params[i].mass * wx;
        *py += params[i].mass * wy;
        *lz += params[i].yaw_inertia * states[i].yaw_rate +
               states[i].x * params[i].mass * wy - states[i].y * params[i].mass * wx;
    }
}

static int rc_rel_ok(double a, double b, double tol)
{
    double scale = 1.0 + fabs(a) + fabs(b);
    return fabs(a - b) <= tol * scale;
}

static void rc_fail_seed(const char *what, uint64_t seed, int trial)
{
    fprintf(stderr, "%s trial %d seed %llu\n", what, trial, (unsigned long long)seed);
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

static int rc_same_manifolds(const rc_manifold *a, int na, const rc_manifold *b, int nb)
{
    int k;
    if (na != nb) {
        return 0;
    }
    for (k = 0; k < na; ++k) {
        if (a[k].wall_side != b[k].wall_side || a[k].wall_seg != b[k].wall_seg ||
            a[k].count != b[k].count || a[k].nx != b[k].nx || a[k].ny != b[k].ny ||
            a[k].point[0].x != b[k].point[0].x || a[k].point[0].y != b[k].point[0].y ||
            a[k].point[0].depth != b[k].point[0].depth) {
            return 0;
        }
    }
    return 1;
}

int main(void)
{
    rc_vehicle_params presets[3];
    rc_contact_params contact;
    uint64_t seed = 0xC0FFEE01BULL;
    int trial;
    int hits = 0;
    static rc_track track;

    RC_CHECK_STATUS(rc_preset_default(&presets[0]), RC_OK);
    RC_CHECK_STATUS(rc_preset_touring(&presets[1]), RC_OK);
    RC_CHECK_STATUS(rc_preset_sprint(&presets[2]), RC_OK);
    RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
    RC_CHECK(rc_fixture_load_track("tracks/oval.json", &track));

    rc_rng_seed(seed);
    while (hits < 100000) {
        rc_vehicle_params params[2];
        rc_vehicle_state states[2];
        rc_body ba;
        rc_body bb;
        rc_manifold man;
        double px0, py0, lz0, px1, py1, lz1, e0, e1;
        double cx0, cy0, cx1, cy1, mass;
        int rounds = 0;
        int passes = 0;
        double wx0, wy0, wx1, wy1;
        params[0] = presets[hits % 3];
        params[1] = presets[(hits / 3) % 3];
        params[0].mass *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
        params[1].mass *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
        params[0].yaw_inertia *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
        params[1].yaw_inertia *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
        memset(states, 0, sizeof(states));
        states[0].yaw = rc_rng_span(-0.4, 0.4);
        states[1].yaw = ((hits % 2) == 0) ? states[0].yaw : rc_rng_span(-0.4, 0.4);
        states[0].vx = rc_rng_span(-4.0, 4.0);
        states[1].vx = rc_rng_span(-4.0, 4.0);
        states[0].vy = rc_rng_span(-1.0, 1.0);
        states[1].vy = rc_rng_span(-1.0, 1.0);
        states[0].yaw_rate = rc_rng_span(-2.0, 2.0);
        states[1].yaw_rate = rc_rng_span(-2.0, 2.0);
        states[1].x = rc_rng_span(0.25, 0.55);
        states[1].y = rc_rng_span(-0.2, 0.2);
        rc_body_build(&params[0], &states[0], &ba);
        rc_body_build(&params[1], &states[1], &bb);
        if (!rc_detect_car_car(&ba, &bb, &man)) {
            continue;
        }
        contact.car_restitution = (hits % 17 == 0) ? 1.0 : 0.2;
        contact.car_friction = (hits % 19 == 0) ? 1.5 : 0.3;
        rc_momentum(params, states, 2, &px0, &py0, &lz0);
        e0 = rc_energy(params, states, 2);
        rc_contact_solve_velocity(params, states, 2, NULL, &contact, &rounds, NULL);
        rc_momentum(params, states, 2, &px1, &py1, &lz1);
        e1 = rc_energy(params, states, 2);
        if (!rc_rel_ok(px0, px1, 1e-12) || !rc_rel_ok(py0, py1, 1e-12) || !rc_rel_ok(lz0, lz1, 1e-12) ||
            e1 > e0 + 1e-12 * (1.0 + e0)) {
            rc_fail_seed("velocity", seed, hits);
            fprintf(stderr, "p %a %a -> %a %a L %a -> %a E %a -> %a rounds %d\n", px0, py0, px1, py1,
                    lz0, lz1, e0, e1, rounds);
            return 1;
        }
        rc_contact_to_world(&states[0], &wx0, &wy0);
        rc_contact_to_world(&states[1], &wx1, &wy1);
        mass = params[0].mass + params[1].mass;
        cx0 = (params[0].mass * states[0].x + params[1].mass * states[1].x) / mass;
        cy0 = (params[0].mass * states[0].y + params[1].mass * states[1].y) / mass;
        rc_contact_solve_position(params, states, 2, NULL, &passes);
        {
            double ax, ay, bx, by;
            rc_contact_to_world(&states[0], &ax, &ay);
            rc_contact_to_world(&states[1], &bx, &by);
            cx1 = (params[0].mass * states[0].x + params[1].mass * states[1].x) / mass;
            cy1 = (params[0].mass * states[0].y + params[1].mass * states[1].y) / mass;
            if (!rc_rel_ok(wx0, ax, 1e-12) || !rc_rel_ok(wy0, ay, 1e-12) || !rc_rel_ok(wx1, bx, 1e-12) ||
                !rc_rel_ok(wy1, by, 1e-12) || !rc_rel_ok(cx0, cx1, 1e-12) || !rc_rel_ok(cy0, cy1, 1e-12)) {
                rc_fail_seed("position", seed, hits);
                return 1;
            }
        }
        hits += 1;
        (void)passes;
    }
    printf("contact impacts %d\n", hits);

    /* every overlapping pair must produce a manifold, including deep side overlap */
    rc_rng_seed(seed ^ 0x0A71ULL);
    for (trial = 0; trial < 4000; ++trial) {
        rc_vehicle_params params[2];
        rc_vehicle_state states[2];
        rc_body ba;
        rc_body bb;
        rc_manifold man;
        int axis;
        int separated = 0;
        params[0] = presets[trial % 3];
        params[1] = presets[(trial / 3) % 3];
        memset(states, 0, sizeof(states));
        states[0].yaw = rc_rng_span(-0.6, 0.6);
        states[1].yaw = rc_rng_span(-0.6, 0.6);
        states[1].x = rc_rng_span(-0.2, 0.45);
        states[1].y = rc_rng_span(-0.25, 0.25);
        rc_body_build(&params[0], &states[0], &ba);
        rc_body_build(&params[1], &states[1], &bb);
        for (axis = 0; axis < 4; ++axis) {
            double ax = (axis == 0) ? ba.fx : ((axis == 1) ? ba.lx : ((axis == 2) ? bb.fx : bb.lx));
            double ay = (axis == 0) ? ba.fy : ((axis == 1) ? ba.ly : ((axis == 2) ? bb.fy : bb.ly));
            double amin = 0.0;
            double amax = 0.0;
            double bmin = 0.0;
            double bmax = 0.0;
            int c;
            amin = amax = ba.corner_x[0] * ax + ba.corner_y[0] * ay;
            bmin = bmax = bb.corner_x[0] * ax + bb.corner_y[0] * ay;
            for (c = 1; c < 4; ++c) {
                double va = ba.corner_x[c] * ax + ba.corner_y[c] * ay;
                double vb = bb.corner_x[c] * ax + bb.corner_y[c] * ay;
                if (va < amin) {
                    amin = va;
                }
                if (va > amax) {
                    amax = va;
                }
                if (vb < bmin) {
                    bmin = vb;
                }
                if (vb > bmax) {
                    bmax = vb;
                }
            }
            if (amax < bmin || bmax < amin) {
                separated = 1;
            }
        }
        if (!separated && !rc_detect_car_car(&ba, &bb, &man)) {
            rc_fail_seed("overlap manifold", seed ^ 0x0A71ULL, trial);
            return 1;
        }
    }

    rc_rng_seed(seed ^ 0x51A9ULL);
    for (trial = 0; trial < 2000; ++trial) {
        rc_vehicle_params params[2];
        rc_vehicle_state a[2];
        rc_vehicle_state b[2];
        rc_body ba;
        rc_body bb;
        rc_manifold man;
        params[0] = presets[trial % 3];
        params[1] = presets[(trial + 1) % 3];
        params[0].mass *= 0.2 + 4.8 * ((trial % 7) / 6.0);
        params[1].yaw_inertia *= 0.2 + 4.8 * ((trial % 11) / 10.0);
        memset(a, 0, sizeof(a));
        a[0].yaw = rc_rng_span(-0.3, 0.3);
        a[1].yaw = ((trial % 2) == 0) ? a[0].yaw : rc_rng_span(-0.3, 0.3);
        a[0].vx = 3.0;
        a[1].vx = -2.0;
        a[0].vy = rc_rng_span(-0.4, 0.4);
        a[1].vy = rc_rng_span(-0.4, 0.4);
        a[1].x = 0.4;
        a[1].y = rc_rng_span(-0.1, 0.1);
        rc_body_build(&params[0], &a[0], &ba);
        rc_body_build(&params[1], &a[1], &bb);
        if (!rc_detect_car_car(&ba, &bb, &man)) {
            continue;
        }
        b[0] = a[1];
        b[1] = a[0];
        {
            rc_vehicle_params swapped[2];
            swapped[0] = params[1];
            swapped[1] = params[0];
            rc_contact_solve_velocity(params, a, 2, NULL, &contact, NULL, NULL);
            rc_contact_solve_velocity(swapped, b, 2, NULL, &contact, NULL, NULL);
        }
        if (fabs(a[0].vx - b[1].vx) > 1e-5 || fabs(a[0].vy - b[1].vy) > 1e-5 ||
            fabs(a[1].vx - b[0].vx) > 1e-5 || fabs(a[1].vy - b[0].vy) > 1e-5) {
            rc_fail_seed("swap", seed ^ 0x51A9ULL, trial);
            fprintf(stderr, "a %a %a %a %a b %a %a %a %a\n", a[0].vx, a[0].vy, a[1].vx, a[1].vy, b[0].vx,
                    b[0].vy, b[1].vx, b[1].vy);
            return 1;
        }
    }

    {
        const char *paths[2] = {"tracks/oval.json", "tracks/course.json"};
        int pi;
        rc_rng_seed(seed ^ 0x9A11ULL);
        for (pi = 0; pi < 2; ++pi) {
            static rc_track skip_track;
            int sample;
            RC_CHECK(rc_fixture_load_track(paths[pi], &skip_track));
            for (sample = 0; sample < 80; ++sample) {
                rc_vehicle_params params;
                rc_vehicle_state state;
                rc_body body;
                rc_manifold skip_m[8];
                rc_manifold full_m[8];
                int ns;
                int nf;
                int idx = (int)(rc_rng_next() % (uint64_t)skip_track.point_count);
                double lat = ((sample % 2) == 0) ? 0.85 : -0.85;
                if (pi == 1) {
                    lat = ((sample % 2) == 0) ? 0.75 : -0.75;
                }
                RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
                state = rc_place_on_track(&skip_track, idx, lat, 0.06 * ((sample % 2) ? 1.0 : -1.0));
                rc_body_build(&params, &state, &body);
                ns = rc_detect_car_wall(&skip_track, &body, 1, skip_m, 8);
                nf = rc_detect_car_wall(&skip_track, &body, 0, full_m, 8);
                if (!rc_same_manifolds(skip_m, ns, full_m, nf)) {
                    rc_fail_seed("wall skip", seed ^ 0x9A11ULL, sample);
                    return 1;
                }
            }
        }
    }

    {
        const char *paths[2] = {"tracks/oval.json", "tracks/course.json"};
        int pi;
        for (pi = 0; pi < 2; ++pi) {
            static rc_track slide_track;
            rc_vehicle_params params;
            rc_contact_params slide_contact;
            int side;
            int speed;
            RC_CHECK(rc_fixture_load_track(paths[pi], &slide_track));
            RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
            RC_CHECK_STATUS(rc_contact_defaults(&slide_contact), RC_OK);
            for (side = -1; side <= 1; side += 2) {
                for (speed = 1; speed <= 8; ++speed) {
                    rc_race race;
                    rc_vehicle_state state;
                    rc_command command;
                    double lo = 0.4;
                    double hi = 1.4;
                    double best = 0.0;
                    double lat;
                    double prev;
                    int step;
                    int slide_hits = 0;
                    int probe;
                    for (probe = 0; probe < 30; ++probe) {
                        double mid = 0.5 * (lo + hi);
                        state = rc_place_on_track(&slide_track, 8, (double)side * mid,
                                                  0.06 * (double)side);
                        state.vx = (double)speed;
                        if (rc_race_init(&race, &params, 1, &state, 1, &slide_track,
                                         &slide_contact) == RC_OK) {
                            best = mid;
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    lat = (double)side * (best - 0.001);
                    state = rc_place_on_track(&slide_track, 8, lat, 0.06 * (double)side);
                    state.vx = (double)speed;
                    RC_CHECK_STATUS(rc_race_init(&race, &params, 1, &state, 1, &slide_track,
                                                 &slide_contact),
                                    RC_OK);
                    command.target_steering_angle = 0.0;
                    command.target_acceleration = 0.0;
                    RC_CHECK_STATUS(rc_race_set_commands(&race, &command, 1), RC_OK);
                    prev = hypot(state.vx, state.vy);
                    for (step = 0; step < 250; ++step) {
                        rc_body body;
                        rc_manifold wall[8];
                        double now;
                        RC_CHECK_STATUS(rc_race_tick(&race), RC_OK);
                        rc_body_build(&params, &race.state[0], &body);
                        if (rc_detect_car_wall(&slide_track, &body, 1, wall, 8) > 0) {
                            slide_hits += 1;
                        }
                        now = hypot(race.state[0].vx, race.state[0].vy);
                        if (now < 0.75 * prev) {
                            fprintf(stderr, "slide %s side %d speed %d tick %d %g -> %g\n",
                                    paths[pi], side, speed, step, prev, now);
                            return 1;
                        }
                        prev = now;
                    }
                    if (slide_hits == 0) {
                        fprintf(stderr, "slide %s side %d speed %d never touched a wall\n", paths[pi],
                                side, speed);
                        return 1;
                    }
                }
            }
        }
    }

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
        rc_vehicle_params params;
        rc_contact_params tunnel_contact;
        int speed_i;
        double speeds[2] = {24.0, 50.0};
        RC_CHECK_STATUS(rc_preset_sprint(&params), RC_OK);
        RC_CHECK_STATUS(rc_contact_defaults(&tunnel_contact), RC_OK);
        rc_rng_seed(seed ^ 0x71E1ULL);
        for (speed_i = 0; speed_i < 2; ++speed_i) {
            int pose;
            for (pose = 0; pose < 20; ++pose) {
                rc_race race;
                rc_vehicle_state state;
                rc_command command;
                int step;
                int idx = (int)(rc_rng_next() % (uint64_t)track.point_count);
                double lat = (pose % 2 == 0) ? 0.7 : -0.7;
                double yaw_off = (pose % 2 == 0) ? 0.9 : -0.9;
                state = rc_place_on_track(&track, idx, lat, yaw_off);
                state.vx = speeds[speed_i];
                if (rc_race_init(&race, &params, 1, &state, 1, &track, &tunnel_contact) != RC_OK) {
                    continue;
                }
                command.target_steering_angle = 0.0;
                command.target_acceleration = 0.0;
                RC_CHECK_STATUS(rc_race_set_commands(&race, &command, 1), RC_OK);
                for (step = 0; step < 40; ++step) {
                    int seg;
                    double s;
                    double off;
                    RC_CHECK_STATUS(rc_race_tick(&race), RC_OK);
                    RC_CHECK(rc_contact_max_depth(&params, race.state, 1, &track) <= RC_CONTACT_DEPTH_MAX);
                    if (rc_track_locate(&track, race.state[0].x, race.state[0].y, &seg, &s, &off) !=
                        RC_OK) {
                        rc_fail_seed("tunnel wall", seed ^ 0x71E1ULL, pose);
                        return 1;
                    }
                }
            }
            {
                rc_race race;
                rc_vehicle_params pair[2];
                rc_vehicle_state states[2];
                rc_command commands[2];
                int step;
                pair[0] = params;
                pair[1] = params;
                states[0] = rc_fixture_pose(2.0, 0.0, 0.0);
                states[1] = rc_fixture_pose(2.0 + params.length + 0.05, 0.0, 3.141592653589793);
                states[0].vx = speeds[speed_i];
                states[1].vx = speeds[speed_i];
                RC_CHECK_STATUS(rc_race_init(&race, pair, 2, states, 2, &track, &tunnel_contact), RC_OK);
                commands[0].target_steering_angle = 0.0;
                commands[0].target_acceleration = 0.0;
                commands[1] = commands[0];
                RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 2), RC_OK);
                for (step = 0; step < 40; ++step) {
                    int seg;
                    double s;
                    double off;
                    RC_CHECK_STATUS(rc_race_tick(&race), RC_OK);
                    RC_CHECK(rc_contact_max_depth(pair, race.state, 2, &track) <= RC_CONTACT_DEPTH_MAX);
                    RC_CHECK_STATUS(rc_track_locate(&track, race.state[0].x, race.state[0].y, &seg, &s,
                                                    &off),
                                    RC_OK);
                    RC_CHECK_STATUS(rc_track_locate(&track, race.state[1].x, race.state[1].y, &seg, &s,
                                                    &off),
                                    RC_OK);
                    if (race.state[0].x > race.state[1].x + 0.05) {
                        rc_fail_seed("tunnel cars", seed ^ 0x71E1ULL, speed_i);
                        return 1;
                    }
                }
            }
        }
    }

    {
        const char *paths[2] = {"tracks/oval.json", "tracks/course.json"};
        int counts[4] = {1, 2, 4, 8};
        int pi;
        int ci;
        double worst = 0.0;
        int max_rounds = 0;
        int max_passes = 0;
        uint64_t race_seed = 0xA11CEB12ULL;
        rc_rng_seed(race_seed);
        for (pi = 0; pi < 2; ++pi) {
            static rc_track race_track;
            RC_CHECK(rc_fixture_load_track(paths[pi], &race_track));
            for (ci = 0; ci < 4; ++ci) {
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
                RC_CHECK_STATUS(rc_contact_defaults(&race_contact), RC_OK);
                for (attempt = 0; attempt < 200 && !placed; ++attempt) {
                    for (i = 0; i < n; ++i) {
                        int idx = (i * race_track.point_count) / n + (int)(rc_rng_next() % 5);
                        double lat = rc_rng_span(-0.35, 0.35);
                        RC_CHECK_STATUS(rc_preset_default(&params[i]), RC_OK);
                        if ((i % 3) == 1) {
                            RC_CHECK_STATUS(rc_preset_touring(&params[i]), RC_OK);
                        } else if ((i % 3) == 2) {
                            RC_CHECK_STATUS(rc_preset_sprint(&params[i]), RC_OK);
                        }
                        params[i].mass *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
                        params[i].yaw_inertia *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
                        states[i] = rc_place_on_track(&race_track, idx, lat, rc_rng_span(-0.15, 0.15));
                        states[i].vx = rc_rng_span(1.0, 8.0);
                        commands[i].target_steering_angle = rc_rng_span(-0.12, 0.12);
                        commands[i].target_acceleration = rc_rng_span(-1.0, 4.0);
                    }
                    placed = rc_race_init(&race, params, n, states, n, &race_track, &race_contact) ==
                             RC_OK;
                }
                if (!placed) {
                    rc_fail_seed("race place", race_seed, pi * 4 + ci);
                    return 1;
                }
                RC_CHECK_STATUS(rc_race_set_commands(&race, commands, n), RC_OK);
                for (step = 0; step < 600; ++step) {
                    rc_vehicle_state staged[RC_MAX_CARS];
                    double depth;
                    double e0;
                    double e1;
                    int rounds = 0;
                    int passes = 0;
                    for (i = 0; i < n; ++i) {
                        staged[i] = race.state[i];
                        RC_CHECK_STATUS(rc_vehicle_step(&params[i], &commands[i], &staged[i]), RC_OK);
                    }
                    e0 = rc_energy(params, staged, n);
                    rc_contact_solve_velocity(params, staged, n, &race_track, &race_contact, &rounds,
                                              NULL);
                    rc_contact_solve_position(params, staged, n, &race_track, &passes);
                    e1 = rc_energy(params, staged, n);
                    if (e1 > e0 + 1e-12 * (1.0 + e0)) {
                        rc_fail_seed("race energy", race_seed, step);
                        return 1;
                    }
                    if (rounds > max_rounds) {
                        max_rounds = rounds;
                    }
                    if (passes > max_passes) {
                        max_passes = passes;
                    }
                    RC_CHECK_STATUS(rc_race_tick(&race), RC_OK);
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
        printf("LARGEST_DEPTH %a\n", worst);
        printf("RACE_ROUNDS %d RACE_PASSES %d\n", max_rounds, max_passes);
        RC_CHECK(worst > 0.0);
    }

    {
        rc_race race;
        rc_vehicle_params params[8];
        rc_vehicle_state states[8];
        rc_command commands[8];
        rc_contact_params pile;
        int i;
        int step;
        int max_rounds = 0;
        int max_passes = 0;
        double worst = 0.0;
        uint64_t pile_seed = 0xBEEF24ULL;
        rc_rng_seed(pile_seed);
        RC_CHECK_STATUS(rc_contact_defaults(&pile), RC_OK);
        for (i = 0; i < 8; ++i) {
            double angle = (double)i * 0.7853981633974483;
            RC_CHECK_STATUS(rc_preset_default(&params[i]), RC_OK);
            params[i].mass *= 0.2 + 4.8 * ((double)i / 7.0);
            params[i].yaw_inertia *= 0.2 + 4.8 * ((double)(7 - i) / 7.0);
            states[i] = rc_fixture_pose(4.0 + 0.92 * cos(angle), 0.92 * sin(angle),
                                        angle + 3.141592653589793);
            states[i].vx = 4.0 + 20.0 * ((double)i / 7.0);
            commands[i].target_steering_angle = 0.0;
            commands[i].target_acceleration = 0.0;
        }
        if (rc_race_init(&race, params, 8, states, 8, &track, &pile) != RC_OK) {
            rc_fail_seed("pile init", pile_seed, 0);
            return 1;
        }
        RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 8), RC_OK);
        for (step = 0; step < 160; ++step) {
            rc_vehicle_state before[8];
            int rounds = 0;
            int passes = 0;
            double depth;
            double e0;
            double e1;
            for (i = 0; i < 8; ++i) {
                before[i] = race.state[i];
                RC_CHECK_STATUS(rc_vehicle_step(&params[i], &commands[i], &before[i]), RC_OK);
            }
            e0 = rc_energy(params, before, 8);
            rc_contact_solve_velocity(params, before, 8, &track, &pile, &rounds, NULL);
            rc_contact_solve_position(params, before, 8, &track, &passes);
            e1 = rc_energy(params, before, 8);
            if (e1 > e0 + 1e-12 * (1.0 + e0)) {
                rc_fail_seed("pile energy", pile_seed, step);
                return 1;
            }
            RC_CHECK_STATUS(rc_race_tick(&race), RC_OK);
            if (rounds > max_rounds) {
                max_rounds = rounds;
            }
            if (passes > max_passes) {
                max_passes = passes;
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
        printf("PILE_DEPTH %a ROUNDS %d PASSES %d\n", worst, max_rounds, max_passes);
        RC_CHECK(worst > 0.0);
    }

    return rc_test_end();
}
