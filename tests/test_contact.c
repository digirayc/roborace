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
        states[0].yaw = rc_rng_span(-3.141592653589793, 3.141592653589793);
        states[1].yaw = ((hits % 2) == 0) ? states[0].yaw
                                          : rc_rng_span(-3.141592653589793, 3.141592653589793);
        states[0].vx = rc_rng_span(-15.0, 15.0);
        states[1].vx = rc_rng_span(-15.0, 15.0);
        states[0].vy = rc_rng_span(-15.0, 15.0);
        states[1].vy = rc_rng_span(-15.0, 15.0);
        states[0].yaw_rate = rc_rng_span(-2.0, 2.0);
        states[1].yaw_rate = rc_rng_span(-2.0, 2.0);
        states[1].x = rc_rng_span(-0.45, 0.45);
        states[1].y = rc_rng_span(-0.35, 0.35);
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
        RC_CHECK(passes >= 0);
    }
    RC_CHECK(hits == 100000);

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
    hits = 0;
    while (hits < 100000) {
        rc_vehicle_params params[2];
        rc_vehicle_state a[2];
        rc_vehicle_state b[2];
        rc_body ba;
        rc_body bb;
        rc_manifold man;
        params[0] = presets[hits % 3];
        params[1] = presets[(hits + 1) % 3];
        params[0].mass *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
        params[1].mass *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
        params[0].yaw_inertia *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
        params[1].yaw_inertia *= 0.2 + 4.8 * rc_rng_span(0.0, 1.0);
        memset(a, 0, sizeof(a));
        a[0].yaw = rc_rng_span(-3.141592653589793, 3.141592653589793);
        a[1].yaw = ((hits % 2) == 0) ? a[0].yaw
                                      : rc_rng_span(-3.141592653589793, 3.141592653589793);
        a[0].vx = rc_rng_span(-15.0, 15.0);
        a[1].vx = rc_rng_span(-15.0, 15.0);
        a[0].vy = rc_rng_span(-15.0, 15.0);
        a[1].vy = rc_rng_span(-15.0, 15.0);
        a[1].x = rc_rng_span(-0.45, 0.45);
        a[1].y = rc_rng_span(-0.35, 0.35);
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
        if (fabs(a[0].vx - b[1].vx) > 1e-9 || fabs(a[0].vy - b[1].vy) > 1e-9 ||
            fabs(a[1].vx - b[0].vx) > 1e-9 || fabs(a[1].vy - b[0].vy) > 1e-9 ||
            fabs(a[0].yaw_rate - b[1].yaw_rate) > 1e-9 ||
            fabs(a[1].yaw_rate - b[0].yaw_rate) > 1e-9) {
            rc_fail_seed("swap", seed ^ 0x51A9ULL, hits);
            fprintf(stderr, "a %a %a %a %a b %a %a %a %a\n", a[0].vx, a[0].vy, a[1].vx, a[1].vy, b[0].vx,
                    b[0].vy, b[1].vx, b[1].vy);
            return 1;
        }
        hits += 1;
    }
    RC_CHECK(hits == 100000);

    {
        rc_vehicle_params params[2];
        rc_vehicle_state states[2];
        rc_body ba;
        rc_body bb;
        rc_manifold man;
        RC_CHECK_STATUS(rc_preset_default(&params[0]), RC_OK);
        params[1] = params[0];
        params[0].lf = 0.24;
        params[0].lr = 0.06;
        params[0].length = 0.40;
        params[0].width = 0.20;
        params[1] = params[0];
        memset(states, 0, sizeof(states));
        states[1].x = 0.48;
        states[1].yaw = 3.141592653589793;
        rc_body_build(&params[0], &states[0], &ba);
        rc_body_build(&params[1], &states[1], &bb);
        RC_CHECK(rc_detect_car_car(&ba, &bb, &man));
        RC_CHECK(fabs(ba.cx - 0.09) < 1e-12);
    }

    {
        const char *paths[2] = {"tracks/oval.json", "tracks/course.json"};
        int pi;
        int wall_contacts = 0;
        rc_rng_seed(seed ^ 0x9A11ULL);
        for (pi = 0; pi < 2; ++pi) {
            static rc_track skip_track;
            int sample;
            rc_vehicle_params params;
            RC_CHECK(rc_fixture_load_track(paths[pi], &skip_track));
            RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
            for (sample = 0; sample < 50000; ++sample) {
                rc_vehicle_state state;
                rc_body body;
                rc_manifold skip_m[8];
                rc_manifold full_m[8];
                int ns;
                int nf;
                int idx = (int)(rc_rng_next() % (uint64_t)skip_track.point_count);
                double lat = rc_rng_span(-1.6, 1.6);
                state = rc_place_on_track(&skip_track, idx, lat,
                                          rc_rng_span(-3.141592653589793, 3.141592653589793));
                rc_body_build(&params, &state, &body);
                ns = rc_detect_car_wall(&skip_track, &body, 1, skip_m, 8);
                nf = rc_detect_car_wall(&skip_track, &body, 0, full_m, 8);
                if (!rc_same_manifolds(skip_m, ns, full_m, nf)) {
                    rc_fail_seed("wall skip", seed ^ 0x9A11ULL, sample);
                    return 1;
                }
                if (ns > 0) {
                    wall_contacts += 1;
                }
            }
        }
        RC_CHECK(wall_contacts >= 20000);
    }

    {
        const char *paths[2] = {"tracks/oval.json", "tracks/course.json"};
        int pi;
        for (pi = 0; pi < 2; ++pi) {
            static rc_track slide_track;
            rc_contact_params slide_contact;
            int preset;
            int side;
            int speed;
            int point;
            RC_CHECK(rc_fixture_load_track(paths[pi], &slide_track));
            RC_CHECK_STATUS(rc_contact_defaults(&slide_contact), RC_OK);
            for (preset = 0; preset < 3; ++preset) {
              rc_vehicle_params params = presets[preset];
              for (point = 0; point < slide_track.point_count; ++point) {
               for (side = -1; side <= 1; side += 2) {
                double lo = 0.05;
                double hi = 2.0;
                double best = -1.0;
                int probe;
                for (probe = 0; probe < 24; ++probe) {
                    rc_vehicle_state state;
                    rc_body body;
                    rc_manifold wall[8];
                    int seg;
                    double s;
                    double off;
                    double mid = 0.5 * (lo + hi);
                    state = rc_place_on_track(&slide_track, point, (double)side * mid,
                                              0.0);
                    rc_body_build(&params, &state, &body);
                    if (rc_track_locate(&slide_track, state.x, state.y, &seg, &s, &off) == RC_OK &&
                        rc_detect_car_wall(&slide_track, &body, 1, wall, 8) == 0) {
                        best = mid;
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                if (best < 0.0) {
                    continue;
                }
                for (speed = 1; speed <= 8; ++speed) {
                    rc_race race;
                    rc_vehicle_state state;
                    rc_command command;
                    double lat = (double)side * (best - 0.001);
                    double prev;
                    int step;
                    int slide_hits = 0;
                    state = rc_place_on_track(&slide_track, point, lat, 0.0);
                    state.vx = (double)speed;
                    state.vy = 0.35 * (double)side;
                    RC_CHECK_STATUS(rc_race_init(&race, &params, 1, &state, 1, &slide_track,
                                                 &slide_contact),
                                    RC_OK);
                    command.target_steering_angle = 0.0;
                    command.target_acceleration = 0.0;
                    RC_CHECK_STATUS(rc_race_set_commands(&race, &command, 1), RC_OK);
                    prev = hypot(state.vx, state.vy);
                    for (step = 0; step < 30; ++step) {
                        rc_body body;
                        rc_manifold wall[8];
                        double now;
                        RC_CHECK_STATUS(rc_race_tick(&race), RC_OK);
                        if (slide_hits == 0) {
                            rc_body_build(&params, &race.state[0], &body);
                            if (rc_detect_car_wall(&slide_track, &body, 1, wall, 8) > 0) {
                                slide_hits = 1;
                            }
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
                        fprintf(stderr, "slide %s preset %d point %d side %d speed %d never touched a wall\n",
                                paths[pi], preset, point, side, speed);
                        return 1;
                    }
                }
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
            int tries = 0;
            for (pose = 0; pose < 1000; ++pose) {
                rc_race race;
                rc_vehicle_state state;
                rc_command command;
                int step;
                int idx = (int)(rc_rng_next() % (uint64_t)track.point_count);
                double side = (rc_rng_next() & 1u) ? 1.0 : -1.0;
                double lat = side * rc_rng_span(0.55, 0.95);
                double yaw_off = side * rc_rng_span(0.4, 1.2);
                state = rc_place_on_track(&track, idx, lat, yaw_off);
                state.vx = speeds[speed_i];
                if (rc_race_init(&race, &params, 1, &state, 1, &track, &tunnel_contact) != RC_OK) {
                    pose -= 1;
                    tries += 1;
                    if (tries > 20000) {
                        rc_fail_seed("tunnel place", seed ^ 0x71E1ULL, pose);
                        return 1;
                    }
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
                int pair_i;
                int pair_tries = 0;
                for (pair_i = 0; pair_i < 1000; ++pair_i) {
                    rc_race race;
                    rc_vehicle_params pair[2];
                    rc_vehicle_state states[2];
                    rc_command commands[2];
                    int step;
                    int idx = (int)(rc_rng_next() % (uint64_t)track.point_count);
                    double lat = rc_rng_span(-0.2, 0.2);
                    double gap = 0.04 + 0.08 * rc_rng_span(0.0, 1.0);
                    pair[0] = params;
                    pair[1] = params;
                    states[0] = rc_place_on_track(&track, idx, lat, 0.0);
                    states[1] = rc_place_on_track(&track, idx, lat, 3.141592653589793);
                    states[1].x = states[0].x + (params.length + gap) * cos(states[0].yaw);
                    states[1].y = states[0].y + (params.length + gap) * sin(states[0].yaw);
                    states[0].vx = speeds[speed_i];
                    states[1].vx = speeds[speed_i];
                    if (rc_race_init(&race, pair, 2, states, 2, &track, &tunnel_contact) != RC_OK) {
                        pair_i -= 1;
                        pair_tries += 1;
                        if (pair_tries > 20000) {
                            rc_fail_seed("tunnel pair place", seed ^ 0x71E1ULL, pair_i);
                            return 1;
                        }
                        continue;
                    }
                    commands[0].target_steering_angle = 0.0;
                    commands[0].target_acceleration = 0.0;
                    commands[1] = commands[0];
                    RC_CHECK_STATUS(rc_race_set_commands(&race, commands, 2), RC_OK);
                    for (step = 0; step < 40; ++step) {
                        int seg;
                        double s;
                        double off;
                        RC_CHECK_STATUS(rc_race_tick(&race), RC_OK);
                        RC_CHECK(rc_contact_max_depth(pair, race.state, 2, &track) <=
                                 RC_CONTACT_DEPTH_MAX);
                        RC_CHECK_STATUS(
                            rc_track_locate(&track, race.state[0].x, race.state[0].y, &seg, &s, &off),
                            RC_OK);
                        RC_CHECK_STATUS(
                            rc_track_locate(&track, race.state[1].x, race.state[1].y, &seg, &s, &off),
                            RC_OK);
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
        RC_CHECK(worst > 0.0);
    }

    {
        int pile_i;
        int max_rounds = 0;
        int max_passes = 0;
        double worst = 0.0;
        uint64_t pile_seed = 0xBEEF24ULL;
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

    {
        static rc_track_point pts[8];
        static rc_track corner;
        int lines[1] = {0};
        rc_vehicle_params params;
        int i;
        int checked = 0;
        int mismatch = 0;
        pts[0] = (rc_track_point){0.0, 0.0, 1.0, 1.0};
        pts[1] = (rc_track_point){4.0, 0.0, 1.0, 1.0};
        pts[2] = (rc_track_point){8.0, 0.0, 1.0, 1.0};
        pts[3] = (rc_track_point){8.0, 4.0, 1.0, 1.0};
        pts[4] = (rc_track_point){8.0, 8.0, 1.0, 1.0};
        pts[5] = (rc_track_point){4.0, 8.0, 1.0, 1.0};
        pts[6] = (rc_track_point){0.0, 8.0, 1.0, 1.0};
        pts[7] = (rc_track_point){0.0, 4.0, 1.0, 1.0};
        RC_CHECK_STATUS(rc_track_build(&corner, pts, 8, lines, 1), RC_OK);
        RC_CHECK_STATUS(rc_preset_default(&params), RC_OK);
        params.width = 0.15;
        params.length = 0.20;
        params.lf = 0.08;
        params.lr = 0.08;
        for (i = 0; i < 2; ++i) {
            int sample;
            if (i == 1) {
                pts[0] = (rc_track_point){0.0, 0.0, 0.6, 0.6};
                pts[1] = (rc_track_point){4.0, 0.0, 0.6, 0.6};
                pts[2] = (rc_track_point){8.0, 0.0, 0.6, 0.6};
                pts[3] = (rc_track_point){6.0, 2.0, 0.6, 0.6};
                pts[4] = (rc_track_point){4.0, 4.0, 0.6, 0.6};
                pts[5] = (rc_track_point){2.0, 2.0, 0.6, 0.6};
                pts[6] = (rc_track_point){0.0, 3.0, 0.6, 0.6};
                pts[7] = (rc_track_point){0.0, 1.5, 0.6, 0.6};
                RC_CHECK_STATUS(rc_track_build(&corner, pts, 8, lines, 1), RC_OK);
            }
            rc_rng_seed(seed ^ (uint64_t)0xC0A4E ^ (uint64_t)i);
            mismatch = 0;
            checked = 0;
            for (sample = 0; sample < 4000; ++sample) {
                int idx = (int)(rc_rng_next() % 8u);
                int next = (idx + 1) % 8;
                int wall_side = (rc_rng_next() & 1u) ? 0 : 1;
                double t = rc_rng_span(0.25, 0.75);
                double outward = (rc_rng_next() & 1u) ? 0.02 : -0.02;
                double ax;
                double ay;
                double bx;
                double by;
                double dx;
                double dy;
                double len;
                double nx;
                double ny;
                double x;
                double y;
                int seg;
                double s;
                double off;
                int on_track;
                rc_vehicle_state state;
                rc_body body;
                rc_manifold wall[8];
                int hit;
                if (wall_side == 0) {
                    ax = corner.left_x[idx];
                    ay = corner.left_y[idx];
                    bx = corner.left_x[next];
                    by = corner.left_y[next];
                } else {
                    ax = corner.right_x[idx];
                    ay = corner.right_y[idx];
                    bx = corner.right_x[next];
                    by = corner.right_y[next];
                }
                dx = bx - ax;
                dy = by - ay;
                len = hypot(dx, dy);
                nx = -dy / len;
                ny = dx / len;
                if (wall_side == 1) {
                    nx = -nx;
                    ny = -ny;
                }
                x = ax + t * dx + outward * nx;
                y = ay + t * dy + outward * ny;
                on_track = rc_track_locate(&corner, x, y, &seg, &s, &off) == RC_OK;
                memset(&state, 0, sizeof(state));
                state.x = x - 0.5 * params.width * nx;
                state.y = y - 0.5 * params.width * ny;
                state.yaw = atan2(ny, nx) - 1.5707963267948966;
                rc_body_build(&params, &state, &body);
                hit = rc_detect_car_wall(&corner, &body, 1, wall, 8) > 0;
                checked += 1;
                if ((outward > 0.0 && on_track) || (outward < 0.0 && !on_track) ||
                    (outward > 0.0 && !hit) || (outward < 0.0 && hit)) {
                    mismatch += 1;
                }
            }
            RC_CHECK(checked == 4000);
            RC_CHECK(mismatch == 0);
        }
        printf("corner side checks 8000\n");
    }

    return rc_test_end();
}
