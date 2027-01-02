/* SPDX-License-Identifier: MIT */
#include "contact_test.h"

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

static double rc_point_approach(const rc_vehicle_state *sa,
                                const rc_vehicle_state *sb,
                                int has_b,
                                rc_vec2 point,
                                rc_vec2 normal)
{
    rc_vehicle_state a = *sa;
    rc_vec2 va;
    rc_vec2 vb = rc_vec(0.0, 0.0);
    double wx;
    double wy;
    rc_contact_to_world(&a, &wx, &wy);
    va = rc_vec(wx - a.yaw_rate * (point.y - a.y), wy + a.yaw_rate * (point.x - a.x));
    if (has_b) {
        rc_vehicle_state b = *sb;
        rc_contact_to_world(&b, &wx, &wy);
        vb = rc_vec(wx - b.yaw_rate * (point.y - b.y), wy + b.yaw_rate * (point.x - b.x));
    }
    return rc_vec_dot(rc_vec_sub(vb, va), normal);
}

static int rc_collect_pair_walls(const rc_vehicle_params *params,
                                 const rc_vehicle_state *states,
                                 int n,
                                 rc_manifold *mans,
                                 int cap)
{
    rc_body bodies[3];
    int i;
    int j;
    int count = 0;
    for (i = 0; i < n; ++i) {
        rc_body_build(&params[i], &states[i], &bodies[i]);
    }
    for (i = 0; i < n; ++i) {
        for (j = i + 1; j < n; ++j) {
            rc_manifold man;
            if (rc_detect_car_car(&bodies[i], &bodies[j], &man) && count < cap) {
                man.car_a = i;
                man.car_b = j;
                mans[count] = man;
                count += 1;
            }
        }
    }
    return count;
}

static int rc_place_three(const rc_vehicle_params *base,
                          rc_vehicle_params *params,
                          rc_vehicle_state *states)
{
    double gap;
    int tries;
    for (tries = 0; tries < 200; ++tries) {
        rc_body ba;
        rc_body bb;
        rc_body bc;
        rc_manifold man;
        params[0] = *base;
        params[1] = *base;
        params[2] = *base;
        memset(states, 0, 3 * sizeof(states[0]));
        gap = 0.002 + 0.006 * rc_rng_span(0.0, 1.0);
        states[0].yaw = rc_rng_span(-0.08, 0.08);
        states[1].yaw = rc_rng_span(-0.08, 0.08);
        states[2].yaw = rc_rng_span(-0.08, 0.08);
        states[0].y = rc_rng_span(-0.02, 0.02);
        states[1].x = base->length - gap;
        states[1].y = rc_rng_span(-0.02, 0.02);
        states[2].x = 2.0 * (base->length - gap);
        states[2].y = rc_rng_span(-0.02, 0.02);
        states[0].vx = rc_rng_span(6.0, 14.0);
        states[1].vx = rc_rng_span(-0.4, 0.4);
        states[2].vx = rc_rng_span(-0.4, 0.4);
        states[0].vy = rc_rng_span(-0.3, 0.3);
        states[1].vy = rc_rng_span(-0.3, 0.3);
        states[2].vy = rc_rng_span(-0.3, 0.3);
        states[0].yaw_rate = rc_rng_span(-0.4, 0.4);
        states[1].yaw_rate = rc_rng_span(-0.4, 0.4);
        states[2].yaw_rate = rc_rng_span(-0.4, 0.4);
        rc_body_build(&params[0], &states[0], &ba);
        rc_body_build(&params[1], &states[1], &bb);
        rc_body_build(&params[2], &states[2], &bc);
        if (rc_detect_car_car(&ba, &bb, &man) && rc_detect_car_car(&bb, &bc, &man)) {
            return 1;
        }
    }
    return 0;
}

int main(void)
{
    rc_vehicle_params presets[3];
    rc_contact_params contact;
    uint64_t seed = 0xC0FFEE01BULL;
    int trial;
    int hits = 0;

    RC_CHECK_STATUS(rc_preset_default(&presets[0]), RC_OK);
    RC_CHECK_STATUS(rc_preset_touring(&presets[1]), RC_OK);
    RC_CHECK_STATUS(rc_preset_sprint(&presets[2]), RC_OK);
    RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);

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
        uint64_t pile_seed = 0x71EF7ULL;
        int cases = 0;
        rc_rng_seed(pile_seed);
        RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
        while (cases < 20000) {
            rc_vehicle_params params[3];
            rc_vehicle_state states[3];
            rc_manifold mans[8];
            int nm;
            int m;
            int p;
            if (!rc_place_three(&presets[cases % 3], params, states)) {
                rc_fail_seed("three place", pile_seed, cases);
                return 1;
            }
            rc_contact_solve_velocity(params, states, 3, NULL, &contact, NULL, NULL);
            nm = rc_collect_pair_walls(params, states, 3, mans, 8);
            for (m = 0; m < nm; ++m) {
                for (p = 0; p < mans[m].count; ++p) {
                    rc_vec2 point = rc_vec(mans[m].point[p].x, mans[m].point[p].y);
                    rc_vec2 normal = rc_vec(mans[m].nx, mans[m].ny);
                    double un = rc_point_approach(&states[mans[m].car_a],
                                                  mans[m].car_b >= 0 ? &states[mans[m].car_b] : NULL,
                                                  mans[m].car_b >= 0, point, normal);
                    if (un < -2.0e-6) {
                        rc_fail_seed("leftover approach", pile_seed, cases);
                        fprintf(stderr, "un %a\n", un);
                        return 1;
                    }
                }
            }
            cases += 1;
        }
        RC_CHECK(cases == 20000);
    }

    {
        static const int order[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2},
                                        {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
        uint64_t num_seed = 0x71EF8ULL;
        int cases = 0;
        rc_rng_seed(num_seed);
        RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
        while (cases < 20000) {
            rc_vehicle_params params[3];
            rc_vehicle_state states[3];
            rc_vehicle_state ref[3];
            int oi;
            if (!rc_place_three(&presets[cases % 3], params, states)) {
                rc_fail_seed("number place", num_seed, cases);
                return 1;
            }
            ref[0] = states[0];
            ref[1] = states[1];
            ref[2] = states[2];
            rc_contact_solve_velocity(params, ref, 3, NULL, &contact, NULL, NULL);
            for (oi = 0; oi < 6; ++oi) {
                rc_vehicle_params mapped_p[3];
                rc_vehicle_state mapped_s[3];
                rc_vehicle_state back[3];
                int i;
                for (i = 0; i < 3; ++i) {
                    mapped_p[i] = params[order[oi][i]];
                    mapped_s[i] = states[order[oi][i]];
                }
                rc_contact_solve_velocity(mapped_p, mapped_s, 3, NULL, &contact, NULL, NULL);
                for (i = 0; i < 3; ++i) {
                    back[order[oi][i]] = mapped_s[i];
                }
                for (i = 0; i < 3; ++i) {
                    if (fabs(back[i].vx - ref[i].vx) > 1e-6 || fabs(back[i].vy - ref[i].vy) > 1e-6 ||
                        fabs(back[i].yaw_rate - ref[i].yaw_rate) > 1e-6) {
                        rc_fail_seed("car numbering", num_seed, cases);
                        fprintf(stderr, "order %d car %d\n", oi, i);
                        return 1;
                    }
                }
            }
            cases += 1;
        }
        RC_CHECK(cases == 20000);
        printf("three-car cases 20000\n");
    }

    return rc_test_end();
}
