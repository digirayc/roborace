/* SPDX-License-Identifier: MIT */
#include "contact_test.h"
#include "track_json.h"

static int rc_load_track(const char *path, rc_track *track)
{
    static char buf[RC_TRACK_JSON_MAX];
    static rc_track_point points[RC_TRACK_MAX_POINTS];
    char name[RC_TRACK_NAME_MAX];
    int lines[RC_TRACK_MAX_LINES];
    FILE *fp = fopen(path, "rb");
    size_t len;
    int n = 0;
    int ln = 0;
    if (fp == NULL) {
        return 0;
    }
    len = fread(buf, 1, sizeof(buf), fp);
    if (ferror(fp) || !feof(fp)) {
        fclose(fp);
        return 0;
    }
    fclose(fp);
    if (rc_track_json_read(buf, len, name, sizeof(name), points, RC_TRACK_MAX_POINTS, &n, lines,
                           RC_TRACK_MAX_LINES, &ln) != RC_OK) {
        return 0;
    }
    return rc_track_build(track, points, n, lines, ln) == RC_OK;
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

static double rc_wall_dist(const rc_track *track, double x, double y)
{
    int i;
    int side;
    double best = 1.0e300;
    for (side = 0; side < 2; ++side) {
        for (i = 0; i < track->point_count; ++i) {
            int next = (i + 1) % track->point_count;
            double ax = (side == 0) ? track->left_x[i] : track->right_x[i];
            double ay = (side == 0) ? track->left_y[i] : track->right_y[i];
            double bx = (side == 0) ? track->left_x[next] : track->right_x[next];
            double by = (side == 0) ? track->left_y[next] : track->right_y[next];
            double abx = bx - ax;
            double aby = by - ay;
            double len2 = abx * abx + aby * aby;
            double t = 0.0;
            double qx;
            double qy;
            double dx;
            double dy;
            double dist;
            if (len2 > 0.0) {
                t = ((x - ax) * abx + (y - ay) * aby) / len2;
                if (t < 0.0) {
                    t = 0.0;
                }
                if (t > 1.0) {
                    t = 1.0;
                }
            }
            if (t == 0.0) {
                qx = ax;
                qy = ay;
            } else if (t == 1.0) {
                qx = bx;
                qy = by;
            } else {
                qx = ax + abx * t;
                qy = ay + aby * t;
            }
            dx = x - qx;
            dy = y - qy;
            dist = hypot(dx, dy);
            if (dist < best) {
                best = dist;
            }
        }
    }
    return best;
}

static int rc_build_polygon(rc_track *track, int corners, double angle)
{
    static rc_track_point pts[16];
    int lines[1] = {0};
    int n = 0;
    int c;
    int per = 1;
    double radius = 10.0;
    double width = 1.0;
    while (corners * per < 8) {
        per += 1;
    }
    for (c = 0; c < corners; ++c) {
        int k;
        double a0 = angle + (2.0 * 3.141592653589793 * (double)c) / (double)corners;
        double a1 = angle + (2.0 * 3.141592653589793 * (double)(c + 1)) / (double)corners;
        double x0 = radius * cos(a0);
        double y0 = radius * sin(a0);
        double x1 = radius * cos(a1);
        double y1 = radius * sin(a1);
        for (k = 0; k < per; ++k) {
            double t = (double)k / (double)per;
            pts[n].x = x0 + t * (x1 - x0);
            pts[n].y = y0 + t * (y1 - y0);
            pts[n].left = width;
            pts[n].right = width;
            n += 1;
        }
    }
    return rc_track_build(track, pts, n, lines, 1) == RC_OK;
}

int main(void)
{
    rc_vehicle_params presets[3];
    rc_contact_params contact;
    uint64_t seed = 0xC0FFEE01BULL;
    static rc_track track;

    RC_CHECK_STATUS(rc_preset_default(&presets[0]), RC_OK);
    RC_CHECK_STATUS(rc_preset_touring(&presets[1]), RC_OK);
    RC_CHECK_STATUS(rc_preset_sprint(&presets[2]), RC_OK);
    RC_CHECK_STATUS(rc_contact_defaults(&contact), RC_OK);
    RC_CHECK(rc_load_track("tracks/oval.json", &track));

    {
        const char *paths[2] = {"tracks/oval.json", "tracks/course.json"};
        int pi;
        int wall_contacts = 0;
        rc_rng_seed(seed ^ 0x9A11ULL);
        for (pi = 0; pi < 2; ++pi) {
            static rc_track skip_track;
            int sample;
            rc_vehicle_params params;
            RC_CHECK(rc_load_track(paths[pi], &skip_track));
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
        const double headings[3] = {-0.06, 0.0, 0.06};
        int pi;
        for (pi = 0; pi < 2; ++pi) {
            static rc_track slide_track;
            rc_contact_params slide_contact;
            int preset;
            int side;
            int speed;
            int point;
            int hi;
            RC_CHECK(rc_load_track(paths[pi], &slide_track));
            RC_CHECK_STATUS(rc_contact_defaults(&slide_contact), RC_OK);
            for (preset = 0; preset < 3; ++preset) {
              rc_vehicle_params params = presets[preset];
              for (point = 0; point < slide_track.point_count; ++point) {
               for (side = -1; side <= 1; side += 2) {
                for (hi = 0; hi < 3; ++hi) {
                double lo = 0.05;
                double hi_lat = 2.0;
                double best = -1.0;
                int probe;
                for (probe = 0; probe < 24; ++probe) {
                    rc_vehicle_state state;
                    rc_body body;
                    rc_manifold wall[8];
                    int seg;
                    double s;
                    double off;
                    double mid = 0.5 * (lo + hi_lat);
                    state = rc_place_on_track(&slide_track, point, (double)side * mid, headings[hi]);
                    rc_body_build(&params, &state, &body);
                    if (rc_track_locate(&slide_track, state.x, state.y, &seg, &s, &off) == RC_OK &&
                        rc_detect_car_wall(&slide_track, &body, 1, wall, 8) == 0) {
                        best = mid;
                        lo = mid;
                    } else {
                        hi_lat = mid;
                    }
                }
                if (best < 0.0) {
                    continue;
                }
                for (speed = 1; speed <= 8; ++speed) {
                    rc_race race;
                    rc_vehicle_state state;
                    rc_command command;
                    double inset = (headings[hi] == 0.0) ? 0.001 : 0.00015;
                    double lat = (double)side * (best - inset);
                    double prev;
                    int step;
                    int slide_hits = 0;
                    state = rc_place_on_track(&slide_track, point, lat, headings[hi]);
                    if (headings[hi] == 0.0) {
                        state.vx = (double)speed;
                        state.vy = 0.35 * (double)side;
                    } else {
                        double latv = 0.22 + 0.065 * (double)speed;
                        double wx = (double)speed * slide_track.dir_x[point] +
                                    latv * (double)side * slide_track.nrm_x[point];
                        double wy = (double)speed * slide_track.dir_y[point] +
                                    latv * (double)side * slide_track.nrm_y[point];
                        double c = cos(state.yaw);
                        double s = sin(state.yaw);
                        state.vx = wx * c + wy * s;
                        state.vy = -wx * s + wy * c;
                    }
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
        static rc_track corner;
        int shapes[3] = {3, 4, 5};
        int si;
        uint64_t corner_seed = 0xC0A4E01BULL;
        int total = 0;
        for (si = 0; si < 3; ++si) {
            int angle_i;
            int checked = 0;
            int mismatch = 0;
            rc_rng_seed(corner_seed ^ (uint64_t)shapes[si]);
            angle_i = 0;
            while (checked < 100000 || angle_i < 100) {
                double angle = rc_rng_span(-3.141592653589793, 3.141592653589793);
                int sample;
                int per = 1;
                while (shapes[si] * per < 8) {
                    per += 1;
                }
                RC_CHECK(rc_build_polygon(&corner, shapes[si], angle));
                for (sample = 0; sample < 1000; ++sample) {
                    int corner_i = (int)(rc_rng_next() % (uint64_t)shapes[si]);
                    int wall_side = (rc_rng_next() & 1u) ? 0 : 1;
                    int idx = corner_i * per;
                    double cx;
                    double cy;
                    double x;
                    double y;
                    int seg;
                    double s;
                    double off;
                    int on_track;
                    int solid;
                    if (wall_side == 0) {
                        cx = corner.left_x[idx];
                        cy = corner.left_y[idx];
                    } else {
                        cx = corner.right_x[idx];
                        cy = corner.right_y[idx];
                    }
                    x = cx + rc_rng_span(-0.02, 0.02);
                    y = cy + rc_rng_span(-0.02, 0.02);
                    if (hypot(x - cx, y - cy) > 0.02) {
                        sample -= 1;
                        continue;
                    }
                    if (rc_wall_dist(&corner, x, y) < 1.0e-8) {
                        sample -= 1;
                        continue;
                    }
                    on_track = rc_track_locate(&corner, x, y, &seg, &s, &off) == RC_OK;
                    solid = rc_wall_point_solid(&corner, rc_vec(x, y));
                    checked += 1;
                    if ((solid && on_track) || (!solid && !on_track)) {
                        mismatch += 1;
                    }
                }
                angle_i += 1;
            }
            RC_CHECK(checked >= 100000);
            RC_CHECK(mismatch == 0);
            total += checked;
        }
        printf("corner side checks %d\n", total);
    }

    return rc_test_end();
}
