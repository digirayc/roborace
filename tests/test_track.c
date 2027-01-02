/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"
#include "track_json.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int read_file(const char *path, char *buf, size_t cap, size_t *len)
{
    FILE *fp = fopen(path, "rb");
    size_t n;
    if (fp == NULL) {
        return 0;
    }
    n = fread(buf, 1, cap, fp);
    if (ferror(fp) || !feof(fp)) {
        fclose(fp);
        return 0;
    }
    fclose(fp);
    *len = n;
    return 1;
}

static rc_status load_track_file(const char *path,
                                 rc_track_point *points,
                                 int *n,
                                 int *lines,
                                 int *ln)
{
    static char buf[RC_TRACK_JSON_MAX];
    char name[RC_TRACK_NAME_MAX];
    size_t len = 0;
    if (!read_file(path, buf, sizeof(buf), &len)) {
        return RC_ERR_TRACK;
    }
    return rc_track_json_read(buf, len, name, sizeof(name), points, RC_TRACK_MAX_POINTS, n, lines,
                              RC_TRACK_MAX_LINES, ln);
}

static void copy_points(rc_track_point *dst, const rc_track_point *src, int n)
{
    int i;
    for (i = 0; i < n; ++i) {
        dst[i] = src[i];
    }
}

static void test_shipped_tracks(void)
{
    static rc_track track;
    static rc_track_point points[RC_TRACK_MAX_POINTS];
    int lines[RC_TRACK_MAX_LINES];
    int n = 0;
    int ln = 0;

    RC_CHECK_STATUS(load_track_file("tracks/oval.json", points, &n, lines, &ln), RC_OK);
    RC_CHECK(n == 156);
    RC_CHECK(ln == 2);
    RC_CHECK(lines[0] == 20 && lines[1] == 78);
    RC_CHECK_STATUS(rc_track_build(&track, points, n, lines, ln), RC_OK);
    RC_CHECK(fabs(track.length - 38.844188257458917) < 1e-9);

    RC_CHECK_STATUS(load_track_file("tracks/course.json", points, &n, lines, &ln), RC_OK);
    RC_CHECK(n == 228);
    RC_CHECK(ln == 3);
    RC_CHECK(lines[0] == 40 && lines[1] == 85 && lines[2] == 167);
    RC_CHECK_STATUS(rc_track_build(&track, points, n, lines, ln), RC_OK);
    RC_CHECK(fabs(track.length - 55.791656611225768) < 1e-9);
}

static void expect_track_error(const rc_track_point *points, int n, const int *lines, int ln)
{
    static rc_track track;
    rc_status st = rc_track_build(&track, points, n, lines, ln);
    RC_CHECK(st == RC_ERR_TRACK || st == RC_ERR_NONFINITE);
}

static void make_circle(rc_track_point *pts, int n, double radius, double width)
{
    int i;
    for (i = 0; i < n; ++i) {
        double a = (double)i * (2.0 * 3.14159265358979323846 / (double)n);
        pts[i].x = radius * cos(a);
        pts[i].y = radius * sin(a);
        pts[i].left = width;
        pts[i].right = width;
    }
}

static void test_one_rule_tracks(void)
{
    static rc_track_point pts[RC_TRACK_MAX_POINTS];
    static rc_track track;
    int lines[2] = {0, 4};

    make_circle(pts, 16, 4.0, 1.0);
    RC_CHECK_STATUS(rc_track_build(&track, pts, 16, lines, 1), RC_OK);

    /* Count rules reject before the geometry is inspected.
     * Seven points of this circle also fail the ahead/behind rule and the thin-solid rule. */
    RC_CHECK_STATUS(rc_track_build(&track, pts, 7, lines, 1), RC_ERR_TRACK);
    RC_CHECK(track.point_count == 0);
    RC_CHECK_STATUS(rc_track_build(&track, pts, 16, lines, 0), RC_ERR_TRACK);

    make_circle(pts, 16, 4.0, 1.0);
    pts[3].x = nan("");
    RC_CHECK_STATUS(rc_track_build(&track, pts, 16, lines, 1), RC_ERR_NONFINITE);

    /* Coordinate limit. Moving one point to 10000.1 also fails the geometry rules. */
    make_circle(pts, 16, 4.0, 1.0);
    pts[3].x = 10000.1;
    RC_CHECK_STATUS(rc_track_build(&track, pts, 16, lines, 1), RC_ERR_TRACK);

    make_circle(pts, 16, 4.0, 1.0);
    pts[3].left = 0.0;
    RC_CHECK_STATUS(rc_track_build(&track, pts, 16, lines, 1), RC_ERR_TRACK);

    /* Centre segment only: shorten one oval segment to 0.04 m. Walls stay longer than 0.001 m. */
    {
        static rc_track_point oval[RC_TRACK_MAX_POINTS];
        int olines[RC_TRACK_MAX_LINES];
        int on = 0;
        int oln = 0;
        double dx;
        double dy;
        double len;
        RC_CHECK_STATUS(load_track_file("tracks/oval.json", oval, &on, olines, &oln), RC_OK);
        dx = oval[2].x - oval[1].x;
        dy = oval[2].y - oval[1].y;
        len = hypot(dx, dy);
        oval[2].x = oval[1].x + dx * (0.04 / len);
        oval[2].y = oval[1].y + dy * (0.04 / len);
        RC_CHECK_STATUS(rc_track_build(&track, oval, on, olines, oln), RC_ERR_TRACK);
    }

    /* Wall segment only: hairpin left width 1.594 leaves wall segments under 0.001 m. */
    {
        static rc_track_point course[RC_TRACK_MAX_POINTS];
        int clines[RC_TRACK_MAX_LINES];
        int cn = 0;
        int cln = 0;
        int k;
        RC_CHECK_STATUS(load_track_file("tracks/course.json", course, &cn, clines, &cln), RC_OK);
        for (k = 65; k <= 79; ++k) {
            course[k].left = 1.594;
        }
        RC_CHECK_STATUS(rc_track_build(&track, course, cn, clines, cln), RC_ERR_TRACK);
    }

    /* Ahead/behind: left width 4.10 puts the next wall point behind the cross-section. */
    pts[0] = (rc_track_point){0.0, 0.0, 1.0, 1.0};
    pts[1] = (rc_track_point){4.0, 0.0, 1.0, 1.0};
    pts[2] = (rc_track_point){8.0, 0.0, 1.0, 1.0};
    pts[3] = (rc_track_point){8.0, 4.0, 1.0, 1.0};
    pts[4] = (rc_track_point){8.0, 8.0, 1.0, 1.0};
    pts[5] = (rc_track_point){4.0, 8.0, 1.0, 1.0};
    pts[6] = (rc_track_point){0.0, 8.0, 1.0, 1.0};
    pts[7] = (rc_track_point){0.0, 4.0, 4.10, 1.0};
    RC_CHECK_STATUS(rc_track_build(&track, pts, 8, lines, 1), RC_ERR_TRACK);

    /* Self-intersection of the walls, while the centreline stays a simple circle.
     * The same widths also fail the ahead/behind rule. */
    make_circle(pts, 16, 3.0, 1.0);
    pts[0].left = 4.5;
    pts[8].left = 4.5;
    RC_CHECK_STATUS(rc_track_build(&track, pts, 16, lines, 1), RC_ERR_TRACK);

    /* Thin solid: inner walls of a small circle are closer than 0.2 m. */
    make_circle(pts, 24, 0.3, 0.25);
    RC_CHECK_STATUS(rc_track_build(&track, pts, 24, lines, 1), RC_ERR_TRACK);

    /* Repeated first point. The closing segment also has length 0, so the geometry fill fails. */
    make_circle(pts, 16, 4.0, 1.0);
    pts[15] = pts[0];
    RC_CHECK_STATUS(rc_track_build(&track, pts, 16, lines, 1), RC_ERR_TRACK);

    make_circle(pts, 16, 4.0, 1.0);
    lines[0] = 4;
    lines[1] = 4;
    RC_CHECK_STATUS(rc_track_build(&track, pts, 16, lines, 2), RC_ERR_TRACK);
}

static void test_validation_rules(void)
{
    static rc_track_point base[RC_TRACK_MAX_POINTS];
    static rc_track_point pts[RC_TRACK_MAX_POINTS];
    static rc_track track;
    int lines[RC_TRACK_MAX_LINES];
    int n = 0;
    int ln = 0;
    int i;
    int bad_lines[2];

    RC_CHECK_STATUS(load_track_file("tracks/oval.json", base, &n, lines, &ln), RC_OK);

    copy_points(pts, base, n);
    expect_track_error(pts, 7, lines, ln);
    expect_track_error(pts, RC_TRACK_MAX_POINTS + 1, lines, ln);
    expect_track_error(pts, n, lines, 0);
    bad_lines[0] = 0;
    bad_lines[1] = 1;
    expect_track_error(pts, n, bad_lines, RC_TRACK_MAX_LINES + 1);

    copy_points(pts, base, n);
    pts[3].x = nan("");
    RC_CHECK_STATUS(rc_track_build(&track, pts, n, lines, ln), RC_ERR_NONFINITE);

    copy_points(pts, base, n);
    pts[3].x = 10000.1;
    expect_track_error(pts, n, lines, ln);

    copy_points(pts, base, n);
    pts[3].left = 0.0;
    expect_track_error(pts, n, lines, ln);
    copy_points(pts, base, n);
    pts[3].right = 100.1;
    expect_track_error(pts, n, lines, ln);

    copy_points(pts, base, n);
    pts[1].x = pts[0].x + 0.01;
    pts[1].y = pts[0].y;
    expect_track_error(pts, n, lines, ln);

    copy_points(pts, base, n);
    pts[n - 1] = pts[0];
    expect_track_error(pts, n, lines, ln);

    bad_lines[0] = 10;
    bad_lines[1] = 10;
    copy_points(pts, base, n);
    expect_track_error(pts, n, bad_lines, 2);
    bad_lines[0] = 10;
    bad_lines[1] = 9;
    expect_track_error(pts, n, bad_lines, 2);
    bad_lines[0] = -1;
    bad_lines[1] = 4;
    expect_track_error(pts, n, bad_lines, 2);

    /* Tight bend: hairpin radius smaller than the width. */
    for (i = 0; i < 16; ++i) {
        double a = (double)i * (3.14159265358979323846 / 8.0);
        pts[i].x = 2.0 * cos(a);
        pts[i].y = 2.0 * sin(a);
        pts[i].left = 1.9;
        pts[i].right = 1.9;
    }
    bad_lines[0] = 0;
    expect_track_error(pts, 16, bad_lines, 1);

    /* Self-intersecting bowtie centreline. */
    pts[0] = (rc_track_point){0.0, 0.0, 0.4, 0.4};
    pts[1] = (rc_track_point){4.0, 0.0, 0.4, 0.4};
    pts[2] = (rc_track_point){4.0, 3.0, 0.4, 0.4};
    pts[3] = (rc_track_point){0.0, 3.0, 0.4, 0.4};
    pts[4] = (rc_track_point){0.0, 1.5, 0.4, 0.4};
    pts[5] = (rc_track_point){4.0, 1.5, 0.4, 0.4};
    pts[6] = (rc_track_point){3.0, 4.0, 0.4, 0.4};
    pts[7] = (rc_track_point){1.0, 4.0, 0.4, 0.4};
    expect_track_error(pts, 8, bad_lines, 1);

    /* Thin solid: two nearby parallel walls on the outside of a neck. */
    copy_points(pts, base, n);
    for (i = 0; i < n; ++i) {
        pts[i].left = 0.05;
        pts[i].right = 0.05;
    }
    /* Oval inner gap is 2*(3-1.25)=3.5; shrink by moving? Use a U-turn of radius 0.3. */
    for (i = 0; i < 24; ++i) {
        double a = (double)i * (2.0 * 3.14159265358979323846 / 24.0);
        pts[i].x = 0.3 * cos(a);
        pts[i].y = 0.3 * sin(a);
        pts[i].left = 0.2;
        pts[i].right = 0.2;
    }
    expect_track_error(pts, 24, bad_lines, 1);

    /* Short wall segment from a sudden width jump on a short centre segment. */
    copy_points(pts, base, n);
    pts[5].left = 0.01;
    pts[6].left = 40.0;
    expect_track_error(pts, n, lines, ln);

    RC_CHECK_STATUS(rc_track_build(NULL, base, n, lines, ln), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_track_build(&track, NULL, n, lines, ln), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_track_build(&track, base, n, NULL, ln), RC_ERR_NULL);
}

static void test_locate(void)
{
    static rc_track track;
    static rc_track_point points[RC_TRACK_MAX_POINTS];
    int lines[RC_TRACK_MAX_LINES];
    int n = 0;
    int ln = 0;
    int i;
    int seg = -1;
    double s = 0.0;
    double off = 0.0;
    double prev_s;
    int side;

    RC_CHECK_STATUS(load_track_file("tracks/oval.json", points, &n, lines, &ln), RC_OK);
    RC_CHECK_STATUS(rc_track_build(&track, points, n, lines, ln), RC_OK);

    RC_CHECK_STATUS(rc_track_locate(&track, 0.0, 0.0, &seg, &s, &off), RC_OK);
    RC_CHECK(seg == 0);
    RC_CHECK(s == 0.0);
    RC_CHECK(fabs(off) < 1e-12);

    RC_CHECK_STATUS(rc_track_locate(&track, 5.0, 0.0, &seg, &s, &off), RC_OK);
    RC_CHECK(fabs(s - 5.0) < 1e-9);
    RC_CHECK(fabs(off) < 1e-9);

    RC_CHECK_STATUS(rc_track_locate(&track, 5.0, 0.5, &seg, &s, &off), RC_OK);
    RC_CHECK(fabs(off - 0.5) < 1e-9);
    RC_CHECK_STATUS(rc_track_locate(&track, 5.0, -0.5, &seg, &s, &off), RC_OK);
    RC_CHECK(fabs(off + 0.5) < 1e-9);
    RC_CHECK_STATUS(rc_track_locate(&track, 2.0, 1.2, &seg, &s, &off), RC_OK);
    RC_CHECK(fabs(off - 1.2) < 1e-9);
    RC_CHECK_STATUS(rc_track_locate(&track, 2.0, -1.2, &seg, &s, &off), RC_OK);
    RC_CHECK(fabs(off + 1.2) < 1e-9);
    RC_CHECK_STATUS(rc_track_locate(&track, 2.5, 0.0, &seg, &s, &off), RC_OK);
    RC_CHECK(fabs(off) < 1e-9);
    RC_CHECK_STATUS(rc_track_locate(&track, 2.5, 1.20, &seg, &s, &off), RC_OK);
    RC_CHECK(fabs(off - 1.20) < 1e-9);
    RC_CHECK_STATUS(rc_track_locate(&track, 2.5, -1.20, &seg, &s, &off), RC_OK);
    RC_CHECK(fabs(off + 1.20) < 1e-9);

    /* Arc of the oval: centre and both walls, offset is the distance to the centreline point. */
    {
        static rc_track course;
        static rc_track_point cpts[RC_TRACK_MAX_POINTS];
        int clines[RC_TRACK_MAX_LINES];
        int cn = 0;
        int cln = 0;
        int k;
        RC_CHECK_STATUS(load_track_file("tracks/course.json", cpts, &cn, clines, &cln), RC_OK);
        RC_CHECK_STATUS(rc_track_build(&course, cpts, cn, clines, cln), RC_OK);
        for (k = 0; k < cn; k += 17) {
            int next = (k + 1 == cn) ? 0 : k + 1;
            double samples[3];
            int si;
            samples[0] = 0.0;
            samples[1] = 0.85 * course.point[k].left;
            samples[2] = -0.85 * course.point[k].right;
            for (si = 0; si < 3; ++si) {
                double lat = samples[si];
                double x = course.point[k].x + lat * course.nrm_x[k];
                double y = course.point[k].y + lat * course.nrm_y[k];
                double d0;
                double d1;
                double u;
                double cx;
                double cy;
                double dx;
                double dy;
                double dist;
                double expect;
                RC_CHECK_STATUS(rc_track_locate(&course, x, y, &seg, &s, &off), RC_OK);
                next = (seg + 1 == cn) ? 0 : seg + 1;
                d0 = (x - course.point[seg].x) * course.dir_x[seg] +
                     (y - course.point[seg].y) * course.dir_y[seg];
                d1 = -((x - course.point[next].x) * course.dir_x[next] +
                       (y - course.point[next].y) * course.dir_y[next]);
                u = d0 / (d0 + d1);
                cx = course.point[seg].x + u * (course.point[next].x - course.point[seg].x);
                cy = course.point[seg].y + u * (course.point[next].y - course.point[seg].y);
                dx = x - cx;
                dy = y - cy;
                dist = hypot(dx, dy);
                expect = (dx * -(course.point[next].y - course.point[seg].y) +
                          dy * (course.point[next].x - course.point[seg].x) >= 0.0)
                             ? dist
                             : -dist;
                RC_CHECK(fabs(off - expect) < 1e-9);
            }
        }
        /* Hairpin wall of the course: offset is the distance to the centreline point at u. */
        {
            int hair = 80;
            double x = course.point[hair].x + 0.95 * course.point[hair].left * course.nrm_x[hair];
            double y = course.point[hair].y + 0.95 * course.point[hair].left * course.nrm_y[hair];
            int next;
            double d0;
            double d1;
            double u;
            double cx;
            double cy;
            double dx;
            double dy;
            double dist;
            double expect;
            RC_CHECK_STATUS(rc_track_locate(&course, x, y, &seg, &s, &off), RC_OK);
            next = (seg + 1 == cn) ? 0 : seg + 1;
            d0 = (x - course.point[seg].x) * course.dir_x[seg] +
                 (y - course.point[seg].y) * course.dir_y[seg];
            d1 = -((x - course.point[next].x) * course.dir_x[next] +
                   (y - course.point[next].y) * course.dir_y[next]);
            u = d0 / (d0 + d1);
            cx = course.point[seg].x + u * (course.point[next].x - course.point[seg].x);
            cy = course.point[seg].y + u * (course.point[next].y - course.point[seg].y);
            dx = x - cx;
            dy = y - cy;
            dist = hypot(dx, dy);
            expect = (dx * -(course.point[next].y - course.point[seg].y) +
                      dy * (course.point[next].x - course.point[seg].x) >= 0.0)
                         ? dist
                         : -dist;
            RC_CHECK(fabs(off - expect) < 1e-9);
        }
        /* Oval arc: centre and both walls. */
        for (k = 40; k < 70; k += 5) {
            double samples[3];
            int si;
            samples[0] = 0.0;
            samples[1] = 0.95 * track.point[k].left;
            samples[2] = -0.95 * track.point[k].right;
            for (si = 0; si < 3; ++si) {
                double lat = samples[si];
                double x = track.point[k].x + lat * track.nrm_x[k];
                double y = track.point[k].y + lat * track.nrm_y[k];
                int next;
                double d0;
                double d1;
                double u;
                double cx;
                double cy;
                double dx;
                double dy;
                double dist;
                double expect;
                RC_CHECK_STATUS(rc_track_locate(&track, x, y, &seg, &s, &off), RC_OK);
                next = (seg + 1 == n) ? 0 : seg + 1;
                d0 = (x - track.point[seg].x) * track.dir_x[seg] +
                     (y - track.point[seg].y) * track.dir_y[seg];
                d1 = -((x - track.point[next].x) * track.dir_x[next] +
                       (y - track.point[next].y) * track.dir_y[next]);
                u = d0 / (d0 + d1);
                cx = track.point[seg].x + u * (track.point[next].x - track.point[seg].x);
                cy = track.point[seg].y + u * (track.point[next].y - track.point[seg].y);
                dx = x - cx;
                dy = y - cy;
                dist = hypot(dx, dy);
                expect = (dx * -(track.point[next].y - track.point[seg].y) +
                          dy * (track.point[next].x - track.point[seg].x) >= 0.0)
                             ? dist
                             : -dist;
                RC_CHECK(fabs(off - expect) < 1e-9);
            }
        }
    }

    RC_CHECK_STATUS(rc_track_locate(&track, 5.0, 2.0, &seg, &s, &off), RC_ERR_RANGE);
    RC_CHECK_STATUS(rc_track_locate(NULL, 0.0, 0.0, &seg, &s, &off), RC_ERR_NULL);
    RC_CHECK_STATUS(rc_track_locate(&track, nan(""), 0.0, &seg, &s, &off), RC_ERR_NONFINITE);

    for (i = 0; i < n; ++i) {
        RC_CHECK_STATUS(rc_track_locate(&track, track.point[i].x, track.point[i].y, &seg, &s, &off),
                        RC_OK);
        RC_CHECK(seg == i);
        RC_CHECK(fabs(s - track.s[i]) < 1e-9);
        RC_CHECK(fabs(off) < 1e-9);
    }

    for (side = -1; side <= 1; ++side) {
        prev_s = -1.0;
        for (i = 0; i < n; ++i) {
            int next = (i + 1 == n) ? 0 : i + 1;
            double cx = 0.5 * (track.point[i].x + track.point[next].x);
            double cy = 0.5 * (track.point[i].y + track.point[next].y);
            double nx = 0.5 * (track.nrm_x[i] + track.nrm_x[next]);
            double ny = 0.5 * (track.nrm_y[i] + track.nrm_y[next]);
            double nlen = hypot(nx, ny);
            double lat = 0.0;
            if (nlen > 0.0) {
                nx /= nlen;
                ny /= nlen;
            }
            if (side > 0) {
                lat = 0.8 * track.point[i].left;
            } else if (side < 0) {
                lat = -0.8 * track.point[i].right;
            }
            RC_CHECK_STATUS(rc_track_locate(&track, cx + lat * nx, cy + lat * ny, &seg, &s, &off),
                            RC_OK);
            RC_CHECK(seg == i);
            if (i == 0) {
                prev_s = s;
            } else {
                RC_CHECK(s > prev_s);
                RC_CHECK(s - prev_s < 1.0);
                prev_s = s;
            }
        }
    }
}

static void test_reader_errors(void)
{
    static char buf[RC_TRACK_JSON_MAX + 8];
    static char orig[RC_TRACK_JSON_MAX];
    static rc_track_point points[RC_TRACK_MAX_POINTS];
    char name[RC_TRACK_NAME_MAX];
    int lines[RC_TRACK_MAX_LINES];
    int n = 99;
    int ln = 99;
    size_t len = 0;
    size_t i;
    const char *bad[] = {
        "",
        "[]",
        "{\"format\":\"race-track\"}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[],\"lines\":[0],\"extra\":1}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[],\"lines\":[0],\"name\":\"y\"}",
        "{\"format\":\"nope\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":2,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1.0,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":1,\"points\":[[0,0,1,1]],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":{},\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1]],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,\"a\"]],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0.5]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0]} trailing",
        "{\"format\":\"race-track\\u0000zzz\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\\u0000x\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[4294967297]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0],\"format\":\"race-track\"}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0],\"version\":1}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0],\"points\":[]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"lines\":[0],\"lines\":[0]}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]],\"other\":0}",
        "{\"format\":\"race-track\",\"version\":1,\"name\":\"x\",\"points\":[[0,0,1,1]]}",
    };
    int b;

    RC_CHECK(read_file("tracks/oval.json", orig, sizeof(orig), &len));
    RC_CHECK_STATUS(rc_track_json_read(orig, len, name, sizeof(name), points, RC_TRACK_MAX_POINTS, &n,
                                      lines, RC_TRACK_MAX_LINES, &ln),
                    RC_OK);
    RC_CHECK(n == 156);
    RC_CHECK(strcmp(name, "oval") == 0);

    RC_CHECK(read_file("tracks/course.json", orig, sizeof(orig), &len));
    RC_CHECK_STATUS(rc_track_json_read(orig, len, name, sizeof(name), points, RC_TRACK_MAX_POINTS, &n,
                                      lines, RC_TRACK_MAX_LINES, &ln),
                    RC_OK);
    RC_CHECK(n == 228);
    RC_CHECK(strcmp(name, "course") == 0);

    RC_CHECK_STATUS(rc_track_json_read(NULL, 1, name, sizeof(name), points, 8, &n, lines, 2, &ln),
                    RC_ERR_NULL);
    RC_CHECK_STATUS(rc_track_json_read(orig, RC_TRACK_JSON_MAX + 1, name, sizeof(name), points,
                                      RC_TRACK_MAX_POINTS, &n, lines, RC_TRACK_MAX_LINES, &ln),
                    RC_ERR_RANGE);
    RC_CHECK_STATUS(rc_track_json_read(orig, len, name, sizeof(name), points, 0, &n, lines,
                                      RC_TRACK_MAX_LINES, &ln),
                    RC_ERR_RANGE);
    RC_CHECK_STATUS(rc_track_json_read(orig, len, name, 1, points, RC_TRACK_MAX_POINTS, &n, lines,
                                      RC_TRACK_MAX_LINES, &ln),
                    RC_ERR_RANGE);
    RC_CHECK_STATUS(rc_track_json_read(orig, len, name, 2, points, RC_TRACK_MAX_POINTS, &n, lines,
                                      RC_TRACK_MAX_LINES, &ln),
                    RC_ERR_RANGE);
    RC_CHECK_STATUS(rc_track_json_read(orig, len, name, sizeof(name), points, 8, &n, lines,
                                      RC_TRACK_MAX_LINES, &ln),
                    RC_ERR_COUNT);
    RC_CHECK_STATUS(rc_track_json_read(orig, len, name, sizeof(name), points, RC_TRACK_MAX_POINTS, &n,
                                      lines, 1, &ln),
                    RC_ERR_COUNT);
    RC_CHECK_STATUS(rc_track_json_read(orig, len, name, sizeof(name), points, RC_TRACK_MAX_POINTS, &n,
                                      lines, 0, &ln),
                    RC_ERR_RANGE);
    {
        const char *ints =
            "{\"format\":\"race-track\",\"version\":1,\"name\":\"n\",\"points\":[[0,0,1,1],[1,0,1,1],[2,0,1,1],[2,1,1,1],[2,2,1,1],[1,2,1,1],[0,2,1,1],[0,1,1,1]],\"lines\":[0]}";
        const char *big =
            "{\"format\":\"race-track\",\"version\":1,\"name\":\"n\",\"points\":[[18446744073709551615,0,1,1]],\"lines\":[0]}";
        RC_CHECK_STATUS(rc_track_json_read(ints, strlen(ints), name, sizeof(name), points,
                                          RC_TRACK_MAX_POINTS, &n, lines, RC_TRACK_MAX_LINES, &ln),
                        RC_OK);
        RC_CHECK(points[0].x == 0.0 && points[1].x == 1.0);
        RC_CHECK_STATUS(rc_track_json_read(big, strlen(big), name, sizeof(name), points,
                                          RC_TRACK_MAX_POINTS, &n, lines, RC_TRACK_MAX_LINES, &ln),
                        RC_OK);
    }
    {
        const char *spaced =
            "{\"format\":\"race-track\",\"version\":1,\"name\":\"n\",\"points\":[[0,0,1,1],[1,0,1,1],[2,0,1,1],[2,1,1,1],[2,2,1,1],[1,2,1,1],[0,2,1,1],[0,1,1,1]],\"lines\":[0]} \n\t";
        RC_CHECK_STATUS(rc_track_json_read(spaced, strlen(spaced), name, sizeof(name), points,
                                          RC_TRACK_MAX_POINTS, &n, lines, RC_TRACK_MAX_LINES, &ln),
                        RC_OK);
    }

    for (b = 0; b < (int)(sizeof(bad) / sizeof(bad[0])); ++b) {
        size_t bl = strlen(bad[b]);
        n = 7;
        ln = 7;
        RC_CHECK_STATUS(rc_track_json_read(bad[b], bl, name, sizeof(name), points, RC_TRACK_MAX_POINTS,
                                          &n, lines, RC_TRACK_MAX_LINES, &ln),
                        RC_ERR_TRACK);
        RC_CHECK(n == 7 && ln == 7);
    }

    RC_CHECK(read_file("tracks/oval.json", orig, sizeof(orig), &len));
    while (len > 0 && (orig[len - 1] == '\n' || orig[len - 1] == '\r' || orig[len - 1] == ' ' ||
                       orig[len - 1] == '\t')) {
        len -= 1;
    }
    for (i = 0; i < len; ++i) {
        memcpy(buf, orig, i);
        n = 3;
        ln = 3;
        RC_CHECK(rc_track_json_read(buf, i, name, sizeof(name), points, RC_TRACK_MAX_POINTS, &n, lines,
                                    RC_TRACK_MAX_LINES, &ln) != RC_OK);
        RC_CHECK(n == 3 && ln == 3);
    }
}

int main(void)
{
    test_shipped_tracks();
    test_one_rule_tracks();
    test_validation_rules();
    test_locate();
    test_reader_errors();
    return rc_test_end();
}
