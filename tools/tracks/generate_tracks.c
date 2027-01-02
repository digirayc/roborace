/* SPDX-License-Identifier: MIT */
#include "rcm_math.h"

#include <locale.h>
#include <stdio.h>
#include <stdlib.h>

#define RC_PI 3.14159265358979323846
#define RC_MAX_GEN_POINTS 512

typedef struct rc_gen_point {
    double x;
    double y;
    double left;
    double right;
} rc_gen_point;

typedef struct rc_gen_track {
    rc_gen_point point[RC_MAX_GEN_POINTS];
    int count;
    double x;
    double y;
    double heading;
    double width;
} rc_gen_track;

static int rc_parts(double length)
{
    int n = 1;
    if (!(length > 0.0)) {
        return 0;
    }
    while ((length / (double)n) > 0.25) {
        n += 1;
    }
    return n;
}

static int rc_append(rc_gen_track *track)
{
    if (track->count >= RC_MAX_GEN_POINTS) {
        return 0;
    }
    track->point[track->count].x = track->x;
    track->point[track->count].y = track->y;
    track->point[track->count].left = track->width;
    track->point[track->count].right = track->width;
    track->count += 1;
    return 1;
}

static double rc_abs_local(double x)
{
    return (x < 0.0) ? -x : x;
}

static int rc_straight(rc_gen_track *track, double length)
{
    int n = rc_parts(length);
    int i;
    double step = length / (double)n;
    double c = rcm_cos(track->heading);
    double s = rcm_sin(track->heading);

    for (i = 0; i < n; ++i) {
        track->x += step * c;
        track->y += step * s;
        if (!rc_append(track)) {
            return 0;
        }
    }
    return n > 0;
}

static int rc_arc(rc_gen_track *track, double radius, double angle)
{
    double length = rc_abs_local(angle) * radius;
    int n = rc_parts(length);
    int i;
    double step = angle / (double)n;
    double side = (angle >= 0.0) ? 1.0 : -1.0;
    double cx = track->x - side * radius * rcm_sin(track->heading);
    double cy = track->y + side * radius * rcm_cos(track->heading);

    for (i = 0; i < n; ++i) {
        track->heading += step;
        track->x = cx + side * radius * rcm_sin(track->heading);
        track->y = cy - side * radius * rcm_cos(track->heading);
        if (!rc_append(track)) {
            return 0;
        }
    }
    return n > 0;
}

static int rc_write_track(const char *path,
                          const char *name,
                          const rc_gen_track *track,
                          const int *lines,
                          int line_count)
{
    FILE *fp = fopen(path, "w");
    int i;

    if (fp == NULL) {
        return 0;
    }
    if (fprintf(fp, "{\n  \"format\": \"race-track\",\n  \"version\": 1,\n  \"name\": \"%s\",\n",
                name) < 0) {
        fclose(fp);
        return 0;
    }
    if (fprintf(fp, "  \"points\": [\n") < 0) {
        fclose(fp);
        return 0;
    }
    for (i = 0; i < track->count; ++i) {
        if (fprintf(fp, "    [%.17g, %.17g, %.17g, %.17g]%s\n", track->point[i].x, track->point[i].y,
                    track->point[i].left, track->point[i].right,
                    (i + 1 < track->count) ? "," : "") < 0) {
            fclose(fp);
            return 0;
        }
    }
    if (fprintf(fp, "  ],\n  \"lines\": [\n") < 0) {
        fclose(fp);
        return 0;
    }
    for (i = 0; i < line_count; ++i) {
        if (fprintf(fp, "    %d%s\n", lines[i], (i + 1 < line_count) ? "," : "") < 0) {
            fclose(fp);
            return 0;
        }
    }
    if (fprintf(fp, "  ]\n}") < 0) {
        fclose(fp);
        return 0;
    }
    return fclose(fp) == 0;
}

static int rc_build_oval(rc_gen_track *track)
{
    track->count = 0;
    track->x = 0.0;
    track->y = 0.0;
    track->heading = 0.0;
    track->width = 1.25;
    if (!rc_append(track)) {
        return 0;
    }
    return rc_straight(track, 10.0) && rc_arc(track, 3.0, RC_PI) && rc_straight(track, 10.0) &&
           rc_arc(track, 3.0, RC_PI);
}

static int rc_build_course(rc_gen_track *track)
{
    double a = 7.0 - 8.0 * rcm_sin(40.0 * RC_PI / 180.0);

    track->count = 0;
    track->x = 0.0;
    track->y = 0.0;
    track->heading = 0.0;
    track->width = 1.1;
    if (!rc_append(track)) {
        return 0;
    }
    return rc_straight(track, 16.0) && rc_arc(track, 1.6, RC_PI) && rc_straight(track, 5.0) &&
           rc_arc(track, 2.0, -0.5 * RC_PI) && rc_straight(track, 3.0) &&
           rc_arc(track, 2.0, 0.5 * RC_PI) && rc_arc(track, 2.0, -40.0 * RC_PI / 180.0) &&
           rc_arc(track, 2.0, 80.0 * RC_PI / 180.0) && rc_arc(track, 2.0, -40.0 * RC_PI / 180.0) &&
           rc_straight(track, a) && rc_arc(track, 2.5, 0.5 * RC_PI) && rc_straight(track, 5.2) &&
           rc_arc(track, 2.5, 0.5 * RC_PI);
}

static int rc_drop_closing_duplicate(rc_gen_track *track)
{
    if (track->count < 2) {
        return 0;
    }
    if (track->point[track->count - 1].x == track->point[0].x &&
        track->point[track->count - 1].y == track->point[0].y) {
        track->count -= 1;
        return 1;
    }
    /* Closed tracks end one sample before the start; drop a near-duplicate too. */
    {
        double dx = track->point[track->count - 1].x - track->point[0].x;
        double dy = track->point[track->count - 1].y - track->point[0].y;
        if (rcm_sqrt(dx * dx + dy * dy) < 1e-9) {
            track->count -= 1;
        }
    }
    return 1;
}

int main(int argc, char **argv)
{
    rc_gen_track oval;
    rc_gen_track course;
    const char *oval_path = "tracks/oval.json";
    const char *course_path = "tracks/course.json";
    const int oval_lines[] = {20, 78};
    const int course_lines[] = {40, 85, 167};

    if (setlocale(LC_NUMERIC, "C") == NULL) {
        return 1;
    }
    if (argc == 3) {
        oval_path = argv[1];
        course_path = argv[2];
    } else if (argc != 1) {
        fprintf(stderr, "usage: generate_tracks [oval.json course.json]\n");
        return 1;
    }
    if (!rc_build_oval(&oval) || !rc_drop_closing_duplicate(&oval) || !rc_build_course(&course) ||
        !rc_drop_closing_duplicate(&course)) {
        fprintf(stderr, "track generation failed\n");
        return 1;
    }
    if (!rc_write_track(oval_path, "oval", &oval, oval_lines, 2) ||
        !rc_write_track(course_path, "course", &course, course_lines, 3)) {
        fprintf(stderr, "cannot write track files\n");
        return 1;
    }
    return 0;
}
