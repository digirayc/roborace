/* SPDX-License-Identifier: MIT */
#ifndef RC_TRACK_FIXTURE_H
#define RC_TRACK_FIXTURE_H

#include "race_core.h"
#include "track_json.h"

#include <stdio.h>
#include <string.h>

static int rc_fixture_read(const char *path, char *buf, size_t cap, size_t *len)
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

static int rc_fixture_load_track(const char *path, rc_track *track)
{
    static char buf[RC_TRACK_JSON_MAX];
    static rc_track_point points[RC_TRACK_MAX_POINTS];
    char name[RC_TRACK_NAME_MAX];
    int lines[RC_TRACK_MAX_LINES];
    size_t len = 0;
    int n = 0;
    int ln = 0;
    if (!rc_fixture_read(path, buf, sizeof(buf), &len)) {
        return 0;
    }
    if (rc_track_json_read(buf, len, name, sizeof(name), points, RC_TRACK_MAX_POINTS, &n, lines,
                           RC_TRACK_MAX_LINES, &ln) != RC_OK) {
        return 0;
    }
    return rc_track_build(track, points, n, lines, ln) == RC_OK;
}

static rc_vehicle_state rc_fixture_pose(double x, double y, double yaw)
{
    rc_vehicle_state s;
    memset(&s, 0, sizeof(s));
    s.x = x;
    s.y = y;
    s.yaw = yaw;
    return s;
}

#endif /* RC_TRACK_FIXTURE_H */
