/* SPDX-License-Identifier: MIT */
#include "harness.h"
#include "race_core.h"
#include "track_json.h"

#include <locale.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint64_t bits_of(double x)
{
    uint64_t bits = 0;
    memcpy(&bits, &x, sizeof(bits));
    return bits;
}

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

static int load_bits(const char *path, uint64_t *out, int cap, int *count)
{
    static char buf[RC_TRACK_JSON_MAX];
    static rc_track_point points[RC_TRACK_MAX_POINTS];
    char name[RC_TRACK_NAME_MAX];
    int lines[RC_TRACK_MAX_LINES];
    size_t len = 0;
    int n = 0;
    int ln = 0;
    int i;

    if (!read_file(path, buf, sizeof(buf), &len)) {
        return 0;
    }
    if (rc_track_json_read(buf, len, name, sizeof(name), points, RC_TRACK_MAX_POINTS, &n, lines,
                           RC_TRACK_MAX_LINES, &ln) != RC_OK) {
        return 0;
    }
    if (n * 4 > cap) {
        return 0;
    }
    for (i = 0; i < n; ++i) {
        out[4 * i + 0] = bits_of(points[i].x);
        out[4 * i + 1] = bits_of(points[i].y);
        out[4 * i + 2] = bits_of(points[i].left);
        out[4 * i + 3] = bits_of(points[i].right);
    }
    *count = n;
    (void)ln;
    return 1;
}

int main(void)
{
    static uint64_t c_oval[RC_TRACK_MAX_POINTS * 4];
    static uint64_t c_course[RC_TRACK_MAX_POINTS * 4];
    static uint64_t d_oval[RC_TRACK_MAX_POINTS * 4];
    static uint64_t d_course[RC_TRACK_MAX_POINTS * 4];
    int n_c_oval = 0;
    int n_c_course = 0;
    int n_d_oval = 0;
    int n_d_course = 0;
    int i;

    if (setlocale(LC_ALL, "C") == NULL) {
        return 1;
    }
    RC_CHECK(load_bits("tracks/oval.json", c_oval, RC_TRACK_MAX_POINTS * 4, &n_c_oval));
    RC_CHECK(load_bits("tracks/course.json", c_course, RC_TRACK_MAX_POINTS * 4, &n_c_course));

    if (setlocale(LC_ALL, "de_DE.UTF-8") == NULL) {
        fprintf(stderr, "locale de_DE.UTF-8 is missing\n");
        return 77;
    }
    RC_CHECK(load_bits("tracks/oval.json", d_oval, RC_TRACK_MAX_POINTS * 4, &n_d_oval));
    RC_CHECK(load_bits("tracks/course.json", d_course, RC_TRACK_MAX_POINTS * 4, &n_d_course));
    RC_CHECK(n_c_oval == n_d_oval);
    RC_CHECK(n_c_course == n_d_course);
    for (i = 0; i < n_c_oval * 4; ++i) {
        RC_CHECK(c_oval[i] == d_oval[i]);
    }
    for (i = 0; i < n_c_course * 4; ++i) {
        RC_CHECK(c_course[i] == d_course[i]);
    }
    return rc_test_end();
}
