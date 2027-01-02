/* SPDX-License-Identifier: MIT */
#include "track_json.h"

#include "yyjson.h"

#include <limits.h>
#include <stdint.h>
#include <string.h>

static int rc_str_eq(yyjson_val *val, const char *name)
{
    size_t n = strlen(name);
    return yyjson_is_str(val) && yyjson_get_len(val) == n &&
           memcmp(yyjson_get_str(val), name, n) == 0;
}

static int rc_json_space(char c)
{
    return c == ' ' || c == '\t' || c == '\n' || c == '\r';
}

static int rc_read_line_index(yyjson_val *val, int *out)
{
    if (yyjson_is_uint(val)) {
        uint64_t u = yyjson_get_uint(val);
        if (u > (uint64_t)INT_MAX) {
            return 0;
        }
        *out = (int)u;
        return 1;
    }
    if (yyjson_is_sint(val)) {
        int64_t s = yyjson_get_sint(val);
        if (s < (int64_t)INT_MIN || s > (int64_t)INT_MAX) {
            return 0;
        }
        *out = (int)s;
        return 1;
    }
    return 0;
}

static rc_status rc_read_number(yyjson_val *val, double *out)
{
    if (yyjson_is_real(val)) {
        *out = yyjson_get_real(val);
        return RC_OK;
    }
    if (yyjson_is_uint(val)) {
        *out = (double)yyjson_get_uint(val);
        return RC_OK;
    }
    if (yyjson_is_sint(val)) {
        *out = (double)yyjson_get_sint(val);
        return RC_OK;
    }
    return RC_ERR_TRACK;
}

rc_status rc_track_json_read(const char *buf,
                             size_t len,
                             char *name,
                             size_t name_cap,
                             rc_track_point *points,
                             int point_cap,
                             int *point_count,
                             int *lines,
                             int line_cap,
                             int *line_count)
{
    yyjson_doc *doc;
    yyjson_val *root;
    yyjson_val *key;
    yyjson_val *val;
    yyjson_obj_iter iter;
    int seen_format = 0;
    int seen_version = 0;
    int seen_name = 0;
    int seen_points = 0;
    int seen_lines = 0;
    yyjson_val *format_v = NULL;
    yyjson_val *version_v = NULL;
    yyjson_val *name_v = NULL;
    yyjson_val *points_v = NULL;
    yyjson_val *lines_v = NULL;
    size_t i;
    size_t npoints;
    size_t nlines;
    const char *name_str;
    size_t name_len;
    size_t read_size;
    size_t tail;

    if (buf == NULL || name == NULL || points == NULL || point_count == NULL || lines == NULL ||
        line_count == NULL) {
        return RC_ERR_NULL;
    }
    if (len > RC_TRACK_JSON_MAX) {
        return RC_ERR_RANGE;
    }
    if (point_cap < 1 || line_cap < 1 || name_cap < 2) {
        return RC_ERR_RANGE;
    }

    doc = yyjson_read(buf, len, YYJSON_READ_STOP_WHEN_DONE);
    if (doc == NULL) {
        return RC_ERR_TRACK;
    }
    read_size = yyjson_doc_get_read_size(doc);
    if (read_size > len) {
        yyjson_doc_free(doc);
        return RC_ERR_TRACK;
    }
    for (tail = read_size; tail < len; ++tail) {
        if (!rc_json_space(buf[tail])) {
            yyjson_doc_free(doc);
            return RC_ERR_TRACK;
        }
    }

    root = yyjson_doc_get_root(doc);
    if (!yyjson_is_obj(root)) {
        yyjson_doc_free(doc);
        return RC_ERR_TRACK;
    }

    yyjson_obj_iter_init(root, &iter);
    while ((key = yyjson_obj_iter_next(&iter)) != NULL) {
        val = yyjson_obj_iter_get_val(key);
        if (rc_str_eq(key, "format")) {
            if (seen_format) {
                yyjson_doc_free(doc);
                return RC_ERR_TRACK;
            }
            seen_format = 1;
            format_v = val;
        } else if (rc_str_eq(key, "version")) {
            if (seen_version) {
                yyjson_doc_free(doc);
                return RC_ERR_TRACK;
            }
            seen_version = 1;
            version_v = val;
        } else if (rc_str_eq(key, "name")) {
            if (seen_name) {
                yyjson_doc_free(doc);
                return RC_ERR_TRACK;
            }
            seen_name = 1;
            name_v = val;
        } else if (rc_str_eq(key, "points")) {
            if (seen_points) {
                yyjson_doc_free(doc);
                return RC_ERR_TRACK;
            }
            seen_points = 1;
            points_v = val;
        } else if (rc_str_eq(key, "lines")) {
            if (seen_lines) {
                yyjson_doc_free(doc);
                return RC_ERR_TRACK;
            }
            seen_lines = 1;
            lines_v = val;
        } else {
            yyjson_doc_free(doc);
            return RC_ERR_TRACK;
        }
    }
    if (!seen_format || !seen_version || !seen_name || !seen_points || !seen_lines) {
        yyjson_doc_free(doc);
        return RC_ERR_TRACK;
    }
    if (!rc_str_eq(format_v, "race-track")) {
        yyjson_doc_free(doc);
        return RC_ERR_TRACK;
    }
    if (!yyjson_is_int(version_v) || yyjson_get_sint(version_v) != 1) {
        yyjson_doc_free(doc);
        return RC_ERR_TRACK;
    }
    if (!yyjson_is_str(name_v)) {
        yyjson_doc_free(doc);
        return RC_ERR_TRACK;
    }
    name_str = yyjson_get_str(name_v);
    name_len = yyjson_get_len(name_v);
    if (name_len + 1 > name_cap) {
        yyjson_doc_free(doc);
        return RC_ERR_RANGE;
    }
    if (!yyjson_is_arr(points_v) || !yyjson_is_arr(lines_v)) {
        yyjson_doc_free(doc);
        return RC_ERR_TRACK;
    }
    npoints = yyjson_arr_size(points_v);
    nlines = yyjson_arr_size(lines_v);
    if (npoints > (size_t)point_cap || nlines > (size_t)line_cap) {
        yyjson_doc_free(doc);
        return RC_ERR_COUNT;
    }

    for (i = 0; i < npoints; ++i) {
        yyjson_val *row = yyjson_arr_get(points_v, i);
        double unused;
        if (!yyjson_is_arr(row) || yyjson_arr_size(row) != 4) {
            yyjson_doc_free(doc);
            return RC_ERR_TRACK;
        }
        if (rc_read_number(yyjson_arr_get(row, 0), &unused) != RC_OK ||
            rc_read_number(yyjson_arr_get(row, 1), &unused) != RC_OK ||
            rc_read_number(yyjson_arr_get(row, 2), &unused) != RC_OK ||
            rc_read_number(yyjson_arr_get(row, 3), &unused) != RC_OK) {
            yyjson_doc_free(doc);
            return RC_ERR_TRACK;
        }
    }
    for (i = 0; i < nlines; ++i) {
        yyjson_val *item = yyjson_arr_get(lines_v, i);
        int index = 0;
        if (!rc_read_line_index(item, &index)) {
            yyjson_doc_free(doc);
            return RC_ERR_TRACK;
        }
    }

    for (i = 0; i < npoints; ++i) {
        yyjson_val *row = yyjson_arr_get(points_v, i);
        rc_track_point point;
        (void)rc_read_number(yyjson_arr_get(row, 0), &point.x);
        (void)rc_read_number(yyjson_arr_get(row, 1), &point.y);
        (void)rc_read_number(yyjson_arr_get(row, 2), &point.left);
        (void)rc_read_number(yyjson_arr_get(row, 3), &point.right);
        points[i] = point;
    }
    for (i = 0; i < nlines; ++i) {
        int index = 0;
        (void)rc_read_line_index(yyjson_arr_get(lines_v, i), &index);
        lines[i] = index;
    }

    memcpy(name, name_str, name_len); /* NOLINT(clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling): copies a bounded name into caller storage; Annex K is unavailable */
    name[name_len] = '\0';
    *point_count = (int)npoints;
    *line_count = (int)nlines;
    yyjson_doc_free(doc);
    return RC_OK;
}
