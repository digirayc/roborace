/* SPDX-License-Identifier: MIT */
#ifndef RC_TRACK_JSON_H
#define RC_TRACK_JSON_H

#include "race_core.h"

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RC_TRACK_JSON_MAX ((size_t)1024 * (size_t)1024)
#define RC_TRACK_NAME_MAX 64

/*
 * Parse a race-track JSON buffer. The reader opens no files.
 * On error the output arrays, counts and name are unchanged.
 * yyjson allocates a document internally and frees it before return.
 */
rc_status rc_track_json_read(const char *buf,
                             size_t len,
                             char *name,
                             size_t name_cap,
                             rc_track_point *points,
                             int point_cap,
                             int *point_count,
                             int *lines,
                             int line_cap,
                             int *line_count);

#ifdef __cplusplus
}
#endif

#endif /* RC_TRACK_JSON_H */
