/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

#include "rcm_math.h"

static int rc_track_point_finite(const rc_track_point *point)
{
    return rc_isfinite(point->x) && rc_isfinite(point->y) && rc_isfinite(point->left) &&
           rc_isfinite(point->right);
}

static int rc_unit(rc_vec2 d, rc_vec2 *out)
{
    double len = rc_vec_len(d);
    if (!(len > 0.0)) {
        return 0;
    }
    *out = rc_vec_scale(d, 1.0 / len);
    return 1;
}

static int rc_point_geom_from_points(const rc_track_point *points, int n, int i, rc_track *track)
{
    int prev = rc_prev_index(i, n);
    int next = rc_next_index(i, n);
    rc_vec2 in_dir;
    rc_vec2 out_dir;
    rc_vec2 dir;

    if (!rc_unit(rc_vec(points[i].x - points[prev].x, points[i].y - points[prev].y), &in_dir) ||
        !rc_unit(rc_vec(points[next].x - points[i].x, points[next].y - points[i].y), &out_dir) ||
        !rc_unit(rc_vec_add(in_dir, out_dir), &dir)) {
        return 0;
    }
    track->dir_x[i] = dir.x;
    track->dir_y[i] = dir.y;
    track->nrm_x[i] = -dir.y;
    track->nrm_y[i] = dir.x;
    track->left_x[i] = points[i].x + points[i].left * track->nrm_x[i];
    track->left_y[i] = points[i].y + points[i].left * track->nrm_y[i];
    track->right_x[i] = points[i].x - points[i].right * track->nrm_x[i];
    track->right_y[i] = points[i].y - points[i].right * track->nrm_y[i];
    return 1;
}

static double rc_signed_to_cross(const rc_track *track, int i, rc_vec2 p)
{
    return rc_vec_dot(rc_vec(p.x - track->point[i].x, p.y - track->point[i].y),
                      rc_vec(track->dir_x[i], track->dir_y[i]));
}

typedef struct rc_wall_ref {
    int side;
    int index;
} rc_wall_ref;

static rc_vec2 rc_wall_point(const rc_track *track, rc_wall_ref ref)
{
    if (ref.side == 0) {
        return rc_vec(track->left_x[ref.index], track->left_y[ref.index]);
    }
    return rc_vec(track->right_x[ref.index], track->right_y[ref.index]);
}

static void rc_box_reset(rc_wall_box *box)
{
    box->min_x = 0.0;
    box->min_y = 0.0;
    box->max_x = 0.0;
    box->max_y = 0.0;
}

static void rc_box_add(rc_wall_box *box, rc_vec2 p, int *started)
{
    if (!*started) {
        box->min_x = p.x;
        box->max_x = p.x;
        box->min_y = p.y;
        box->max_y = p.y;
        *started = 1;
        return;
    }
    if (p.x < box->min_x) {
        box->min_x = p.x;
    }
    if (p.x > box->max_x) {
        box->max_x = p.x;
    }
    if (p.y < box->min_y) {
        box->min_y = p.y;
    }
    if (p.y > box->max_y) {
        box->max_y = p.y;
    }
}

static void rc_fill_group_boxes(rc_track *track)
{
    int n = track->point_count;
    int groups = (n + RC_TRACK_GROUP - 1) / RC_TRACK_GROUP;
    int g;
    int side;
    int i;

    track->group_count = groups;
    for (side = 0; side < 2; ++side) {
        for (g = 0; g < groups; ++g) {
            rc_wall_box *box = (side == 0) ? &track->left_box[g] : &track->right_box[g];
            int begin = g * RC_TRACK_GROUP;
            int end = begin + RC_TRACK_GROUP;
            int started = 0;
            rc_box_reset(box);
            if (end > n) {
                end = n;
            }
            for (i = begin; i < end; ++i) {
                int next = rc_next_index(i, n);
                rc_box_add(box, rc_wall_point(track, (rc_wall_ref){side, i}), &started);
                rc_box_add(box, rc_wall_point(track, (rc_wall_ref){side, next}), &started);
            }
        }
    }
    for (i = 0; i < n; ++i) {
        int next = rc_next_index(i, n);
        track->left_dx[i] = track->left_x[next] - track->left_x[i];
        track->left_dy[i] = track->left_y[next] - track->left_y[i];
        track->left_len2[i] = track->left_dx[i] * track->left_dx[i] + track->left_dy[i] * track->left_dy[i];
        track->right_dx[i] = track->right_x[next] - track->right_x[i];
        track->right_dy[i] = track->right_y[next] - track->right_y[i];
        track->right_len2[i] =
            track->right_dx[i] * track->right_dx[i] + track->right_dy[i] * track->right_dy[i];
    }
}

static int rc_boxes_overlap(rc_wall_box a, rc_wall_box b)
{
    return a.min_x <= b.max_x && b.min_x <= a.max_x && a.min_y <= b.max_y && b.min_y <= a.max_y;
}

static rc_wall_box rc_segment_box(rc_vec2 a, rc_vec2 b)
{
    rc_wall_box box;
    box.min_x = (a.x < b.x) ? a.x : b.x;
    box.max_x = (a.x > b.x) ? a.x : b.x;
    box.min_y = (a.y < b.y) ? a.y : b.y;
    box.max_y = (a.y > b.y) ? a.y : b.y;
    return box;
}

static int rc_on_segment(rc_vec2 a, rc_vec2 b, rc_vec2 p)
{
    rc_vec2 ab = rc_vec_sub(b, a);
    rc_vec2 ap = rc_vec_sub(p, a);
    double cross = rc_vec_cross(ab, ap);
    double dot;
    double len2;

    if (cross != 0.0) {
        return 0;
    }
    dot = rc_vec_dot(ap, ab);
    if (dot < 0.0) {
        return 0;
    }
    len2 = rc_vec_dot(ab, ab);
    return dot <= len2;
}

static int rc_orient_sign(rc_vec2 a, rc_vec2 b, rc_vec2 c)
{
    double v = rc_vec_cross(rc_vec_sub(b, a), rc_vec_sub(c, a));
    if (v > 0.0) {
        return 1;
    }
    if (v < 0.0) {
        return -1;
    }
    return 0;
}

static int rc_segments_touch(rc_vec2 a, rc_vec2 b, rc_vec2 c, rc_vec2 d)
{
    int o1 = rc_orient_sign(a, b, c);
    int o2 = rc_orient_sign(a, b, d);
    int o3 = rc_orient_sign(c, d, a);
    int o4 = rc_orient_sign(c, d, b);

    if (o1 != 0 && o2 != 0 && o3 != 0 && o4 != 0 && o1 != o2 && o3 != o4) {
        return 1;
    }
    if (o1 == 0 && rc_on_segment(a, b, c)) {
        return 1;
    }
    if (o2 == 0 && rc_on_segment(a, b, d)) {
        return 1;
    }
    if (o3 == 0 && rc_on_segment(c, d, a)) {
        return 1;
    }
    if (o4 == 0 && rc_on_segment(c, d, b)) {
        return 1;
    }
    return 0;
}

static int rc_wall_share(int n, rc_wall_ref a, rc_wall_ref b)
{
    int i1 = rc_next_index(a.index, n);
    int j1 = rc_next_index(b.index, n);
    if (a.side != b.side) {
        return 0;
    }
    return a.index == b.index || a.index == j1 || i1 == b.index || i1 == j1;
}

static rc_status rc_validate_input(const rc_track_point *points,
                                   int point_count,
                                   const int *lines,
                                   int line_count)
{
    int i;

    if (point_count < RC_TRACK_MIN_POINTS || point_count > RC_TRACK_MAX_POINTS || line_count < 1 ||
        line_count > RC_TRACK_MAX_LINES) {
        return RC_ERR_TRACK;
    }
    for (i = 0; i < point_count; ++i) {
        if (!rc_track_point_finite(&points[i])) {
            return RC_ERR_NONFINITE;
        }
        if (rc_abs(points[i].x) > RC_TRACK_COORD_MAX || rc_abs(points[i].y) > RC_TRACK_COORD_MAX ||
            !(points[i].left > 0.0) || points[i].left > RC_TRACK_WIDTH_MAX ||
            !(points[i].right > 0.0) || points[i].right > RC_TRACK_WIDTH_MAX) {
            return RC_ERR_TRACK;
        }
    }
    if (points[0].x == points[point_count - 1].x && points[0].y == points[point_count - 1].y) {
        return RC_ERR_TRACK;
    }
    for (i = 0; i < line_count; ++i) {
        if (lines[i] < 0 || lines[i] >= point_count) {
            return RC_ERR_TRACK;
        }
        if (i > 0 && lines[i] <= lines[i - 1]) {
            return RC_ERR_TRACK;
        }
    }
    return RC_OK;
}

static rc_status rc_fill_track(rc_track *track,
                               const rc_track_point *points,
                               int point_count,
                               const int *lines,
                               int line_count)
{
    int i;

    memset(track, 0, sizeof(*track)); /* NOLINT(clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling): clears caller-owned track storage of known size */
    track->point_count = point_count;
    track->line_count = line_count;
    for (i = 0; i < point_count; ++i) {
        int next = rc_next_index(i, point_count);
        track->point[i] = points[i];
        if (!rc_point_geom_from_points(points, point_count, i, track)) {
            track->point_count = 0;
            return RC_ERR_TRACK;
        }
        track->seg_len[i] =
            rc_hypot(points[next].x - points[i].x, points[next].y - points[i].y);
    }
    for (i = 0; i < line_count; ++i) {
        track->line[i] = lines[i];
    }
    track->s[0] = 0.0;
    for (i = 0; i < point_count - 1; ++i) {
        track->s[i + 1] = track->s[i] + track->seg_len[i];
    }
    track->length = track->s[point_count - 1] + track->seg_len[point_count - 1];
    rc_fill_group_boxes(track);
    return RC_OK;
}

static int rc_group_hits_segment(const rc_track *track, int side, int group, rc_wall_box seg)
{
    const rc_wall_box *box = (side == 0) ? &track->left_box[group] : &track->right_box[group];
    return rc_boxes_overlap(*box, seg);
}

static rc_status rc_validate_geometry(const rc_track *track)
{
    int n = track->point_count;
    int i;
    int side_a;
    int side_b;
    int j;
    int g;

    for (i = 0; i < n; ++i) {
        int next = rc_next_index(i, n);
        rc_vec2 left_i = rc_wall_point(track, (rc_wall_ref){0, i});
        rc_vec2 left_n = rc_wall_point(track, (rc_wall_ref){0, next});
        rc_vec2 right_i = rc_wall_point(track, (rc_wall_ref){1, i});
        rc_vec2 right_n = rc_wall_point(track, (rc_wall_ref){1, next});
        double left_len = rc_vec_len(rc_vec_sub(left_n, left_i));
        double right_len = rc_vec_len(rc_vec_sub(right_n, right_i));

        if (track->seg_len[i] < RC_TRACK_CENTRE_SEG_MIN) {
            return RC_ERR_TRACK;
        }
        if (left_len < RC_TRACK_WALL_SEG_MIN || right_len < RC_TRACK_WALL_SEG_MIN) {
            return RC_ERR_TRACK;
        }
        if (!(rc_signed_to_cross(track, i, left_n) > 0.0) ||
            !(rc_signed_to_cross(track, i, right_n) > 0.0) ||
            !(rc_signed_to_cross(track, next, left_i) < 0.0) ||
            !(rc_signed_to_cross(track, next, right_i) < 0.0)) {
            return RC_ERR_TRACK;
        }
    }

    for (side_a = 0; side_a < 2; ++side_a) {
        for (i = 0; i < n; ++i) {
            int next_i = rc_next_index(i, n);
            rc_vec2 a = rc_wall_point(track, (rc_wall_ref){side_a, i});
            rc_vec2 b = rc_wall_point(track, (rc_wall_ref){side_a, next_i});
            rc_wall_box seg = rc_segment_box(a, b);
            for (side_b = side_a; side_b < 2; ++side_b) {
                for (g = 0; g < track->group_count; ++g) {
                    int begin;
                    int end;
                    if (!rc_group_hits_segment(track, side_b, g, seg)) {
                        continue;
                    }
                    begin = g * RC_TRACK_GROUP;
                    end = begin + RC_TRACK_GROUP;
                    if (end > n) {
                        end = n;
                    }
                    for (j = begin; j < end; ++j) {
                        int next_j;
                        rc_vec2 c;
                        rc_vec2 d;
                        if (side_b == side_a && j <= i) {
                            continue;
                        }
                        if (rc_wall_share(n, (rc_wall_ref){side_a, i}, (rc_wall_ref){side_b, j})) {
                            continue;
                        }
                        next_j = rc_next_index(j, n);
                        c = rc_wall_point(track, (rc_wall_ref){side_b, j});
                        d = rc_wall_point(track, (rc_wall_ref){side_b, next_j});
                        if (rc_segments_touch(a, b, c, d)) {
                            return RC_ERR_TRACK;
                        }
                    }
                }
            }
        }
    }

    for (i = 0; i < n; ++i) {
        int prev = rc_prev_index(i, n);
        for (side_a = 0; side_a < 2; ++side_a) {
            rc_vec2 p = rc_wall_point(track, (rc_wall_ref){side_a, i});
            rc_vec2 outward = (side_a == 0) ? rc_vec(track->nrm_x[i], track->nrm_y[i])
                                            : rc_vec(-track->nrm_x[i], -track->nrm_y[i]);
            rc_vec2 q = rc_vec_add(p, rc_vec_scale(outward, RC_TRACK_SOLID_MIN));
            rc_wall_box probe = rc_segment_box(p, q);
            for (side_b = 0; side_b < 2; ++side_b) {
                for (g = 0; g < track->group_count; ++g) {
                    int begin;
                    int end;
                    if (!rc_group_hits_segment(track, side_b, g, probe)) {
                        continue;
                    }
                    begin = g * RC_TRACK_GROUP;
                    end = begin + RC_TRACK_GROUP;
                    if (end > n) {
                        end = n;
                    }
                    for (j = begin; j < end; ++j) {
                        int next_j;
                        rc_vec2 a;
                        rc_vec2 b;
                        if (side_a == side_b && (j == i || j == prev)) {
                            continue;
                        }
                        next_j = rc_next_index(j, n);
                        a = rc_wall_point(track, (rc_wall_ref){side_b, j});
                        b = rc_wall_point(track, (rc_wall_ref){side_b, next_j});
                        if (rc_segments_touch(p, q, a, b)) {
                            return RC_ERR_TRACK;
                        }
                    }
                }
            }
        }
    }
    return RC_OK;
}

rc_status rc_track_build(rc_track *track,
                         const rc_track_point *points,
                         int point_count,
                         const int *lines,
                         int line_count)
{
    rc_status st;

    if (track == NULL || points == NULL || lines == NULL) {
        return RC_ERR_NULL;
    }
    st = rc_validate_input(points, point_count, lines, line_count);
    if (st != RC_OK) {
        track->point_count = 0;
        return st;
    }
    st = rc_fill_track(track, points, point_count, lines, line_count);
    if (st != RC_OK) {
        track->point_count = 0;
        return st;
    }
    st = rc_validate_geometry(track);
    if (st != RC_OK) {
        track->point_count = 0;
        return st;
    }
    return RC_OK;
}

rc_status rc_track_locate(const rc_track *track,
                          double x,
                          double y,
                          int *segment_out,
                          double *distance_out,
                          double *offset_out)
{
    int i;
    int found = -1;
    double d0 = 0.0;
    double d1 = 0.0;
    rc_vec2 p = rc_vec(x, y);

    if (track == NULL || segment_out == NULL || distance_out == NULL || offset_out == NULL) {
        return RC_ERR_NULL;
    }
    if (!rc_isfinite(x) || !rc_isfinite(y)) {
        return RC_ERR_NONFINITE;
    }
    if (track->point_count < RC_TRACK_MIN_POINTS || track->point_count > RC_TRACK_MAX_POINTS) {
        return RC_ERR_TRACK;
    }

    for (i = 0; i < track->point_count; ++i) {
        int next = rc_next_index(i, track->point_count);
        double s0 = rc_signed_to_cross(track, i, p);
        double s1 = rc_signed_to_cross(track, next, p);
        double left_cross;
        double right_cross;
        if (!(s0 >= 0.0 && s1 < 0.0)) {
            continue;
        }
        left_cross = rc_vec_cross(rc_vec_sub(rc_wall_point(track, (rc_wall_ref){0, next}), rc_wall_point(track, (rc_wall_ref){0, i})),
                                  rc_vec_sub(p, rc_wall_point(track, (rc_wall_ref){0, i})));
        right_cross =
            rc_vec_cross(rc_vec_sub(rc_wall_point(track, (rc_wall_ref){1, next}), rc_wall_point(track, (rc_wall_ref){1, i})),
                         rc_vec_sub(p, rc_wall_point(track, (rc_wall_ref){1, i})));
        if (left_cross <= 0.0 && right_cross >= 0.0) {
            found = i;
            d0 = s0;
            d1 = -s1;
            break;
        }
    }
    if (found < 0) {
        return RC_ERR_RANGE;
    }
    {
        int next = rc_next_index(found, track->point_count);
        double u;
        rc_vec2 c;
        rc_vec2 delta;
        rc_vec2 left;
        double dist;
        double offset;
        if (!(d0 + d1 > 0.0)) {
            return RC_ERR_RANGE;
        }
        u = d0 / (d0 + d1);
        c = rc_vec(track->point[found].x + u * (track->point[next].x - track->point[found].x),
                   track->point[found].y + u * (track->point[next].y - track->point[found].y));
        delta = rc_vec_sub(p, c);
        dist = rc_vec_len(delta);
        left = rc_vec(-(track->point[next].y - track->point[found].y),
                      track->point[next].x - track->point[found].x);
        offset = (rc_vec_dot(delta, left) >= 0.0) ? dist : -dist;
        *segment_out = found;
        *distance_out = track->s[found] + u * track->seg_len[found];
        *offset_out = offset;
    }
    return RC_OK;
}
