/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

#include "rcm_math.h"

typedef struct rc_track_geom {
    double dir_x;
    double dir_y;
    double nrm_x;
    double nrm_y;
    double left_x;
    double left_y;
    double right_x;
    double right_y;
} rc_track_geom;

static int rc_track_point_finite(const rc_track_point *point)
{
    return rc_isfinite(point->x) && rc_isfinite(point->y) && rc_isfinite(point->left) &&
           rc_isfinite(point->right);
}

static int rc_unit(double dx, double dy, double *ux, double *uy)
{
    double len = rc_hypot(dx, dy);
    if (!(len > 0.0)) {
        return 0;
    }
    *ux = dx / len;
    *uy = dy / len;
    return 1;
}

static int rc_point_geom(const rc_track_point *points, int n, int i, rc_track_geom *geom)
{
    int prev = rc_prev_index(i, n);
    int next = rc_next_index(i, n);
    double in_x;
    double in_y;
    double out_x;
    double out_y;

    if (!rc_unit(points[i].x - points[prev].x, points[i].y - points[prev].y, &in_x, &in_y) ||
        !rc_unit(points[next].x - points[i].x, points[next].y - points[i].y, &out_x, &out_y) ||
        !rc_unit(in_x + out_x, in_y + out_y, &geom->dir_x, &geom->dir_y)) {
        return 0;
    }
    geom->nrm_x = -geom->dir_y;
    geom->nrm_y = geom->dir_x;
    geom->left_x = points[i].x + points[i].left * geom->nrm_x;
    geom->left_y = points[i].y + points[i].left * geom->nrm_y;
    geom->right_x = points[i].x - points[i].right * geom->nrm_x;
    geom->right_y = points[i].y - points[i].right * geom->nrm_y;
    return 1;
}

static double rc_signed_to_cross(const rc_track_point *points,
                                 const rc_track_geom *geom,
                                 double x,
                                 double y)
{
    return rc_dot(x - points->x, y - points->y, geom->dir_x, geom->dir_y);
}

static int rc_on_segment(double ax, double ay, /* NOLINT(bugprone-easily-swappable-parameters) */
                         double bx, double by, /* NOLINT(bugprone-easily-swappable-parameters) */
                         double px, double py)
{
    double abx = bx - ax;
    double aby = by - ay;
    double apx = px - ax;
    double apy = py - ay;
    double cross = rc_cross(abx, aby, apx, apy);
    double dot;
    double len2;

    if (cross != 0.0) {
        return 0;
    }
    dot = rc_dot(apx, apy, abx, aby);
    if (dot < 0.0) {
        return 0;
    }
    len2 = rc_dot(abx, aby, abx, aby);
    return dot <= len2;
}

static int rc_orient_sign(double ax, double ay, double bx, double by, double cx, double cy)
{
    double v = rc_cross(bx - ax, by - ay, cx - ax, cy - ay);
    if (v > 0.0) {
        return 1;
    }
    if (v < 0.0) {
        return -1;
    }
    return 0;
}

static int rc_segments_touch(double ax,
                             double ay,
                             double bx,
                             double by,
                             double cx,
                             double cy,
                             double dx,
                             double dy)
{
    int o1 = rc_orient_sign(ax, ay, bx, by, cx, cy);
    int o2 = rc_orient_sign(ax, ay, bx, by, dx, dy);
    int o3 = rc_orient_sign(cx, cy, dx, dy, ax, ay);
    int o4 = rc_orient_sign(cx, cy, dx, dy, bx, by);

    if (o1 != 0 && o2 != 0 && o3 != 0 && o4 != 0 && o1 != o2 && o3 != o4) {
        return 1;
    }
    if (o1 == 0 && rc_on_segment(ax, ay, bx, by, cx, cy)) {
        return 1;
    }
    if (o2 == 0 && rc_on_segment(ax, ay, bx, by, dx, dy)) {
        return 1;
    }
    if (o3 == 0 && rc_on_segment(cx, cy, dx, dy, ax, ay)) {
        return 1;
    }
    if (o4 == 0 && rc_on_segment(cx, cy, dx, dy, bx, by)) {
        return 1;
    }
    return 0;
}

static void rc_wall_ends(const rc_track_geom *a,
                         const rc_track_geom *b,
                         int side,
                         double *ax, /* NOLINT(bugprone-easily-swappable-parameters) */
                         double *ay, /* NOLINT(bugprone-easily-swappable-parameters) */
                         double *bx, /* NOLINT(bugprone-easily-swappable-parameters) */
                         double *by)
{
    if (side == 0) {
        *ax = a->left_x;
        *ay = a->left_y;
        *bx = b->left_x;
        *by = b->left_y;
    } else {
        *ax = a->right_x;
        *ay = a->right_y;
        *bx = b->right_x;
        *by = b->right_y;
    }
}

static int rc_wall_share(int n, int side_a, int i, /* NOLINT(bugprone-easily-swappable-parameters) */
                         int side_b, int j) /* NOLINT(bugprone-easily-swappable-parameters) */

{
    int i1 = rc_next_index(i, n);
    int j1 = rc_next_index(j, n);
    if (side_a != side_b) {
        return 0;
    }
    return i == j || i == j1 || i1 == j || i1 == j1;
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

static rc_status rc_validate_geometry(const rc_track_point *points, int n)
{
    int i;
    int side_a;
    int side_b;
    int j;

    for (i = 0; i < n; ++i) {
        rc_track_geom gi;
        rc_track_geom gn;
        int next = rc_next_index(i, n);
        double centre_len = rc_hypot(points[next].x - points[i].x, points[next].y - points[i].y);
        double left_len;
        double right_len;

        if (centre_len < RC_TRACK_CENTRE_SEG_MIN) {
            return RC_ERR_TRACK;
        }
        if (!rc_point_geom(points, n, i, &gi) || !rc_point_geom(points, n, next, &gn)) {
            return RC_ERR_TRACK;
        }
        left_len = rc_hypot(gn.left_x - gi.left_x, gn.left_y - gi.left_y);
        right_len = rc_hypot(gn.right_x - gi.right_x, gn.right_y - gi.right_y);
        if (left_len < RC_TRACK_WALL_SEG_MIN || right_len < RC_TRACK_WALL_SEG_MIN) {
            return RC_ERR_TRACK;
        }
        if (!(rc_signed_to_cross(&points[i], &gi, gn.left_x, gn.left_y) > 0.0) ||
            !(rc_signed_to_cross(&points[i], &gi, gn.right_x, gn.right_y) > 0.0) ||
            !(rc_signed_to_cross(&points[next], &gn, gi.left_x, gi.left_y) < 0.0) ||
            !(rc_signed_to_cross(&points[next], &gn, gi.right_x, gi.right_y) < 0.0)) {
            return RC_ERR_TRACK;
        }
    }

    for (side_a = 0; side_a < 2; ++side_a) {
        for (i = 0; i < n; ++i) {
            rc_track_geom a0;
            rc_track_geom a1;
            double ax;
            double ay;
            double bx;
            double by;
            if (!rc_point_geom(points, n, i, &a0) ||
                !rc_point_geom(points, n, rc_next_index(i, n), &a1)) {
                return RC_ERR_TRACK;
            }
            rc_wall_ends(&a0, &a1, side_a, &ax, &ay, &bx, &by);
            for (side_b = side_a; side_b < 2; ++side_b) {
                int j0 = (side_b == side_a) ? (i + 1) : 0;
                for (j = j0; j < n; ++j) {
                    rc_track_geom b0;
                    rc_track_geom b1;
                    double cx;
                    double cy;
                    double dx;
                    double dy;
                    if (rc_wall_share(n, side_a, i, side_b, j)) {
                        continue;
                    }
                    if (!rc_point_geom(points, n, j, &b0) ||
                        !rc_point_geom(points, n, rc_next_index(j, n), &b1)) {
                        return RC_ERR_TRACK;
                    }
                    rc_wall_ends(&b0, &b1, side_b, &cx, &cy, &dx, &dy);
                    if (rc_segments_touch(ax, ay, bx, by, cx, cy, dx, dy)) {
                        return RC_ERR_TRACK;
                    }
                }
            }
        }
    }

    for (i = 0; i < n; ++i) {
        rc_track_geom gi;
        int prev = rc_prev_index(i, n);
        if (!rc_point_geom(points, n, i, &gi)) {
            return RC_ERR_TRACK;
        }
        for (side_a = 0; side_a < 2; ++side_a) {
            double px;
            double py;
            double qx;
            double qy;
            double ox = (side_a == 0) ? gi.nrm_x : -gi.nrm_x;
            double oy = (side_a == 0) ? gi.nrm_y : -gi.nrm_y;
            if (side_a == 0) {
                px = gi.left_x;
                py = gi.left_y;
            } else {
                px = gi.right_x;
                py = gi.right_y;
            }
            qx = px + RC_TRACK_SOLID_MIN * ox;
            qy = py + RC_TRACK_SOLID_MIN * oy;
            for (side_b = 0; side_b < 2; ++side_b) {
                for (j = 0; j < n; ++j) {
                    rc_track_geom b0;
                    rc_track_geom b1;
                    double ax;
                    double ay;
                    double bx;
                    double by;
                    if (side_a == side_b && (j == i || j == prev)) {
                        continue;
                    }
                    if (!rc_point_geom(points, n, j, &b0) ||
                        !rc_point_geom(points, n, rc_next_index(j, n), &b1)) {
                        return RC_ERR_TRACK;
                    }
                    rc_wall_ends(&b0, &b1, side_b, &ax, &ay, &bx, &by);
                    if (rc_segments_touch(px, py, qx, qy, ax, ay, bx, by)) {
                        return RC_ERR_TRACK;
                    }
                }
            }
        }
    }
    return RC_OK;
}

static void rc_fill_track(rc_track *track,
                          const rc_track_point *points,
                          int point_count,
                          const int *lines,
                          int line_count)
{
    int i;

    memset(track, 0, sizeof(*track)); /* NOLINT(clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling) */
    track->point_count = point_count;
    track->line_count = line_count;
    for (i = 0; i < point_count; ++i) {
        rc_track_geom geom;
        int next = rc_next_index(i, point_count);
        memset(&geom, 0, sizeof(geom)); /* NOLINT(clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling) */
        track->point[i] = points[i];
        (void)rc_point_geom(points, point_count, i, &geom);
        track->dir_x[i] = geom.dir_x;
        track->dir_y[i] = geom.dir_y;
        track->nrm_x[i] = geom.nrm_x;
        track->nrm_y[i] = geom.nrm_y;
        track->left_x[i] = geom.left_x;
        track->left_y[i] = geom.left_y;
        track->right_x[i] = geom.right_x;
        track->right_y[i] = geom.right_y;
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
        return st;
    }
    st = rc_validate_geometry(points, point_count);
    if (st != RC_OK) {
        return st;
    }
    rc_fill_track(track, points, point_count, lines, line_count);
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
        double s0 = rc_dot(x - track->point[i].x, y - track->point[i].y, track->dir_x[i],
                           track->dir_y[i]);
        double s1 = rc_dot(x - track->point[next].x, y - track->point[next].y, track->dir_x[next],
                           track->dir_y[next]);
        double left_cross;
        double right_cross;
        if (!(s0 >= 0.0 && s1 < 0.0)) {
            continue;
        }
        left_cross = rc_cross(track->left_x[next] - track->left_x[i],
                              track->left_y[next] - track->left_y[i], x - track->left_x[i],
                              y - track->left_y[i]);
        right_cross = rc_cross(track->right_x[next] - track->right_x[i],
                               track->right_y[next] - track->right_y[i], x - track->right_x[i],
                               y - track->right_y[i]);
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
        double cx;
        double cy;
        double sx;
        double sy;
        double offset;
        if (!(d0 + d1 > 0.0)) {
            return RC_ERR_RANGE;
        }
        u = d0 / (d0 + d1);
        cx = track->point[found].x + u * (track->point[next].x - track->point[found].x);
        cy = track->point[found].y + u * (track->point[next].y - track->point[found].y);
        if (!rc_unit(track->point[next].x - track->point[found].x,
                     track->point[next].y - track->point[found].y, &sx, &sy)) {
            return RC_ERR_TRACK;
        }
        offset = rc_dot(x - cx, y - cy, -sy, sx);
        *segment_out = found;
        *distance_out = track->s[found] + u * track->seg_len[found];
        *offset_out = offset;
    }
    return RC_OK;
}
