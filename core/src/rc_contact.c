/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

#include "rcm_math.h"

enum { RC_MAX_MANIFOLDS = 128 };

static void rc_rotate(double x, double y, double yaw, double *ox, /* NOLINT(bugprone-easily-swappable-parameters) */
                      double *oy)
{
    double c = rcm_cos(yaw);
    double s = rcm_sin(yaw);
    *ox = x * c - y * s;
    *oy = x * s + y * c;
}

void rc_body_build(const rc_vehicle_params *params, const rc_vehicle_state *state, rc_body *body)
{
    double shift = 0.5 * (params->lf - params->lr);
    double hx[4];
    double hy[4];
    int i;

    body->yaw = state->yaw;
    body->fx = rcm_cos(state->yaw);
    body->fy = rcm_sin(state->yaw);
    body->lx = -body->fy;
    body->ly = body->fx;
    body->half_l = 0.5 * params->length;
    body->half_w = 0.5 * params->width;
    body->cx = state->x + shift * body->fx;
    body->cy = state->y + shift * body->fy;
    hx[0] = body->half_l;
    hy[0] = body->half_w;
    hx[1] = body->half_l;
    hy[1] = -body->half_w;
    hx[2] = -body->half_l;
    hy[2] = -body->half_w;
    hx[3] = -body->half_l;
    hy[3] = body->half_w;
    for (i = 0; i < 4; ++i) {
        double rx;
        double ry;
        rc_rotate(hx[i], hy[i], state->yaw, &rx, &ry);
        body->corner_x[i] = body->cx + rx;
        body->corner_y[i] = body->cy + ry;
    }
}

static void rc_project(const rc_body *body, double ax, double ay, double *min_out, /* NOLINT(bugprone-easily-swappable-parameters) */
                       double *max_out)
{
    int i;
    double v = rc_dot(body->corner_x[0], body->corner_y[0], ax, ay);
    *min_out = v;
    *max_out = v;
    for (i = 1; i < 4; ++i) {
        v = rc_dot(body->corner_x[i], body->corner_y[i], ax, ay);
        if (v < *min_out) {
            *min_out = v;
        }
        if (v > *max_out) {
            *max_out = v;
        }
    }
}

static double rc_overlap_on_axis(const rc_body *a, const rc_body *b, double ax, double ay)
{
    double amin;
    double amax;
    double bmin;
    double bmax;
    rc_project(a, ax, ay, &amin, &amax);
    rc_project(b, ax, ay, &bmin, &bmax);
    if (amax < bmin || bmax < amin) {
        return -1.0;
    }
    {
        double o1 = amax - bmin;
        double o2 = bmax - amin;
        return (o1 < o2) ? o1 : o2;
    }
}

static int rc_clip_edge(double x0, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double y0, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double x1, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double y1, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double nx, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double ny, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double *ox0, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double *oy0, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double *ox1, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double *oy1)
{
    double d0 = rc_dot(x0 - px, y0 - py, nx, ny);
    double d1 = rc_dot(x1 - px, y1 - py, nx, ny);
    int n = 0;
    double ix[2];
    double iy[2];

    if (d0 <= 0.0) {
        ix[n] = x0;
        iy[n] = y0;
        n += 1;
    }
    if (d0 * d1 < 0.0) {
        double t = d0 / (d0 - d1);
        ix[n] = x0 + t * (x1 - x0);
        iy[n] = y0 + t * (y1 - y0);
        n += 1;
    }
    if (d1 <= 0.0) {
        if (n < 2) {
            ix[n] = x1;
            iy[n] = y1;
            n += 1;
        }
    }
    if (n == 0) {
        return 0;
    }
    *ox0 = ix[0];
    *oy0 = iy[0];
    if (n == 1) {
        *ox1 = ix[0];
        *oy1 = iy[0];
        return 1;
    }
    *ox1 = ix[1];
    *oy1 = iy[1];
    return 2;
}

static int rc_detect_car_car_ordered(const rc_body *a, const rc_body *b, rc_manifold *out);

int rc_detect_car_car(const rc_body *a, const rc_body *b, rc_manifold *out)
{
    int swap = 0;
    int hit;
    if (a->cx > b->cx || (a->cx == b->cx && a->cy > b->cy) ||
        (a->cx == b->cx && a->cy == b->cy && a->yaw > b->yaw)) {
        swap = 1;
    }
    hit = swap ? rc_detect_car_car_ordered(b, a, out) : rc_detect_car_car_ordered(a, b, out);
    if (hit && swap) {
        out->nx = -out->nx;
        out->ny = -out->ny;
    }
    return hit;
}

static int rc_detect_car_car_ordered(const rc_body *a, const rc_body *b, rc_manifold *out)
{
    double axes_x[4];
    double axes_y[4];
    double best = 0.0;
    int best_i = -1;
    int i;
    int ref_is_a;
    const rc_body *ref;
    const rc_body *inc;
    double nx;
    double ny;
    double best_ref = -2.0;
    int ref_face = 0;
    int inc_face = 0;
    double best_inc = 2.0;
    double rx;
    double ry;
    double ex0;
    double ey0;
    double ex1;
    double ey1;
    double cx0;
    double cy0;
    double cx1;
    double cy1;
    int nclip;
    double depth;

    axes_x[0] = a->fx;
    axes_y[0] = a->fy;
    axes_x[1] = a->lx;
    axes_y[1] = a->ly;
    axes_x[2] = b->fx;
    axes_y[2] = b->fy;
    axes_x[3] = b->lx;
    axes_y[3] = b->ly;

    for (i = 0; i < 4; ++i) {
        double ov = rc_overlap_on_axis(a, b, axes_x[i], axes_y[i]);
        if (ov < 0.0) {
            return 0;
        }
        if (best_i < 0 || ov < best) {
            best = ov;
            best_i = i;
        }
    }

    nx = axes_x[best_i];
    ny = axes_y[best_i];
    if (rc_dot(b->cx - a->cx, b->cy - a->cy, nx, ny) < 0.0) {
        nx = -nx;
        ny = -ny;
    }

    for (i = 0; i < 4; ++i) {
        double d = rc_dot((i == 0) ? a->fx : ((i == 1) ? a->lx : ((i == 2) ? -a->fx : -a->lx)),
                          (i == 0) ? a->fy : ((i == 1) ? a->ly : ((i == 2) ? -a->fy : -a->ly)), nx,
                          ny);
        if (d > best_ref) {
            best_ref = d;
            ref_face = i;
        }
    }
    {
        double best_b = -2.0;
        int face_b = 0;
        for (i = 0; i < 4; ++i) {
            double d =
                rc_dot((i == 0) ? b->fx : ((i == 1) ? b->lx : ((i == 2) ? -b->fx : -b->lx)),
                       (i == 0) ? b->fy : ((i == 1) ? b->ly : ((i == 2) ? -b->fy : -b->ly)), -nx,
                       -ny);
            if (d > best_b) {
                best_b = d;
                face_b = i;
            }
        }
        if (best_ref >= best_b) {
            ref_is_a = 1;
            ref = a;
            inc = b;
        } else {
            ref_is_a = 0;
            ref = b;
            inc = a;
            ref_face = face_b;
            nx = -nx;
            ny = -ny;
        }
    }

    rx = (ref_face == 0) ? ref->fx : ((ref_face == 1) ? ref->lx : ((ref_face == 2) ? -ref->fx : -ref->lx));
    ry = (ref_face == 0) ? ref->fy : ((ref_face == 1) ? ref->ly : ((ref_face == 2) ? -ref->fy : -ref->ly));

    for (i = 0; i < 4; ++i) {
        double d =
            rc_dot((i == 0) ? inc->fx : ((i == 1) ? inc->lx : ((i == 2) ? -inc->fx : -inc->lx)),
                   (i == 0) ? inc->fy : ((i == 1) ? inc->ly : ((i == 2) ? -inc->fy : -inc->ly)), rx,
                   ry);
        if (d < best_inc) {
            best_inc = d;
            inc_face = i;
        }
    }

    {
        int c0;
        int c1;
        if (inc_face == 0) {
            c0 = 0;
            c1 = 1;
        } else if (inc_face == 1) {
            c0 = 3;
            c1 = 0;
        } else if (inc_face == 2) {
            c0 = 2;
            c1 = 3;
        } else {
            c0 = 1;
            c1 = 2;
        }
        ex0 = inc->corner_x[c0];
        ey0 = inc->corner_y[c0];
        ex1 = inc->corner_x[c1];
        ey1 = inc->corner_y[c1];
    }

    {
        double tx = -ry;
        double ty = rx;
        double half = (ref_face == 0 || ref_face == 2) ? ref->half_w : ref->half_l;
        double fx = ref->cx + rx * ((ref_face == 0 || ref_face == 2) ? ref->half_l : ref->half_w);
        double fy = ref->cy + ry * ((ref_face == 0 || ref_face == 2) ? ref->half_l : ref->half_w);
        double sx0;
        double sy0;
        double sx1;
        double sy1;
        nclip = rc_clip_edge(ex0, ey0, ex1, ey1, fx + tx * half, fy + ty * half, tx, ty, &sx0, &sy0,
                             &sx1, &sy1);
        if (nclip == 0) {
            return 0;
        }
        nclip = rc_clip_edge(sx0, sy0, sx1, sy1, fx - tx * half, fy - ty * half, -tx, -ty, &cx0, &cy0,
                             &cx1, &cy1);
        if (nclip == 0) {
            return 0;
        }
        out->count = 0;
        depth = rc_dot(fx - cx0, fy - cy0, rx, ry);
        if (depth >= 0.0) {
            out->point[out->count].x = cx0;
            out->point[out->count].y = cy0;
            out->point[out->count].depth = depth;
            out->count += 1;
        }
        if (nclip > 1) {
            depth = rc_dot(fx - cx1, fy - cy1, rx, ry);
            if (depth >= 0.0) {
                out->point[out->count].x = cx1;
                out->point[out->count].y = cy1;
                out->point[out->count].depth = depth;
                out->count += 1;
            }
        }
        if (out->count == 0) {
            return 0;
        }
    }

    if (!ref_is_a) {
        nx = -nx;
        ny = -ny;
    }
    out->nx = nx;
    out->ny = ny;
    out->car_b = -1;
    out->wall_side = -1;
    out->wall_seg = -1;
    return 1;
}

static void rc_nearest_on_seg(double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double ax, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double ay, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double bx, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double by, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double *qx, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double *qy, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double *dist2)
{
    double abx = bx - ax;
    double aby = by - ay;
    double apx = px - ax;
    double apy = py - ay;
    double len2 = rc_dot(abx, aby, abx, aby);
    double t = 0.0;
    double dx;
    double dy;
    if (len2 > 0.0) {
        t = rc_dot(apx, apy, abx, aby) / len2;
        if (t < 0.0) {
            t = 0.0;
        }
        if (t > 1.0) {
            t = 1.0;
        }
    }
    *qx = ax + t * abx;
    *qy = ay + t * aby;
    dx = px - *qx;
    dy = py - *qy;
    *dist2 = dx * dx + dy * dy;
}

static int rc_aabb_farther(double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double minx, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double miny, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double maxx, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double maxy, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double best2)
{
    double dx = 0.0;
    double dy = 0.0;
    if (px < minx) {
        dx = minx - px;
    } else if (px > maxx) {
        dx = px - maxx;
    }
    if (py < miny) {
        dy = miny - py;
    } else if (py > maxy) {
        dy = py - maxy;
    }
    return dx * dx + dy * dy > best2;
}

static void rc_wall_seg(const rc_track *track, int side, /* NOLINT(bugprone-easily-swappable-parameters) */
                        int i, double *ax, double *ay, /* NOLINT(bugprone-easily-swappable-parameters) */
                        double *bx, double *by)
{
    int n = rc_next_index(i, track->point_count);
    if (side == 0) {
        *ax = track->left_x[i];
        *ay = track->left_y[i];
        *bx = track->left_x[n];
        *by = track->left_y[n];
    } else {
        *ax = track->right_x[i];
        *ay = track->right_y[i];
        *bx = track->right_x[n];
        *by = track->right_y[n];
    }
}

static void rc_inward_at(const rc_track *track, int side, int i, /* NOLINT(bugprone-easily-swappable-parameters) */
                         double *nx, double *ny)
{
    if (side == 0) {
        *nx = -track->nrm_x[i];
        *ny = -track->nrm_y[i];
    } else {
        *nx = track->nrm_x[i];
        *ny = track->nrm_y[i];
    }
}

static int rc_corner_solid(const rc_track *track,
                           int side, /* NOLINT(bugprone-easily-swappable-parameters) */
                           int seg, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double qx, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double qy)
{
    double ax;
    double ay;
    double bx;
    double by;
    double inx;
    double iny;
    int next = rc_next_index(seg, track->point_count);
    int shared = -1;

    rc_wall_seg(track, side, seg, &ax, &ay, &bx, &by);
    if (qx == ax && qy == ay) {
        shared = seg;
    } else if (qx == bx && qy == by) {
        shared = next;
    }
    if (shared >= 0) {
        double n0x;
        double n0y;
        double n1x;
        double n1y;
        int prev = rc_prev_index(shared, track->point_count);
        rc_inward_at(track, side, prev, &n0x, &n0y);
        rc_inward_at(track, side, shared, &n1x, &n1y);
        inx = n0x + n1x;
        iny = n0y + n1y;
        return rc_dot(px - qx, py - qy, inx, iny) < 0.0;
    }
    rc_inward_at(track, side, seg, &inx, &iny);
    /* If the nearest point is interior, use the segment inward normal at the start. */
    {
        double sx = bx - ax;
        double sy = by - ay;
        double leftx = -sy;
        double lefty = sx;
        if (side == 0) {
            return rc_dot(px - qx, py - qy, leftx, lefty) > 0.0;
        }
        return rc_dot(px - qx, py - qy, leftx, lefty) < 0.0;
    }
}

static int rc_point_in_body(const rc_body *body, double x, double y) /* NOLINT(bugprone-easily-swappable-parameters) */

{
    double dx = x - body->cx;
    double dy = y - body->cy;
    double lx = rc_dot(dx, dy, body->fx, body->fy);
    double ly = rc_dot(dx, dy, body->lx, body->ly);
    return rc_abs(lx) <= body->half_l && rc_abs(ly) <= body->half_w;
}

int rc_detect_car_wall(const rc_track *track, const rc_body *body, int skip, rc_manifold *out,
                       int cap)
{
    int count = 0;
    int corner;
    int side;
    int i;
    int n = track->point_count;
    double best_depth[2];
    int best_seg[2];
    double best_x[2];
    double best_y[2];
    double best_nx[2];
    double best_ny[2];
    int have_wallpt[2];

    best_depth[0] = -1.0;
    best_depth[1] = -1.0;
    have_wallpt[0] = 0;
    have_wallpt[1] = 0;

    for (corner = 0; corner < 4; ++corner) {
        double px = body->corner_x[corner];
        double py = body->corner_y[corner];
        double best2 = 0.0;
        int have = 0;
        int best_side = 0;
        int best_i = 0;
        double bqx = 0.0;
        double bqy = 0.0;

        for (side = 0; side < 2; ++side) {
            for (i = 0; i < n; ++i) {
                double ax;
                double ay;
                double bx;
                double by;
                double qx;
                double qy;
                double dist2;
                rc_wall_seg(track, side, i, &ax, &ay, &bx, &by);
                if (skip) {
                    double minx = (ax < bx) ? ax : bx;
                    double maxx = (ax > bx) ? ax : bx;
                    double miny = (ay < by) ? ay : by;
                    double maxy = (ay > by) ? ay : by;
                    if (have && rc_aabb_farther(px, py, minx, miny, maxx, maxy, best2)) {
                        continue;
                    }
                }
                rc_nearest_on_seg(px, py, ax, ay, bx, by, &qx, &qy, &dist2);
                if (!have || dist2 < best2) {
                    have = 1;
                    best2 = dist2;
                    best_side = side;
                    best_i = i;
                    bqx = qx;
                    bqy = qy;
                }
            }
        }
        if (have && rc_corner_solid(track, best_side, best_i, px, py, bqx, bqy) && count < cap) {
            double nx;
            double ny;
            double len = rc_hypot(px - bqx, py - bqy);
            if (len > 0.0) {
                nx = (px - bqx) / len;
                ny = (py - bqy) / len;
            } else {
                rc_inward_at(track, best_side, best_i, &nx, &ny);
                nx = -nx;
                ny = -ny;
            }
            out[count].car_a = 0;
            out[count].car_b = -1;
            out[count].wall_side = best_side;
            out[count].wall_seg = best_i;
            out[count].count = 1;
            out[count].nx = nx;
            out[count].ny = ny;
            out[count].point[0].x = px;
            out[count].point[0].y = py;
            out[count].point[0].depth = len;
            count += 1;
        }
    }

    for (side = 0; side < 2; ++side) {
        for (i = 0; i < n; ++i) {
            double wx;
            double wy;
            int face;
            double face_best = 0.0;
            int have_face = 0;
            double fnx = 0.0;
            double fny = 0.0;
            double inx;
            double iny;
            if (side == 0) {
                wx = track->left_x[i];
                wy = track->left_y[i];
            } else {
                wx = track->right_x[i];
                wy = track->right_y[i];
            }
            if (skip) {
                double minx = body->corner_x[0];
                double maxx = body->corner_x[0];
                double miny = body->corner_y[0];
                double maxy = body->corner_y[0];
                int c;
                for (c = 1; c < 4; ++c) {
                    if (body->corner_x[c] < minx) {
                        minx = body->corner_x[c];
                    }
                    if (body->corner_x[c] > maxx) {
                        maxx = body->corner_x[c];
                    }
                    if (body->corner_y[c] < miny) {
                        miny = body->corner_y[c];
                    }
                    if (body->corner_y[c] > maxy) {
                        maxy = body->corner_y[c];
                    }
                }
                if (wx < minx || wx > maxx || wy < miny || wy > maxy) {
                    continue;
                }
            }
            if (!rc_point_in_body(body, wx, wy)) {
                continue;
            }
            rc_inward_at(track, side, i, &inx, &iny);
            for (face = 0; face < 4; ++face) {
                double ox = (face == 0) ? body->fx
                                        : ((face == 1) ? body->lx : ((face == 2) ? -body->fx : -body->lx));
                double oy = (face == 0) ? body->fy
                                        : ((face == 1) ? body->ly : ((face == 2) ? -body->fy : -body->ly));
                double cosine = rc_dot(ox, oy, -inx, -iny);
                double depth;
                double fx;
                double fy;
                if (cosine < RC_WALL_COSINE_MIN) {
                    continue;
                }
                fx = body->cx + ox * ((face == 0 || face == 2) ? body->half_l : body->half_w);
                fy = body->cy + oy * ((face == 0 || face == 2) ? body->half_l : body->half_w);
                depth = rc_dot(fx - wx, fy - wy, ox, oy);
                if (!have_face || depth < face_best) {
                    have_face = 1;
                    face_best = depth;
                    fnx = ox;
                    fny = oy;
                }
            }
            if (have_face && face_best > best_depth[side]) {
                best_depth[side] = face_best;
                best_seg[side] = i;
                best_x[side] = wx;
                best_y[side] = wy;
                best_nx[side] = fnx;
                best_ny[side] = fny;
                have_wallpt[side] = 1;
            }
        }
    }

    for (side = 0; side < 2; ++side) {
        if (have_wallpt[side] && count < cap) {
            out[count].car_a = 0;
            out[count].car_b = -1;
            out[count].wall_side = side;
            out[count].wall_seg = best_seg[side];
            out[count].count = 1;
            out[count].nx = best_nx[side];
            out[count].ny = best_ny[side];
            out[count].point[0].x = best_x[side];
            out[count].point[0].y = best_y[side];
            out[count].point[0].depth = best_depth[side];
            count += 1;
        }
    }
    return count;
}

void rc_contact_to_world(rc_vehicle_state *state, double *wx, double *wy)
{
    double c = rcm_cos(state->yaw);
    double s = rcm_sin(state->yaw);
    *wx = state->vx * c - state->vy * s;
    *wy = state->vx * s + state->vy * c;
}

void rc_contact_to_body(rc_vehicle_state *state, double wx, double wy)
{
    double c = rcm_cos(state->yaw);
    double s = rcm_sin(state->yaw);
    state->vx = wx * c + wy * s;
    state->vy = -wx * s + wy * c;
}

static void rc_point_velocity(const rc_vehicle_state *state,
                              double wx, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double wy, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double *vx,
                              double *vy)
{
    double rx = px - state->x;
    double ry = py - state->y;
    *vx = wx - state->yaw_rate * ry;
    *vy = wy + state->yaw_rate * rx;
}

static void rc_apply_impulse(const rc_vehicle_params *params,
                             rc_vehicle_state *state,
                             double *wx,
                             double *wy,
                             double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                             double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                             double ix, /* NOLINT(bugprone-easily-swappable-parameters) */
                             double iy)
{
    double rx = px - state->x;
    double ry = py - state->y;
    *wx += ix / params->mass;
    *wy += iy / params->mass;
    state->yaw_rate += (rx * iy - ry * ix) / params->yaw_inertia;
}

static int rc_collect_manifolds(const rc_vehicle_params *params,
                                const rc_vehicle_state *states,
                                int car_count,
                                const rc_track *track,
                                rc_manifold *mans,
                                int cap)
{
    rc_body bodies[RC_MAX_CARS];
    int i;
    int j;
    int count = 0;

    for (i = 0; i < car_count; ++i) {
        rc_body_build(&params[i], &states[i], &bodies[i]);
    }
    for (i = 0; i < car_count; ++i) {
        for (j = i + 1; j < car_count; ++j) {
            rc_manifold man;
            if (rc_detect_car_car(&bodies[i], &bodies[j], &man) && count < cap) {
                man.car_a = i;
                man.car_b = j;
                mans[count] = man;
                count += 1;
            }
        }
    }
    if (track != NULL) {
        for (i = 0; i < car_count; ++i) {
            rc_manifold wall[8];
            int nwall = rc_detect_car_wall(track, &bodies[i], 1, wall, 8);
            int k;
            for (k = 0; k < nwall && count < cap; ++k) {
                wall[k].car_a = i;
                mans[count] = wall[k];
                count += 1;
            }
        }
    }
    return count;
}

static void rc_solve_point(const rc_vehicle_params *pa,
                           rc_vehicle_state *sa,
                           double *wax,
                           double *way,
                           const rc_vehicle_params *pb,
                           rc_vehicle_state *sb,
                           double *wbx, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double *wby,
                           int has_b, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double nx, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double ny, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double restitution, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double friction, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double *ix_out, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double *iy_out)
{
    double tx = -ny;
    double ty = nx;
    double vax;
    double vay;
    double vbx = 0.0;
    double vby = 0.0;
    double rvx;
    double rvy;
    double un;
    double ut;
    double rax = px - sa->x;
    double ray = py - sa->y;
    double rbx = 0.0;
    double rby = 0.0;
    double ran = rax * ny - ray * nx;
    double rat = rax * ty - ray * tx;
    double rbn = 0.0;
    double rbt = 0.0;
    double knn;
    double knt;
    double ktt;
    double det;
    double ln;
    double lt;
    double e = restitution;

    rc_point_velocity(sa, *wax, *way, px, py, &vax, &vay);
    if (has_b) {
        rbx = px - sb->x;
        rby = py - sb->y;
        rbn = rbx * ny - rby * nx;
        rbt = rbx * ty - rby * tx;
        rc_point_velocity(sb, *wbx, *wby, px, py, &vbx, &vby);
    }
    rvx = vbx - vax;
    rvy = vby - vay;
    un = rc_dot(rvx, rvy, nx, ny);
    ut = rc_dot(rvx, rvy, tx, ty);

    knn = 1.0 / pa->mass + ran * ran / pa->yaw_inertia;
    knt = ran * rat / pa->yaw_inertia;
    ktt = 1.0 / pa->mass + rat * rat / pa->yaw_inertia;
    if (has_b) {
        knn += 1.0 / pb->mass + rbn * rbn / pb->yaw_inertia;
        knt += rbn * rbt / pb->yaw_inertia;
        ktt += 1.0 / pb->mass + rbt * rbt / pb->yaw_inertia;
    }
    det = knn * ktt - knt * knt;
    if (!(det > 0.0)) {
        *ix_out = 0.0;
        *iy_out = 0.0;
        return;
    }
    ln = (-un * ktt + ut * knt) / det;
    lt = (-ut * knn + un * knt) / det;
    if (!(ln > 0.0) || rc_abs(lt) > friction * ln) {
        double sign = (lt >= 0.0) ? 1.0 : -1.0;
        double denom = knn + friction * sign * knt;
        if (!(denom > 0.0)) {
            *ix_out = 0.0;
            *iy_out = 0.0;
            return;
        }
        ln = -un / denom;
        if (!(ln > 0.0)) {
            *ix_out = 0.0;
            *iy_out = 0.0;
            return;
        }
        lt = friction * ln * sign;
    }
    if (un > -RC_RESTITUTION_SPEED) {
        e = 0.0;
    }
    ln *= (1.0 + e);
    lt *= (1.0 + e);
    *ix_out = ln * nx + lt * tx;
    *iy_out = ln * ny + lt * ty;
}

static void rc_log_impulse(rc_impulse_log *log,
                           const rc_manifold *man,
                           double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double ax, /* NOLINT(bugprone-easily-swappable-parameters) */
                           double ay)
{
    double jn;
    int i;
    int a;
    int b;
    if (log == NULL) {
        return;
    }
    jn = rc_abs(ax * man->nx + ay * man->ny);
    if (!(jn > 0.0) && ax == 0.0 && ay == 0.0) {
        return;
    }
    if (man->car_b >= 0) {
        a = man->car_a;
        b = man->car_b;
        log->pair_jn[a][b] += jn;
        log->pair_ix[a][b] += ax;
        log->pair_iy[a][b] += ay;
        log->pair_wx[a][b] += jn * px;
        log->pair_wy[a][b] += jn * py;
        return;
    }
    for (i = 0; i < log->wall_count; ++i) {
        if (log->wall_car[i] == man->car_a && log->wall_side[i] == man->wall_side &&
            log->wall_seg[i] == man->wall_seg) {
            log->wall_jn[i] += jn;
            log->wall_ix[i] += -ax;
            log->wall_iy[i] += -ay;
            log->wall_wx[i] += jn * px;
            log->wall_wy[i] += jn * py;
            return;
        }
    }
    if (log->wall_count < RC_MAX_WALL_EVENTS) {
        i = log->wall_count;
        log->wall_car[i] = man->car_a;
        log->wall_side[i] = man->wall_side;
        log->wall_seg[i] = man->wall_seg;
        log->wall_jn[i] = jn;
        log->wall_ix[i] = -ax;
        log->wall_iy[i] = -ay;
        log->wall_wx[i] = jn * px;
        log->wall_wy[i] = jn * py;
        log->wall_count += 1;
    }
}

int rc_contact_solve_velocity(const rc_vehicle_params *params,
                              rc_vehicle_state *states,
                              int car_count,
                              const rc_track *track,
                              const rc_contact_params *contact,
                              int *rounds_out,
                              rc_impulse_log *log)
{
    double wx[RC_MAX_CARS];
    double wy[RC_MAX_CARS];
    int used[RC_MAX_CARS];
    int round;
    int i;
    rc_manifold mans[RC_MAX_MANIFOLDS];
    int nm;

    if (log != NULL) {
        memset(log, 0, sizeof(*log)); /* NOLINT(clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling) */
    }
    for (i = 0; i < car_count; ++i) {
        used[i] = 0;
        wx[i] = 0.0;
        wy[i] = 0.0;
    }

    nm = rc_collect_manifolds(params, states, car_count, track, mans, RC_MAX_MANIFOLDS);
    for (i = 0; i < nm; ++i) {
        used[mans[i].car_a] = 1;
        if (mans[i].car_b >= 0) {
            used[mans[i].car_b] = 1;
        }
    }
    for (i = 0; i < car_count; ++i) {
        if (used[i]) {
            rc_contact_to_world(&states[i], &wx[i], &wy[i]);
        }
    }

    for (round = 0; round < RC_VEL_SOLVE_MAX; ++round) {
        double best_speed = 0.0;
        int best = -1;
        int m;
        int p;
        nm = rc_collect_manifolds(params, states, car_count, track, mans, RC_MAX_MANIFOLDS);
        for (m = 0; m < nm; ++m) {
            for (p = 0; p < mans[m].count; ++p) {
                double vax;
                double vay;
                double vbx = 0.0;
                double vby = 0.0;
                double un;
                rc_point_velocity(&states[mans[m].car_a], wx[mans[m].car_a], wy[mans[m].car_a],
                                  mans[m].point[p].x, mans[m].point[p].y, &vax, &vay);
                if (mans[m].car_b >= 0) {
                    rc_point_velocity(&states[mans[m].car_b], wx[mans[m].car_b], wy[mans[m].car_b],
                                      mans[m].point[p].x, mans[m].point[p].y, &vbx, &vby);
                }
                un = rc_dot(vbx - vax, vby - vay, mans[m].nx, mans[m].ny);
                if (un < -RC_APPROACH_STOP) {
                    double speed = -un;
                    int better = 0;
                    if (best < 0 || speed > best_speed + RC_APPROACH_TIE) {
                        better = 1;
                    } else if (rc_abs(speed - best_speed) <= RC_APPROACH_TIE) {
                        int best_wall = mans[best].car_b < 0;
                        int cur_wall = mans[m].car_b < 0;
                        if (!cur_wall && best_wall) {
                            better = 1;
                        } else if (cur_wall == best_wall) {
                            if (mans[m].car_a < mans[best].car_a ||
                                (mans[m].car_a == mans[best].car_a &&
                                 mans[m].car_b < mans[best].car_b)) {
                                better = 1;
                            }
                        }
                    }
                    if (better) {
                        best = m;
                        best_speed = speed;
                    }
                }
            }
        }
        if (best < 0) {
            break;
        }
        {
            int group[RC_MAX_MANIFOLDS];
            int ng = 0;
            int g;
            int points = 0;
            double ix[8];
            double iy[8];
            int ip = 0;
            for (m = 0; m < nm; ++m) {
                int same = 0;
                if (mans[best].car_b >= 0) {
                    same = mans[m].car_a == mans[best].car_a && mans[m].car_b == mans[best].car_b;
                } else {
                    same = mans[m].car_b < 0 && mans[m].car_a == mans[best].car_a;
                }
                if (same) {
                    group[ng] = m;
                    ng += 1;
                    points += mans[m].count;
                }
            }
            if (points < 1) {
                break;
            }
            for (g = 0; g < ng; ++g) {
                m = group[g];
                for (p = 0; p < mans[m].count; ++p) {
                    double vax;
                    double vay;
                    double vbx = 0.0;
                    double vby = 0.0;
                    double un;
                    rc_point_velocity(&states[mans[m].car_a], wx[mans[m].car_a], wy[mans[m].car_a],
                                      mans[m].point[p].x, mans[m].point[p].y, &vax, &vay);
                    if (mans[m].car_b >= 0) {
                        rc_point_velocity(&states[mans[m].car_b], wx[mans[m].car_b],
                                          wy[mans[m].car_b], mans[m].point[p].x, mans[m].point[p].y,
                                          &vbx, &vby);
                    }
                    un = rc_dot(vbx - vax, vby - vay, mans[m].nx, mans[m].ny);
                    if (un < -RC_APPROACH_STOP) {
                        double restitution = (mans[m].car_b >= 0) ? contact->car_restitution
                                                                  : contact->wall_restitution;
                        double friction =
                            (mans[m].car_b >= 0) ? contact->car_friction : contact->wall_friction;
                        rc_solve_point(&params[mans[m].car_a], &states[mans[m].car_a],
                                       &wx[mans[m].car_a], &wy[mans[m].car_a],
                                       (mans[m].car_b >= 0) ? &params[mans[m].car_b] : NULL,
                                       (mans[m].car_b >= 0) ? &states[mans[m].car_b] : NULL,
                                       (mans[m].car_b >= 0) ? &wx[mans[m].car_b] : NULL,
                                       (mans[m].car_b >= 0) ? &wy[mans[m].car_b] : NULL,
                                       mans[m].car_b >= 0, mans[m].point[p].x, mans[m].point[p].y,
                                       mans[m].nx, mans[m].ny, restitution, friction, &ix[ip],
                                       &iy[ip]);
                    } else {
                        ix[ip] = 0.0;
                        iy[ip] = 0.0;
                    }
                    ip += 1;
                }
            }
            ip = 0;
            for (g = 0; g < ng; ++g) {
                m = group[g];
                for (p = 0; p < mans[m].count; ++p) {
                    double ax = ix[ip] / (double)points;
                    double ay = iy[ip] / (double)points;
                    rc_apply_impulse(&params[mans[m].car_a], &states[mans[m].car_a],
                                     &wx[mans[m].car_a], &wy[mans[m].car_a], mans[m].point[p].x,
                                     mans[m].point[p].y, -ax, -ay);
                    if (mans[m].car_b >= 0) {
                        rc_apply_impulse(&params[mans[m].car_b], &states[mans[m].car_b],
                                         &wx[mans[m].car_b], &wy[mans[m].car_b], mans[m].point[p].x,
                                         mans[m].point[p].y, ax, ay);
                    }
                    rc_log_impulse(log, &mans[m], mans[m].point[p].x, mans[m].point[p].y, ax, ay);
                    ip += 1;
                }
            }
        }
    }
    if (rounds_out != NULL) {
        *rounds_out = round;
    }
    for (i = 0; i < car_count; ++i) {
        if (used[i]) {
            rc_contact_to_body(&states[i], wx[i], wy[i]);
        }
    }
    return 1;
}

static void rc_apply_position(const rc_vehicle_params *pa,
                              rc_vehicle_state *sa,
                              const rc_vehicle_params *pb,
                              rc_vehicle_state *sb,
                              int has_b, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double px, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double py, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double nx, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double ny, /* NOLINT(bugprone-easily-swappable-parameters) */
                              double corr)
{
    double rax = px - sa->x;
    double ray = py - sa->y;
    double ran = rax * ny - ray * nx;
    double wa = 1.0 / pa->mass + ran * ran / pa->yaw_inertia;
    double wb = 0.0;
    double rbn = 0.0;
    double w;
    double lambda;
    double dwx;
    double dwy;

    if (has_b) {
        double rbx = px - sb->x;
        double rby = py - sb->y;
        rbn = rbx * ny - rby * nx;
        wb = 1.0 / pb->mass + rbn * rbn / pb->yaw_inertia;
    }
    w = wa + wb;
    if (!(w > 0.0) || !(corr > 0.0)) {
        return;
    }
    lambda = corr / w;
    rc_contact_to_world(sa, &dwx, &dwy);
    sa->x -= nx * lambda / pa->mass;
    sa->y -= ny * lambda / pa->mass;
    sa->yaw -= ran * lambda / pa->yaw_inertia;
    rc_contact_to_body(sa, dwx, dwy);
    if (has_b) {
        rc_contact_to_world(sb, &dwx, &dwy);
        sb->x += nx * lambda / pb->mass;
        sb->y += ny * lambda / pb->mass;
        sb->yaw += rbn * lambda / pb->yaw_inertia;
        rc_contact_to_body(sb, dwx, dwy);
    }
}

int rc_contact_solve_position(const rc_vehicle_params *params,
                              rc_vehicle_state *states,
                              int car_count,
                              const rc_track *track,
                              int *passes_out)
{
    int pass;
    int i;
    int j;

    for (pass = 0; pass < RC_POS_SOLVE_MAX; ++pass) {
        double worst = 0.0;
        rc_body bodies[RC_MAX_CARS];
        for (i = 0; i < car_count; ++i) {
            rc_body_build(&params[i], &states[i], &bodies[i]);
        }
        for (i = 0; i < car_count; ++i) {
            for (j = i + 1; j < car_count; ++j) {
                rc_manifold man;
                if (rc_detect_car_car(&bodies[i], &bodies[j], &man)) {
                    int p;
                    double share;
                    double maxd = 0.0;
                    for (p = 0; p < man.count; ++p) {
                        if (man.point[p].depth > maxd) {
                            maxd = man.point[p].depth;
                        }
                    }
                    if (maxd > worst) {
                        worst = maxd;
                    }
                    if (maxd > RC_CONTACT_SLOP) {
                        share = (maxd - RC_CONTACT_SLOP) / (double)man.count;
                        for (p = 0; p < man.count; ++p) {
                            rc_apply_position(&params[i], &states[i], &params[j], &states[j], 1,
                                              man.point[p].x, man.point[p].y, man.nx, man.ny, share);
                        }
                        rc_body_build(&params[i], &states[i], &bodies[i]);
                        rc_body_build(&params[j], &states[j], &bodies[j]);
                    }
                }
            }
        }
        for (i = 0; track != NULL && i < car_count; ++i) {
            rc_manifold wall[8];
            int nwall;
            int k;
            rc_body_build(&params[i], &states[i], &bodies[i]);
            nwall = rc_detect_car_wall(track, &bodies[i], 1, wall, 8);
            for (k = 0; k < nwall; ++k) {
                double depth = wall[k].point[0].depth;
                if (depth > worst) {
                    worst = depth;
                }
                if (depth > RC_CONTACT_SLOP) {
                    rc_apply_position(&params[i], &states[i], NULL, NULL, 0, wall[k].point[0].x,
                                      wall[k].point[0].y, wall[k].nx, wall[k].ny,
                                      depth - RC_CONTACT_SLOP);
                    rc_body_build(&params[i], &states[i], &bodies[i]);
                }
            }
        }
        if (worst <= RC_CONTACT_SLOP) {
            if (passes_out != NULL) {
                *passes_out = pass + 1;
            }
            return 1;
        }
    }
    if (passes_out != NULL) {
        *passes_out = RC_POS_SOLVE_MAX;
    }
    return 1;
}

double rc_contact_max_depth(const rc_vehicle_params *params,
                            const rc_vehicle_state *states,
                            int car_count,
                            const rc_track *track)
{
    rc_manifold mans[RC_MAX_MANIFOLDS];
    int nm = rc_collect_manifolds(params, states, car_count, track, mans, RC_MAX_MANIFOLDS);
    int i;
    int p;
    double worst = 0.0;
    for (i = 0; i < nm; ++i) {
        for (p = 0; p < mans[i].count; ++p) {
            if (mans[i].point[p].depth > worst) {
                worst = mans[i].point[p].depth;
            }
        }
    }
    return worst;
}

rc_status rc_contact_defaults(rc_contact_params *out)
{
    if (out == NULL) {
        return RC_ERR_NULL;
    }
    out->car_restitution = 0.2;
    out->car_friction = 0.3;
    out->wall_restitution = 0.2;
    out->wall_friction = 0.3;
    return RC_OK;
}

rc_status rc_contact_validate(const rc_contact_params *params)
{
    if (params == NULL) {
        return RC_ERR_NULL;
    }
    if (!rc_isfinite(params->car_restitution) || !rc_isfinite(params->car_friction) ||
        !rc_isfinite(params->wall_restitution) || !rc_isfinite(params->wall_friction)) {
        return RC_ERR_NONFINITE;
    }
    if (params->car_restitution < 0.0 || params->car_restitution > 1.0 ||
        params->wall_restitution < 0.0 || params->wall_restitution > 1.0 ||
        params->car_friction < 0.0 || params->wall_friction < 0.0) {
        return RC_ERR_PARAMS;
    }
    return RC_OK;
}
