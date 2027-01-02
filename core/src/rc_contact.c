/* SPDX-License-Identifier: MIT */
#include "rc_internal.h"

#include "rcm_math.h"

enum { RC_MAX_MANIFOLDS = 128, RC_MAX_CONTACT_POINTS = 256 };

typedef struct rc_solve_hit {
    int man;
    int point;
    double un0;
    rc_vec2 impulse;
} rc_solve_hit;

RC_INLINE void rc_rotate(rc_vec2 p, double yaw, rc_vec2 *out)
{
    double c = rcm_cos(yaw);
    double s = rcm_sin(yaw);
    out->x = p.x * c - p.y * s;
    out->y = p.x * s + p.y * c;
}

void rc_body_build(const rc_vehicle_params *params, const rc_vehicle_state *state, rc_body *body)
{
    double shift = 0.5 * (params->lf - params->lr);
    rc_vec2 local[4];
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
    local[0] = rc_vec(body->half_l, body->half_w);
    local[1] = rc_vec(body->half_l, -body->half_w);
    local[2] = rc_vec(-body->half_l, -body->half_w);
    local[3] = rc_vec(-body->half_l, body->half_w);
    for (i = 0; i < 4; ++i) {
        rc_vec2 rotated;
        rc_rotate(local[i], state->yaw, &rotated);
        body->corner_x[i] = body->cx + rotated.x;
        body->corner_y[i] = body->cy + rotated.y;
    }
}

typedef struct rc_span {
    double min;
    double max;
} rc_span;

static rc_span rc_project(const rc_body *body, rc_vec2 axis)
{
    rc_span span;
    int i;
    double v = rc_dot(body->corner_x[0], body->corner_y[0], axis.x, axis.y);
    span.min = v;
    span.max = v;
    for (i = 1; i < 4; ++i) {
        v = rc_dot(body->corner_x[i], body->corner_y[i], axis.x, axis.y);
        if (v < span.min) {
            span.min = v;
        }
        if (v > span.max) {
            span.max = v;
        }
    }
    return span;
}

static double rc_overlap_on_axis(const rc_body *a, const rc_body *b, rc_vec2 axis)
{
    rc_span sa = rc_project(a, axis);
    rc_span sb = rc_project(b, axis);
    if (sa.max < sb.min || sb.max < sa.min) {
        return -1.0;
    }
    {
        double o1 = sa.max - sb.min;
        double o2 = sb.max - sa.min;
        return (o1 < o2) ? o1 : o2;
    }
}

static int rc_clip_edge(rc_vec2 a, rc_vec2 b, rc_vec2 plane, rc_vec2 normal, rc_vec2 *out_a,
                        rc_vec2 *out_b)
{
    double d0 = rc_vec_dot(rc_vec_sub(a, plane), normal);
    double d1 = rc_vec_dot(rc_vec_sub(b, plane), normal);
    int n = 0;
    rc_vec2 hit[2];

    if (d0 <= 0.0) {
        hit[n] = a;
        n += 1;
    }
    if (d0 * d1 < 0.0) {
        double t = d0 / (d0 - d1);
        hit[n] = rc_vec_add(a, rc_vec_scale(rc_vec_sub(b, a), t));
        n += 1;
    }
    if (d1 <= 0.0) {
        if (n < 2) {
            hit[n] = b;
            n += 1;
        }
    }
    if (n == 0) {
        return 0;
    }
    *out_a = hit[0];
    *out_b = (n == 1) ? hit[0] : hit[1];
    return n;
}

static int rc_detect_car_car_ordered(const rc_body *a, const rc_body *b, rc_manifold *out);
static rc_wall_box rc_body_box(const rc_body *body);
static int rc_boxes_overlap(rc_wall_box a, rc_wall_box b);

int rc_detect_car_car(const rc_body *a, const rc_body *b, rc_manifold *out)
{
    int swap = 0;
    int hit;
    if (!rc_boxes_overlap(rc_body_box(a), rc_body_box(b))) {
        return 0;
    }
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

static rc_vec2 rc_face_normal(const rc_body *body, int face)
{
    if (face == 0) {
        return rc_vec(body->fx, body->fy);
    }
    if (face == 1) {
        return rc_vec(body->lx, body->ly);
    }
    if (face == 2) {
        return rc_vec(-body->fx, -body->fy);
    }
    return rc_vec(-body->lx, -body->ly);
}

static int rc_detect_car_car_ordered(const rc_body *a, const rc_body *b, rc_manifold *out)
{
    rc_vec2 axes[4];
    double best = 0.0;
    int best_i = -1;
    int i;
    int ref_is_a;
    const rc_body *ref;
    const rc_body *inc;
    rc_vec2 n;
    double best_ref = -2.0;
    int ref_face = 0;
    int inc_face = 0;
    double best_inc = 2.0;
    rc_vec2 ref_n;
    rc_vec2 edge_a;
    rc_vec2 edge_b;
    rc_vec2 clip_a;
    rc_vec2 clip_b;
    rc_vec2 hit_a;
    rc_vec2 hit_b;
    int nclip;
    double depth;

    axes[0] = rc_vec(a->fx, a->fy);
    axes[1] = rc_vec(a->lx, a->ly);
    axes[2] = rc_vec(b->fx, b->fy);
    axes[3] = rc_vec(b->lx, b->ly);

    for (i = 0; i < 4; ++i) {
        double ov = rc_overlap_on_axis(a, b, axes[i]);
        if (ov < 0.0) {
            return 0;
        }
        if (best_i < 0 || ov < best) {
            best = ov;
            best_i = i;
        }
    }

    n = axes[best_i];
    if (rc_dot(b->cx - a->cx, b->cy - a->cy, n.x, n.y) < 0.0) {
        n = rc_vec_scale(n, -1.0);
    }

    for (i = 0; i < 4; ++i) {
        double d = rc_vec_dot(rc_face_normal(a, i), n);
        if (d > best_ref) {
            best_ref = d;
            ref_face = i;
        }
    }
    {
        double best_b = -2.0;
        int face_b = 0;
        for (i = 0; i < 4; ++i) {
            double d = rc_vec_dot(rc_face_normal(b, i), rc_vec_scale(n, -1.0));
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
            n = rc_vec_scale(n, -1.0);
        }
    }

    ref_n = rc_face_normal(ref, ref_face);
    for (i = 0; i < 4; ++i) {
        double d = rc_vec_dot(rc_face_normal(inc, i), ref_n);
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
        edge_a = rc_vec(inc->corner_x[c0], inc->corner_y[c0]);
        edge_b = rc_vec(inc->corner_x[c1], inc->corner_y[c1]);
    }

    {
        rc_vec2 tangent = rc_vec(-ref_n.y, ref_n.x);
        double half = (ref_face == 0 || ref_face == 2) ? ref->half_w : ref->half_l;
        rc_vec2 face = rc_vec(ref->cx + ref_n.x * ((ref_face == 0 || ref_face == 2) ? ref->half_l
                                                                                    : ref->half_w),
                              ref->cy + ref_n.y * ((ref_face == 0 || ref_face == 2) ? ref->half_l
                                                                                    : ref->half_w));
        nclip = rc_clip_edge(edge_a, edge_b, rc_vec_add(face, rc_vec_scale(tangent, half)), tangent,
                             &clip_a, &clip_b);
        if (nclip == 0) {
            return 0;
        }
        nclip = rc_clip_edge(clip_a, clip_b, rc_vec_sub(face, rc_vec_scale(tangent, half)),
                             rc_vec_scale(tangent, -1.0), &hit_a, &hit_b);
        if (nclip == 0) {
            return 0;
        }
        out->count = 0;
        depth = rc_vec_dot(rc_vec_sub(face, hit_a), ref_n);
        if (depth >= 0.0) {
            out->point[out->count].x = hit_a.x;
            out->point[out->count].y = hit_a.y;
            out->point[out->count].depth = depth;
            out->count += 1;
        }
        if (nclip > 1) {
            depth = rc_vec_dot(rc_vec_sub(face, hit_b), ref_n);
            if (depth >= 0.0) {
                out->point[out->count].x = hit_b.x;
                out->point[out->count].y = hit_b.y;
                out->point[out->count].depth = depth;
                out->count += 1;
            }
        }
        if (out->count == 0) {
            return 0;
        }
    }

    if (!ref_is_a) {
        n = rc_vec_scale(n, -1.0);
    }
    out->nx = n.x;
    out->ny = n.y;
    out->car_b = -1;
    out->wall_side = -1;
    out->wall_seg = -1;
    return 1;
}

static double rc_box_dist2(rc_vec2 p, rc_wall_box box)
{
    double dx = 0.0;
    double dy = 0.0;
    if (p.x < box.min_x) {
        dx = box.min_x - p.x;
    } else if (p.x > box.max_x) {
        dx = p.x - box.max_x;
    }
    if (p.y < box.min_y) {
        dy = box.min_y - p.y;
    } else if (p.y > box.max_y) {
        dy = p.y - box.max_y;
    }
    return dx * dx + dy * dy;
}

typedef struct rc_wall_seg_pts {
    rc_vec2 a;
    rc_vec2 b;
} rc_wall_seg_pts;

typedef struct rc_wall_hit {
    double best2;
    int have;
    int side;
    int index;
    rc_vec2 q;
} rc_wall_hit;

static int rc_seg_farther(rc_vec2 p, rc_wall_seg_pts seg, double best2)
{
    rc_wall_box box;
    box.min_x = seg.a.x < seg.b.x ? seg.a.x : seg.b.x;
    box.max_x = seg.a.x < seg.b.x ? seg.b.x : seg.a.x;
    box.min_y = seg.a.y < seg.b.y ? seg.a.y : seg.b.y;
    box.max_y = seg.a.y < seg.b.y ? seg.b.y : seg.a.y;
    return rc_box_dist2(p, box) > best2;
}

static void rc_scan_wall_range(const rc_track *track,
                               int side,
                               int begin,
                               int end,
                               rc_vec2 p,
                               rc_wall_hit *hit,
                               int limit)
{
    int i;
    int n = track->point_count;
    for (i = begin; i < end; ++i) {
        int next = rc_next_index(i, n);
        double ax;
        double ay;
        double bx;
        double by;
        double abx;
        double aby;
        double apx;
        double apy;
        double len2;
        double t = 0.0;
        double qx;
        double qy;
        double dx;
        double dy;
        double dist2;
        if (side == 0) {
            ax = track->left_x[i];
            ay = track->left_y[i];
            bx = track->left_x[next];
            by = track->left_y[next];
            abx = track->left_dx[i];
            aby = track->left_dy[i];
            len2 = track->left_len2[i];
        } else {
            ax = track->right_x[i];
            ay = track->right_y[i];
            bx = track->right_x[next];
            by = track->right_y[next];
            abx = track->right_dx[i];
            aby = track->right_dy[i];
            len2 = track->right_len2[i];
        }
        if ((limit || hit->have) &&
            rc_seg_farther(p, (rc_wall_seg_pts){rc_vec(ax, ay), rc_vec(bx, by)}, hit->best2)) {
            continue;
        }
        apx = p.x - ax;
        apy = p.y - ay;
        if (len2 > 0.0) {
            t = (apx * abx + apy * aby) / len2;
            if (t < 0.0) {
                t = 0.0;
            }
            if (t > 1.0) {
                t = 1.0;
            }
        }
        qx = ax + abx * t;
        qy = ay + aby * t;
        dx = p.x - qx;
        dy = p.y - qy;
        dist2 = dx * dx + dy * dy;
        if (!hit->have || dist2 < hit->best2) {
            hit->have = 1;
            hit->best2 = dist2;
            hit->side = side;
            hit->index = i;
            hit->q.x = qx;
            hit->q.y = qy;
        }
    }
}

RC_INLINE int rc_aabb_farther(rc_vec2 p, rc_wall_box box, double best2)
{
    double dx = 0.0;
    double dy = 0.0;
    if (p.x < box.min_x) {
        dx = box.min_x - p.x;
    } else if (p.x > box.max_x) {
        dx = p.x - box.max_x;
    }
    if (p.y < box.min_y) {
        dy = box.min_y - p.y;
    } else if (p.y > box.max_y) {
        dy = p.y - box.max_y;
    }
    return dx * dx + dy * dy > best2;
}

typedef struct rc_wall_ref {
    int side;
    int index;
} rc_wall_ref;

RC_INLINE rc_wall_seg_pts rc_wall_seg(const rc_track *track, rc_wall_ref ref)
{
    rc_wall_seg_pts seg;
    int n = rc_next_index(ref.index, track->point_count);
    if (ref.side == 0) {
        seg.a = rc_vec(track->left_x[ref.index], track->left_y[ref.index]);
        seg.b = rc_vec(track->left_x[n], track->left_y[n]);
    } else {
        seg.a = rc_vec(track->right_x[ref.index], track->right_y[ref.index]);
        seg.b = rc_vec(track->right_x[n], track->right_y[n]);
    }
    return seg;
}

RC_INLINE rc_vec2 rc_inward_at(const rc_track *track, rc_wall_ref ref)
{
    if (ref.side == 0) {
        return rc_vec(-track->nrm_x[ref.index], -track->nrm_y[ref.index]);
    }
    return rc_vec(track->nrm_x[ref.index], track->nrm_y[ref.index]);
}

static rc_vec2 rc_solid_normal(rc_wall_seg_pts seg, int side)
{
    rc_vec2 dir = rc_vec_sub(seg.b, seg.a);
    rc_vec2 left = rc_vec(-dir.y, dir.x);
    if (side == 0) {
        return left;
    }
    return rc_vec_scale(left, -1.0);
}

RC_INLINE int rc_corner_solid(const rc_track *track, int side, int seg, rc_vec2 p, rc_vec2 q)
{
    rc_vec2 a;
    rc_vec2 b;
    int next = rc_next_index(seg, track->point_count);
    int shared = -1;

    {
        rc_wall_seg_pts seg_pts = rc_wall_seg(track, (rc_wall_ref){side, seg});
        a = seg_pts.a;
        b = seg_pts.b;
    }
    if (q.x == a.x && q.y == a.y) {
        shared = seg;
    } else if (q.x == b.x && q.y == b.y) {
        shared = next;
    }
    if (shared >= 0) {
        rc_vec2 prev_a;
        rc_vec2 prev_b;
        rc_vec2 next_a;
        rc_vec2 next_b;
        rc_vec2 n0;
        rc_vec2 n1;
        int prev = rc_prev_index(shared, track->point_count);
        {
            rc_wall_seg_pts prev_seg = rc_wall_seg(track, (rc_wall_ref){side, prev});
            rc_wall_seg_pts next_seg = rc_wall_seg(track, (rc_wall_ref){side, shared});
            prev_a = prev_seg.a;
            prev_b = prev_seg.b;
            next_a = next_seg.a;
            next_b = next_seg.b;
        }
        n0 = rc_solid_normal((rc_wall_seg_pts){prev_a, prev_b}, side);
        n1 = rc_solid_normal((rc_wall_seg_pts){next_a, next_b}, side);
        return rc_vec_dot(rc_vec_sub(p, q), rc_vec_add(n0, n1)) > 0.0;
    }
    return rc_vec_dot(rc_vec_sub(p, q), rc_solid_normal((rc_wall_seg_pts){a, b}, side)) > 0.0;
}

RC_INLINE int rc_point_in_body(const rc_body *body, rc_vec2 p)
{
    rc_vec2 d = rc_vec(p.x - body->cx, p.y - body->cy);
    double lx = rc_dot(d.x, d.y, body->fx, body->fy);
    double ly = rc_dot(d.x, d.y, body->lx, body->ly);
    return rc_abs(lx) <= body->half_l && rc_abs(ly) <= body->half_w;
}

static rc_wall_box rc_body_box(const rc_body *body)
{
    rc_wall_box box;
    int c;
    box.min_x = body->corner_x[0];
    box.max_x = body->corner_x[0];
    box.min_y = body->corner_y[0];
    box.max_y = body->corner_y[0];
    for (c = 1; c < 4; ++c) {
        if (body->corner_x[c] < box.min_x) {
            box.min_x = body->corner_x[c];
        }
        if (body->corner_x[c] > box.max_x) {
            box.max_x = body->corner_x[c];
        }
        if (body->corner_y[c] < box.min_y) {
            box.min_y = body->corner_y[c];
        }
        if (body->corner_y[c] > box.max_y) {
            box.max_y = body->corner_y[c];
        }
    }
    return box;
}

static int rc_boxes_overlap(rc_wall_box a, rc_wall_box b)
{
    return a.min_x <= b.max_x && b.min_x <= a.max_x && a.min_y <= b.max_y && b.min_y <= a.max_y;
}

int rc_detect_car_wall(const rc_track *track, const rc_body *body, int skip, rc_manifold *out,
                       int cap)
{
    int count = 0;
    int corner;
    int side;
    int i;
    int g;
    int n = track->point_count;
    double best_depth[2];
    int best_seg[2];
    rc_vec2 best_p[2];
    rc_vec2 best_n[2];
    int have_wallpt[2];
    rc_wall_box body_box = rc_body_box(body);

    best_depth[0] = -1.0;
    best_depth[1] = -1.0;
    have_wallpt[0] = 0;
    have_wallpt[1] = 0;

    for (corner = 0; corner < 4; ++corner) {
        rc_vec2 p = rc_vec(body->corner_x[corner], body->corner_y[corner]);
        double best2 = 0.0;
        int have = 0;
        int best_side = 0;
        int best_i = 0;
        int seed_have = 0;
        rc_vec2 best_q = rc_vec(0.0, 0.0);

        if (skip && track->group_count > 0) {
            int seed_side = 0;
            int seed_g = 0;
            double seed_d = rc_box_dist2(p, track->left_box[0]);
            for (side = 0; side < 2; ++side) {
                for (g = 0; g < track->group_count; ++g) {
                    const rc_wall_box *box =
                        (side == 0) ? &track->left_box[g] : &track->right_box[g];
                    double d = rc_box_dist2(p, *box);
                    if (d < seed_d) {
                        seed_d = d;
                        seed_side = side;
                        seed_g = g;
                    }
                }
            }
            {
                int begin = seed_g * RC_TRACK_GROUP;
                int end = begin + RC_TRACK_GROUP;
                if (end > n) {
                    end = n;
                }
                rc_wall_hit seed_hit;
                seed_hit.best2 = best2;
                seed_hit.have = seed_have;
                seed_hit.side = seed_side;
                seed_hit.index = 0;
                seed_hit.q = rc_vec(0.0, 0.0);
                rc_scan_wall_range(track, seed_side, begin, end, p, &seed_hit, 0);
                best2 = seed_hit.best2;
                seed_have = seed_hit.have;
            }
            /* The seed only supplies a skip radius. The ordered scan below keeps the old tie. */
            have = 0;
        }
        for (side = 0; side < 2; ++side) {
            int groups = skip ? track->group_count : 1;
            for (g = 0; g < groups; ++g) {
                int begin = skip ? g * RC_TRACK_GROUP : 0;
                int end = skip ? begin + RC_TRACK_GROUP : n;
                const rc_wall_box *box =
                    (side == 0) ? &track->left_box[g] : &track->right_box[g];
                if (skip && have && rc_aabb_farther(p, *box, best2)) {
                    continue;
                }
                if (skip && !have && best2 > 0.0 && rc_aabb_farther(p, *box, best2)) {
                    continue;
                }
                if (end > n) {
                    end = n;
                }
                rc_wall_hit hit;
                hit.best2 = best2;
                hit.have = have;
                hit.side = best_side;
                hit.index = best_i;
                hit.q = best_q;
                rc_scan_wall_range(track, side, begin, end, p, &hit, seed_have);
                best2 = hit.best2;
                have = hit.have;
                best_side = hit.side;
                best_i = hit.index;
                best_q = hit.q;
            }
        }
        if (have && rc_corner_solid(track, best_side, best_i, p, best_q) && count < cap) {
            rc_vec2 nrm;
            double len = rc_vec_len(rc_vec_sub(p, best_q));
            if (len > 0.0) {
                nrm = rc_vec_scale(rc_vec_sub(p, best_q), 1.0 / len);
            } else {
                nrm = rc_vec_scale(rc_inward_at(track, (rc_wall_ref){best_side, best_i}), -1.0);
            }
            out[count].car_a = 0;
            out[count].car_b = -1;
            out[count].wall_side = best_side;
            out[count].wall_seg = best_i;
            out[count].count = 1;
            out[count].nx = nrm.x;
            out[count].ny = nrm.y;
            out[count].point[0].x = p.x;
            out[count].point[0].y = p.y;
            out[count].point[0].depth = len;
            count += 1;
        }
    }

    for (side = 0; side < 2; ++side) {
        int groups = skip ? track->group_count : 1;
        for (g = 0; g < groups; ++g) {
            int begin = skip ? g * RC_TRACK_GROUP : 0;
            int end = skip ? begin + RC_TRACK_GROUP : n;
            const rc_wall_box *box = (side == 0) ? &track->left_box[g] : &track->right_box[g];
            if (skip && !rc_boxes_overlap(*box, body_box)) {
                continue;
            }
            if (end > n) {
                end = n;
            }
            for (i = begin; i < end; ++i) {
                rc_vec2 w = (side == 0) ? rc_vec(track->left_x[i], track->left_y[i])
                                        : rc_vec(track->right_x[i], track->right_y[i]);
                int face;
                double face_best = 0.0;
                int have_face = 0;
                rc_vec2 face_n = rc_vec(0.0, 0.0);
                rc_vec2 inward;
                if (skip) {
                    if (w.x < body_box.min_x || w.x > body_box.max_x || w.y < body_box.min_y ||
                        w.y > body_box.max_y) {
                        continue;
                    }
                }
                if (!rc_point_in_body(body, w)) {
                    continue;
                }
                inward = rc_inward_at(track, (rc_wall_ref){side, i});
                for (face = 0; face < 4; ++face) {
                    rc_vec2 outward = rc_face_normal(body, face);
                    double cosine = rc_vec_dot(outward, rc_vec_scale(inward, -1.0));
                    double depth;
                    rc_vec2 face_p;
                    if (cosine < RC_WALL_COSINE_MIN) {
                        continue;
                    }
                    face_p = rc_vec(body->cx + outward.x * ((face == 0 || face == 2) ? body->half_l
                                                                                     : body->half_w),
                                    body->cy + outward.y * ((face == 0 || face == 2) ? body->half_l
                                                                                     : body->half_w));
                    depth = rc_vec_dot(rc_vec_sub(face_p, w), outward);
                    if (!have_face || depth < face_best) {
                        have_face = 1;
                        face_best = depth;
                        face_n = outward;
                    }
                }
                if (have_face && face_best > best_depth[side]) {
                    best_depth[side] = face_best;
                    best_seg[side] = i;
                    best_p[side] = w;
                    best_n[side] = face_n;
                    have_wallpt[side] = 1;
                }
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
            out[count].nx = best_n[side].x;
            out[count].ny = best_n[side].y;
            out[count].point[0].x = best_p[side].x;
            out[count].point[0].y = best_p[side].y;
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

RC_INLINE rc_vec2 rc_point_velocity(const rc_vehicle_state *state, rc_vec2 world, rc_vec2 p)
{
    rc_vec2 r = rc_vec(p.x - state->x, p.y - state->y);
    return rc_vec(world.x - state->yaw_rate * r.y, world.y + state->yaw_rate * r.x);
}

static void rc_apply_impulse(const rc_vehicle_params *params,
                             rc_vehicle_state *state,
                             rc_vec2 *world,
                             rc_vec2 p,
                             rc_vec2 impulse)
{
    rc_vec2 r = rc_vec(p.x - state->x, p.y - state->y);
    world->x += impulse.x / params->mass;
    world->y += impulse.y / params->mass;
    state->yaw_rate += rc_vec_cross(r, impulse) / params->yaw_inertia;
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

static rc_vec2 rc_solve_point(const rc_vehicle_params *pa,
                              const rc_vehicle_state *sa,
                              rc_vec2 wa,
                              const rc_vehicle_params *pb,
                              const rc_vehicle_state *sb,
                              rc_vec2 wb,
                              int has_b,
                              rc_vec2 p,
                              rc_vec2 n,
                              double friction)
{
    rc_vec2 t = rc_vec(-n.y, n.x);
    rc_vec2 va = rc_point_velocity(sa, wa, p);
    rc_vec2 vb = rc_vec(0.0, 0.0);
    rc_vec2 rv;
    double un;
    double ut;
    rc_vec2 ra = rc_vec(p.x - sa->x, p.y - sa->y);
    rc_vec2 rb;
    double ran = rc_vec_cross(ra, n);
    double rat = rc_vec_cross(ra, t);
    double rbn = 0.0;
    double rbt = 0.0;
    double knn;
    double knt;
    double ktt;
    double det;
    double ln;
    double lt;

    if (has_b) {
        rb = rc_vec(p.x - sb->x, p.y - sb->y);
        rbn = rc_vec_cross(rb, n);
        rbt = rc_vec_cross(rb, t);
        vb = rc_point_velocity(sb, wb, p);
    }
    rv = rc_vec_sub(vb, va);
    un = rc_vec_dot(rv, n);
    ut = rc_vec_dot(rv, t);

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
        return rc_vec(0.0, 0.0);
    }
    ln = (-un * ktt + ut * knt) / det;
    lt = (-ut * knn + un * knt) / det;
    if (!(ln > 0.0) || rc_abs(lt) > friction * ln) {
        double sign = (lt >= 0.0) ? 1.0 : -1.0;
        double denom = knn + friction * sign * knt;
        if (!(denom > 0.0)) {
            return rc_vec(0.0, 0.0);
        }
        ln = -un / denom;
        if (!(ln > 0.0)) {
            return rc_vec(0.0, 0.0);
        }
        lt = friction * ln * sign;
    }
    return rc_vec(ln * n.x + lt * t.x, ln * n.y + lt * t.y);
}

static void rc_log_impulse(rc_impulse_log *log, const rc_manifold *man, rc_vec2 p, rc_vec2 impulse)
{
    double jn;
    int i;
    int a;
    int b;
    if (log == NULL) {
        return;
    }
    jn = rc_abs(impulse.x * man->nx + impulse.y * man->ny);
    if (!(jn > 0.0) && impulse.x == 0.0 && impulse.y == 0.0) {
        return;
    }
    if (man->car_b >= 0) {
        a = man->car_a;
        b = man->car_b;
        log->pair_jn[a][b] += jn;
        log->pair_ix[a][b] += impulse.x;
        log->pair_iy[a][b] += impulse.y;
        log->pair_wx[a][b] += jn * p.x;
        log->pair_wy[a][b] += jn * p.y;
        return;
    }
    for (i = 0; i < log->wall_count; ++i) {
        if (log->wall_car[i] == man->car_a && log->wall_side[i] == man->wall_side &&
            log->wall_seg[i] == man->wall_seg) {
            log->wall_jn[i] += jn;
            log->wall_ix[i] += -impulse.x;
            log->wall_iy[i] += -impulse.y;
            log->wall_wx[i] += jn * p.x;
            log->wall_wy[i] += jn * p.y;
            return;
        }
    }
    if (log->wall_count < RC_MAX_WALL_EVENTS) {
        i = log->wall_count;
        log->wall_car[i] = man->car_a;
        log->wall_side[i] = man->wall_side;
        log->wall_seg[i] = man->wall_seg;
        log->wall_jn[i] = jn;
        log->wall_ix[i] = -impulse.x;
        log->wall_iy[i] = -impulse.y;
        log->wall_wx[i] = jn * p.x;
        log->wall_wy[i] = jn * p.y;
        log->wall_count += 1;
    }
}

static double rc_kinetic(const rc_vehicle_params *params,
                         const rc_vehicle_state *states,
                         const rc_vec2 *world,
                         const int *used,
                         int car_count)
{
    int i;
    double e = 0.0;
    for (i = 0; i < car_count; ++i) {
        double vx = states[i].vx;
        double vy = states[i].vy;
        if (used[i]) {
            vx = world[i].x;
            vy = world[i].y;
        }
        e += 0.5 * params[i].mass * (vx * vx + vy * vy) +
             0.5 * params[i].yaw_inertia * states[i].yaw_rate * states[i].yaw_rate;
    }
    return e;
}

static int rc_stop_rounds(const rc_vehicle_params *params,
                          rc_vehicle_state *states,
                          rc_vec2 *world,
                          const rc_contact_params *contact,
                          const rc_manifold *mans,
                          int nm,
                          rc_solve_hit *hits,
                          int nh,
                          rc_impulse_log *log,
                          int accumulate)
{
    int round;
    for (round = 0; round < RC_VEL_SOLVE_MAX; ++round) {
        double best_speed = 0.0;
        int best = -1;
        int m;
        int p;
        for (m = 0; m < nm; ++m) {
            for (p = 0; p < mans[m].count; ++p) {
                rc_vec2 point = rc_vec(mans[m].point[p].x, mans[m].point[p].y);
                rc_vec2 va = rc_point_velocity(&states[mans[m].car_a], world[mans[m].car_a], point);
                rc_vec2 vb = rc_vec(0.0, 0.0);
                double un;
                if (mans[m].car_b >= 0) {
                    vb = rc_point_velocity(&states[mans[m].car_b], world[mans[m].car_b], point);
                }
                un = rc_vec_dot(rc_vec_sub(vb, va), rc_vec(mans[m].nx, mans[m].ny));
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
            rc_vec2 impulses[8];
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
                    rc_vec2 point = rc_vec(mans[m].point[p].x, mans[m].point[p].y);
                    rc_vec2 va =
                        rc_point_velocity(&states[mans[m].car_a], world[mans[m].car_a], point);
                    rc_vec2 vb = rc_vec(0.0, 0.0);
                    double un;
                    if (mans[m].car_b >= 0) {
                        vb = rc_point_velocity(&states[mans[m].car_b], world[mans[m].car_b], point);
                    }
                    un = rc_vec_dot(rc_vec_sub(vb, va), rc_vec(mans[m].nx, mans[m].ny));
                    if (un < -RC_APPROACH_STOP) {
                        double friction =
                            (mans[m].car_b >= 0) ? contact->car_friction : contact->wall_friction;
                        impulses[ip] = rc_solve_point(
                            &params[mans[m].car_a], &states[mans[m].car_a], world[mans[m].car_a],
                            (mans[m].car_b >= 0) ? &params[mans[m].car_b] : NULL,
                            (mans[m].car_b >= 0) ? &states[mans[m].car_b] : NULL,
                            (mans[m].car_b >= 0) ? world[mans[m].car_b] : rc_vec(0.0, 0.0),
                            mans[m].car_b >= 0, point, rc_vec(mans[m].nx, mans[m].ny), friction);
                    } else {
                        impulses[ip] = rc_vec(0.0, 0.0);
                    }
                    ip += 1;
                }
            }
            ip = 0;
            for (g = 0; g < ng; ++g) {
                m = group[g];
                for (p = 0; p < mans[m].count; ++p) {
                    rc_vec2 applied = rc_vec_scale(impulses[ip], 1.0 / (double)points);
                    rc_vec2 point = rc_vec(mans[m].point[p].x, mans[m].point[p].y);
                    int h;
                    rc_apply_impulse(&params[mans[m].car_a], &states[mans[m].car_a],
                                     &world[mans[m].car_a], point, rc_vec_scale(applied, -1.0));
                    if (mans[m].car_b >= 0) {
                        rc_apply_impulse(&params[mans[m].car_b], &states[mans[m].car_b],
                                         &world[mans[m].car_b], point, applied);
                    }
                    rc_log_impulse(log, &mans[m], point, applied);
                    if (accumulate) {
                        for (h = 0; h < nh; ++h) {
                            if (hits[h].man == m && hits[h].point == p) {
                                hits[h].impulse = rc_vec_add(hits[h].impulse, applied);
                                break;
                            }
                        }
                    }
                    ip += 1;
                }
            }
        }
    }
    return round;
}

static void rc_velocity_on_manifolds(const rc_vehicle_params *params,
                                     rc_vehicle_state *states,
                                     int car_count,
                                     const rc_contact_params *contact,
                                     rc_manifold *mans,
                                     int nm,
                                     int *rounds_out,
                                     rc_impulse_log *log)
{
    rc_vec2 world[RC_MAX_CARS];
    int used[RC_MAX_CARS];
    int i;
    int m;
    int p;
    rc_solve_hit hits[RC_MAX_CONTACT_POINTS];
    int nh = 0;
    int rounds_a;
    int rounds_b;
    double energy0;
    rc_vec2 world_stop[RC_MAX_CARS];
    double yaw_stop[RC_MAX_CARS];
    rc_vec2 world_full[RC_MAX_CARS];
    double yaw_full[RC_MAX_CARS];

    if (log != NULL) {
        memset(log, 0, sizeof(*log)); /* NOLINT(clang-analyzer-security.insecureAPI.DeprecatedOrUnsafeBufferHandling): clears the caller impulse log of known size */
    }
    for (i = 0; i < car_count; ++i) {
        used[i] = 0;
        world[i] = rc_vec(0.0, 0.0);
    }

    for (i = 0; i < nm; ++i) {
        used[mans[i].car_a] = 1;
        if (mans[i].car_b >= 0) {
            used[mans[i].car_b] = 1;
        }
    }
    for (i = 0; i < car_count; ++i) {
        if (used[i]) {
            double wx;
            double wy;
            rc_contact_to_world(&states[i], &wx, &wy);
            world[i] = rc_vec(wx, wy);
        }
    }

    for (m = 0; m < nm; ++m) {
        for (p = 0; p < mans[m].count && nh < RC_MAX_CONTACT_POINTS; ++p) {
            rc_vec2 point = rc_vec(mans[m].point[p].x, mans[m].point[p].y);
            rc_vec2 va = rc_point_velocity(&states[mans[m].car_a], world[mans[m].car_a], point);
            rc_vec2 vb = rc_vec(0.0, 0.0);
            if (mans[m].car_b >= 0) {
                vb = rc_point_velocity(&states[mans[m].car_b], world[mans[m].car_b], point);
            }
            hits[nh].man = m;
            hits[nh].point = p;
            hits[nh].un0 = rc_vec_dot(rc_vec_sub(vb, va), rc_vec(mans[m].nx, mans[m].ny));
            hits[nh].impulse = rc_vec(0.0, 0.0);
            nh += 1;
        }
    }

    energy0 = rc_kinetic(params, states, world, used, car_count);
    rounds_a = rc_stop_rounds(params, states, world, contact, mans, nm, hits, nh, log, 1);

    for (i = 0; i < car_count; ++i) {
        world_stop[i] = world[i];
        yaw_stop[i] = states[i].yaw_rate;
    }
    for (i = 0; i < nh; ++i) {
        const rc_manifold *man = &mans[hits[i].man];
        rc_vec2 point = rc_vec(man->point[hits[i].point].x, man->point[hits[i].point].y);
        double restitution =
            (man->car_b >= 0) ? contact->car_restitution : contact->wall_restitution;
        rc_vec2 give;
        if (!(hits[i].un0 < -RC_RESTITUTION_SPEED)) {
            continue;
        }
        give = rc_vec_scale(hits[i].impulse, restitution);
        rc_apply_impulse(&params[man->car_a], &states[man->car_a], &world[man->car_a], point,
                         rc_vec_scale(give, -1.0));
        if (man->car_b >= 0) {
            rc_apply_impulse(&params[man->car_b], &states[man->car_b], &world[man->car_b], point,
                             give);
        }
    }
    for (i = 0; i < car_count; ++i) {
        world_full[i] = world[i];
        yaw_full[i] = states[i].yaw_rate;
    }
    {
        double energy1;
        double scale = 1.0;
        for (i = 0; i < car_count; ++i) {
            states[i].yaw_rate = yaw_full[i];
        }
        energy1 = rc_kinetic(params, states, world_full, used, car_count);
        for (i = 0; i < car_count; ++i) {
            world[i] = world_stop[i];
            states[i].yaw_rate = yaw_stop[i];
        }
        if (energy1 > energy0) {
            double a = 0.0;
            double b = 0.0;
            double disc;
            double e_stop = rc_kinetic(params, states, world_stop, used, car_count);
            for (i = 0; i < car_count; ++i) {
                rc_vec2 dv;
                double dw;
                if (!used[i]) {
                    continue;
                }
                dv = rc_vec_sub(world_full[i], world_stop[i]);
                dw = yaw_full[i] - yaw_stop[i];
                a += 0.5 * params[i].mass * rc_vec_dot(dv, dv) +
                     0.5 * params[i].yaw_inertia * dw * dw;
                b += params[i].mass * (world_stop[i].x * dv.x + world_stop[i].y * dv.y) +
                     params[i].yaw_inertia * yaw_stop[i] * dw;
            }
            {
                double c = e_stop - energy0;
                if (a > 0.0) {
                    disc = b * b - 4.0 * a * c;
                    if (disc < 0.0) {
                        disc = 0.0;
                    }
                    scale = (-b + rcm_sqrt(disc)) / (2.0 * a);
                } else if (b > 0.0) {
                    scale = (energy0 - e_stop) / b;
                } else {
                    scale = 0.0;
                }
                if (scale < 0.0) {
                    scale = 0.0;
                }
                if (scale > 1.0) {
                    scale = 1.0;
                }
            }
        }
        for (i = 0; i < nh; ++i) {
            const rc_manifold *man = &mans[hits[i].man];
            rc_vec2 point = rc_vec(man->point[hits[i].point].x, man->point[hits[i].point].y);
            double restitution =
                (man->car_b >= 0) ? contact->car_restitution : contact->wall_restitution;
            rc_vec2 give;
            if (!(hits[i].un0 < -RC_RESTITUTION_SPEED)) {
                continue;
            }
            give = rc_vec_scale(hits[i].impulse, restitution * scale);
            rc_apply_impulse(&params[man->car_a], &states[man->car_a], &world[man->car_a], point,
                             rc_vec_scale(give, -1.0));
            if (man->car_b >= 0) {
                rc_apply_impulse(&params[man->car_b], &states[man->car_b], &world[man->car_b], point,
                                 give);
            }
            rc_log_impulse(log, man, point, give);
        }
    }

    rounds_b = rc_stop_rounds(params, states, world, contact, mans, nm, hits, nh, log, 0);
    if (rounds_out != NULL) {
        *rounds_out = (rounds_a > rounds_b) ? rounds_a : rounds_b;
    }
    for (i = 0; i < car_count; ++i) {
        if (used[i]) {
            rc_contact_to_body(&states[i], world[i].x, world[i].y);
        }
    }
}

void rc_contact_solve_velocity(const rc_vehicle_params *params,
                               rc_vehicle_state *states,
                               int car_count,
                               const rc_track *track,
                               const rc_contact_params *contact,
                               int *rounds_out,
                               rc_impulse_log *log)
{
    rc_manifold mans[RC_MAX_MANIFOLDS];
    int nm = rc_collect_manifolds(params, states, car_count, track, mans, RC_MAX_MANIFOLDS);
    rc_velocity_on_manifolds(params, states, car_count, contact, mans, nm, rounds_out, log);
}

void rc_contact_resolve(const rc_vehicle_params *params,
                        rc_vehicle_state *states,
                        int car_count,
                        const rc_track *track,
                        const rc_contact_params *contact,
                        rc_impulse_log *log,
                        rc_solve_stats *stats)
{
    rc_manifold mans[RC_MAX_MANIFOLDS];
    int nm = rc_collect_manifolds(params, states, car_count, track, mans, RC_MAX_MANIFOLDS);
    int m;
    int p;
    double worst = 0.0;
    int *rounds_out = (stats != NULL) ? &stats->rounds : NULL;
    int *passes_out = (stats != NULL) ? &stats->passes : NULL;

    rc_velocity_on_manifolds(params, states, car_count, contact, mans, nm, rounds_out, log);
    if (passes_out != NULL) {
        *passes_out = 0;
    }
    for (m = 0; m < nm; ++m) {
        for (p = 0; p < mans[m].count; ++p) {
            if (mans[m].point[p].depth > worst) {
                worst = mans[m].point[p].depth;
            }
        }
    }
    /* Velocity solving does not move the cars. A first position pass would see
     * the same contacts and, within the slop, leave the poses unchanged. */
    if (worst > RC_CONTACT_SLOP && worst - RC_CONTACT_SLOP > 1.0e-12) {
        rc_contact_solve_position(params, states, car_count, track, passes_out);
    }
}

static void rc_apply_position(const rc_vehicle_params *pa,
                              rc_vehicle_state *sa,
                              const rc_vehicle_params *pb,
                              rc_vehicle_state *sb,
                              int has_b,
                              rc_vec2 p,
                              rc_vec2 n,
                              double corr)
{
    rc_vec2 ra = rc_vec(p.x - sa->x, p.y - sa->y);
    double ran = rc_vec_cross(ra, n);
    double wa = 1.0 / pa->mass + ran * ran / pa->yaw_inertia;
    double wb = 0.0;
    double rbn = 0.0;
    double w;
    double lambda;
    double dwx;
    double dwy;

    if (has_b) {
        rc_vec2 rb = rc_vec(p.x - sb->x, p.y - sb->y);
        rbn = rc_vec_cross(rb, n);
        wb = 1.0 / pb->mass + rbn * rbn / pb->yaw_inertia;
    }
    w = wa + wb;
    if (!(w > 0.0) || !(corr > 0.0)) {
        return;
    }
    lambda = corr / w;
    rc_contact_to_world(sa, &dwx, &dwy);
    sa->x -= n.x * lambda / pa->mass;
    sa->y -= n.y * lambda / pa->mass;
    sa->yaw -= ran * lambda / pa->yaw_inertia;
    rc_contact_to_body(sa, dwx, dwy);
    if (has_b) {
        rc_contact_to_world(sb, &dwx, &dwy);
        sb->x += n.x * lambda / pb->mass;
        sb->y += n.y * lambda / pb->mass;
        sb->yaw += rbn * lambda / pb->yaw_inertia;
        rc_contact_to_body(sb, dwx, dwy);
    }
}

void rc_contact_solve_position(const rc_vehicle_params *params,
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
        double gain = (pass >= 8) ? 1.5 : 1.0;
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
                    if (maxd > RC_CONTACT_SLOP && maxd - RC_CONTACT_SLOP > 1.0e-12) {
                        share = gain * (maxd - RC_CONTACT_SLOP) / (double)man.count;
                        for (p = 0; p < man.count; ++p) {
                            rc_apply_position(&params[i], &states[i], &params[j], &states[j], 1,
                                              rc_vec(man.point[p].x, man.point[p].y),
                                              rc_vec(man.nx, man.ny), share);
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
                if (depth > RC_CONTACT_SLOP && depth - RC_CONTACT_SLOP > 1.0e-12) {
                    rc_apply_position(&params[i], &states[i], NULL, NULL, 0,
                                      rc_vec(wall[k].point[0].x, wall[k].point[0].y),
                                      rc_vec(wall[k].nx, wall[k].ny),
                                      gain * (depth - RC_CONTACT_SLOP));
                    rc_body_build(&params[i], &states[i], &bodies[i]);
                }
            }
        }
        if (worst <= RC_CONTACT_SLOP || worst - RC_CONTACT_SLOP <= 1.0e-12) {
            if (passes_out != NULL) {
                *passes_out = pass + 1;
            }
            return;
        }
    }
    if (passes_out != NULL) {
        *passes_out = RC_POS_SOLVE_MAX;
    }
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
