/* ivp_spatial_query.c -- Stack-allocated GJK, EPA, GJK-RayCast (Shapecast),
 * and AT-synchronized multi-physics spatial queries (Rigid + Softbody).
 */
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_ledgetree.h>
#include <ivp/geometry/ivp_surman.h>

#include "collision/ivp_ov_query.h"
#include "collision/ivp_spatial_query_internal.h"
#include "math/ivp_finite.h"
#include "dynamics/ivp_env_pipeline.h"
#include "geometry/ivp_ledgetree_query_internal.h"
#if IVP_ENABLE_TERRAIN
#include "geometry/ivp_surman_mutable_tiles_internal.h"
#endif
#include "math/ivp_vec3d_internal.h"
#if IVP_ENABLE_SOFTBODY
#include "softbody/ivp_soft_internal.h"
#endif
#if IVP_ENABLE_CHARACTER
#include "controllers/ivp_character_internal.h"
#endif

#include <float.h>
#include <math.h>
#include <string.h>

/* ── Internal math helpers (delegating vector ops to ivp_vec3d_internal.h) */

#define sq_dot3   ivp_v3d_dot
#define sq_cross3 ivp_v3d_cross
#define sq_norm3  ivp_v3d_norm

static inline double sq_len3(const double v[3])
{
    return sqrt(sq_dot3(v, v));
}

static inline double sq_clamp_cyl_cr(double r, double hh, double cr)
{
    if (!(cr > 0.0)) return 0.0;
    const double min_dim = r < hh ? r : hh;
    const double max_rc = 0.49 * min_dim;
    return cr > max_rc ? max_rc : cr;
}

static inline void sq_xform_pt(const ivp_transform_r_t *xf, const double in[3], double out[3])
{
    out[0] = (double)xf->rot.rows[0].k[0] * in[0] + (double)xf->rot.rows[0].k[1] * in[1] +
             (double)xf->rot.rows[0].k[2] * in[2] + (double)xf->pos.k[0];
    out[1] = (double)xf->rot.rows[1].k[0] * in[0] + (double)xf->rot.rows[1].k[1] * in[1] +
             (double)xf->rot.rows[1].k[2] * in[2] + (double)xf->pos.k[1];
    out[2] = (double)xf->rot.rows[2].k[0] * in[0] + (double)xf->rot.rows[2].k[1] * in[1] +
             (double)xf->rot.rows[2].k[2] * in[2] + (double)xf->pos.k[2];
}

static inline void sq_xform_vec(const ivp_transform_r_t *xf, const double in[3], double out[3])
{
    out[0] = (double)xf->rot.rows[0].k[0] * in[0] + (double)xf->rot.rows[0].k[1] * in[1] +
             (double)xf->rot.rows[0].k[2] * in[2];
    out[1] = (double)xf->rot.rows[1].k[0] * in[0] + (double)xf->rot.rows[1].k[1] * in[1] +
             (double)xf->rot.rows[1].k[2] * in[2];
    out[2] = (double)xf->rot.rows[2].k[0] * in[0] + (double)xf->rot.rows[2].k[1] * in[1] +
             (double)xf->rot.rows[2].k[2] * in[2];
}

static inline void sq_inv_xform_vec(const ivp_transform_r_t *xf, const double in[3], double out[3])
{
    out[0] = (double)xf->rot.rows[0].k[0] * in[0] + (double)xf->rot.rows[1].k[0] * in[1] +
             (double)xf->rot.rows[2].k[0] * in[2];
    out[1] = (double)xf->rot.rows[0].k[1] * in[0] + (double)xf->rot.rows[1].k[1] * in[1] +
             (double)xf->rot.rows[2].k[1] * in[2];
    out[2] = (double)xf->rot.rows[0].k[2] * in[0] + (double)xf->rot.rows[1].k[2] * in[1] +
             (double)xf->rot.rows[2].k[2] * in[2];
}

static inline void sq_inv_xform_pt(const ivp_transform_r_t *xf, const double in[3], double out[3])
{
    const double rel[3] = {
        in[0] - (double)xf->pos.k[0],
        in[1] - (double)xf->pos.k[1],
        in[2] - (double)xf->pos.k[2]
    };
    sq_inv_xform_vec(xf, rel, out);
}

/* ── Extended internal convex primitive (adds world-space triangle for soft) */

typedef struct sq_convex {
    ivp_query_shape_t shape;
    ivp_transform_r_t pose;
    bool              is_tri;
    double            tri[3][3];
    double            tri_radius;
} sq_convex_t;

static void sq_convex_bounds_ws(const sq_convex_t *c, double out_min[3], double out_max[3])
{
    if (c->is_tri) {
        for (int k = 0; k < 3; ++k) {
            double mn = c->tri[0][k], mx = c->tri[0][k];
            if (c->tri[1][k] < mn) mn = c->tri[1][k];
            if (c->tri[2][k] < mn) mn = c->tri[2][k];
            if (c->tri[1][k] > mx) mx = c->tri[1][k];
            if (c->tri[2][k] > mx) mx = c->tri[2][k];
            out_min[k] = mn - c->tri_radius;
            out_max[k] = mx + c->tri_radius;
        }
        return;
    }

    const ivp_query_shape_t *s = &c->shape;
    const double cr = (double)s->convex_radius > 0.0 ? (double)s->convex_radius : 0.0;
    const double px = (double)c->pose.pos.k[0];
    const double py = (double)c->pose.pos.k[1];
    const double pz = (double)c->pose.pos.k[2];

    switch (s->kind) {
    case IVP_QUERY_SPHERE: {
        const double r = (double)s->radius + cr;
        out_min[0] = px - r; out_max[0] = px + r;
        out_min[1] = py - r; out_max[1] = py + r;
        out_min[2] = pz - r; out_max[2] = pz + r;
        return;
    }
    case IVP_QUERY_CAPSULE: {
        const double r = (double)s->radius + cr;
        const double hh = (double)s->half_height;
        const double ax[3] = {
            fabs((double)c->pose.rot.rows[0].k[1]) * hh + r,
            fabs((double)c->pose.rot.rows[1].k[1]) * hh + r,
            fabs((double)c->pose.rot.rows[2].k[1]) * hh + r
        };
        out_min[0] = px - ax[0]; out_max[0] = px + ax[0];
        out_min[1] = py - ax[1]; out_max[1] = py + ax[1];
        out_min[2] = pz - ax[2]; out_max[2] = pz + ax[2];
        return;
    }
    case IVP_QUERY_BOX: {
        const double he[3] = {
            (double)s->half_extents.k[0],
            (double)s->half_extents.k[1],
            (double)s->half_extents.k[2]
        };
        for (int row = 0; row < 3; ++row) {
            const double ex = fabs((double)c->pose.rot.rows[row].k[0]) * he[0] +
                              fabs((double)c->pose.rot.rows[row].k[1]) * he[1] +
                              fabs((double)c->pose.rot.rows[row].k[2]) * he[2] + cr;
            const double pc = (double)c->pose.pos.k[row];
            out_min[row] = pc - ex;
            out_max[row] = pc + ex;
        }
        return;
    }
    case IVP_QUERY_CYLINDER: {
        /* Outer dimensions are (radius, half_height); edge rounding convex_radius
         * shrinks the sharp inner core to (R - rc, H - rc) + sphere(rc), so outer
         * extent stays exact (R, H). */
        const double r = (double)s->radius;
        const double hh = (double)s->half_height;
        for (int row = 0; row < 3; ++row) {
            const double ay = (double)c->pose.rot.rows[row].k[1];
            const double sin_a = sqrt(1.0 - ay * ay > 0.0 ? (1.0 - ay * ay) : 0.0);
            const double ex = fabs(ay) * hh + sin_a * r;
            const double pc = (double)c->pose.pos.k[row];
            out_min[row] = pc - ex;
            out_max[row] = pc + ex;
        }
        return;
    }
    case IVP_QUERY_LEDGE: {
        if (!s->ledge) {
            out_min[0] = out_max[0] = px;
            out_min[1] = out_max[1] = py;
            out_min[2] = out_max[2] = pz;
            return;
        }
        /* Traverse vertices via this ledge's own triangle edges so point-merged
         * compound surfaces (IVP_SLMP_MERGE_*) never read another ledge's points. */
        const int nt = ivp_ledge_get_n_triangles(s->ledge);
        const ivp_compact_triangle_t *ft = ivp_ledge_get_first_triangle(s->ledge);
        out_min[0] = out_min[1] = out_min[2] = DBL_MAX;
        out_max[0] = out_max[1] = out_max[2] = -DBL_MAX;
        for (int t = 0; t < nt; ++t) {
            for (int e = 0; e < 3; ++e) {
                const ivp_compact_poly_point_t *pt =
                    ivp_edge_get_start_point(&ft[t].edges[e], s->ledge);
                const double p_os[3] = { (double)pt->k[0], (double)pt->k[1], (double)pt->k[2] };
                double p_ws[3];
                sq_xform_pt(&c->pose, p_os, p_ws);
                for (int k = 0; k < 3; ++k) {
                    if (p_ws[k] - cr < out_min[k]) out_min[k] = p_ws[k] - cr;
                    if (p_ws[k] + cr > out_max[k]) out_max[k] = p_ws[k] + cr;
                }
            }
        }
        return;
    }
    }
}

/* Every shape is a sharp core dilated by a sphere of this radius. */
static double sq_margin(const sq_convex_t *c)
{
    if (c->is_tri) return c->tri_radius;
    const ivp_query_shape_t *s = &c->shape;
    const double cr = (double)s->convex_radius > 0.0 ? (double)s->convex_radius : 0.0;
    switch (s->kind) {
    case IVP_QUERY_SPHERE:
    case IVP_QUERY_CAPSULE:
        return (double)s->radius + cr;
    case IVP_QUERY_CYLINDER:
        return sq_clamp_cyl_cr((double)s->radius, (double)s->half_height, cr);
    case IVP_QUERY_BOX:
    case IVP_QUERY_LEDGE:
        return cr;
    }
    return 0.0;
}

/* Support point of the sharp core: point, segment, box, cylinder, hull or triangle. */
static void sq_support_core_ws(const sq_convex_t *c, const double dir_ws[3], double out_ws[3])
{
    if (c->is_tri) {
        const double d0 = sq_dot3(c->tri[0], dir_ws);
        const double d1 = sq_dot3(c->tri[1], dir_ws);
        const double d2 = sq_dot3(c->tri[2], dir_ws);
        int best = 0;
        double bd = d0;
        if (d1 > bd) { bd = d1; best = 1; }
        if (d2 > bd) { best = 2; }
        for (int k = 0; k < 3; ++k) out_ws[k] = c->tri[best][k];
        return;
    }

    double d_os[3];
    sq_inv_xform_vec(&c->pose, dir_ws, d_os);
    double p_os[3] = { 0.0, 0.0, 0.0 };
    const ivp_query_shape_t *s = &c->shape;

    switch (s->kind) {
    case IVP_QUERY_SPHERE:
        break;
    case IVP_QUERY_CAPSULE:
        p_os[1] = d_os[1] >= 0.0 ? (double)s->half_height : -(double)s->half_height;
        break;
    case IVP_QUERY_BOX:
        p_os[0] = d_os[0] >= 0.0 ? (double)s->half_extents.k[0] : -(double)s->half_extents.k[0];
        p_os[1] = d_os[1] >= 0.0 ? (double)s->half_extents.k[1] : -(double)s->half_extents.k[1];
        p_os[2] = d_os[2] >= 0.0 ? (double)s->half_extents.k[2] : -(double)s->half_extents.k[2];
        break;
    case IVP_QUERY_CYLINDER: {
        const double rc = sq_margin(c);
        const double core_r = (double)s->radius - rc;
        const double core_h = (double)s->half_height - rc;
        p_os[1] = d_os[1] >= 0.0 ? core_h : -core_h;
        const double r_xz = sqrt(d_os[0] * d_os[0] + d_os[2] * d_os[2]);
        if (r_xz > 1.0e-12) {
            p_os[0] = (d_os[0] / r_xz) * core_r;
            p_os[2] = (d_os[2] / r_xz) * core_r;
        }
        break;
    }
    case IVP_QUERY_LEDGE:
        if (s->ledge) {
            const int nt = ivp_ledge_get_n_triangles(s->ledge);
            const ivp_compact_triangle_t *ft = ivp_ledge_get_first_triangle(s->ledge);
            double best = -DBL_MAX;
            for (int t = 0; t < nt; ++t) {
                for (int e = 0; e < 3; ++e) {
                    const ivp_compact_poly_point_t *pt =
                        ivp_edge_get_start_point(&ft[t].edges[e], s->ledge);
                    const double dot = (double)pt->k[0] * d_os[0] +
                                       (double)pt->k[1] * d_os[1] +
                                       (double)pt->k[2] * d_os[2];
                    if (dot > best) {
                        best = dot;
                        p_os[0] = (double)pt->k[0];
                        p_os[1] = (double)pt->k[1];
                        p_os[2] = (double)pt->k[2];
                    }
                }
            }
        }
        break;
    }
    sq_xform_pt(&c->pose, p_os, out_ws);
}

static void sq_support_ws(const sq_convex_t *c, const double dir_ws[3], double out_ws[3])
{
    sq_support_core_ws(c, dir_ws, out_ws);
    const double margin = sq_margin(c);
    double u_dir[3] = { dir_ws[0], dir_ws[1], dir_ws[2] };
    if (margin > 0.0 && sq_norm3(u_dir)) {
        for (int k = 0; k < 3; ++k) out_ws[k] += u_dir[k] * margin;
    }
}

/* ── Stack GJK + EPA Engine (Minkowski difference A - B) ────────────────── */

typedef struct sq_gjk_vtx {
    double p[3]; /* a - b */
    double a[3]; /* witness on A */
    double b[3]; /* witness on B */
} sq_gjk_vtx_t;

typedef struct sq_simplex {
    sq_gjk_vtx_t v[4];
    double       bary[4];
    int          count;
} sq_simplex_t;

static void sq_minkowski_support(const sq_convex_t *a,
                                 const sq_convex_t *b,
                                 const double dir[3],
                                 sq_gjk_vtx_t *out)
{
    const double neg_d[3] = { -dir[0], -dir[1], -dir[2] };
    sq_support_ws(a, dir, out->a);
    sq_support_ws(b, neg_d, out->b);
    out->p[0] = out->a[0] - out->b[0];
    out->p[1] = out->a[1] - out->b[1];
    out->p[2] = out->a[2] - out->b[2];
}

static double sq_dist2(const double a[3], const double b[3])
{
    const double d[3] = { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
    return sq_dot3(d, d);
}

static void sq_simplex_closest_to_pt(sq_simplex_t *s, const double q[3], double out_cl[3]);

/* Replace `s` by the closest of its sub-simplices listed in `sub`. */
static void sq_simplex_closest_subset(sq_simplex_t *s, const double q[3], double out_cl[3],
                                      const int sub[][3], int sub_count, int sub_verts)
{
    sq_simplex_t best_s = *s;
    double best_d2 = DBL_MAX;
    for (int i = 0; i < sub_count; ++i) {
        sq_simplex_t fs;
        double fcl[3];
        fs.count = sub_verts;
        for (int k = 0; k < sub_verts; ++k) fs.v[k] = s->v[sub[i][k]];
        sq_simplex_closest_to_pt(&fs, q, fcl);
        const double d2 = sq_dist2(fcl, q);
        if (d2 < best_d2) {
            best_d2 = d2;
            best_s = fs;
            for (int c = 0; c < 3; ++c) out_cl[c] = fcl[c];
        }
    }
    *s = best_s;
}

/* Reduce simplex (1..4 verts) to minimal subset closest to target point `q`.
 * Writes closest point `out_cl` and populates s->bary[0..s->count-1].
 *
 * Simplices against large flat shapes are slivers: two rim points a few
 * micrometres apart and a floor corner a hundred metres away. The areas are
 * therefore taken from the shortest edges, and a simplex too thin to have a
 * reliable normal falls back to its faces or edges. */
static void sq_simplex_closest_to_pt(sq_simplex_t *s, const double q[3], double out_cl[3])
{
    if (s->count == 1) {
        s->bary[0] = 1.0;
        for (int c = 0; c < 3; ++c) out_cl[c] = s->v[0].p[c];
        return;
    }

    if (s->count == 2) {
        const double *a = s->v[0].p;
        const double *b = s->v[1].p;
        const double ab[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
        const double aq[3] = { q[0] - a[0], q[1] - a[1], q[2] - a[2] };
        const double ab2 = sq_dot3(ab, ab);
        const double t = ab2 > 1.0e-24 ? sq_dot3(aq, ab) / ab2 : 0.0;
        if (t > 0.0 && t < 1.0) {
            s->bary[0] = 1.0 - t;
            s->bary[1] = t;
            for (int c = 0; c < 3; ++c) out_cl[c] = a[c] + t * ab[c];
            return;
        }
        if (t >= 1.0) s->v[0] = s->v[1];
        s->count = 1;
        s->bary[0] = 1.0;
        for (int c = 0; c < 3; ++c) out_cl[c] = s->v[0].p[c];
        return;
    }

    if (s->count == 3) {
        /* e[k] and w[k] belong to the edge opposite vertex k. */
        double r[3][3], e[3][3], len2[3];
        for (int k = 0; k < 3; ++k) {
            for (int c = 0; c < 3; ++c) r[k][c] = s->v[k].p[c] - q[c];
        }
        int longest = 0;
        for (int k = 0; k < 3; ++k) {
            const double *from = s->v[(k + 1) % 3].p;
            const double *to = s->v[(k + 2) % 3].p;
            for (int c = 0; c < 3; ++c) e[k][c] = to[c] - from[c];
            len2[k] = sq_dot3(e[k], e[k]);
            if (len2[k] > len2[longest]) longest = k;
        }
        const int i1 = (longest + 1) % 3, i2 = (longest + 2) % 3;
        double n[3];
        sq_cross3(e[i1], e[i2], n);
        const double nn = sq_dot3(n, n);
        if (nn > 1.0e-24 * len2[i1] * len2[i2]) {
            double w[3], sum = 0.0;
            for (int k = 0; k < 3; ++k) {
                /* n . (r[from] x e[k]), measured from the nearer end of the edge */
                const double *from = r[(k + 1) % 3];
                const double *to = r[(k + 2) % 3];
                double x[3];
                sq_cross3(sq_dot3(from, from) <= sq_dot3(to, to) ? from : to, e[k], x);
                w[k] = sq_dot3(n, x);
                sum += w[k];
            }
            if (w[0] > 0.0 && w[1] > 0.0 && w[2] > 0.0) {
                const int k0 = sq_dot3(r[0], r[0]) <= sq_dot3(r[1], r[1])
                                   ? (sq_dot3(r[0], r[0]) <= sq_dot3(r[2], r[2]) ? 0 : 2)
                                   : (sq_dot3(r[1], r[1]) <= sq_dot3(r[2], r[2]) ? 1 : 2);
                const double h = sq_dot3(n, r[k0]) / nn;
                for (int k = 0; k < 3; ++k) s->bary[k] = w[k] / sum;
                for (int c = 0; c < 3; ++c) out_cl[c] = q[c] + h * n[c];
                return;
            }
        }
        static const int k_edges[3][3] = { { 0, 1, 0 }, { 1, 2, 0 }, { 0, 2, 0 } };
        sq_simplex_closest_subset(s, q, out_cl, k_edges, 3, 2);
        return;
    }

    /* Tetrahedron: q is inside when it lies on the inner side of all four faces */
    static const int k_faces[4][3] = {
        { 0, 1, 2 }, { 0, 3, 1 }, { 0, 2, 3 }, { 1, 3, 2 }
    };
    static const int k_opp[4] = { 3, 2, 1, 0 };
    double vol[4], vol_sum = 0.0; /* share of the vertex opposite each face */
    bool inside = true;
    for (int f = 0; f < 4 && inside; ++f) {
        const double *a = s->v[k_faces[f][0]].p;
        const double *b = s->v[k_faces[f][1]].p;
        const double *c = s->v[k_faces[f][2]].p;
        const double *d = s->v[k_opp[f]].p;
        const double ab[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
        const double ac[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
        const double ad[3] = { d[0] - a[0], d[1] - a[1], d[2] - a[2] };
        const double aq[3] = { q[0] - a[0], q[1] - a[1], q[2] - a[2] };
        double n[3];
        sq_cross3(ab, ac, n);
        const double sign_d = sq_dot3(n, ad);
        const double sign_q = sq_dot3(n, aq);
        /* A flat tetrahedron contains nothing, whatever its size. */
        if (sign_d * sign_q < 0.0 ||
            sign_d * sign_d <= 1.0e-24 * sq_dot3(n, n) * sq_dot3(ad, ad)) {
            inside = false;
        } else {
            vol[k_opp[f]] = sign_q / sign_d;
            vol_sum += vol[k_opp[f]];
        }
    }
    if (inside) {
        for (int k = 0; k < 4; ++k) s->bary[k] = vol[k] / vol_sum;
        for (int c = 0; c < 3; ++c) out_cl[c] = q[c];
        return;
    }
    sq_simplex_closest_subset(s, q, out_cl, k_faces, 4, 3);
}

/* Distance between `a`, displaced by -q, and `b`: the closest point of the
 * Minkowski difference A - B to `q`. `support` selects the shapes, the sharp
 * cores or the rounded solids. */
typedef void (*sq_support_fn)(const sq_convex_t *c, const double dir_ws[3], double out_ws[3]);

#define SQ_GJK_MAX_ITER     128
#define SQ_CORE_CONTACT     1.0e-7

typedef struct sq_core_dist {
    double dist;      /* length of the closest vector found, an upper bound */
    double sep;       /* certified gap between the shapes along `n` */
    double n[3];      /* unit, from B toward A; undefined when they touch */
    bool   touching;  /* the shapes overlap or are closer than SQ_CORE_CONTACT */
} sq_gjk_dist_t;

/* `s` may hold vertices of A - B from an earlier call; it returns the closest
 * simplex with its barycentrics. */
static void sq_gjk_distance(const sq_convex_t *a, const sq_convex_t *b, sq_support_fn support,
                            const double q[3], sq_simplex_t *s, sq_gjk_dist_t *out)
{
    double cl[3];
    if (s->count == 0) {
        double dir[3];
        for (int c = 0; c < 3; ++c) {
            dir[c] = (double)b->pose.pos.k[c] - (double)a->pose.pos.k[c] + q[c];
        }
        if (!sq_norm3(dir)) dir[0] = 1.0;
        support(a, dir, s->v[0].a);
        const double neg[3] = { -dir[0], -dir[1], -dir[2] };
        support(b, neg, s->v[0].b);
        for (int c = 0; c < 3; ++c) s->v[0].p[c] = s->v[0].a[c] - s->v[0].b[c];
        s->count = 1;
    }
    sq_simplex_closest_to_pt(s, q, cl);

    memset(out, 0, sizeof(*out));
    out->sep = -DBL_MAX;
    double v[3] = { cl[0] - q[0], cl[1] - q[1], cl[2] - q[2] };
    double d2 = sq_dot3(v, v);

    for (int iter = 0; iter < SQ_GJK_MAX_ITER; ++iter) {
        /* A certified gap overrules a simplex that rounding made contain q. */
        if (d2 <= SQ_CORE_CONTACT * SQ_CORE_CONTACT && out->sep <= SQ_CORE_CONTACT) {
            out->touching = true;
            out->dist = sqrt(d2);
            return;
        }
        const double d = sqrt(d2);
        const double search[3] = { -v[0], -v[1], -v[2] };
        sq_gjk_vtx_t nv;
        support(a, search, nv.a);
        support(b, v, nv.b);
        for (int c = 0; c < 3; ++c) nv.p[c] = nv.a[c] - nv.b[c];

        const double w[3] = { nv.p[0] - q[0], nv.p[1] - q[1], nv.p[2] - q[2] };
        out->dist = d;
        out->sep = sq_dot3(w, v) / d;
        for (int c = 0; c < 3; ++c) out->n[c] = v[c] / d;
        if (d - out->sep <= 1.0e-11) return;

        for (int k = 0; k < s->count; ++k) {
            if (sq_dist2(nv.p, s->v[k].p) <= 1.0e-24) return;
        }
        if (s->count >= 4) return;

        sq_simplex_t next = *s;
        next.v[next.count++] = nv;
        sq_simplex_closest_to_pt(&next, q, cl);
        const double nv3[3] = { cl[0] - q[0], cl[1] - q[1], cl[2] - q[2] };
        const double next_d2 = sq_dot3(nv3, nv3);
        /* The distance falls strictly until rounding takes over; stopping there
         * is what keeps a sliver simplex from cycling. */
        if (!(next_d2 < d2)) return;
        if (next_d2 <= SQ_CORE_CONTACT * SQ_CORE_CONTACT && out->sep > SQ_CORE_CONTACT) return;
        *s = next;
        d2 = next_d2;
        for (int c = 0; c < 3; ++c) v[c] = nv3[c];
    }
}

static void sq_simplex_witness(const sq_simplex_t *s, double pa[3], double pb[3])
{
    for (int c = 0; c < 3; ++c) {
        pa[c] = 0.0;
        pb[c] = 0.0;
        for (int k = 0; k < s->count; ++k) {
            pa[c] += s->bary[k] * s->v[k].a[c];
            pb[c] += s->bary[k] * s->v[k].b[c];
        }
    }
}

/* The support point farthest from the point, line or plane of `s`, on either
 * side of each direction. Returns its distance along that direction. */
static double sq_epa_far_support(const sq_convex_t *a, const sq_convex_t *b,
                                 const sq_simplex_t *s, const double dirs[][3], int ndirs,
                                 sq_gjk_vtx_t *out)
{
    double far = 0.0;
    for (int i = 0; i < 2 * ndirs; ++i) {
        const double sign = (i & 1) ? -1.0 : 1.0;
        const double d[3] = {
            sign * dirs[i / 2][0], sign * dirs[i / 2][1], sign * dirs[i / 2][2]
        };
        sq_gjk_vtx_t cand;
        sq_minkowski_support(a, b, d, &cand);
        const double h = sq_dot3(cand.p, d) - sq_dot3(s->v[0].p, d);
        if (h > far) {
            far = h;
            *out = cand;
        }
    }
    return far;
}

/* Add support points of A - B until `s` is a tetrahedron. It keeps the vertices
 * it has, and with them the origin, also when that lies on the surface of
 * A - B. False if A - B is flat; `s` then spans it. */
#define SQ_EPA_MIN_EXTENT 1.0e-7

static bool sq_epa_expand_simplex(const sq_convex_t *a, const sq_convex_t *b, sq_simplex_t *s)
{
    static const double k_axes[3][3] = {
        { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 }
    };
    if (s->count == 4) {
        /* A sliver has no usable normals: keep the face nearest to the origin. */
        double n[3];
        const double *p0 = s->v[0].p;
        double e[3][3];
        for (int k = 0; k < 3; ++k) {
            for (int c = 0; c < 3; ++c) e[k][c] = s->v[k + 1].p[c] - p0[c];
        }
        sq_cross3(e[0], e[1], n);
        double height = sq_norm3(n) ? fabs(sq_dot3(n, e[2])) : 0.0;
        if (height > SQ_EPA_MIN_EXTENT) return true;
        const double zero[3] = { 0.0, 0.0, 0.0 };
        sq_simplex_t best = *s;
        double best_d2 = DBL_MAX;
        for (int drop = 0; drop < 4; ++drop) {
            sq_simplex_t t;
            memset(&t, 0, sizeof(t));
            for (int k = 0; k < 4; ++k) {
                if (k != drop) t.v[t.count++] = s->v[k];
            }
            double cl[3];
            sq_simplex_closest_to_pt(&t, zero, cl);
            const double d2 = sq_dot3(cl, cl);
            if (d2 < best_d2) {
                best_d2 = d2;
                best = t;
            }
        }
        *s = best;
    }
    if (s->count == 0) {
        sq_minkowski_support(a, b, k_axes[0], &s->v[0]);
        s->count = 1;
    }
    if (s->count == 1) {
        if (sq_epa_far_support(a, b, s, k_axes, 3, &s->v[1]) <= SQ_EPA_MIN_EXTENT) return false;
        s->count = 2;
    }
    if (s->count == 2) {
        double ab[3], ref[3] = { 0.0, 0.0, 0.0 }, dirs[2][3];
        for (int c = 0; c < 3; ++c) ab[c] = s->v[1].p[c] - s->v[0].p[c];
        ref[fabs(ab[0]) <= fabs(ab[1]) ? (fabs(ab[0]) <= fabs(ab[2]) ? 0 : 2)
                                       : (fabs(ab[1]) <= fabs(ab[2]) ? 1 : 2)] = 1.0;
        sq_cross3(ab, ref, dirs[0]);
        if (!sq_norm3(dirs[0])) return false;
        sq_cross3(ab, dirs[0], dirs[1]);
        if (!sq_norm3(dirs[1])) return false;
        if (sq_epa_far_support(a, b, s, (const double (*)[3])dirs, 2, &s->v[2]) <= SQ_EPA_MIN_EXTENT) return false;
        s->count = 3;
    }
    if (s->count == 3) {
        double ab[3], ac[3], n[1][3];
        for (int c = 0; c < 3; ++c) {
            ab[c] = s->v[1].p[c] - s->v[0].p[c];
            ac[c] = s->v[2].p[c] - s->v[0].p[c];
        }
        sq_cross3(ab, ac, n[0]);
        if (!sq_norm3(n[0])) return false;
        if (sq_epa_far_support(a, b, s, (const double (*)[3])n, 1, &s->v[3]) <= SQ_EPA_MIN_EXTENT) return false;
        s->count = 4;
    }
    return true;
}

#define SQ_EPA_MAX_VERTS 128
#define SQ_EPA_MAX_FACES 256
#define SQ_EPA_TOLERANCE 1.0e-6

typedef struct sq_epa_face {
    int    idx[3];
    double n[3];
    double dist;
} sq_epa_face_t;

/* Face with outward normal normalize((v1 - v0) x (v2 - v0)) */
static bool sq_epa_face_from_ccw(const sq_gjk_vtx_t *verts, int i0, int i1, int i2,
                                 sq_epa_face_t *out)
{
    const double *a = verts[i0].p;
    const double *b = verts[i1].p;
    const double *c = verts[i2].p;
    const double ab[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
    const double ac[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
    double n[3];
    sq_cross3(ab, ac, n);
    if (!sq_norm3(n)) return false;
    out->idx[0] = i0;
    out->idx[1] = i1;
    out->idx[2] = i2;
    for (int k = 0; k < 3; ++k) out->n[k] = n[k];
    out->dist = sq_dot3(n, a);
    return true;
}

/* Replace the faces that see `verts[nvi]` by a fan around it. False, with the
 * faces unchanged, if the result would not be a closed polytope. */
static bool sq_epa_add_vertex(const sq_gjk_vtx_t *verts, int nvi, int seed,
                              sq_epa_face_t faces[SQ_EPA_MAX_FACES], int *fcount)
{
    /* Grow the visible region from the face the point was searched for, so that
     * rounding on faraway coplanar faces cannot tear a second hole. */
    bool visible[SQ_EPA_MAX_FACES] = { false };
    int queue[SQ_EPA_MAX_FACES], qn = 0;
    int horizon[SQ_EPA_MAX_FACES][2], hn = 0;
    visible[seed] = true;
    queue[qn++] = seed;
    for (int qi = 0; qi < qn; ++qi) {
        const sq_epa_face_t *face = &faces[queue[qi]];
        for (int e = 0; e < 3; ++e) {
            const int u = face->idx[e], v = face->idx[(e + 1) % 3];
            int nb = -1;
            for (int f = 0; f < *fcount && nb < 0; ++f) {
                for (int g = 0; g < 3; ++g) {
                    if (faces[f].idx[g] == v && faces[f].idx[(g + 1) % 3] == u) nb = f;
                }
            }
            if (nb < 0) return false;
            if (visible[nb]) continue;
            if (sq_dot3(faces[nb].n, verts[nvi].p) - faces[nb].dist > 1.0e-10) {
                visible[nb] = true;
                queue[qn++] = nb;
            }
        }
    }
    for (int qi = 0; qi < qn; ++qi) {
        const sq_epa_face_t *face = &faces[queue[qi]];
        for (int e = 0; e < 3; ++e) {
            const int u = face->idx[e], v = face->idx[(e + 1) % 3];
            bool inner = false;
            for (int qj = 0; qj < qn && !inner; ++qj) {
                const int *id = faces[queue[qj]].idx;
                for (int g = 0; g < 3; ++g) {
                    if (id[g] == v && id[(g + 1) % 3] == u) inner = true;
                }
            }
            if (inner) continue;
            if (hn == SQ_EPA_MAX_FACES) return false;
            horizon[hn][0] = u;
            horizon[hn][1] = v;
            hn++;
        }
    }
    if (hn < 3 || *fcount - qn + hn > SQ_EPA_MAX_FACES) return false;
    sq_epa_face_t fan[SQ_EPA_MAX_FACES];
    for (int h = 0; h < hn; ++h) {
        if (!sq_epa_face_from_ccw(verts, horizon[h][0], horizon[h][1], nvi, &fan[h])) return false;
    }
    int dst = 0;
    for (int f = 0; f < *fcount; ++f) {
        if (!visible[f]) faces[dst++] = faces[f];
    }
    for (int h = 0; h < hn; ++h) faces[dst++] = fan[h];
    *fcount = dst;
    return true;
}

static bool sq_epa_solve(const sq_convex_t *a,
                         const sq_convex_t *b,
                         sq_simplex_t *simplex,
                         double *out_depth,
                         double out_normal[3],
                         double out_pt_a[3],
                         double out_pt_b[3])
{
    static const double zero[3] = { 0.0, 0.0, 0.0 };
    sq_gjk_vtx_t verts[SQ_EPA_MAX_VERTS];
    sq_epa_face_t faces[SQ_EPA_MAX_FACES];
    int vcount = 0, fcount = 0;
    sq_epa_face_t best;
    double depth = DBL_MAX;

    if (sq_epa_expand_simplex(a, b, simplex)) {
        static const int k_tetra[4][3] = { { 0, 1, 2 }, { 0, 3, 1 }, { 0, 2, 3 }, { 1, 3, 2 } };
        for (int i = 0; i < 4; ++i) verts[i] = simplex->v[i];
        vcount = 4;
        double e[3][3], n[3];
        for (int k = 0; k < 3; ++k) {
            for (int c = 0; c < 3; ++c) e[k][c] = verts[k + 1].p[c] - verts[0].p[c];
        }
        sq_cross3(e[0], e[1], n);
        if (sq_dot3(n, e[2]) > 0.0) { /* make (0, 1, 2) face away from vertex 3 */
            const sq_gjk_vtx_t t = verts[1];
            verts[1] = verts[2];
            verts[2] = t;
        }
        for (int f = 0; f < 4; ++f) {
            if (sq_epa_face_from_ccw(verts, k_tetra[f][0], k_tetra[f][1], k_tetra[f][2],
                                     &faces[fcount])) {
                fcount++;
            }
        }
    } else if (simplex->count == 3) {
        /* A - B is flat, and the origin in it: they touch in one plane. */
        for (int i = 0; i < 3; ++i) verts[i] = simplex->v[i];
        if (!sq_epa_face_from_ccw(verts, 0, 1, 2, &best)) return false;
        double off = 0.0;
        for (int c = 0; c < 3; ++c) {
            off += best.n[c] * ((double)b->pose.pos.k[c] - (double)a->pose.pos.k[c]);
        }
        if (off < 0.0) {
            for (int c = 0; c < 3; ++c) best.n[c] = -best.n[c];
        }
        depth = 0.0;
    } else {
        return false;
    }

    /* The nearest face bounds the depth from below, and the extent of A - B
     * along any normal bounds it from above. The answer is the least such
     * extent, so moving A by it always separates the shapes. */
    for (int iter = 0; fcount == 4 || (fcount > 4 && iter < SQ_EPA_MAX_VERTS); ++iter) {
        int nearest = 0;
        for (int f = 1; f < fcount; ++f) {
            if (faces[f].dist < faces[nearest].dist) nearest = f;
        }
        const sq_epa_face_t face = faces[nearest];
        sq_gjk_vtx_t nv;
        sq_minkowski_support(a, b, face.n, &nv);
        const double extent = sq_dot3(nv.p, face.n);
        if (extent < depth) {
            depth = extent;
            best = face;
        }
        if (depth - face.dist < SQ_EPA_TOLERANCE || vcount == SQ_EPA_MAX_VERTS) break;
        verts[vcount] = nv;
        if (!sq_epa_add_vertex(verts, vcount, nearest, faces, &fcount)) break;
        vcount++;
    }
    if (depth == DBL_MAX) return false;

    /* Witness points: the origin projected onto the face */
    sq_simplex_t tri;
    memset(&tri, 0, sizeof(tri));
    tri.count = 3;
    for (int k = 0; k < 3; ++k) tri.v[k] = verts[best.idx[k]];
    double cl[3];
    sq_simplex_closest_to_pt(&tri, zero, cl);
    const double foot[3] = { depth * best.n[0], depth * best.n[1], depth * best.n[2] };
    if (sq_dist2(cl, foot) > SQ_EPA_TOLERANCE * SQ_EPA_TOLERANCE) {
        /* It falls beside the triangle, onto another part of the same flat
         * side of A - B: look for the points that make it up. */
        sq_gjk_dist_t at_foot;
        sq_gjk_distance(a, b, sq_support_ws, foot, &tri, &at_foot);
    }
    sq_simplex_witness(&tri, out_pt_a, out_pt_b);

    *out_depth = depth > 0.0 ? depth : 0.0;
    /* The normal is outward on A - B; its reverse pushes A out of B. */
    for (int c = 0; c < 3; ++c) out_normal[c] = -best.n[c];
    return true;
}

static bool sq_gjk_collide_internal(const sq_convex_t *a,
                                    const sq_convex_t *b,
                                    double *out_depth,
                                    double out_normal[3],
                                    double out_pt_a[3],
                                    double out_pt_b[3])
{
    /* Exact O(1) analytic fast-path for Sphere vs Sphere */
    if (!a->is_tri && !b->is_tri &&
        a->shape.kind == IVP_QUERY_SPHERE && b->shape.kind == IVP_QUERY_SPHERE) {
        const double d[3] = {
            (double)a->pose.pos.k[0] - (double)b->pose.pos.k[0],
            (double)a->pose.pos.k[1] - (double)b->pose.pos.k[1],
            (double)a->pose.pos.k[2] - (double)b->pose.pos.k[2]
        };
        const double dist = sq_len3(d);
        const double ra = (double)a->shape.radius;
        const double rb = (double)b->shape.radius;
        double n[3] = { 1.0, 0.0, 0.0 };
        if (dist > 1.0e-12) {
            n[0] = d[0] / dist; n[1] = d[1] / dist; n[2] = d[2] / dist;
        }
        *out_depth = (ra + rb) - dist;
        out_normal[0] = n[0]; out_normal[1] = n[1]; out_normal[2] = n[2];
        for (int c = 0; c < 3; ++c) {
            out_pt_a[c] = (double)a->pose.pos.k[c] - ra * n[c];
            out_pt_b[c] = (double)b->pose.pos.k[c] + rb * n[c];
        }
        return *out_depth > 0.0;
    }

    /* GJK sees only the sharp cores; the rounding is added to the result. This
     * is exact while the cores are apart, shallow penetration included. */
    const double zero[3] = { 0.0, 0.0, 0.0 };
    sq_simplex_t s;
    sq_gjk_dist_t core;
    memset(&s, 0, sizeof(s));
    sq_gjk_distance(a, b, sq_support_core_ws, zero, &s, &core);
    const double ma = sq_margin(a), mb = sq_margin(b);
    if (core.touching) {
        /* EPA works on the solids, whose surface is at least the rounding away
         * from the origin: start it from a simplex of the solids too. */
        if (ma + mb > 0.0) {
            sq_gjk_dist_t solid;
            memset(&s, 0, sizeof(s));
            sq_gjk_distance(a, b, sq_support_ws, zero, &s, &solid);
        }
        return sq_epa_solve(a, b, &s, out_depth, out_normal, out_pt_a, out_pt_b);
    }

    double pa[3], pb[3];
    sq_simplex_witness(&s, pa, pb);
    *out_depth = (ma + mb) - core.dist;
    for (int c = 0; c < 3; ++c) {
        out_normal[c] = core.n[c];
        out_pt_a[c] = pa[c] - ma * core.n[c];
        out_pt_b[c] = pb[c] + mb * core.n[c];
    }
    return *out_depth > 0.0;
}

/* Linear sweep of A along `delta_ws` against B. The gap along the closest
 * normal is a certified lower bound of the distance, so every step stays in
 * front of the first contact, and the steps are Newton iterations on a convex
 * function. A - B does not change during the sweep: the simplex carries over. */
#define SQ_CAST_MAX_ITER    64
#define SQ_CAST_TOLERANCE   1.0e-6

static bool sq_gjk_shapecast_internal(const sq_convex_t *a,
                                      const double delta_ws[3],
                                      const sq_convex_t *b,
                                      double *out_toi,
                                      double out_pt_ws[3],
                                      double out_normal_ws[3],
                                      bool *out_init_overlap,
                                      double *out_pen_depth)
{
    /* 1. Check exact initial overlap at t = 0 */
    double depth0 = 0.0, n0[3], pa0[3], pb0[3];
    if (sq_gjk_collide_internal(a, b, &depth0, n0, pa0, pb0)) {
        *out_toi = 0.0;
        *out_init_overlap = true;
        *out_pen_depth = depth0;
        out_pt_ws[0] = pb0[0]; out_pt_ws[1] = pb0[1]; out_pt_ws[2] = pb0[2];
        out_normal_ws[0] = n0[0]; out_normal_ws[1] = n0[1]; out_normal_ws[2] = n0[2];
        return true;
    }
    if (sq_dot3(delta_ws, delta_ws) <= 1.0e-20) return false;

    /* 2. Advance to the first contact */
    const double mb = sq_margin(b);
    const double margin = sq_margin(a) + mb;
    double lambda = 0.0;
    double hit_n[3] = { n0[0], n0[1], n0[2] };
    sq_simplex_t s;
    sq_gjk_dist_t core;
    memset(&s, 0, sizeof(s));

    for (int iter = 0;; ++iter) {
        const double q[3] = { -lambda * delta_ws[0], -lambda * delta_ws[1], -lambda * delta_ws[2] };
        sq_gjk_distance(a, b, sq_support_core_ws, q, &s, &core);
        /* The normal of a sharp contact is the last plane that separated it. */
        if (!core.touching && margin > 0.0) {
            for (int c = 0; c < 3; ++c) hit_n[c] = core.n[c];
        }
        if (core.touching || core.dist - margin <= SQ_CAST_TOLERANCE) break;

        const double gap = core.sep - margin;
        const double closing = -sq_dot3(delta_ws, core.n);
        if (gap > 0.0) {
            for (int c = 0; c < 3; ++c) hit_n[c] = core.n[c];
            if (closing <= 0.0) return false;
            const double next = lambda + gap / closing;
            if (next > 1.0) return false;
            if (next > lambda && iter < SQ_CAST_MAX_ITER) {
                lambda = next;
                continue;
            }
        }
        /* No certified progress is left: report a contact only when the shapes
         * are actually within tolerance (otherwise SQ_CAST_MAX_ITER expired on
         * a separated near-grazing miss). */
        if (!core.touching && core.dist - margin > 1.0e-3) return false;
        break;
    }

    double pa[3], pb[3];
    sq_simplex_witness(&s, pa, pb);
    if (!sq_norm3(hit_n)) {
        for (int c = 0; c < 3; ++c) hit_n[c] = -delta_ws[c];
        (void)sq_norm3(hit_n);
    }
    *out_toi = lambda;
    *out_init_overlap = false;
    *out_pen_depth = 0.0;
    for (int c = 0; c < 3; ++c) {
        out_pt_ws[c] = pb[c] + mb * hit_n[c];
        out_normal_ws[c] = hit_n[c];
    }
    return true;
}

/* ── Public pairwise wrappers ───────────────────────────────────────────── */

static bool sq_finite_vec(const ivp_vec3r_t *v)
{
    return ivp_is_finite_double((double)v->k[0]) && ivp_is_finite_double((double)v->k[1]) &&
           ivp_is_finite_double((double)v->k[2]);
}

static bool sq_finite_pose(const ivp_transform_r_t *pose)
{
    return sq_finite_vec(&pose->pos) && sq_finite_vec(&pose->rot.rows[0]) &&
           sq_finite_vec(&pose->rot.rows[1]) && sq_finite_vec(&pose->rot.rows[2]);
}

static bool sq_valid_query_shape(const ivp_query_shape_t *s)
{
    if (!s) return false;
    switch (s->kind) {
    case IVP_QUERY_SPHERE:
        return ivp_is_finite_double((double)s->radius) && s->radius >= IVP_REAL(0.0);
    case IVP_QUERY_CAPSULE:
    case IVP_QUERY_CYLINDER:
        return ivp_is_finite_double((double)s->radius) && s->radius >= IVP_REAL(0.0) &&
               ivp_is_finite_double((double)s->half_height) && s->half_height >= IVP_REAL(0.0) &&
               ivp_is_finite_double((double)s->convex_radius) && s->convex_radius >= IVP_REAL(0.0);
    case IVP_QUERY_BOX:
        return sq_finite_vec(&s->half_extents) &&
               s->half_extents.k[0] >= IVP_REAL(0.0) &&
               s->half_extents.k[1] >= IVP_REAL(0.0) &&
               s->half_extents.k[2] >= IVP_REAL(0.0) &&
               ivp_is_finite_double((double)s->convex_radius) && s->convex_radius >= IVP_REAL(0.0);
    case IVP_QUERY_LEDGE:
        return s->ledge != NULL &&
               ivp_is_finite_double((double)s->convex_radius) && s->convex_radius >= IVP_REAL(0.0);
    default:
        return false;
    }
}

bool ivp_convex_collide(const ivp_query_shape_t *shape_a,
                        const ivp_transform_r_t *pose_a,
                        const ivp_query_shape_t *shape_b,
                        const ivp_transform_r_t *pose_b,
                        ivp_convex_collide_result_t *out)
{
    if (!sq_valid_query_shape(shape_a) || !pose_a ||
        !sq_valid_query_shape(shape_b) || !pose_b) {
        if (out) memset(out, 0, sizeof(*out));
        return false;
    }
    if (!sq_finite_pose(pose_a) || !sq_finite_pose(pose_b)) {
        if (out) memset(out, 0, sizeof(*out));
        return false;
    }
    sq_convex_t ca, cb;
    memset(&ca, 0, sizeof(ca));
    memset(&cb, 0, sizeof(cb));
    ca.shape = *shape_a; ca.pose = *pose_a;
    cb.shape = *shape_b; cb.pose = *pose_b;

    double depth = 0.0, n[3] = { 0.0, 1.0, 0.0 }, pa[3] = { 0 }, pb[3] = { 0 };
    const bool hit = sq_gjk_collide_internal(&ca, &cb, &depth, n, pa, pb);
    if (out) {
        out->depth = (ivp_real_t)depth;
        out->normal_ws = ivp_vec3r((ivp_real_t)n[0], (ivp_real_t)n[1], (ivp_real_t)n[2]);
        out->point_a_ws = ivp_vec3r((ivp_real_t)pa[0], (ivp_real_t)pa[1], (ivp_real_t)pa[2]);
        out->point_b_ws = ivp_vec3r((ivp_real_t)pb[0], (ivp_real_t)pb[1], (ivp_real_t)pb[2]);
    }
    return hit;
}

bool ivp_convex_shapecast(const ivp_query_shape_t *shape_a,
                          const ivp_transform_r_t *pose_a,
                          const ivp_vec3r_t *delta_ws,
                          const ivp_query_shape_t *shape_b,
                          const ivp_transform_r_t *pose_b,
                          ivp_convex_shapecast_result_t *out)
{
    if (!sq_valid_query_shape(shape_a) || !pose_a || !delta_ws ||
        !sq_valid_query_shape(shape_b) || !pose_b) {
        return false;
    }
    if (!sq_finite_pose(pose_a) || !sq_finite_vec(delta_ws) || !sq_finite_pose(pose_b)) return false;
    sq_convex_t ca, cb;
    memset(&ca, 0, sizeof(ca));
    memset(&cb, 0, sizeof(cb));
    ca.shape = *shape_a; ca.pose = *pose_a;
    cb.shape = *shape_b; cb.pose = *pose_b;
    const double d[3] = { (double)delta_ws->k[0], (double)delta_ws->k[1], (double)delta_ws->k[2] };

    double toi = 1.0, pt[3] = { 0 }, n[3] = { 0.0, 1.0, 0.0 }, pen = 0.0;
    bool init_ov = false;
    const bool hit = sq_gjk_shapecast_internal(&ca, d, &cb, &toi, pt, n, &init_ov, &pen);
    if (!hit) return false;
    if (out) {
        out->toi = (ivp_real_t)toi;
        out->point_ws = ivp_vec3r((ivp_real_t)pt[0], (ivp_real_t)pt[1], (ivp_real_t)pt[2]);
        out->normal_ws = ivp_vec3r((ivp_real_t)n[0], (ivp_real_t)n[1], (ivp_real_t)n[2]);
        out->initially_overlapping = init_ov;
        out->penetration_depth = (ivp_real_t)pen;
    }
    return true;
}

/* ── Internal analytic rigid/softbody narrowphase bridge ────────────────── */

bool ivp_sq_object_to_query_shape(const ivp_object_t *obj,
                                  const ivp_compact_ledge_t *ledge,
                                  ivp_query_shape_t *out_shape)
{
    if (!obj || !out_shape) return false;
    if (obj->type == IVP_OBJECT_BALL) {
        *out_shape = ivp_query_shape_sphere((ivp_real_t)obj->extra_radius);
        return true;
    }
    float ar = 0.0f, ahh = 0.0f, acr = 0.0f;
    const ivp_analytic_primitive_t akind = ivp_surman_get_analytic(obj->surman, &ar, &ahh, &acr);
    if (akind == IVP_ANALYTIC_CAPSULE) {
        const double extra_user = (double)obj->extra_radius > (double)ar
                                      ? ((double)obj->extra_radius - (double)ar)
                                      : 0.0;
        *out_shape = ivp_query_shape_capsule((ivp_real_t)((double)ar + extra_user),
                                             (ivp_real_t)ahh);
        return true;
    }
    if (akind == IVP_ANALYTIC_CYLINDER) {
        const double extra_user = (double)obj->extra_radius > (double)acr
                                      ? ((double)obj->extra_radius - (double)acr)
                                      : 0.0;
        *out_shape = ivp_query_shape_cylinder((ivp_real_t)((double)ar + extra_user),
                                              (ivp_real_t)((double)ahh + extra_user),
                                              (ivp_real_t)((double)acr + extra_user));
        return true;
    }
    if (!ledge) return false;
    *out_shape = ivp_query_shape_ledge(ledge, (ivp_real_t)obj->extra_radius);
    return true;
}

bool ivp_sq_analytic_pair_distance(const ivp_object_t *obj0,
                                   const ivp_compact_edge_t *edge0,
                                   const ivp_transform_r_t *pose0,
                                   const ivp_object_t *obj1,
                                   const ivp_compact_edge_t *edge1,
                                   const ivp_transform_r_t *pose1,
                                   double *out_signed_dist,
                                   double out_p0_ws[3],
                                   double out_p1_ws[3],
                                   double out_n_1to0_ws[3])
{
    if (!obj0 || !pose0 || !obj1 || !pose1) return false;
    const ivp_compact_ledge_t *l0 = (obj0->type != IVP_OBJECT_BALL && edge0)
                                        ? ivp_edge_get_compact_ledge(edge0)
                                        : NULL;
    const ivp_compact_ledge_t *l1 = (obj1->type != IVP_OBJECT_BALL && edge1)
                                        ? ivp_edge_get_compact_ledge(edge1)
                                        : NULL;
    sq_convex_t c0, c1;
    memset(&c0, 0, sizeof(c0));
    memset(&c1, 0, sizeof(c1));
    if (!ivp_sq_object_to_query_shape(obj0, l0, &c0.shape) ||
        !ivp_sq_object_to_query_shape(obj1, l1, &c1.shape)) {
        return false;
    }
    c0.pose = *pose0;
    c1.pose = *pose1;

    double depth = 0.0, n[3] = { 0.0, 1.0, 0.0 }, pa[3] = { 0 }, pb[3] = { 0 };
    (void)sq_gjk_collide_internal(&c0, &c1, &depth, n, pa, pb);
    if (!sq_norm3(n)) {
        n[0] = 0.0; n[1] = 1.0; n[2] = 0.0;
    }
    if (out_signed_dist) *out_signed_dist = -depth;
    if (out_p0_ws) { out_p0_ws[0] = pa[0]; out_p0_ws[1] = pa[1]; out_p0_ws[2] = pa[2]; }
    if (out_p1_ws) { out_p1_ws[0] = pb[0]; out_p1_ws[1] = pb[1]; out_p1_ws[2] = pb[2]; }
    if (out_n_1to0_ws) { out_n_1to0_ws[0] = n[0]; out_n_1to0_ws[1] = n[1]; out_n_1to0_ws[2] = n[2]; }
    return true;
}

bool ivp_sq_analytic_point_contact_os(ivp_analytic_primitive_t kind,
                                      double radius,
                                      double half_height,
                                      double convex_radius,
                                      const double p_os[3],
                                      double extra_margin,
                                      double out_surf_os[3],
                                      double out_normal_os[3],
                                      double *out_pen)
{
    if (kind == IVP_ANALYTIC_CAPSULE) {
        const double r_eff = radius + extra_margin;
        double cy = p_os[1];
        if (cy < -half_height) cy = -half_height;
        if (cy >  half_height) cy =  half_height;
        const double dx = p_os[0], dy = p_os[1] - cy, dz = p_os[2];
        const double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= r_eff * r_eff) return false;
        const double dist = sqrt(d2);
        if (dist > 1.0e-9) {
            out_normal_os[0] = dx / dist;
            out_normal_os[1] = dy / dist;
            out_normal_os[2] = dz / dist;
        } else {
            out_normal_os[0] = 0.0; out_normal_os[1] = 1.0; out_normal_os[2] = 0.0;
        }
        *out_pen = r_eff - dist;
        out_surf_os[0] = out_normal_os[0] * radius;
        out_surf_os[1] = cy + out_normal_os[1] * radius;
        out_surf_os[2] = out_normal_os[2] * radius;
        return true;
    }

    if (kind == IVP_ANALYTIC_CYLINDER) {
        /* Exact rounded cylinder: Minkowski sum of core (R - rc, H - rc) + sphere(rc). */
        const double rc = sq_clamp_cyl_cr(radius, half_height, convex_radius);
        const double core_r = radius - rc;
        const double core_h = half_height - rc;
        const double margin = rc + extra_margin;

        const double r_xz = sqrt(p_os[0] * p_os[0] + p_os[2] * p_os[2]);
        const double ay = fabs(p_os[1]);
        const double d_rad = r_xz - core_r;
        const double d_ax  = ay - core_h;
        if (d_rad >= margin || d_ax >= margin) return false;

        if (d_rad <= 0.0 && d_ax <= 0.0) {
            /* Inside sharp core cylinder: push out along shallower face */
            if (d_ax > d_rad) {
                const double sy = p_os[1] >= 0.0 ? 1.0 : -1.0;
                out_normal_os[0] = 0.0; out_normal_os[1] = sy; out_normal_os[2] = 0.0;
                out_surf_os[0] = p_os[0]; out_surf_os[1] = sy * half_height; out_surf_os[2] = p_os[2];
                *out_pen = margin - d_ax;
            } else {
                const double inv_r = r_xz > 1.0e-9 ? (1.0 / r_xz) : 0.0;
                out_normal_os[0] = inv_r > 0.0 ? (p_os[0] * inv_r) : 1.0;
                out_normal_os[1] = 0.0;
                out_normal_os[2] = inv_r > 0.0 ? (p_os[2] * inv_r) : 0.0;
                out_surf_os[0] = out_normal_os[0] * radius;
                out_surf_os[1] = p_os[1];
                out_surf_os[2] = out_normal_os[2] * radius;
                *out_pen = margin - d_rad;
            }
            return true;
        }

        /* Exterior closest point on core cylinder, then offset outward by rc */
        const double cr_xz = r_xz > core_r ? core_r : r_xz;
        const double scale = r_xz > 1.0e-9 ? (cr_xz / r_xz) : 0.0;
        const double qx = p_os[0] * scale;
        const double qy = p_os[1] < -core_h ? -core_h : (p_os[1] > core_h ? core_h : p_os[1]);
        const double qz = p_os[2] * scale;
        const double dx = p_os[0] - qx;
        const double dy = p_os[1] - qy;
        const double dz = p_os[2] - qz;
        const double dist = sqrt(dx * dx + dy * dy + dz * dz);
        if (dist >= margin || dist <= 1.0e-12) return false;

        out_normal_os[0] = dx / dist;
        out_normal_os[1] = dy / dist;
        out_normal_os[2] = dz / dist;
        out_surf_os[0] = qx + out_normal_os[0] * rc;
        out_surf_os[1] = qy + out_normal_os[1] * rc;
        out_surf_os[2] = qz + out_normal_os[2] * rc;
        *out_pen = margin - dist;
        return true;
    }

    return false;
}

const ivp_compact_edge_t *ivp_sq_find_nearest_ledge_vertex_edge(
    const ivp_compact_ledge_t *ledge,
    const double pt_os[3])
{
    if (!ledge) return NULL;
    const int nt = ivp_ledge_get_n_triangles(ledge);
    const ivp_compact_triangle_t *ft = ivp_ledge_get_first_triangle(ledge);
    const ivp_compact_edge_t *best_e = NULL;
    double best_d2 = DBL_MAX;
    for (int t = 0; t < nt; ++t) {
        for (int e = 0; e < 3; ++e) {
            const ivp_compact_edge_t *ce = &ft[t].edges[e];
            const ivp_compact_poly_point_t *p = ivp_edge_get_start_point(ce, ledge);
            const double dx = (double)p->k[0] - pt_os[0];
            const double dy = (double)p->k[1] - pt_os[1];
            const double dz = (double)p->k[2] - pt_os[2];
            const double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < best_d2) {
                best_d2 = d2;
                best_e = ce;
            }
        }
    }
    return best_e;
}

const ivp_compact_edge_t *ivp_sq_find_nearest_ledge_tri_edge(
    const ivp_compact_ledge_t *ledge,
    const double pt_os[3],
    const double out_normal_os[3])
{
    if (!ledge) return NULL;
    const int nt = ivp_ledge_get_n_triangles(ledge);
    const ivp_compact_triangle_t *ft = ivp_ledge_get_first_triangle(ledge);
    const int tri_end = (nt == 2) ? 1 : nt;
    const ivp_compact_edge_t *best_e = &ft[0].edges[0];
    double best_score = -DBL_MAX;
    for (int t = 0; t < tri_end; ++t) {
        const ivp_compact_poly_point_t *q0 = ivp_edge_get_start_point(&ft[t].edges[0], ledge);
        const ivp_compact_poly_point_t *q1 = ivp_edge_get_start_point(&ft[t].edges[1], ledge);
        const ivp_compact_poly_point_t *q2 = ivp_edge_get_start_point(&ft[t].edges[2], ledge);
        const double p0[3] = { (double)q0->k[0], (double)q0->k[1], (double)q0->k[2] };
        const double e1[3] = { (double)q1->k[0] - p0[0], (double)q1->k[1] - p0[1], (double)q1->k[2] - p0[2] };
        const double e2[3] = { (double)q2->k[0] - p0[0], (double)q2->k[1] - p0[1], (double)q2->k[2] - p0[2] };
        double n[3];
        sq_cross3(e1, e2, n);
        if (!sq_norm3(n)) continue;
        const double align = sq_dot3(n, out_normal_os);
        const double pd = fabs(sq_dot3(n, pt_os) - sq_dot3(n, p0));
        const double score = align - 0.05 * pd;
        if (score > best_score) {
            best_score = score;
            best_e = &ft[t].edges[0];
        }
    }
    return best_e;
}

/* ── Filter & Ledge/Weld helpers for environment queries ────────────────── */

static bool sq_object_passes_filter(const ivp_object_t *obj, const ivp_spatial_filter_t *f)
{
    if (!obj || !obj->physical_core) return false;
    if (f->ignore_object && obj == f->ignore_object) return false;
    if ((obj->layer_mask & f->layer_mask) == 0u) return false;
    if (f->collision_group != 0 && obj->collision_group == f->collision_group) return false;

    const bool is_phantom = (obj->controller_phantom != NULL);
    if (is_phantom) {
        return (f->flags & IVP_SPATIAL_INCLUDE_PHANTOMS) != 0u;
    }
    const bool is_static = obj->physical_core->physical_unmoveable;
    if (is_static) {
        return (f->flags & IVP_SPATIAL_INCLUDE_RIGID_STATIC) != 0u;
    }
    return (f->flags & IVP_SPATIAL_INCLUDE_RIGID_DYNAMIC) != 0u;
}

static bool sq_weld_edge_candidate(const ivp_compact_ledge_t *ledge,
                                   const ivp_compact_edge_t *ce,
                                   const double pt_os[3], const double n_os_d[3],
                                   double limit_sq, double *alignment, double *distance_sq)
{
    const ivp_compact_poly_point_t *pa = ivp_edge_get_start_point(ce, ledge);
    const ivp_compact_poly_point_t *pb = ivp_edge_get_start_point(ivp_edge_get_next(ce), ledge);
    const double ax = (double)pa->k[0], ay = (double)pa->k[1], az = (double)pa->k[2];
    const double ex = (double)pb->k[0] - ax, ey = (double)pb->k[1] - ay, ez = (double)pb->k[2] - az;
    const double el2 = ex * ex + ey * ey + ez * ez;
    if (el2 <= 1.0e-14) return false;
    double s = ((pt_os[0] - ax) * ex + (pt_os[1] - ay) * ey + (pt_os[2] - az) * ez) / el2;
    if (s < 0.0) s = 0.0;
    if (s > 1.0) s = 1.0;
    const double dx = pt_os[0] - (ax + s * ex);
    const double dy = pt_os[1] - (ay + s * ey);
    const double dz = pt_os[2] - (az + s * ez);
    const double d2 = dx * dx + dy * dy + dz * dz;
    if (d2 > limit_sq) return false;
    if (distance_sq) *distance_sq = d2;
    if (alignment) {
        const double inv_el = 1.0 / sqrt(el2);
        *alignment = fabs((n_os_d[0] * ex + n_os_d[1] * ey + n_os_d[2] * ez) * inv_el);
    }
    return true;
}

/* Clamp a spatial-query normal against an object's edge_weld table if the
 * contact point sits on a welded internal seam edge or hidden wall face. */
static void sq_apply_weld_to_hit(const ivp_object_t *obj,
                                 const ivp_compact_ledge_t *ledge,
                                 const ivp_transform_r_t *obj_pose,
                                 const double hit_pt_ws[3],
                                 double io_normal_ws[3])
{
    if (!obj || !obj->surman || !ledge) return;
    const ivp_compact_triangle_t *ft = ivp_ledge_get_first_triangle(ledge);
    const ivp_edge_weld_t *weld =
        ivp_surman_get_edge_weld_for_edge(obj->surman, &ft[0].edges[0]);
    if (!weld) return;

    double pt_os[3], n_os_d[3];
    sq_inv_xform_pt(obj_pose, hit_pt_ws, pt_os);
    sq_inv_xform_vec(obj_pose, io_normal_ws, n_os_d);
    const float n_os[3] = { (float)n_os_d[0], (float)n_os_d[1], (float)n_os_d[2] };

    /* Find closest edge distance on this ledge to pt_os */
    const int nt = ivp_ledge_get_n_triangles(ledge);
    double best_ed2 = 1.0e-4; /* within 1 cm of seam edge */

    for (int t = 0; t < nt; ++t) {
        for (int e = 0; e < 3; ++e) {
            const ivp_compact_edge_t *ce = &ft[t].edges[e];
            double d2;
            if (!sq_weld_edge_candidate(ledge, ce, pt_os, n_os_d, best_ed2, NULL, &d2)) continue;
            if (d2 < best_ed2) {
                best_ed2 = d2;
            }
        }
    }
    if (best_ed2 >= 1.0e-4) {
        /* Interior of a face: clamp hidden internal wall normals (e.g. deep
         * penetration into an abutting greedy-meshed voxel box). */
        const float pt_os_f[3] = { (float)pt_os[0], (float)pt_os[1], (float)pt_os[2] };
        int best_ti = -1;
        double best_plane_err = 1.0e-2;
        for (int t = 0; t < nt; ++t) {
            const ivp_compact_poly_point_t *q0 = ivp_edge_get_start_point(&ft[t].edges[0], ledge);
            const ivp_compact_poly_point_t *q1 = ivp_edge_get_start_point(&ft[t].edges[1], ledge);
            const ivp_compact_poly_point_t *q2 = ivp_edge_get_start_point(&ft[t].edges[2], ledge);
            const double e1[3] = { (double)q1->k[0] - (double)q0->k[0],
                                   (double)q1->k[1] - (double)q0->k[1],
                                   (double)q1->k[2] - (double)q0->k[2] };
            const double e2[3] = { (double)q2->k[0] - (double)q0->k[0],
                                   (double)q2->k[1] - (double)q0->k[1],
                                   (double)q2->k[2] - (double)q0->k[2] };
            double tn[3];
            sq_cross3(e1, e2, tn);
            if (!sq_norm3(tn)) continue;
            /* target normal in io_normal_ws points from target to query or vice versa;
             * match against outward face normal within either sign */
            const double align = fabs(sq_dot3(tn, n_os_d));
            if (align < 0.7) continue;
            const double dist = fabs((pt_os[0] - (double)q0->k[0]) * tn[0] +
                                     (pt_os[1] - (double)q0->k[1]) * tn[1] +
                                     (pt_os[2] - (double)q0->k[2]) * tn[2]);
            if (dist < best_plane_err) {
                best_plane_err = dist;
                best_ti = t;
            }
        }
        if (best_ti >= 0) {
            float face_clamped_os[3];
            const float neg_n_os[3] = { -n_os[0], -n_os[1], -n_os[2] };
            /* Spatial-query normals point outward from target (or query->target in collide);
             * test the sign matching outward triangle normal. */
            const ivp_compact_poly_point_t *q0 = ivp_edge_get_start_point(&ft[best_ti].edges[0], ledge);
            const ivp_compact_poly_point_t *q1 = ivp_edge_get_start_point(&ft[best_ti].edges[1], ledge);
            const ivp_compact_poly_point_t *q2 = ivp_edge_get_start_point(&ft[best_ti].edges[2], ledge);
            const double e1[3] = { (double)q1->k[0] - (double)q0->k[0],
                                   (double)q1->k[1] - (double)q0->k[1],
                                   (double)q1->k[2] - (double)q0->k[2] };
            const double e2[3] = { (double)q2->k[0] - (double)q0->k[0],
                                   (double)q2->k[1] - (double)q0->k[1],
                                   (double)q2->k[2] - (double)q0->k[2] };
            double tn[3];
            sq_cross3(e1, e2, tn);
            const bool negated = sq_dot3(tn, n_os_d) < 0.0;
            if (ivp_edge_weld_clamp_face_normal(weld, &ft[best_ti].edges[0], pt_os_f,
                                                negated ? neg_n_os : n_os, face_clamped_os)) {
                const double sgn = negated ? -1.0 : 1.0;
                const double c_d[3] = {
                    sgn * (double)face_clamped_os[0],
                    sgn * (double)face_clamped_os[1],
                    sgn * (double)face_clamped_os[2]
                };
                sq_xform_vec(obj_pose, c_d, io_normal_ws);
                (void)sq_norm3(io_normal_ws);
            }
        }
        return;
    }

    /* At a vertex shared by multiple edges (e.g. a real 90-deg exterior step lip
     * crossing a welded sub-tile seam), pick the tied edge(s) most orthogonal to
     * n_os so an exterior step-corner normal is never snapped to a perpendicular
     * welded riser seam. Among equally orthogonal twin half-edges, prefer the
     * clamped normal with minimum angular deviation from n_os. */
    const double d2_tie = best_ed2 + 1.0e-7;
    double best_align = 2.0;
    for (int t = 0; t < nt; ++t) {
        for (int e = 0; e < 3; ++e) {
            const ivp_compact_edge_t *ce = &ft[t].edges[e];
            double align;
            if (!sq_weld_edge_candidate(ledge, ce, pt_os, n_os_d, d2_tie, &align, NULL)) continue;
            if (align < best_align) best_align = align;
        }
    }

    bool any_clamped = false;
    double best_dot = -2.0;
    float best_clamped_os[3] = { 0.0f, 0.0f, 0.0f };
    for (int t = 0; t < nt; ++t) {
        for (int e = 0; e < 3; ++e) {
            const ivp_compact_edge_t *ce = &ft[t].edges[e];
            double align;
            if (!sq_weld_edge_candidate(ledge, ce, pt_os, n_os_d, d2_tie, &align, NULL)) continue;
            if (align > best_align + 1.0e-3) continue;
            float cand_os[3];
            if (ivp_edge_weld_clamp_edge_normal(weld, ce, n_os, cand_os)) {
                const double dot_c = n_os_d[0] * (double)cand_os[0] +
                                     n_os_d[1] * (double)cand_os[1] +
                                     n_os_d[2] * (double)cand_os[2];
                if (!any_clamped || dot_c > best_dot) {
                    any_clamped = true;
                    best_dot = dot_c;
                    best_clamped_os[0] = cand_os[0];
                    best_clamped_os[1] = cand_os[1];
                    best_clamped_os[2] = cand_os[2];
                }
            }
        }
    }

    if (any_clamped) {
        const double c_d[3] = {
            (double)best_clamped_os[0],
            (double)best_clamped_os[1],
            (double)best_clamped_os[2]
        };
        sq_xform_vec(obj_pose, c_d, io_normal_ws);
        (void)sq_norm3(io_normal_ws);
    }
}

/* Stream every candidate. Tree order need not match distance order. */
static void sq_visit_ledges_in_aabb_os(const ivp_surman_t *sm,
                                        const double bmin_os[3],
                                        const double bmax_os[3],
                                        ivp_surman_ledge_fn visit, void *ctx)
{
    if (!sm) return;
#if IVP_ENABLE_TERRAIN
    if (ivp_surman_is_mutable_tiles(sm)) {
        ivp_surman_mutable_tiles_collect_ledges_aabb_os(sm, bmin_os, bmax_os,
                                                        visit, ctx);
        return;
    }
#endif
    const ivp_compact_ledgetree_node_t *root = ivp_surman_get_ledgetree_root(sm);
    if (!root) {
        const ivp_compact_ledge_t *single = ivp_surman_get_single_convex(sm);
        if (single) {
            visit(ctx, single);
        } else {
            const double mid[3] = {
                0.5 * (bmin_os[0] + bmax_os[0]),
                0.5 * (bmin_os[1] + bmax_os[1]),
                0.5 * (bmin_os[2] + bmax_os[2])
            };
            const double hx = 0.5 * (bmax_os[0] - bmin_os[0]);
            const double hy = 0.5 * (bmax_os[1] - bmin_os[1]);
            const double hz = 0.5 * (bmax_os[2] - bmin_os[2]);
            const double rad = sqrt(hx * hx + hy * hy + hz * hz) + 1.0e-3;
            ivp_surman_get_all_ledges_within_radius(sm, mid, rad, NULL, NULL,
                                                    visit, ctx);
        }
        return;
    }

    ivp_ledgetree_collect_aabb_os(root, bmin_os, bmax_os, visit, ctx);
}

static void sq_world_aabb_to_os(const ivp_transform_r_t *xf,
                                const double wmin[3],
                                const double wmax[3],
                                double omin[3],
                                double omax[3])
{
    const double mid_ws[3] = {
        0.5 * (wmin[0] + wmax[0]),
        0.5 * (wmin[1] + wmax[1]),
        0.5 * (wmin[2] + wmax[2])
    };
    const double he_ws[3] = {
        0.5 * (wmax[0] - wmin[0]),
        0.5 * (wmax[1] - wmin[1]),
        0.5 * (wmax[2] - wmin[2])
    };
    double mid_os[3];
    sq_inv_xform_pt(xf, mid_ws, mid_os);
    for (int col = 0; col < 3; ++col) {
        const double ex = fabs((double)xf->rot.rows[0].k[col]) * he_ws[0] +
                          fabs((double)xf->rot.rows[1].k[col]) * he_ws[1] +
                          fabs((double)xf->rot.rows[2].k[col]) * he_ws[2];
        omin[col] = mid_os[col] - ex;
        omax[col] = mid_os[col] + ex;
    }
}

/* ── OV-tree node filter shared across spatial queries ──────────────────── */

typedef struct sq_ov_box {
    const ivp_ov_tree_t *tree;
    double               bmin[3];
    double               bmax[3];
} sq_ov_box_t;

static bool sq_ov_node_overlap(void *opaque, const ivp_ov_node_t *node)
{
    const sq_ov_box_t *box = (const sq_ov_box_t *)opaque;
    float luf[3], cubesize = 0.0f;
    ivp_ov_tree_get_luf_coordinates_ws(box->tree, node, luf, &cubesize);
    const double nmin_x = (double)luf[0], nmin_y = (double)luf[1], nmin_z = (double)luf[2];
    const double sz = (double)cubesize;
    if (nmin_x + sz < box->bmin[0] || nmin_x > box->bmax[0]) return false;
    if (nmin_y + sz < box->bmin[1] || nmin_y > box->bmax[1]) return false;
    if (nmin_z + sz < box->bmin[2] || nmin_z > box->bmax[2]) return false;
    return true;
}

/* ── Exact analytic ray vs Ball / Capsule / Cylinder / Compact Ledge ────── */

static bool sq_ray_vs_sphere_os(const double ro[3], const double rd[3], double r,
                                double max_d, double *out_t, double out_n[3])
{
    const double b = sq_dot3(ro, rd);
    const double c = sq_dot3(ro, ro) - r * r;
    if (c <= 0.0) return false; /* ray starts inside sphere */
    if (b > 0.0) return false;
    const double disc = b * b - c;
    if (disc < 0.0) return false;
    const double t = -b - sqrt(disc);
    if (t < 0.0 || t > max_d) return false;
    *out_t = t;
    const double inv = r > 1.0e-12 ? (1.0 / r) : 1.0;
    out_n[0] = (ro[0] + t * rd[0]) * inv;
    out_n[1] = (ro[1] + t * rd[1]) * inv;
    out_n[2] = (ro[2] + t * rd[2]) * inv;
    return true;
}

/* Shared clipped cylinder side-wall ray intersection (x^2 + z^2 = r^2, y in [-hh, hh]). */
static bool sq_ray_vs_cyl_side_os(const double ro[3], const double rd[3],
                                  double r, double hh, double max_d,
                                  double *out_t, double out_n[3])
{
    const double a = rd[0] * rd[0] + rd[2] * rd[2];
    if (a <= 1.0e-14) return false;
    const double b = ro[0] * rd[0] + ro[2] * rd[2];
    const double c = ro[0] * ro[0] + ro[2] * ro[2] - r * r;
    const double disc = b * b - a * c;
    if (disc < 0.0) return false;
    const double t = (-b - sqrt(disc)) / a;
    if (t < 0.0 || t > max_d) return false;
    const double y = ro[1] + t * rd[1];
    if (y < -hh || y > hh) return false;
    *out_t = t;
    const double inv = r > 1.0e-12 ? (1.0 / r) : 1.0;
    out_n[0] = (ro[0] + t * rd[0]) * inv;
    out_n[1] = 0.0;
    out_n[2] = (ro[2] + t * rd[2]) * inv;
    return true;
}

static bool sq_ray_vs_capsule_os(const double ro[3], const double rd[3],
                                 double r, double hh, double max_d,
                                 double *out_t, double out_n[3])
{
    /* Reject rays starting strictly inside the capsule (consistent with sphere/convex). */
    double cy = ro[1];
    if (cy < -hh) cy = -hh;
    if (cy >  hh) cy =  hh;
    const double idy = ro[1] - cy;
    if (ro[0] * ro[0] + idy * idy + ro[2] * ro[2] <= r * r) return false;

    bool hit = false;
    double best_t = max_d;
    double best_n[3] = { 0.0, 1.0, 0.0 };

    double st = best_t, sn[3];
    if (sq_ray_vs_cyl_side_os(ro, rd, r, hh, best_t, &st, sn)) {
        hit = true;
        best_t = st;
        best_n[0] = sn[0]; best_n[1] = sn[1]; best_n[2] = sn[2];
    }

    const double ys[2] = { -hh, hh };
    for (int i = 0; i < 2; ++i) {
        const double sro[3] = { ro[0], ro[1] - ys[i], ro[2] };
        double ct = best_t, cn[3];
        if (sq_ray_vs_sphere_os(sro, rd, r, best_t, &ct, cn)) {
            hit = true;
            best_t = ct;
            best_n[0] = cn[0]; best_n[1] = cn[1]; best_n[2] = cn[2];
        }
    }

    if (!hit) return false;
    *out_t = best_t;
    out_n[0] = best_n[0]; out_n[1] = best_n[1]; out_n[2] = best_n[2];
    return true;
}

static bool sq_ray_vs_cylinder_os(const double ro[3], const double rd[3],
                                  double r, double hh, double max_d,
                                  double *out_t, double out_n[3])
{
    /* Reject rays starting strictly inside the finite cylinder (never exit-hit far cap). */
    if (ro[0] * ro[0] + ro[2] * ro[2] <= r * r && fabs(ro[1]) <= hh) return false;

    bool hit = false;
    double best_t = max_d;
    double best_n[3] = { 0.0, 1.0, 0.0 };

    double st = best_t, sn[3];
    if (sq_ray_vs_cyl_side_os(ro, rd, r, hh, best_t, &st, sn)) {
        hit = true;
        best_t = st;
        best_n[0] = sn[0]; best_n[1] = sn[1]; best_n[2] = sn[2];
    }

    /* Front-facing flat endcaps y = -hh (requires rd[1] > 0) and y = +hh (requires rd[1] < 0) */
    if (fabs(rd[1]) > 1.0e-12) {
        const double caps[2] = { -hh, hh };
        for (int i = 0; i < 2; ++i) {
            const double ny = (i == 0) ? -1.0 : 1.0;
            if (rd[1] * ny >= 0.0) continue; /* back-face cull exit cap */
            const double t = (caps[i] - ro[1]) / rd[1];
            if (t >= 0.0 && t <= best_t) {
                const double hx = ro[0] + t * rd[0];
                const double hz = ro[2] + t * rd[2];
                if (hx * hx + hz * hz <= r * r + 1.0e-12) {
                    hit = true;
                    best_t = t;
                    best_n[0] = 0.0;
                    best_n[1] = ny;
                    best_n[2] = 0.0;
                }
            }
        }
    }

    if (!hit) return false;
    *out_t = best_t;
    out_n[0] = best_n[0]; out_n[1] = best_n[1]; out_n[2] = best_n[2];
    return true;
}

#if IVP_ENABLE_SOFTBODY
/* Ray vs arbitrary world-space capsule segment [a, b] with radius r (for Cosserat rods). */
static bool sq_ray_vs_world_capsule(const double ro[3], const double rd[3],
                                    const double a[3], const double b[3],
                                    double r, double max_d,
                                    double *out_t, double out_n[3])
{
    double mid[3], axis[3];
    for (int k = 0; k < 3; ++k) {
        mid[k] = 0.5 * (a[k] + b[k]);
        axis[k] = b[k] - a[k];
    }
    const double len = sq_len3(axis);
    if (len <= 1.0e-12) {
        const double sro[3] = { ro[0] - mid[0], ro[1] - mid[1], ro[2] - mid[2] };
        return sq_ray_vs_sphere_os(sro, rd, r, max_d, out_t, out_n);
    }
    const double hh = 0.5 * len;
    axis[0] /= len; axis[1] /= len; axis[2] /= len;

    double u[3], w[3];
    if (fabs(axis[0]) < 0.8) {
        const double ref[3] = { 1.0, 0.0, 0.0 };
        sq_cross3(axis, ref, u);
    } else {
        const double ref[3] = { 0.0, 1.0, 0.0 };
        sq_cross3(axis, ref, u);
    }
    if (!sq_norm3(u)) return false;
    sq_cross3(axis, u, w);

    const double rel[3] = { ro[0] - mid[0], ro[1] - mid[1], ro[2] - mid[2] };
    const double lro[3] = { sq_dot3(rel, u), sq_dot3(rel, axis), sq_dot3(rel, w) };
    const double lrd[3] = { sq_dot3(rd, u),  sq_dot3(rd, axis),  sq_dot3(rd, w) };
    double t = 0.0, ln[3];
    if (!sq_ray_vs_capsule_os(lro, lrd, r, hh, max_d, &t, ln)) return false;
    *out_t = t;
    for (int k = 0; k < 3; ++k) {
        out_n[k] = ln[0] * u[k] + ln[1] * axis[k] + ln[2] * w[k];
    }
    (void)sq_norm3(out_n);
    return true;
}
#endif

static bool sq_ray_vs_tri_os(const double ro[3], const double rd[3],
                             const double v0[3], const double v1[3], const double v2[3],
                             double max_d, bool double_sided,
                             double *out_t, double out_n[3])
{
    const double e1[3] = { v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2] };
    const double e2[3] = { v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2] };
    double h[3];
    sq_cross3(rd, e2, h);
    const double det = sq_dot3(e1, h);
    if (fabs(det) < 1.0e-14) return false;
    const double inv_det = 1.0 / det;
    const double s[3] = { ro[0] - v0[0], ro[1] - v0[1], ro[2] - v0[2] };
    const double u = sq_dot3(s, h) * inv_det;
    if (u < -1.0e-7 || u > 1.0 + 1.0e-7) return false;
    double q[3];
    sq_cross3(s, e1, q);
    const double v = sq_dot3(rd, q) * inv_det;
    if (v < -1.0e-7 || u + v > 1.0 + 1.0e-7) return false;
    const double t = sq_dot3(e2, q) * inv_det;
    if (t < 0.0 || t > max_d) return false;

    /* IVP compact triangle outward normal is e1 x e2 (standard right-handed CCW) */
    double n[3];
    sq_cross3(e1, e2, n);
    if (!sq_norm3(n)) return false;
    if (sq_dot3(n, rd) > 0.0) {
        if (!double_sided) return false;
        n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2];
    }
    *out_t = t;
    out_n[0] = n[0]; out_n[1] = n[1]; out_n[2] = n[2];
    return true;
}

/* ── Shared Object Bounding Sphere & Rigid/Softbody Read-Only Visitors ──── */

/* Compute an exact conservative world-space bounding sphere for `obj` at
 * `at_time` that handles arbitrary offset-CoM surfaces (e.g. voxel chunks in
 * [0, 16]^3 whose object origin differs from mass center). */
static void sq_obj_world_sphere_at(const ivp_object_t *obj,
                                   ivp_time_t at_time,
                                   const ivp_transform_r_t *pose_obj,
                                   double out_center_ws[3],
                                   double *out_radius)
{
    if (obj->type == IVP_OBJECT_BALL) {
        out_center_ws[0] = (double)pose_obj->pos.k[0];
        out_center_ws[1] = (double)pose_obj->pos.k[1];
        out_center_ws[2] = (double)pose_obj->pos.k[2];
        *out_radius = (double)obj->extra_radius + 0.05;
        return;
    }

    float ar = 0.0f, ahh = 0.0f, acr = 0.0f;
    const ivp_analytic_primitive_t akind = ivp_surman_get_analytic(obj->surman, &ar, &ahh, &acr);
    if (akind == IVP_ANALYTIC_CAPSULE || akind == IVP_ANALYTIC_CYLINDER) {
        const double extra_base = (akind == IVP_ANALYTIC_CAPSULE) ? (double)ar : (double)acr;
        const double extra_user = (double)obj->extra_radius > extra_base
                                      ? ((double)obj->extra_radius - extra_base)
                                      : 0.0;
        const double r = (double)ar + extra_user;
        const double hh = (double)ahh + (akind == IVP_ANALYTIC_CYLINDER ? extra_user : 0.0);
        out_center_ws[0] = (double)pose_obj->pos.k[0];
        out_center_ws[1] = (double)pose_obj->pos.k[1];
        out_center_ws[2] = (double)pose_obj->pos.k[2];
        *out_radius = (akind == IVP_ANALYTIC_CAPSULE)
                          ? (r + hh + 0.05)
                          : (sqrt(r * r + hh * hh) + 0.05);
        return;
    }

#if IVP_ENABLE_TERRAIN
    if (ivp_surman_is_mutable_tiles(obj->surman)) {
        double pmin[3], pmax[3];
        if (!ivp_surman_mutable_tiles_get_populated_bounds_os(obj->surman, pmin, pmax)) {
            out_center_ws[0] = (double)pose_obj->pos.k[0];
            out_center_ws[1] = (double)pose_obj->pos.k[1];
            out_center_ws[2] = (double)pose_obj->pos.k[2];
            *out_radius = -1.0; /* empty terrain never overlaps */
            return;
        }
        const double c_os[3] = {
            0.5 * (pmin[0] + pmax[0]),
            0.5 * (pmin[1] + pmax[1]),
            0.5 * (pmin[2] + pmax[2])
        };
        const double hx = 0.5 * (pmax[0] - pmin[0]);
        const double hy = 0.5 * (pmax[1] - pmin[1]);
        const double hz = 0.5 * (pmax[2] - pmin[2]);
        sq_xform_pt(pose_obj, c_os, out_center_ws);
        *out_radius = sqrt(hx * hx + hy * hy + hz * hz) + (double)obj->extra_radius + 0.05;
        return;
    }
#endif

    const ivp_compact_surface_t *surf = ivp_surman_get_polygon_surface(obj->surman);
    if (surf) {
        const ivp_compact_ledgetree_node_t *root = ivp_surface_get_ledgetree_root(surf);
        if (root) {
            const double c_os[3] = { (double)root->center[0], (double)root->center[1], (double)root->center[2] };
            sq_xform_pt(pose_obj, c_os, out_center_ws);
            *out_radius = (double)root->radius + (double)obj->extra_radius + 0.05;
            return;
        }
    }

    /* Fallback: core-centered upper_limit_radius around core AT position */
    ivp_transform_r_t core_at;
    ivp_core_calc_at_matrix_ref(obj->physical_core, at_time, &core_at);
    out_center_ws[0] = (double)core_at.pos.k[0];
    out_center_ws[1] = (double)core_at.pos.k[1];
    out_center_ws[2] = (double)core_at.pos.k[2];
    *out_radius = (double)obj->physical_core->upper_limit_radius + (double)obj->extra_radius + 0.05;
}

static bool sq_sphere_overlaps_aabb(const double c[3], double r,
                                    const double bmin[3], const double bmax[3])
{
    if (r < 0.0) return false;
    return c[0] + r >= bmin[0] && c[0] - r <= bmax[0] &&
           c[1] + r >= bmin[1] && c[1] - r <= bmax[1] &&
           c[2] + r >= bmin[2] && c[2] - r <= bmax[2];
}

typedef void (*sq_rigid_convex_fn)(void *ctx,
                                   const sq_convex_t *target,
                                   ivp_object_t *obj,
                                   const ivp_compact_ledge_t *ledge,
                                   const ivp_transform_r_t *pose);

typedef struct sq_part_visit {
    sq_rigid_convex_fn cb;
    void *ctx;
    ivp_object_t *obj;
    sq_convex_t *target;
} sq_part_visit_t;

static void sq_visit_part(void *opaque, const ivp_compact_ledge_t *ledge)
{
    sq_part_visit_t *v = opaque;
    if (ledge && ivp_sq_object_to_query_shape(v->obj, ledge, &v->target->shape)) {
        v->cb(v->ctx, v->target, v->obj, ledge, &v->target->pose);
    }
}

/* Unified rigid object convex-part dispatcher shared by shapecast_at and
 * collide_shape_at (eliminates duplicated Ball/Analytic/Ledge visit loops). */
static void sq_visit_rigid_convex_parts(ivp_object_t *obj,
                                        ivp_time_t at_time,
                                        const double query_bmin[3],
                                        const double query_bmax[3],
                                        sq_rigid_convex_fn cb,
                                        void *ctx)
{
    ivp_transform_r_t pose;
    ivp_object_calc_at_matrix(obj, at_time, &pose);

    double sc[3], sr = 0.0;
    sq_obj_world_sphere_at(obj, at_time, &pose, sc, &sr);
    if (!sq_sphere_overlaps_aabb(sc, sr, query_bmin, query_bmax)) return;

    sq_convex_t target;
    memset(&target, 0, sizeof(target));
    target.pose = pose;

    if (obj->type == IVP_OBJECT_BALL || ivp_surman_is_analytic(obj->surman)) {
        if (ivp_sq_object_to_query_shape(obj, NULL, &target.shape)) {
            cb(ctx, &target, obj, NULL, &pose);
        }
        return;
    }

    double omin[3], omax[3];
    sq_world_aabb_to_os(&pose, query_bmin, query_bmax, omin, omax);
    for (int k = 0; k < 3; ++k) {
        omin[k] -= (double)obj->extra_radius + 0.01;
        omax[k] += (double)obj->extra_radius + 0.01;
    }
    sq_part_visit_t visit = { cb, ctx, obj, &target };
    sq_visit_ledges_in_aabb_os(obj->surman, omin, omax, sq_visit_part, &visit);
}

#if IVP_ENABLE_SOFTBODY || IVP_ENABLE_CHARACTER
static bool sq_aabb_overlaps(const double amin[3], const double amax[3],
                             const double bmin[3], const double bmax[3])
{
    return amax[0] >= bmin[0] && amin[0] <= bmax[0] &&
           amax[1] >= bmin[1] && amin[1] <= bmax[1] &&
           amax[2] >= bmin[2] && amin[2] <= bmax[2];
}
#endif

#if IVP_ENABLE_SOFTBODY

/* Strictly read-only AT interpolation helpers (ZERO mutation of softbody arena
 * caches or dqbvh, preserving const, thread safety, and CoW snapshot identity). */
static bool sq_soft_live_substep(const ivp_environment_t *env, const ivp_spatial_filter_t *filter)
{
    return filter && (filter->flags & IVP_SPATIAL_INTERNAL_LIVE_SUBSTEP) != 0u &&
           env->pl && env->pl->in_psi;
}

static double sq_soft_eval_alpha(const ivp_environment_t *env,
                                 ivp_time_t at_time,
                                 const ivp_spatial_filter_t *filter)
{
    if (sq_soft_live_substep(env, filter)) return 1.0;
    const ivp_time_t t0 = env->pl->time_of_last_psi;
    const double dt = ivp_env_get_delta_psi_time(env);
    double alpha = dt > 1.0e-12 ? (ivp_time_diff(at_time, t0) / dt) : 1.0;
    if (alpha < 0.0) alpha = 0.0;
    if (alpha > 1.0) alpha = 1.0;
    return alpha;
}

static bool sq_soft_passes_filter(const ivp_softbody_inst_t *sb,
                                  const ivp_spatial_filter_t *filter)
{
    if (!sb || !sb->alive) return false;
    if ((sb->layer_mask & filter->layer_mask) == 0u) return false;
    if (filter->collision_group != 0 && sb->collision_group == filter->collision_group) return false;
    if (ivp_softbody_handle_is_valid(filter->ignore_softbody) &&
        sb->slot == filter->ignore_softbody.slot &&
        sb->generation == filter->ignore_softbody.generation) {
        return false;
    }
    return true;
}

static bool sq_soft_use_anchor_poses(const ivp_environment_t *env, const ivp_spatial_filter_t *filter,
                                     const ivp_softbody_inst_t *sb)
{
    /* The bus has solved even hard anchors at the live substep. Rebuilding
     * them from the rigid AT pose would move them back to PSI start. */
    if (sq_soft_live_substep(env, filter)) return false;
    const ivp_soft_system_t *sys = env->pl->soft_system;
    for (uint32_t ai = 0u; ai < sys->anchor_cap; ++ai) {
        const ivp_soft_anchor_t *anc = &sys->anchors[ai];
        if (anc->alive && anc->soft_slot == sb->slot && anc->soft_gen == sb->generation &&
            anc->compliance <= IVP_REAL(1.0e-6) && anc->rigid_obj && anc->rigid_obj->physical_core) {
            return true;
        }
    }
    return false;
}

static void sq_soft_node_pos_at(const ivp_soft_system_t *sys,
                                const ivp_softbody_inst_t *sb,
                                uint32_t ni,
                                ivp_time_t at_time,
                                double alpha,
                                bool has_hard_anchors,
                                double out_p[3])
{
    if (has_hard_anchors) {
        for (uint32_t ai = 0u; ai < sys->anchor_cap; ++ai) {
            const ivp_soft_anchor_t *anc = &sys->anchors[ai];
            if (!anc->alive || anc->soft_slot != sb->slot || anc->soft_gen != sb->generation ||
                anc->node_index != ni || anc->compliance > IVP_REAL(1.0e-6) ||
                !anc->rigid_obj || !anc->rigid_obj->physical_core) {
                continue;
            }
            ivp_transform_r_t m_core_at;
            ivp_core_calc_at_matrix_ref(anc->rigid_obj->physical_core, at_time, &m_core_at);
            ivp_vec3r_t p_cs, p_at;
            ivp_soft_object_point_to_core_space(anc->rigid_obj, &anc->anchor_pos_os, &p_cs);
            ivp_transform_point(&p_at, &m_core_at, &p_cs);
            out_p[0] = (double)p_at.k[0];
            out_p[1] = (double)p_at.k[1];
            out_p[2] = (double)p_at.k[2];
            return;
        }
    }
    const double one_m_a = 1.0 - alpha;
    out_p[0] = one_m_a * (double)sb->nodes.last_psi_x[ni] + alpha * (double)sb->nodes.pos_x[ni];
    out_p[1] = one_m_a * (double)sb->nodes.last_psi_y[ni] + alpha * (double)sb->nodes.pos_y[ni];
    out_p[2] = one_m_a * (double)sb->nodes.last_psi_z[ni] + alpha * (double)sb->nodes.pos_z[ni];
}

static void sq_soft_aabb_at(const ivp_soft_system_t *sys,
                            const ivp_softbody_inst_t *sb,
                            ivp_time_t at_time,
                            double alpha,
                            bool has_hard_anchors,
                            double out_min[3],
                            double out_max[3])
{
    const double pad = (double)sb->material.thickness;
    out_min[0] = out_min[1] = out_min[2] = DBL_MAX;
    out_max[0] = out_max[1] = out_max[2] = -DBL_MAX;
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        double p[3];
        sq_soft_node_pos_at(sys, sb, i, at_time, alpha, has_hard_anchors, p);
        for (int k = 0; k < 3; ++k) {
            if (p[k] - pad < out_min[k]) out_min[k] = p[k] - pad;
            if (p[k] + pad > out_max[k]) out_max[k] = p[k] + pad;
        }
    }
}

#endif /* IVP_ENABLE_SOFTBODY */

#if IVP_ENABLE_CHARACTER
static bool sq_char_passes_filter(const ivp_char_inst_t *inst,
                                  const ivp_spatial_filter_t *filter)
{
    if (!inst || !inst->num.alive || !inst->num.active) return false;
    if ((inst->num.layer_mask & filter->layer_mask) == 0u) return false;
    if (filter->collision_group != 0 && inst->num.collision_group == filter->collision_group) {
        return false;
    }
    if (ivp_character_handle_is_valid(filter->ignore_character) &&
        inst->num.slot == filter->ignore_character.slot &&
        inst->num.generation == filter->ignore_character.generation) {
        return false;
    }
    return true;
}
#endif

/* ── Environment AT Raycast ─────────────────────────────────────────────── */

typedef struct sq_ray_ctx {
    sq_ov_box_t                 box;
    ivp_time_t                  at_time;
    double                      ro[3];
    double                      rd[3];
    double                      max_d;
    const ivp_spatial_filter_t *filter;
    bool                        has_hit;
    ivp_shapecast_hit_t         best;
#if IVP_ENABLE_SOFTBODY
    uint64_t                    soft_seq;
    double                      soft_toi, soft_pen;
#endif
} sq_ray_ctx_t;

/* Products with an infinite distance are NaN. This is farther than any world reaches. */
static double sq_finite_distance(ivp_real_t distance)
{
    return ivp_is_finite_double((double)distance) ? (double)distance : 1.0e15;
}

static bool sq_ray_obj_filter(void *opaque, ivp_object_t *obj)
{
    const sq_ray_ctx_t *ctx = (const sq_ray_ctx_t *)opaque;
    return sq_object_passes_filter(obj, ctx->filter);
}

static void sq_ray_record_rigid(sq_ray_ctx_t *ctx,
                                ivp_object_t *obj,
                                const ivp_compact_ledge_t *ledge,
                                double dist,
                                const double pt_ws[3],
                                const double n_ws[3])
{
    ctx->has_hit = true;
    memset(&ctx->best, 0, sizeof(ctx->best));
    ctx->best.target = IVP_SPATIAL_HIT_RIGID;
    ctx->best.distance = (ivp_real_t)dist;
    ctx->best.toi = ctx->max_d > 0.0 ? (ivp_real_t)(dist / ctx->max_d) : IVP_REAL(0.0);
    ctx->best.hit_point_ws = ivp_vec3r((ivp_real_t)pt_ws[0], (ivp_real_t)pt_ws[1], (ivp_real_t)pt_ws[2]);
    ctx->best.hit_normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
    ctx->best.rigid_object = obj;
    ctx->best.rigid_ledge = ledge;
}

static void sq_ray_test_ledge(sq_ray_ctx_t *ctx,
                              ivp_object_t *obj,
                              const ivp_transform_r_t *pose,
                              const double ro_os[3],
                              const double rd_os[3],
                              bool has_extra,
                              const ivp_compact_ledge_t *ledge)
{
    const double lim = ctx->has_hit ? (double)ctx->best.distance : ctx->max_d;

    if (has_extra) {
        sq_convex_t pt_a, target_b;
        memset(&pt_a, 0, sizeof(pt_a));
        memset(&target_b, 0, sizeof(target_b));
        pt_a.shape = ivp_query_shape_sphere(IVP_REAL(0.0));
        ivp_transform_identity(&pt_a.pose);
        pt_a.pose.pos = ivp_vec3r((ivp_real_t)ctx->ro[0], (ivp_real_t)ctx->ro[1], (ivp_real_t)ctx->ro[2]);
        target_b.shape = ivp_query_shape_ledge(ledge, (ivp_real_t)obj->extra_radius);
        target_b.pose = *pose;
        const double delta[3] = { ctx->rd[0] * lim, ctx->rd[1] * lim, ctx->rd[2] * lim };
        double toi = 1.0, pt_ws[3], n_ws[3], pen = 0.0;
        bool init_ov = false;
        if (sq_gjk_shapecast_internal(&pt_a, delta, &target_b, &toi, pt_ws, n_ws, &init_ov, &pen) &&
            !init_ov) {
            const double dist = toi * lim;
            if (!ctx->has_hit || dist < (double)ctx->best.distance) {
                sq_apply_weld_to_hit(obj, ledge, pose, pt_ws, n_ws);
                sq_ray_record_rigid(ctx, obj, ledge, dist, pt_ws, n_ws);
            }
        }
        return;
    }

    const int nt = ivp_ledge_get_n_triangles(ledge);
    const ivp_compact_triangle_t *ft = ivp_ledge_get_first_triangle(ledge);
    const ivp_edge_weld_t *weld = (obj && obj->surman && nt > 0)
                                      ? ivp_surman_get_edge_weld_for_edge(obj->surman, &ft[0].edges[0])
                                      : NULL;
    const bool is_flat = (nt == 2);
    const int tri_end = is_flat ? 1 : nt;
    for (int ti = 0; ti < tri_end; ++ti) {
        const ivp_compact_poly_point_t *q0 = ivp_edge_get_start_point(&ft[ti].edges[0], ledge);
        const ivp_compact_poly_point_t *q1 = ivp_edge_get_start_point(&ft[ti].edges[1], ledge);
        const ivp_compact_poly_point_t *q2 = ivp_edge_get_start_point(&ft[ti].edges[2], ledge);
        const double v0[3] = { (double)q0->k[0], (double)q0->k[1], (double)q0->k[2] };
        const double v1[3] = { (double)q1->k[0], (double)q1->k[1], (double)q1->k[2] };
        const double v2[3] = { (double)q2->k[0], (double)q2->k[1], (double)q2->k[2] };
        double t = 0.0, n_os[3];
        const double best_now = ctx->has_hit ? (double)ctx->best.distance : ctx->max_d;
        if (sq_ray_vs_tri_os(ro_os, rd_os, v0, v1, v2, best_now, is_flat, &t, n_os)) {
            if (weld && !is_flat) {
                const float hit_os_f[3] = {
                    (float)(ro_os[0] + t * rd_os[0]),
                    (float)(ro_os[1] + t * rd_os[1]),
                    (float)(ro_os[2] + t * rd_os[2])
                };
                const float n_os_f[3] = { (float)n_os[0], (float)n_os[1], (float)n_os[2] };
                float clamped_os[3];
                if (ivp_edge_weld_clamp_face_normal(weld, &ft[ti].edges[0], hit_os_f, n_os_f, clamped_os)) {
                    const float dot_c = n_os_f[0] * clamped_os[0] +
                                        n_os_f[1] * clamped_os[1] +
                                        n_os_f[2] * clamped_os[2];
                    if (dot_c < 0.999f) continue; /* occluded internal seam wall */
                }
            }
            double n_ws[3];
            sq_xform_vec(pose, n_os, n_ws);
            (void)sq_norm3(n_ws);
            const double pt[3] = {
                ctx->ro[0] + t * ctx->rd[0],
                ctx->ro[1] + t * ctx->rd[1],
                ctx->ro[2] + t * ctx->rd[2]
            };
            sq_ray_record_rigid(ctx, obj, ledge, t, pt, n_ws);
        }
    }
}

typedef struct sq_ray_tile_ctx {
    sq_ray_ctx_t            *ray_ctx;
    ivp_object_t            *obj;
    const ivp_transform_r_t *pose;
    const double            *ro_os;
    const double            *rd_os;
    bool                     has_extra;
} sq_ray_tile_ctx_t;

static void sq_ray_visit_ledge(void *opaque, const ivp_compact_ledge_t *ledge)
{
    sq_ray_tile_ctx_t *v = opaque;
    if (ledge) sq_ray_test_ledge(v->ray_ctx, v->obj, v->pose, v->ro_os, v->rd_os, v->has_extra, ledge);
}

#if IVP_ENABLE_TERRAIN

static void sq_ray_visit_mutable_tile(void *opaque, const ivp_terrain_tile_asset_t *tile)
{
    sq_ray_tile_ctx_t *tctx = (sq_ray_tile_ctx_t *)opaque;
    const ivp_compact_surface_t *surf = ivp_terrain_tile_surface(tile);
    if (!surf) return;
    const ivp_compact_ledgetree_node_t *root = ivp_surface_get_ledgetree_root(surf);
    if (!root) return;

    const double step = (double)IVP_COMPACT_BOUNDINGBOX_STEP_SIZE;
    const ivp_compact_ledgetree_node_t *stack[128];
    uint32_t sp = 0u;
    stack[sp++] = root;
    while (sp > 0u) {
        const ivp_compact_ledgetree_node_t *node = stack[--sp];
        const double lim = tctx->ray_ctx->has_hit
                               ? (double)tctx->ray_ctx->best.distance
                               : tctx->ray_ctx->max_d;
        const double work2 = step * (double)node->radius;
        const double ex = (double)node->box_sizes[0] * work2;
        const double ey = (double)node->box_sizes[1] * work2;
        const double ez = (double)node->box_sizes[2] * work2;
        const double bmin[3] = { (double)node->center[0] - ex,
                                 (double)node->center[1] - ey,
                                 (double)node->center[2] - ez };
        const double bmax[3] = { (double)node->center[0] + ex,
                                 (double)node->center[1] + ey,
                                 (double)node->center[2] + ez };
        if (!ivp_ray_hits_aabb_os(tctx->ro_os, tctx->rd_os, lim, bmin, bmax)) continue;

        if (ivp_ledgetree_is_terminal(node)) {
            sq_ray_test_ledge(tctx->ray_ctx, tctx->obj, tctx->pose,
                              tctx->ro_os, tctx->rd_os, false,
                              ivp_ledgetree_get_compact_ledge(node));
            continue;
        }
        if (sp + 2u <= 128u) {
            stack[sp++] = ivp_ledgetree_right_son(node);
            stack[sp++] = ivp_ledgetree_left_son(node);
        }
    }
}
#endif /* IVP_ENABLE_TERRAIN */

static void sq_ray_visit_obj(void *opaque, ivp_object_t *obj)
{
    sq_ray_ctx_t *ctx = (sq_ray_ctx_t *)opaque;
    ivp_transform_r_t pose;
    ivp_object_calc_at_matrix(obj, ctx->at_time, &pose);

    double ro_os[3], rd_os[3];
    sq_inv_xform_pt(&pose, ctx->ro, ro_os);
    sq_inv_xform_vec(&pose, ctx->rd, rd_os);

    const double cur_max = ctx->has_hit ? (double)ctx->best.distance : ctx->max_d;

    if (obj->type == IVP_OBJECT_BALL) {
        double t = 0.0, n_os[3];
        if (sq_ray_vs_sphere_os(ro_os, rd_os, (double)obj->extra_radius, cur_max, &t, n_os)) {
            double n_ws[3];
            sq_xform_vec(&pose, n_os, n_ws);
            (void)sq_norm3(n_ws);
            const double pt[3] = {
                ctx->ro[0] + t * ctx->rd[0],
                ctx->ro[1] + t * ctx->rd[1],
                ctx->ro[2] + t * ctx->rd[2]
            };
            sq_ray_record_rigid(ctx, obj, NULL, t, pt, n_ws);
        }
        return;
    }

    if (ivp_surman_is_analytic(obj->surman)) {
        ivp_query_shape_t qshape;
        if (!ivp_sq_object_to_query_shape(obj, NULL, &qshape)) return;
        if (qshape.kind == IVP_QUERY_CYLINDER && (double)qshape.convex_radius > 1.0e-5) {
            /* Rounded cylinder: exact GJK-RayCast of point-sphere(0) against rounded cylinder */
            sq_convex_t pt_a, target_b;
            memset(&pt_a, 0, sizeof(pt_a));
            memset(&target_b, 0, sizeof(target_b));
            pt_a.shape = ivp_query_shape_sphere(IVP_REAL(0.0));
            ivp_transform_identity(&pt_a.pose);
            pt_a.pose.pos = ivp_vec3r((ivp_real_t)ctx->ro[0], (ivp_real_t)ctx->ro[1], (ivp_real_t)ctx->ro[2]);
            target_b.shape = qshape;
            target_b.pose = pose;
            const double delta[3] = { ctx->rd[0] * cur_max, ctx->rd[1] * cur_max, ctx->rd[2] * cur_max };
            double toi = 1.0, pt_ws[3], n_ws[3], pen = 0.0;
            bool init_ov = false;
            if (sq_gjk_shapecast_internal(&pt_a, delta, &target_b, &toi, pt_ws, n_ws, &init_ov, &pen) &&
                !init_ov) {
                const double dist = toi * cur_max;
                if (!ctx->has_hit || dist < (double)ctx->best.distance) {
                    sq_ray_record_rigid(ctx, obj, NULL, dist, pt_ws, n_ws);
                }
            }
            return;
        }
        double t = 0.0, n_os[3];
        const bool ok = (qshape.kind == IVP_QUERY_CAPSULE)
                            ? sq_ray_vs_capsule_os(ro_os, rd_os, (double)qshape.radius,
                                                   (double)qshape.half_height, cur_max, &t, n_os)
                            : sq_ray_vs_cylinder_os(ro_os, rd_os, (double)qshape.radius,
                                                    (double)qshape.half_height, cur_max, &t, n_os);
        if (ok) {
            double n_ws[3];
            sq_xform_vec(&pose, n_os, n_ws);
            (void)sq_norm3(n_ws);
            const double pt[3] = {
                ctx->ro[0] + t * ctx->rd[0],
                ctx->ro[1] + t * ctx->rd[1],
                ctx->ro[2] + t * ctx->rd[2]
            };
            sq_ray_record_rigid(ctx, obj, NULL, t, pt, n_ws);
        }
        return;
    }

    const bool has_extra = obj->extra_radius > 1.0e-5f;
    sq_ray_tile_ctx_t tctx = { ctx, obj, &pose, ro_os, rd_os, has_extra };

#if IVP_ENABLE_TERRAIN
    /* Mutable tiled terrain: direct 4-way Tile QBVH ray-slab traversal for long diagonal rays. */
    if (!has_extra && ivp_surman_is_mutable_tiles(obj->surman)) {
        ivp_surman_mutable_tiles_visit_ray_os(obj->surman, ro_os, rd_os, cur_max,
                                              sq_ray_visit_mutable_tile, &tctx);
        return;
    }
#endif

    /* Polygon / Trimesh: collect candidate ledges intersecting ray AABB in OS */
    double rmin_os[3], rmax_os[3];
    for (int k = 0; k < 3; ++k) {
        const double e0 = ro_os[k];
        const double e1 = ro_os[k] + rd_os[k] * cur_max;
        const double pad = (double)obj->extra_radius + 0.01;
        rmin_os[k] = (e0 < e1 ? e0 : e1) - pad;
        rmax_os[k] = (e0 > e1 ? e0 : e1) + pad;
    }
    sq_visit_ledges_in_aabb_os(obj->surman, rmin_os, rmax_os, sq_ray_visit_ledge, &tctx);
}

bool ivp_environment_raycast_at(const struct ivp_environment *env,
                                ivp_time_t at_time,
                                const ivp_vec3r_t *start_ws,
                                const ivp_vec3r_t *dir_unit_ws,
                                ivp_real_t max_distance,
                                const ivp_spatial_filter_t *in_filter,
                                ivp_shapecast_hit_t *out_hit)
{
    if (!env || !start_ws || !dir_unit_ws || !ivp_is_finite_double((double)at_time) ||
        !sq_finite_vec(start_ws) || !(max_distance > IVP_REAL(0.0))) {
        return false;
    }
    ivp_spatial_filter_t filter;
    if (in_filter) filter = *in_filter;
    else ivp_spatial_filter_init(&filter);

    sq_ray_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.at_time = at_time;
    ctx.ro[0] = (double)start_ws->k[0];
    ctx.ro[1] = (double)start_ws->k[1];
    ctx.ro[2] = (double)start_ws->k[2];
    ctx.rd[0] = (double)dir_unit_ws->k[0];
    ctx.rd[1] = (double)dir_unit_ws->k[1];
    ctx.rd[2] = (double)dir_unit_ws->k[2];
    if (!sq_norm3(ctx.rd)) return false;
    ctx.max_d = sq_finite_distance(max_distance);
    ctx.filter = &filter;

    for (int k = 0; k < 3; ++k) {
        const double p1 = ctx.ro[k] + ctx.rd[k] * ctx.max_d;
        ctx.box.bmin[k] = (ctx.ro[k] < p1 ? ctx.ro[k] : p1) - 0.5;
        ctx.box.bmax[k] = (ctx.ro[k] > p1 ? ctx.ro[k] : p1) + 0.5;
    }

    if ((filter.flags & (IVP_SPATIAL_INCLUDE_RIGID_DYNAMIC |
                         IVP_SPATIAL_INCLUDE_RIGID_STATIC |
                         IVP_SPATIAL_INCLUDE_PHANTOMS)) != 0u &&
        env->pl && env->pl->ov_tree.root) {
        ctx.box.tree = &env->pl->ov_tree;
        ivp_ov_query_visit_objects(&env->pl->ov_tree, env->pl->ov_tree.root,
                                   IVP_OV_QUERY_FORWARD,
                                   sq_ov_node_overlap, sq_ray_obj_filter,
                                   sq_ray_visit_obj, &ctx);
    }

#if IVP_ENABLE_SOFTBODY
    if ((filter.flags & IVP_SPATIAL_INCLUDE_SOFTBODIES) != 0u &&
        env->pl && env->pl->soft_system && env->pl->soft_system->body_count > 0u) {
        const ivp_soft_system_t *sys = env->pl->soft_system;
        const double alpha = sq_soft_eval_alpha(env, at_time, &filter);
        uint64_t best_seq = UINT64_MAX;

        for (uint32_t s = 0u; s < sys->body_cap; ++s) {
            const ivp_softbody_inst_t *sb = &sys->bodies[s];
            if (!sq_soft_passes_filter(sb, &filter)) continue;
            const bool has_anc = sq_soft_use_anchor_poses(env, &filter, sb);
            double smin[3], smax[3];
            sq_soft_aabb_at(sys, sb, at_time, alpha, has_anc, smin, smax);
            if (!sq_aabb_overlaps(smin, smax, ctx.box.bmin, ctx.box.bmax)) continue;

            const ivp_softbody_handle_t sh = { sb->slot, sb->generation };
            if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
                const double r = (double)sb->material.thickness > 1.0e-4
                                     ? (double)sb->material.thickness
                                     : 1.0e-4;
                for (uint32_t e = 0u; e < sb->mesh->edge_count; ++e) {
                    if (!sb->rod_edge_alive[e]) continue;
                    const uint32_t a_i = sb->mesh->edge_indices[(size_t)e * 2u + 0u];
                    const uint32_t b_i = sb->mesh->edge_indices[(size_t)e * 2u + 1u];
                    double pa[3], pb[3];
                    sq_soft_node_pos_at(sys, sb, a_i, at_time, alpha, has_anc, pa);
                    sq_soft_node_pos_at(sys, sb, b_i, at_time, alpha, has_anc, pb);
                    const double lim = ctx.has_hit ? (double)ctx.best.distance : ctx.max_d;
                    double t = 0.0, n_ws[3];
                    if (sq_ray_vs_world_capsule(ctx.ro, ctx.rd, pa, pb, r, lim, &t, n_ws)) {
                        const bool closer = (!ctx.has_hit || t < (double)ctx.best.distance - 1.0e-7);
                        const bool tie_win = (ctx.has_hit &&
                                              ctx.best.target == IVP_SPATIAL_HIT_SOFTBODY &&
                                              fabs(t - (double)ctx.best.distance) <= 1.0e-7 &&
                                              sb->create_seq < best_seq);
                        if (closer || tie_win) {
                            ctx.has_hit = true;
                            best_seq = sb->create_seq;
                            memset(&ctx.best, 0, sizeof(ctx.best));
                            ctx.best.target = IVP_SPATIAL_HIT_SOFTBODY;
                            ctx.best.distance = (ivp_real_t)t;
                            ctx.best.toi = (ivp_real_t)(t / ctx.max_d);
                            ctx.best.hit_point_ws = ivp_vec3r(
                                (ivp_real_t)(ctx.ro[0] + t * ctx.rd[0]),
                                (ivp_real_t)(ctx.ro[1] + t * ctx.rd[1]),
                                (ivp_real_t)(ctx.ro[2] + t * ctx.rd[2]));
                            ctx.best.hit_normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
                            ctx.best.soft_handle = sh;
                            ctx.best.element_index = e;
                        }
                    }
                }
            } else {
                for (uint32_t t_i = 0u; t_i < sb->active_tri_count; ++t_i) {
                    const uint32_t v0 = sb->tri_nodes[(size_t)t_i * 3u + 0u];
                    const uint32_t v1 = sb->tri_nodes[(size_t)t_i * 3u + 1u];
                    const uint32_t v2 = sb->tri_nodes[(size_t)t_i * 3u + 2u];
                    if (v0 == v1 || v1 == v2 || v0 == v2) continue;
                    double p0[3], p1[3], p2[3];
                    sq_soft_node_pos_at(sys, sb, v0, at_time, alpha, has_anc, p0);
                    sq_soft_node_pos_at(sys, sb, v1, at_time, alpha, has_anc, p1);
                    sq_soft_node_pos_at(sys, sb, v2, at_time, alpha, has_anc, p2);
                    const double lim = ctx.has_hit ? (double)ctx.best.distance : ctx.max_d;
                    double dist = 0.0, n_ws[3];
                    if (sq_ray_vs_tri_os(ctx.ro, ctx.rd, p0, p1, p2, lim, true, &dist, n_ws)) {
                        const bool closer = (!ctx.has_hit || dist < (double)ctx.best.distance - 1.0e-7);
                        const bool tie_win = (ctx.has_hit &&
                                              ctx.best.target == IVP_SPATIAL_HIT_SOFTBODY &&
                                              fabs(dist - (double)ctx.best.distance) <= 1.0e-7 &&
                                              sb->create_seq < best_seq);
                        if (closer || tie_win) {
                            ctx.has_hit = true;
                            best_seq = sb->create_seq;
                            memset(&ctx.best, 0, sizeof(ctx.best));
                            ctx.best.target = IVP_SPATIAL_HIT_SOFTBODY;
                            ctx.best.distance = (ivp_real_t)dist;
                            ctx.best.toi = (ivp_real_t)(dist / ctx.max_d);
                            ctx.best.hit_point_ws = ivp_vec3r(
                                (ivp_real_t)(ctx.ro[0] + dist * ctx.rd[0]),
                                (ivp_real_t)(ctx.ro[1] + dist * ctx.rd[1]),
                                (ivp_real_t)(ctx.ro[2] + dist * ctx.rd[2]));
                            ctx.best.hit_normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
                            ctx.best.soft_handle = sh;
                            ctx.best.element_index = t_i;
                        }
                    }
                }
            }
        }
    }
#endif

#if IVP_ENABLE_CHARACTER
    if ((filter.flags & IVP_SPATIAL_INCLUDE_CHARACTERS) != 0u &&
        env->pl && env->pl->char_system && env->pl->char_system->count > 0u) {
        const ivp_char_system_t *csys = env->pl->char_system;
        const bool live = ((filter.flags & IVP_SPATIAL_INTERNAL_LIVE_SUBSTEP) != 0u);
        for (uint32_t ci = csys->first_live; ci != UINT32_MAX; ci = csys->chars[ci].num.next_live) {
            const ivp_char_inst_t *ch = &csys->chars[ci];
            if (!sq_char_passes_filter(ch, &filter)) continue;
            ivp_transform_r_t cpose;
            double cr = 0.0, chh = 0.0, cmin[3], cmax[3];
            if (!ivp_char_eval_capsule_at(env, ci, at_time, live,
                                          &cpose, &cr, &chh, cmin, cmax)) {
                continue;
            }
            if (!sq_aabb_overlaps(cmin, cmax, ctx.box.bmin, ctx.box.bmax)) continue;
            double ro_os[3], rd_os[3];
            sq_inv_xform_pt(&cpose, ctx.ro, ro_os);
            sq_inv_xform_vec(&cpose, ctx.rd, rd_os);
            const double lim = ctx.has_hit ? (double)ctx.best.distance : ctx.max_d;
            double t = 0.0, n_os[3];
            if (sq_ray_vs_capsule_os(ro_os, rd_os, cr, chh, lim, &t, n_os)) {
                if (!ctx.has_hit || t < (double)ctx.best.distance - 1.0e-7) {
                    double n_ws[3];
                    sq_xform_vec(&cpose, n_os, n_ws);
                    (void)sq_norm3(n_ws);
                    ctx.has_hit = true;
                    memset(&ctx.best, 0, sizeof(ctx.best));
                    ctx.best.target = IVP_SPATIAL_HIT_CHARACTER;
                    ctx.best.distance = (ivp_real_t)t;
                    ctx.best.toi = (ivp_real_t)(t / ctx.max_d);
                    ctx.best.hit_point_ws = ivp_vec3r(
                        (ivp_real_t)(ctx.ro[0] + t * ctx.rd[0]),
                        (ivp_real_t)(ctx.ro[1] + t * ctx.rd[1]),
                        (ivp_real_t)(ctx.ro[2] + t * ctx.rd[2]));
                    ctx.best.hit_normal_ws = ivp_vec3r(
                        (ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
                    ctx.best.char_handle.slot = ch->num.slot;
                    ctx.best.char_handle.generation = ch->num.generation;
                }
            }
        }
    }
#endif

    if (ctx.has_hit && out_hit) *out_hit = ctx.best;
    return ctx.has_hit;
}

/* ── Environment AT Shapecast (Linear Sweep) ────────────────────────────── */

typedef struct sq_sweep_ctx {
    sq_ov_box_t                 box;
    ivp_time_t                  at_time;
    sq_convex_t                 query;
    double                      delta[3];
    double                      max_d;
    const ivp_spatial_filter_t *filter;
    bool                        has_hit;
    ivp_shapecast_hit_t         best;
#if IVP_ENABLE_SOFTBODY
    uint64_t                    soft_seq;
    double                      soft_toi, soft_pen;
#endif
} sq_sweep_ctx_t;

static bool sq_sweep_obj_filter(void *opaque, ivp_object_t *obj)
{
    const sq_sweep_ctx_t *ctx = (const sq_sweep_ctx_t *)opaque;
    return sq_object_passes_filter(obj, ctx->filter);
}

static void sq_sweep_test_convex(void *opaque,
                                 const sq_convex_t *target,
                                 ivp_object_t *obj,
                                 const ivp_compact_ledge_t *ledge,
                                 const ivp_transform_r_t *obj_pose)
{
    sq_sweep_ctx_t *ctx = (sq_sweep_ctx_t *)opaque;
    double toi = 1.0, pt_ws[3], n_ws[3], pen = 0.0;
    bool init_ov = false;
    if (!sq_gjk_shapecast_internal(&ctx->query, ctx->delta, target,
                                   &toi, pt_ws, n_ws, &init_ov, &pen)) {
        return;
    }
    if (!ctx->has_hit || toi < (double)ctx->best.toi ||
        (init_ov && ctx->best.initially_overlapping && pen > (double)ctx->best.penetration_depth)) {
        if (obj && ledge && obj_pose) {
            sq_apply_weld_to_hit(obj, ledge, obj_pose, pt_ws, n_ws);
        }
        ctx->has_hit = true;
        memset(&ctx->best, 0, sizeof(ctx->best));
        ctx->best.target = IVP_SPATIAL_HIT_RIGID;
        ctx->best.toi = (ivp_real_t)toi;
        ctx->best.distance = (ivp_real_t)(toi * ctx->max_d);
        ctx->best.hit_point_ws = ivp_vec3r((ivp_real_t)pt_ws[0], (ivp_real_t)pt_ws[1], (ivp_real_t)pt_ws[2]);
        ctx->best.hit_normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
        ctx->best.initially_overlapping = init_ov;
        ctx->best.penetration_depth = (ivp_real_t)pen;
        ctx->best.rigid_object = obj;
        ctx->best.rigid_ledge = ledge;
    }
}

static void sq_sweep_visit_obj(void *opaque, ivp_object_t *obj)
{
    sq_sweep_ctx_t *ctx = (sq_sweep_ctx_t *)opaque;
    sq_visit_rigid_convex_parts(obj, ctx->at_time, ctx->box.bmin, ctx->box.bmax,
                                sq_sweep_test_convex, ctx);
}

#if IVP_ENABLE_SOFTBODY
static void sq_sweep_test_soft_elem(sq_sweep_ctx_t *ctx,
                                    const sq_convex_t *elem,
                                    ivp_softbody_handle_t sh,
                                    uint64_t seq, uint32_t elem_idx)
{
    double emin[3], emax[3];
    sq_convex_bounds_ws(elem, emin, emax);
    if (!sq_aabb_overlaps(emin, emax, ctx->box.bmin, ctx->box.bmax)) return;

    double toi = 1.0, pt_ws[3], n_ws[3], pen = 0.0;
    bool init_ov = false;
    if (!sq_gjk_shapecast_internal(&ctx->query, ctx->delta, elem,
                                   &toi, pt_ws, n_ws, &init_ov, &pen)) {
        return;
    }
    /* Compare unrounded sweep results before using creation order to
     * break soft-body ties. The slot number depends on past removals. */
    const bool soft = ctx->has_hit && ctx->best.target == IVP_SPATIAL_HIT_SOFTBODY;
    const double prev_toi = soft ? ctx->soft_toi : (double)ctx->best.toi;
    const double prev_pen = soft ? ctx->soft_pen : (double)ctx->best.penetration_depth;
    const bool overlap = init_ov && ctx->best.initially_overlapping;
    if (!ctx->has_hit || toi < prev_toi || (overlap && pen > prev_pen) ||
        (soft && toi == prev_toi && (!overlap || pen == prev_pen) && seq < ctx->soft_seq)) {
        ctx->soft_seq = seq;
        ctx->soft_toi = toi;
        ctx->soft_pen = pen;
        ctx->has_hit = true;
        memset(&ctx->best, 0, sizeof(ctx->best));
        ctx->best.target = IVP_SPATIAL_HIT_SOFTBODY;
        ctx->best.toi = (ivp_real_t)toi;
        ctx->best.distance = (ivp_real_t)(toi * ctx->max_d);
        ctx->best.hit_point_ws = ivp_vec3r((ivp_real_t)pt_ws[0], (ivp_real_t)pt_ws[1], (ivp_real_t)pt_ws[2]);
        ctx->best.hit_normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
        ctx->best.initially_overlapping = init_ov;
        ctx->best.penetration_depth = (ivp_real_t)pen;
        ctx->best.soft_handle = sh;
        ctx->best.element_index = elem_idx;
    }
}
#endif

static bool sq_sweep_begin(sq_sweep_ctx_t *ctx,
                           ivp_time_t at_time,
                           const ivp_query_shape_t *shape,
                           const ivp_transform_r_t *start_pose_ws,
                           const ivp_vec3r_t *dir_unit_ws,
                           ivp_real_t max_distance,
                           const ivp_spatial_filter_t *filter)
{
    if (!sq_valid_query_shape(shape) || !start_pose_ws || !dir_unit_ws ||
        !ivp_is_finite_double((double)at_time) || !sq_finite_pose(start_pose_ws) ||
        !(max_distance >= IVP_REAL(0.0))) {
        return false;
    }
    double d_unit[3] = { (double)dir_unit_ws->k[0], (double)dir_unit_ws->k[1], (double)dir_unit_ws->k[2] };
    if (max_distance > IVP_REAL(0.0) && !sq_norm3(d_unit)) return false;

    memset(ctx, 0, sizeof(*ctx));
    ctx->at_time = at_time;
    ctx->query.shape = *shape;
    ctx->query.pose = *start_pose_ws;
    ctx->max_d = sq_finite_distance(max_distance);
    ctx->filter = filter;

    double qmin[3], qmax[3];
    sq_convex_bounds_ws(&ctx->query, qmin, qmax);
    for (int k = 0; k < 3; ++k) {
        ctx->delta[k] = d_unit[k] * ctx->max_d;
        const double e0 = qmin[k], e1 = qmin[k] + ctx->delta[k];
        const double f0 = qmax[k], f1 = qmax[k] + ctx->delta[k];
        ctx->box.bmin[k] = (e0 < e1 ? e0 : e1);
        ctx->box.bmax[k] = (f0 > f1 ? f0 : f1);
    }
    return true;
}

bool ivp_sq_shapecast_object_at(ivp_object_t *obj,
                                ivp_time_t at_time,
                                const ivp_query_shape_t *shape,
                                const ivp_transform_r_t *start_pose_ws,
                                const ivp_vec3r_t *dir_unit_ws,
                                ivp_real_t max_distance,
                                ivp_shapecast_hit_t *out_hit)
{
    sq_sweep_ctx_t ctx;
    if (!sq_sweep_begin(&ctx, at_time, shape, start_pose_ws, dir_unit_ws, max_distance, NULL)) return false;
    sq_sweep_visit_obj(&ctx, obj);
    if (ctx.has_hit) *out_hit = ctx.best;
    return ctx.has_hit;
}

bool ivp_environment_shapecast_at(const struct ivp_environment *env,
                                  ivp_time_t at_time,
                                  const ivp_query_shape_t *shape,
                                  const ivp_transform_r_t *start_pose_ws,
                                  const ivp_vec3r_t *dir_unit_ws,
                                  ivp_real_t max_distance,
                                  const ivp_spatial_filter_t *in_filter,
                                  ivp_shapecast_hit_t *out_hit)
{
    ivp_spatial_filter_t filter;
    if (in_filter) filter = *in_filter;
    else ivp_spatial_filter_init(&filter);
    sq_sweep_ctx_t ctx;
    if (!env || !sq_sweep_begin(&ctx, at_time, shape, start_pose_ws, dir_unit_ws, max_distance, &filter)) {
        return false;
    }

    if ((filter.flags & (IVP_SPATIAL_INCLUDE_RIGID_DYNAMIC |
                         IVP_SPATIAL_INCLUDE_RIGID_STATIC |
                         IVP_SPATIAL_INCLUDE_PHANTOMS)) != 0u &&
        env->pl && env->pl->ov_tree.root) {
        ctx.box.tree = &env->pl->ov_tree;
        ivp_ov_query_visit_objects(&env->pl->ov_tree, env->pl->ov_tree.root,
                                   IVP_OV_QUERY_FORWARD,
                                   sq_ov_node_overlap, sq_sweep_obj_filter,
                                   sq_sweep_visit_obj, &ctx);
    }

#if IVP_ENABLE_SOFTBODY
    if ((filter.flags & IVP_SPATIAL_INCLUDE_SOFTBODIES) != 0u &&
        env->pl && env->pl->soft_system && env->pl->soft_system->body_count > 0u) {
        const ivp_soft_system_t *sys = env->pl->soft_system;
        const double alpha = sq_soft_eval_alpha(env, at_time, &filter);
        for (uint32_t s = 0u; s < sys->body_cap; ++s) {
            const ivp_softbody_inst_t *sb = &sys->bodies[s];
            if (!sq_soft_passes_filter(sb, &filter)) continue;
            const bool has_anc = sq_soft_use_anchor_poses(env, &filter, sb);
            double smin[3], smax[3];
            sq_soft_aabb_at(sys, sb, at_time, alpha, has_anc, smin, smax);
            if (!sq_aabb_overlaps(smin, smax, ctx.box.bmin, ctx.box.bmax)) continue;

            const ivp_softbody_handle_t sh = { sb->slot, sb->generation };
            const double thick = (double)sb->material.thickness;
            if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
                for (uint32_t e = 0u; e < sb->mesh->edge_count; ++e) {
                    if (!sb->rod_edge_alive[e]) continue;
                    const uint32_t a_i = sb->mesh->edge_indices[(size_t)e * 2u + 0u];
                    const uint32_t b_i = sb->mesh->edge_indices[(size_t)e * 2u + 1u];
                    sq_convex_t seg;
                    memset(&seg, 0, sizeof(seg));
                    seg.is_tri = true;
                    seg.tri_radius = thick;
                    sq_soft_node_pos_at(sys, sb, a_i, at_time, alpha, has_anc, seg.tri[0]);
                    sq_soft_node_pos_at(sys, sb, b_i, at_time, alpha, has_anc, seg.tri[1]);
                    seg.tri[2][0] = seg.tri[1][0];
                    seg.tri[2][1] = seg.tri[1][1];
                    seg.tri[2][2] = seg.tri[1][2];
                    sq_sweep_test_soft_elem(&ctx, &seg, sh, sb->create_seq, e);
                }
            } else {
                for (uint32_t t = 0u; t < sb->active_tri_count; ++t) {
                    const uint32_t v0 = sb->tri_nodes[(size_t)t * 3u + 0u];
                    const uint32_t v1 = sb->tri_nodes[(size_t)t * 3u + 1u];
                    const uint32_t v2 = sb->tri_nodes[(size_t)t * 3u + 2u];
                    if (v0 == v1 || v1 == v2 || v0 == v2) continue;
                    sq_convex_t tri;
                    memset(&tri, 0, sizeof(tri));
                    tri.is_tri = true;
                    tri.tri_radius = thick;
                    sq_soft_node_pos_at(sys, sb, v0, at_time, alpha, has_anc, tri.tri[0]);
                    sq_soft_node_pos_at(sys, sb, v1, at_time, alpha, has_anc, tri.tri[1]);
                    sq_soft_node_pos_at(sys, sb, v2, at_time, alpha, has_anc, tri.tri[2]);
                    sq_sweep_test_soft_elem(&ctx, &tri, sh, sb->create_seq, t);
                }
            }
        }
    }
#endif

#if IVP_ENABLE_CHARACTER
    if ((filter.flags & IVP_SPATIAL_INCLUDE_CHARACTERS) != 0u &&
        env->pl && env->pl->char_system && env->pl->char_system->count > 0u) {
        const ivp_char_system_t *csys = env->pl->char_system;
        const bool live = ((filter.flags & IVP_SPATIAL_INTERNAL_LIVE_SUBSTEP) != 0u);
        for (uint32_t ci = csys->first_live; ci != UINT32_MAX; ci = csys->chars[ci].num.next_live) {
            const ivp_char_inst_t *ch = &csys->chars[ci];
            if (!sq_char_passes_filter(ch, &filter)) continue;
            ivp_transform_r_t cpose;
            double cr = 0.0, chh = 0.0, cmin[3], cmax[3];
            if (!ivp_char_eval_capsule_at(env, ci, at_time, live,
                                          &cpose, &cr, &chh, cmin, cmax)) {
                continue;
            }
            if (!sq_aabb_overlaps(cmin, cmax, ctx.box.bmin, ctx.box.bmax)) continue;
            sq_convex_t cap;
            memset(&cap, 0, sizeof(cap));
            cap.shape = ivp_query_shape_capsule((ivp_real_t)cr, (ivp_real_t)chh);
            cap.pose = cpose;
            double toi = 1.0, pt_ws[3], n_ws[3], pen = 0.0;
            bool init_ov = false;
            if (sq_gjk_shapecast_internal(&ctx.query, ctx.delta, &cap,
                                          &toi, pt_ws, n_ws, &init_ov, &pen)) {
                if (!ctx.has_hit || toi < (double)ctx.best.toi ||
                    (init_ov && ctx.best.initially_overlapping &&
                     pen > (double)ctx.best.penetration_depth)) {
                    ctx.has_hit = true;
                    memset(&ctx.best, 0, sizeof(ctx.best));
                    ctx.best.target = IVP_SPATIAL_HIT_CHARACTER;
                    ctx.best.toi = (ivp_real_t)toi;
                    ctx.best.distance = (ivp_real_t)(toi * ctx.max_d);
                    ctx.best.hit_point_ws = ivp_vec3r(
                        (ivp_real_t)pt_ws[0], (ivp_real_t)pt_ws[1], (ivp_real_t)pt_ws[2]);
                    ctx.best.hit_normal_ws = ivp_vec3r(
                        (ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
                    ctx.best.initially_overlapping = init_ov;
                    ctx.best.penetration_depth = (ivp_real_t)pen;
                    ctx.best.char_handle.slot = ch->num.slot;
                    ctx.best.char_handle.generation = ch->num.generation;
                }
            }
        }
    }
#endif

    if (ctx.has_hit && out_hit) *out_hit = ctx.best;
    return ctx.has_hit;
}

/* ── Environment AT Collide Shape (Exact GJK + EPA) ─────────────────────── */

typedef struct sq_collide_ctx {
    sq_ov_box_t                 box;
    ivp_time_t                  at_time;
    sq_convex_t                 query;
    const ivp_spatial_filter_t *filter;
    ivp_collide_shape_hit_t    *out_hits;
    size_t                      max_hits;
    size_t                      total_hits;
} sq_collide_ctx_t;

static bool sq_collide_obj_filter(void *opaque, ivp_object_t *obj)
{
    const sq_collide_ctx_t *ctx = (const sq_collide_ctx_t *)opaque;
    return sq_object_passes_filter(obj, ctx->filter);
}

static void sq_collide_record_rigid(void *opaque,
                                    const sq_convex_t *target,
                                    ivp_object_t *obj,
                                    const ivp_compact_ledge_t *ledge,
                                    const ivp_transform_r_t *pose)
{
    sq_collide_ctx_t *ctx = (sq_collide_ctx_t *)opaque;
    double depth = 0.0, n_ws[3], pa[3], pb[3];
    if (!sq_gjk_collide_internal(&ctx->query, target, &depth, n_ws, pa, pb)) return;
    if (obj && ledge && pose) {
        sq_apply_weld_to_hit(obj, ledge, pose, pb, n_ws);
    }
    if (ctx->out_hits && ctx->total_hits < ctx->max_hits) {
        ivp_collide_shape_hit_t *h = &ctx->out_hits[ctx->total_hits];
        memset(h, 0, sizeof(*h));
        h->target = IVP_SPATIAL_HIT_RIGID;
        h->penetration_depth = (ivp_real_t)depth;
        h->point_on_query_ws = ivp_vec3r((ivp_real_t)pa[0], (ivp_real_t)pa[1], (ivp_real_t)pa[2]);
        h->point_on_target_ws = ivp_vec3r((ivp_real_t)pb[0], (ivp_real_t)pb[1], (ivp_real_t)pb[2]);
        h->normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
        h->rigid_object = obj;
        h->rigid_ledge = ledge;
    }
    ctx->total_hits++;
}

static void sq_collide_visit_obj(void *opaque, ivp_object_t *obj)
{
    sq_collide_ctx_t *ctx = (sq_collide_ctx_t *)opaque;
    sq_visit_rigid_convex_parts(obj, ctx->at_time, ctx->box.bmin, ctx->box.bmax,
                                sq_collide_record_rigid, ctx);
}

#if IVP_ENABLE_SOFTBODY
static void sq_collide_test_soft_elem(sq_collide_ctx_t *ctx,
                                      const sq_convex_t *elem,
                                      ivp_softbody_handle_t sh,
                                      uint32_t elem_idx)
{
    double emin[3], emax[3];
    sq_convex_bounds_ws(elem, emin, emax);
    if (!sq_aabb_overlaps(emin, emax, ctx->box.bmin, ctx->box.bmax)) return;

    double depth = 0.0, n_ws[3], pa[3], pb[3];
    if (!sq_gjk_collide_internal(&ctx->query, elem, &depth, n_ws, pa, pb)) return;
    if (ctx->out_hits && ctx->total_hits < ctx->max_hits) {
        ivp_collide_shape_hit_t *h = &ctx->out_hits[ctx->total_hits];
        memset(h, 0, sizeof(*h));
        h->target = IVP_SPATIAL_HIT_SOFTBODY;
        h->penetration_depth = (ivp_real_t)depth;
        h->point_on_query_ws = ivp_vec3r((ivp_real_t)pa[0], (ivp_real_t)pa[1], (ivp_real_t)pa[2]);
        h->point_on_target_ws = ivp_vec3r((ivp_real_t)pb[0], (ivp_real_t)pb[1], (ivp_real_t)pb[2]);
        h->normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
        h->soft_handle = sh;
        h->element_index = elem_idx;
    }
    ctx->total_hits++;
}
#endif

size_t ivp_environment_collide_shape_at(const struct ivp_environment *env,
                                        ivp_time_t at_time,
                                        const ivp_query_shape_t *shape,
                                        const ivp_transform_r_t *pose_ws,
                                        const ivp_spatial_filter_t *in_filter,
                                        ivp_collide_shape_hit_t *out_hits,
                                        size_t max_hits)
{
    if (!env || !sq_valid_query_shape(shape) || !pose_ws ||
        !ivp_is_finite_double((double)at_time) || !sq_finite_pose(pose_ws)) {
        return 0u;
    }
    ivp_spatial_filter_t filter;
    if (in_filter) filter = *in_filter;
    else ivp_spatial_filter_init(&filter);

    sq_collide_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.at_time = at_time;
    ctx.query.shape = *shape;
    ctx.query.pose = *pose_ws;
    ctx.filter = &filter;
    ctx.out_hits = out_hits;
    ctx.max_hits = max_hits;
    sq_convex_bounds_ws(&ctx.query, ctx.box.bmin, ctx.box.bmax);

    if ((filter.flags & (IVP_SPATIAL_INCLUDE_RIGID_DYNAMIC |
                         IVP_SPATIAL_INCLUDE_RIGID_STATIC |
                         IVP_SPATIAL_INCLUDE_PHANTOMS)) != 0u &&
        env->pl && env->pl->ov_tree.root) {
        ctx.box.tree = &env->pl->ov_tree;
        ivp_ov_query_visit_objects(&env->pl->ov_tree, env->pl->ov_tree.root,
                                   IVP_OV_QUERY_FORWARD,
                                   sq_ov_node_overlap, sq_collide_obj_filter,
                                   sq_collide_visit_obj, &ctx);
    }

#if IVP_ENABLE_SOFTBODY
    if ((filter.flags & IVP_SPATIAL_INCLUDE_SOFTBODIES) != 0u &&
        env->pl && env->pl->soft_system && env->pl->soft_system->body_count > 0u) {
        const ivp_soft_system_t *sys = env->pl->soft_system;
        const double alpha = sq_soft_eval_alpha(env, at_time, &filter);
        /* KCC projects contacts in this order and may only request a prefix. */
        for (uint32_t s = sys->first_live; s != UINT32_MAX; s = sys->bodies[s].next_live) {
            const ivp_softbody_inst_t *sb = &sys->bodies[s];
            if (!sq_soft_passes_filter(sb, &filter)) continue;
            const bool has_anc = sq_soft_use_anchor_poses(env, &filter, sb);
            double smin[3], smax[3];
            sq_soft_aabb_at(sys, sb, at_time, alpha, has_anc, smin, smax);
            if (!sq_aabb_overlaps(smin, smax, ctx.box.bmin, ctx.box.bmax)) continue;

            const ivp_softbody_handle_t sh = { sb->slot, sb->generation };
            const double thick = (double)sb->material.thickness;
            if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
                for (uint32_t e = 0u; e < sb->mesh->edge_count; ++e) {
                    if (!sb->rod_edge_alive[e]) continue;
                    const uint32_t a_i = sb->mesh->edge_indices[(size_t)e * 2u + 0u];
                    const uint32_t b_i = sb->mesh->edge_indices[(size_t)e * 2u + 1u];
                    sq_convex_t seg;
                    memset(&seg, 0, sizeof(seg));
                    seg.is_tri = true;
                    seg.tri_radius = thick;
                    sq_soft_node_pos_at(sys, sb, a_i, at_time, alpha, has_anc, seg.tri[0]);
                    sq_soft_node_pos_at(sys, sb, b_i, at_time, alpha, has_anc, seg.tri[1]);
                    seg.tri[2][0] = seg.tri[1][0];
                    seg.tri[2][1] = seg.tri[1][1];
                    seg.tri[2][2] = seg.tri[1][2];
                    sq_collide_test_soft_elem(&ctx, &seg, sh, e);
                }
            } else {
                for (uint32_t t = 0u; t < sb->active_tri_count; ++t) {
                    const uint32_t v0 = sb->tri_nodes[(size_t)t * 3u + 0u];
                    const uint32_t v1 = sb->tri_nodes[(size_t)t * 3u + 1u];
                    const uint32_t v2 = sb->tri_nodes[(size_t)t * 3u + 2u];
                    if (v0 == v1 || v1 == v2 || v0 == v2) continue;
                    sq_convex_t tri;
                    memset(&tri, 0, sizeof(tri));
                    tri.is_tri = true;
                    tri.tri_radius = thick;
                    sq_soft_node_pos_at(sys, sb, v0, at_time, alpha, has_anc, tri.tri[0]);
                    sq_soft_node_pos_at(sys, sb, v1, at_time, alpha, has_anc, tri.tri[1]);
                    sq_soft_node_pos_at(sys, sb, v2, at_time, alpha, has_anc, tri.tri[2]);
                    sq_collide_test_soft_elem(&ctx, &tri, sh, t);
                }
            }
        }
    }
#endif

#if IVP_ENABLE_CHARACTER
    if ((filter.flags & IVP_SPATIAL_INCLUDE_CHARACTERS) != 0u &&
        env->pl && env->pl->char_system && env->pl->char_system->count > 0u) {
        const ivp_char_system_t *csys = env->pl->char_system;
        const bool live = ((filter.flags & IVP_SPATIAL_INTERNAL_LIVE_SUBSTEP) != 0u);
        for (uint32_t ci = csys->first_live; ci != UINT32_MAX; ci = csys->chars[ci].num.next_live) {
            const ivp_char_inst_t *ch = &csys->chars[ci];
            if (!sq_char_passes_filter(ch, &filter)) continue;
            ivp_transform_r_t cpose;
            double cr = 0.0, chh = 0.0, cmin[3], cmax[3];
            if (!ivp_char_eval_capsule_at(env, ci, at_time, live,
                                          &cpose, &cr, &chh, cmin, cmax)) {
                continue;
            }
            if (!sq_aabb_overlaps(cmin, cmax, ctx.box.bmin, ctx.box.bmax)) continue;
            sq_convex_t cap;
            memset(&cap, 0, sizeof(cap));
            cap.shape = ivp_query_shape_capsule((ivp_real_t)cr, (ivp_real_t)chh);
            cap.pose = cpose;
            double depth = 0.0, n_ws[3], pa[3], pb[3];
            if (!sq_gjk_collide_internal(&ctx.query, &cap, &depth, n_ws, pa, pb)) continue;
            if (ctx.out_hits && ctx.total_hits < ctx.max_hits) {
                ivp_collide_shape_hit_t *h = &ctx.out_hits[ctx.total_hits];
                memset(h, 0, sizeof(*h));
                h->target = IVP_SPATIAL_HIT_CHARACTER;
                h->penetration_depth = (ivp_real_t)depth;
                h->point_on_query_ws = ivp_vec3r((ivp_real_t)pa[0], (ivp_real_t)pa[1], (ivp_real_t)pa[2]);
                h->point_on_target_ws = ivp_vec3r((ivp_real_t)pb[0], (ivp_real_t)pb[1], (ivp_real_t)pb[2]);
                h->normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
                h->char_handle.slot = ch->num.slot;
                h->char_handle.generation = ch->num.generation;
            }
            ctx.total_hits++;
        }
    }
#endif

    return ctx.total_hits;
}

/* ── Environment AT Overlap AABB ────────────────────────────────────────── */

typedef struct sq_overlap_ctx {
    sq_ov_box_t                 box;
    ivp_time_t                  at_time;
    const ivp_spatial_filter_t *filter;
    ivp_overlap_entry_t        *entries;
    size_t                      max_entries;
    size_t                      total;
} sq_overlap_ctx_t;

static bool sq_overlap_obj_filter(void *opaque, ivp_object_t *obj)
{
    const sq_overlap_ctx_t *ctx = (const sq_overlap_ctx_t *)opaque;
    return sq_object_passes_filter(obj, ctx->filter);
}

#if IVP_ENABLE_TERRAIN
static void sq_overlap_ledge_hit(void *opaque, const ivp_compact_ledge_t *ledge)
{
    (void)ledge;
    *(bool *)opaque = true;
}
#endif

static void sq_overlap_visit_obj(void *opaque, ivp_object_t *obj)
{
    sq_overlap_ctx_t *ctx = (sq_overlap_ctx_t *)opaque;
    ivp_transform_r_t pose;
    ivp_object_calc_at_matrix(obj, ctx->at_time, &pose);

    double sc[3], sr = 0.0;
    sq_obj_world_sphere_at(obj, ctx->at_time, &pose, sc, &sr);
    if (!sq_sphere_overlaps_aabb(sc, sr, ctx->box.bmin, ctx->box.bmax)) return;

#if IVP_ENABLE_TERRAIN
    if (ivp_surman_is_mutable_tiles(obj->surman)) {
        double omin[3], omax[3];
        sq_world_aabb_to_os(&pose, ctx->box.bmin, ctx->box.bmax, omin, omax);
        for (int k = 0; k < 3; ++k) {
            omin[k] -= (double)obj->extra_radius + 0.01;
            omax[k] += (double)obj->extra_radius + 0.01;
        }
        bool any_ledge = false;
        ivp_surman_mutable_tiles_collect_ledges_aabb_os(
            obj->surman, omin, omax, sq_overlap_ledge_hit, &any_ledge);
        if (!any_ledge) return;
    }
#endif

    if (ctx->entries && ctx->total < ctx->max_entries) {
        memset(&ctx->entries[ctx->total], 0, sizeof(ctx->entries[ctx->total]));
        ctx->entries[ctx->total].target = IVP_SPATIAL_HIT_RIGID;
        ctx->entries[ctx->total].rigid_object = obj;
    }
    ctx->total++;
}

size_t ivp_environment_overlap_aabb_at(const struct ivp_environment *env,
                                       ivp_time_t at_time,
                                       const ivp_vec3r_t *aabb_min_ws,
                                       const ivp_vec3r_t *aabb_max_ws,
                                       const ivp_spatial_filter_t *in_filter,
                                       ivp_overlap_entry_t *out_entries,
                                       size_t max_entries)
{
    if (!env || !aabb_min_ws || !aabb_max_ws) return 0u;
    ivp_spatial_filter_t filter;
    if (in_filter) filter = *in_filter;
    else ivp_spatial_filter_init(&filter);

    sq_overlap_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.at_time = at_time;
    ctx.filter = &filter;
    ctx.entries = out_entries;
    ctx.max_entries = max_entries;
    for (int k = 0; k < 3; ++k) {
        ctx.box.bmin[k] = (double)aabb_min_ws->k[k];
        ctx.box.bmax[k] = (double)aabb_max_ws->k[k];
    }

    if ((filter.flags & (IVP_SPATIAL_INCLUDE_RIGID_DYNAMIC |
                         IVP_SPATIAL_INCLUDE_RIGID_STATIC |
                         IVP_SPATIAL_INCLUDE_PHANTOMS)) != 0u &&
        env->pl && env->pl->ov_tree.root) {
        ctx.box.tree = &env->pl->ov_tree;
        ivp_ov_query_visit_objects(&env->pl->ov_tree, env->pl->ov_tree.root,
                                   IVP_OV_QUERY_FORWARD,
                                   sq_ov_node_overlap, sq_overlap_obj_filter,
                                   sq_overlap_visit_obj, &ctx);
    }

#if IVP_ENABLE_SOFTBODY
    if ((filter.flags & IVP_SPATIAL_INCLUDE_SOFTBODIES) != 0u &&
        env->pl && env->pl->soft_system && env->pl->soft_system->body_count > 0u) {
        const ivp_soft_system_t *sys = env->pl->soft_system;
        const double alpha = sq_soft_eval_alpha(env, at_time, &filter);
        for (uint32_t s = sys->first_live; s != UINT32_MAX; s = sys->bodies[s].next_live) {
            const ivp_softbody_inst_t *sb = &sys->bodies[s];
            if (!sq_soft_passes_filter(sb, &filter)) continue;
            const bool has_anc = sq_soft_use_anchor_poses(env, &filter, sb);
            double smin[3], smax[3];
            sq_soft_aabb_at(sys, sb, at_time, alpha, has_anc, smin, smax);
            if (!sq_aabb_overlaps(smin, smax, ctx.box.bmin, ctx.box.bmax)) continue;
            if (ctx.entries && ctx.total < ctx.max_entries) {
                memset(&ctx.entries[ctx.total], 0, sizeof(ctx.entries[ctx.total]));
                ctx.entries[ctx.total].target = IVP_SPATIAL_HIT_SOFTBODY;
                ctx.entries[ctx.total].soft_handle.slot = sb->slot;
                ctx.entries[ctx.total].soft_handle.generation = sb->generation;
            }
            ctx.total++;
        }
    }
#endif

#if IVP_ENABLE_CHARACTER
    if ((filter.flags & IVP_SPATIAL_INCLUDE_CHARACTERS) != 0u &&
        env->pl && env->pl->char_system && env->pl->char_system->count > 0u) {
        const ivp_char_system_t *csys = env->pl->char_system;
        const bool live = ((filter.flags & IVP_SPATIAL_INTERNAL_LIVE_SUBSTEP) != 0u);
        for (uint32_t ci = csys->first_live; ci != UINT32_MAX; ci = csys->chars[ci].num.next_live) {
            const ivp_char_inst_t *ch = &csys->chars[ci];
            if (!sq_char_passes_filter(ch, &filter)) continue;
            ivp_transform_r_t cpose;
            double cr = 0.0, chh = 0.0, cmin[3], cmax[3];
            if (!ivp_char_eval_capsule_at(env, ci, at_time, live,
                                          &cpose, &cr, &chh, cmin, cmax)) {
                continue;
            }
            if (!sq_aabb_overlaps(cmin, cmax, ctx.box.bmin, ctx.box.bmax)) continue;
            if (ctx.entries && ctx.total < ctx.max_entries) {
                memset(&ctx.entries[ctx.total], 0, sizeof(ctx.entries[ctx.total]));
                ctx.entries[ctx.total].target = IVP_SPATIAL_HIT_CHARACTER;
                ctx.entries[ctx.total].char_handle.slot = ch->num.slot;
                ctx.entries[ctx.total].char_handle.generation = ch->num.generation;
            }
            ctx.total++;
        }
    }
#endif

    return ctx.total;
}
