/* test_convex_query.c — Pairwise convex distance, overlap and linear sweeps
 *
 * The results are checked against bounds that do not depend on GJK. For any
 * unit vector n, the gap between two convex shapes along n never exceeds their
 * distance, and the distance never exceeds that of any two points taken from
 * them. A result whose normal and witness points give the same number is
 * therefore exact.
 */
#include "ivp_test.h"

#include <ivp/builder/ivp_build_surface.h>
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/dynamics/ivp_world.h>

#include <stdint.h>

/* ── Deterministic random shapes and poses ──────────────────────────────── */

static uint64_t s_rng;

static double rnd(double lo, double hi)
{
    s_rng = s_rng * 6364136223846793005ull + 1442695040888963407ull;
    return lo + (hi - lo) * (double)(s_rng >> 40) / 16777216.0;
}

/* Multiples of 0.1: axis-aligned, touching and degenerate configurations */
static double rnd_grid(double lo, double hi)
{
    return floor(rnd(lo, hi) * 10.0 + 0.5) / 10.0;
}

enum { K_SPHERE, K_CAPSULE, K_BOX, K_ROUND_BOX, K_CYLINDER, K_ROUND_CYLINDER, K_FLOOR, K_COUNT };

static ivp_query_shape_t random_shape(int kind)
{
    switch (kind) {
    case K_SPHERE:
        return ivp_query_shape_sphere((ivp_real_t)rnd(0.1, 1.0));
    case K_CAPSULE:
        return ivp_query_shape_capsule((ivp_real_t)rnd(0.1, 0.6), (ivp_real_t)rnd(0.1, 1.5));
    case K_BOX:
    case K_ROUND_BOX:
        return ivp_query_shape_box((ivp_real_t)rnd(0.1, 1.5), (ivp_real_t)rnd(0.1, 1.5),
                                   (ivp_real_t)rnd(0.1, 1.5),
                                   kind == K_BOX ? IVP_REAL(0.0) : IVP_REAL(0.05));
    case K_CYLINDER:
    case K_ROUND_CYLINDER:
        return ivp_query_shape_cylinder((ivp_real_t)rnd(0.2, 1.0), (ivp_real_t)rnd(0.2, 1.0),
                                        kind == K_CYLINDER ? IVP_REAL(0.0) : IVP_REAL(0.04));
    default:
        return ivp_query_shape_box(IVP_REAL(60.0), IVP_REAL(0.5), IVP_REAL(60.0), IVP_REAL(0.0));
    }
}

static void random_rotation(ivp_transform_r_t *t)
{
    double q[4], n = 0.0;
    for (int i = 0; i < 4; ++i) { q[i] = rnd(-1.0, 1.0); n += q[i] * q[i]; }
    n = sqrt(n);
    ivp_quatr_t qr;
    qr.x = (ivp_real_t)(q[0] / n);
    qr.y = (ivp_real_t)(q[1] / n);
    qr.z = (ivp_real_t)(q[2] / n);
    qr.w = (ivp_real_t)(q[3] / n);
    ivp_quat_to_mat3(&qr, &t->rot);
}

/* ── Independent support function and containment ───────────────────────── */

typedef struct core_shape {
    double half[3]; /* box half extents, or (radius, half height, radius) */
    double margin;
    bool   round;   /* the core is a cylinder */
} core_shape_t;

static core_shape_t core_of(const ivp_query_shape_t *s)
{
    core_shape_t c;
    memset(&c, 0, sizeof(c));
    switch (s->kind) {
    case IVP_QUERY_SPHERE:
        c.margin = (double)s->radius;
        break;
    case IVP_QUERY_CAPSULE:
        c.half[1] = (double)s->half_height;
        c.margin = (double)s->radius;
        break;
    case IVP_QUERY_BOX:
        for (int k = 0; k < 3; ++k) c.half[k] = (double)s->half_extents.k[k];
        c.margin = (double)s->convex_radius;
        break;
    default:
        c.margin = (double)s->convex_radius;
        c.half[0] = c.half[2] = (double)s->radius - c.margin;
        c.half[1] = (double)s->half_height - c.margin;
        c.round = true;
        break;
    }
    return c;
}

static void to_local(const ivp_transform_r_t *t, const double v[3], double out[3])
{
    for (int c = 0; c < 3; ++c) {
        out[c] = 0.0;
        for (int r = 0; r < 3; ++r) out[c] += (double)t->rot.rows[r].k[c] * v[r];
    }
}

/* max over the shape of dot(n, p) */
static double support_value(const ivp_query_shape_t *s, const ivp_transform_r_t *t,
                            const double n[3])
{
    const core_shape_t c = core_of(s);
    double l[3], v = c.margin;
    to_local(t, n, l);
    v += fabs(l[1]) * c.half[1];
    v += c.round ? sqrt(l[0] * l[0] + l[2] * l[2]) * c.half[0]
                 : fabs(l[0]) * c.half[0] + fabs(l[2]) * c.half[2];
    for (int k = 0; k < 3; ++k) v += n[k] * (double)t->pos.k[k];
    return v;
}

/* Distance from a world point to the shape, 0 inside */
static double point_distance(const ivp_query_shape_t *s, const ivp_transform_r_t *t,
                             const ivp_vec3r_t *p)
{
    const core_shape_t c = core_of(s);
    double rel[3], l[3], d[3];
    for (int k = 0; k < 3; ++k) rel[k] = (double)p->k[k] - (double)t->pos.k[k];
    to_local(t, rel, l);
    for (int k = 0; k < 3; ++k) d[k] = fmax(fabs(l[k]) - c.half[k], 0.0);
    if (c.round) {
        d[0] = fmax(sqrt(l[0] * l[0] + l[2] * l[2]) - c.half[0], 0.0);
        d[2] = 0.0;
    }
    return fmax(sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) - c.margin, 0.0);
}

/* Gap between A and B along n, which points from B toward A */
static double gap_along(const ivp_query_shape_t *a, const ivp_transform_r_t *ta,
                        const ivp_query_shape_t *b, const ivp_transform_r_t *tb,
                        const ivp_vec3r_t *normal)
{
    const double n[3] = { (double)normal->k[0], (double)normal->k[1], (double)normal->k[2] };
    const double m[3] = { -n[0], -n[1], -n[2] };
    return -support_value(a, ta, m) - support_value(b, tb, n);
}

static const double k_eps = sizeof(ivp_real_t) == sizeof(double) ? 1.0e-6 : 1.0e-4;

/* ── Distance ───────────────────────────────────────────────────────────── */

IVP_TEST(separated_distance_is_exact)
{
    int bad_gap = 0, bad_witness = 0, separated = 0;
    s_rng = 1u;
    for (int ka = 0; ka < K_FLOOR; ++ka) {
        for (int kb = 0; kb < K_COUNT; ++kb) {
            for (int i = 0; i < 1500; ++i) {
                const ivp_query_shape_t a = random_shape(ka), b = random_shape(kb);
                ivp_transform_r_t ta, tb;
                ivp_transform_identity(&ta);
                ivp_transform_identity(&tb);
                random_rotation(&ta);
                if (kb == K_FLOOR) {
                    const double m[3] = { 0.0, 1.0, 0.0 };
                    const double reach = support_value(&a, &ta, m);
                    const double span = i % 3 == 0 ? 0.0 : 58.0;
                    ta.pos = ivp_vec3r((ivp_real_t)rnd(-span, span),
                                       (ivp_real_t)(-0.5 - reach - rnd(0.0005, 0.05)),
                                       (ivp_real_t)rnd(-span, span));
                } else {
                    random_rotation(&tb);
                    ta.pos = ivp_vec3r((ivp_real_t)rnd(-2.5, 2.5), (ivp_real_t)rnd(-2.5, 2.5),
                                       (ivp_real_t)rnd(-2.5, 2.5));
                }
                ivp_convex_collide_result_t r;
                if (ivp_convex_collide(&a, &ta, &b, &tb, &r)) continue;
                separated++;
                const double dist = -(double)r.depth;
                if (fabs(gap_along(&a, &ta, &b, &tb, &r.normal_ws) - dist) > k_eps) bad_gap++;
                double between = 0.0;
                for (int k = 0; k < 3; ++k) {
                    between += ((double)r.point_a_ws.k[k] - (double)r.point_b_ws.k[k]) *
                               (double)r.normal_ws.k[k];
                }
                if (fabs(between - dist) > k_eps ||
                    point_distance(&a, &ta, &r.point_a_ws) > k_eps ||
                    point_distance(&b, &tb, &r.point_b_ws) > k_eps) {
                    bad_witness++;
                }
            }
        }
    }
    IVP_ASSERT_TRUE(separated > 20000);
    IVP_ASSERT_EQ(bad_gap, 0);
    IVP_ASSERT_EQ(bad_witness, 0);
}

/* ── Penetration ────────────────────────────────────────────────────────── */

/* How far A must move along unit `u` to leave B */
static double exit_along(const ivp_query_shape_t *a, const ivp_transform_r_t *ta,
                         const ivp_query_shape_t *b, const ivp_transform_r_t *tb,
                         const double u[3])
{
    const ivp_vec3r_t n = ivp_vec3r((ivp_real_t)u[0], (ivp_real_t)u[1], (ivp_real_t)u[2]);
    return -gap_along(a, ta, b, tb, &n);
}

/* Exact depth of two boxes: the least exit along the 15 separating axes */
static double box_box_depth(const ivp_query_shape_t *a, const ivp_transform_r_t *ta,
                            const ivp_query_shape_t *b, const ivp_transform_r_t *tb,
                            double best_u[3])
{
    double best = 1.0e30;
    for (int i = 0; i < 15; ++i) {
        double u[3], p[3], q[3], len = 0.0;
        for (int c = 0; c < 3; ++c) {
            p[c] = (double)ta->rot.rows[c].k[i < 6 ? i % 3 : (i - 6) / 3];
            q[c] = (double)tb->rot.rows[c].k[i % 3];
        }
        for (int c = 0; c < 3; ++c) {
            const int c1 = (c + 1) % 3, c2 = (c + 2) % 3;
            u[c] = i < 3 ? p[c] : i < 6 ? q[c] : p[c1] * q[c2] - p[c2] * q[c1];
            len += u[c] * u[c];
        }
        len = sqrt(len);
        if (len < 1.0e-3) continue; /* parallel edges: a face axis does it */
        for (int side = -1; side <= 1; side += 2) {
            double w[3];
            for (int c = 0; c < 3; ++c) w[c] = side * u[c] / len;
            const double d = exit_along(a, ta, b, tb, w);
            if (d < best) {
                best = d;
                memcpy(best_u, w, sizeof(w));
            }
        }
    }
    return best;
}

static void quarter_rotation(ivp_transform_r_t *t)
{
    const double half = 0.125 * 3.14159265358979323846 * floor(rnd(0.0, 8.0));
    ivp_quatr_t q = ivp_quatr_identity();
    const int axis = (int)rnd(0.0, 3.0);
    const ivp_real_t s = (ivp_real_t)sin(half);
    if (axis == 0) q.x = s;
    else if (axis == 1) q.y = s;
    else q.z = s;
    q.w = (ivp_real_t)cos(half);
    ivp_quat_to_mat3(&q, &t->rot);
}

/* Boxes deep in each other, and moved apart until they only just touch: the
 * depth is the least of all exits and the witness points are that far apart. */
IVP_TEST(box_penetration_is_exact_down_to_touching)
{
    int hits = 0, bad_depth = 0, bad_witness = 0;
    s_rng = 5u;
    for (int i = 0; i < 12000; ++i) {
        const bool grid = i % 2;
        ivp_query_shape_t s[2];
        ivp_transform_r_t t[2];
        for (int k = 0; k < 2; ++k) {
            double h[3];
            for (int c = 0; c < 3; ++c) {
                h[c] = grid ? rnd_grid(0.1, 1.5) : rnd(0.1, 1.5);
                t[k].pos.k[c] = (ivp_real_t)(grid ? rnd_grid(-1.2, 1.2) : rnd(-1.2, 1.2));
            }
            s[k] = ivp_query_shape_box((ivp_real_t)h[0], (ivp_real_t)h[1], (ivp_real_t)h[2],
                                       IVP_REAL(0.0));
            const ivp_vec3r_t pos = t[k].pos;
            ivp_transform_identity(&t[k]);
            t[k].pos = pos;
            if (i % 3 == 1) random_rotation(&t[k]);
            if (i % 3 == 2) quarter_rotation(&t[k]);
        }
        double u[3];
        double depth = box_box_depth(&s[0], &t[0], &s[1], &t[1], u);
        if (i % 4 >= 2) {
            for (int c = 0; c < 3; ++c) {
                t[0].pos.k[c] += (ivp_real_t)(u[c] * (depth - (i % 4 == 2 ? 1.0e-9 : 1.0e-4)));
            }
            depth = box_box_depth(&s[0], &t[0], &s[1], &t[1], u);
        }
        ivp_convex_collide_result_t r;
        if (!ivp_convex_collide(&s[0], &t[0], &s[1], &t[1], &r)) {
            if (depth > 10.0 * k_eps) bad_depth++;
            continue;
        }
        hits++;
        const double n[3] = { (double)r.normal_ws.k[0], (double)r.normal_ws.k[1],
                              (double)r.normal_ws.k[2] };
        if (fabs((double)r.depth - fmax(depth, 0.0)) > 10.0 * k_eps ||
            fabs(exit_along(&s[0], &t[0], &s[1], &t[1], n) - (double)r.depth) > 10.0 * k_eps) {
            bad_depth++;
        }
        for (int c = 0; c < 3; ++c) {
            if (fabs((double)r.point_b_ws.k[c] - (double)r.point_a_ws.k[c] -
                     n[c] * (double)r.depth) > 100.0 * k_eps) {
                bad_witness++;
                break;
            }
        }
    }
    IVP_ASSERT_TRUE(hits > 6000);
    IVP_ASSERT_EQ(bad_depth, 0);
    IVP_ASSERT_EQ(bad_witness, 0);
}

/* ── Sphere against box: closed-form distance on a coarse grid ──────────── */

static double sphere_box_distance(const double p[3], const double h[3], double r)
{
    double d2 = 0.0;
    for (int k = 0; k < 3; ++k) {
        const double d = fmax(fabs(p[k]) - h[k], 0.0);
        d2 += d * d;
    }
    return sqrt(d2) - r;
}

/* The distance is convex along the path, so a ternary search finds its minimum. */
static double sphere_box_closest(const double p[3], const double d[3], const double h[3],
                                 double r, double until)
{
    double lo = 0.0, hi = until;
    for (int i = 0; i < 80; ++i) {
        const double m1 = lo + (hi - lo) / 3.0, m2 = hi - (hi - lo) / 3.0;
        const double x1[3] = { p[0] + m1 * d[0], p[1] + m1 * d[1], p[2] + m1 * d[2] };
        const double x2[3] = { p[0] + m2 * d[0], p[1] + m2 * d[1], p[2] + m2 * d[2] };
        if (sphere_box_distance(x1, h, r) <= sphere_box_distance(x2, h, r)) hi = m2;
        else lo = m1;
    }
    const double x[3] = { p[0] + lo * d[0], p[1] + lo * d[1], p[2] + lo * d[2] };
    return sphere_box_distance(x, h, r);
}

IVP_TEST(sphere_box_overlap_and_sweep_match_closed_form)
{
    int false_overlap = 0, lost_overlap = 0, missed = 0, false_hit = 0, wrong_toi = 0, hits = 0;
    ivp_transform_r_t origin;
    ivp_transform_identity(&origin);
    s_rng = 3u;
    for (int i = 0; i < 100000; ++i) {
        double h[3], p[3], d[3];
        for (int k = 0; k < 3; ++k) {
            h[k] = rnd_grid(0.1, 2.0);
            p[k] = rnd_grid(-4.0, 4.0);
            d[k] = rnd_grid(-8.0, 8.0);
        }
        const double r = rnd_grid(0.1, 1.0);
        const ivp_query_shape_t ball = ivp_query_shape_sphere((ivp_real_t)r);
        const ivp_query_shape_t box = ivp_query_shape_box((ivp_real_t)h[0], (ivp_real_t)h[1],
                                                          (ivp_real_t)h[2], IVP_REAL(0.0));
        ivp_transform_r_t pose = origin;
        pose.pos = ivp_vec3r((ivp_real_t)p[0], (ivp_real_t)p[1], (ivp_real_t)p[2]);

        ivp_convex_collide_result_t c;
        const bool overlap = ivp_convex_collide(&ball, &pose, &box, &origin, &c);
        const double dist = sphere_box_distance(p, h, r);
        if (overlap && dist > k_eps) false_overlap++;
        if (!overlap && dist < -k_eps) lost_overlap++;
        if (dist <= k_eps) continue;

        const ivp_vec3r_t delta = ivp_vec3r((ivp_real_t)d[0], (ivp_real_t)d[1], (ivp_real_t)d[2]);
        ivp_convex_shapecast_result_t s;
        if (!ivp_convex_shapecast(&ball, &pose, &delta, &box, &origin, &s)) {
            if (sphere_box_closest(p, d, h, r, 1.0) < -1.0e-5) missed++;
            continue;
        }
        hits++;
        const double t = (double)s.toi;
        const double x[3] = { p[0] + t * d[0], p[1] + t * d[1], p[2] + t * d[2] };
        if (sphere_box_closest(p, d, h, r, 1.0) > 1.0e-5) false_hit++;
        else if (s.initially_overlapping || fabs(sphere_box_distance(x, h, r)) > 1.0e-5 ||
                 sphere_box_closest(p, d, h, r, t) < -1.0e-5) wrong_toi++;
    }
    IVP_ASSERT_TRUE(hits > 5000);
    IVP_ASSERT_EQ(false_overlap, 0);
    IVP_ASSERT_EQ(lost_overlap, 0);
    IVP_ASSERT_EQ(missed, 0);
    IVP_ASSERT_EQ(false_hit, 0);
    IVP_ASSERT_EQ(wrong_toi, 0);
}

/* ── Sweeps of every shape pair ─────────────────────────────────────────── */

static double swept_distance(const ivp_query_shape_t *a, const ivp_transform_r_t *ta,
                             const ivp_vec3r_t *delta, double t,
                             const ivp_query_shape_t *b, const ivp_transform_r_t *tb)
{
    ivp_transform_r_t at = *ta;
    for (int k = 0; k < 3; ++k) at.pos.k[k] += (ivp_real_t)(t * (double)delta->k[k]);
    ivp_convex_collide_result_t r;
    (void)ivp_convex_collide(a, &at, b, tb, &r);
    return -(double)r.depth;
}

IVP_TEST(sweeps_stop_at_first_contact)
{
    int missed = 0, not_touching = 0, late = 0, hits = 0, misses = 0;
    s_rng = 7u;
    for (int ka = 0; ka < K_FLOOR; ++ka) {
        for (int kb = 0; kb < K_COUNT; ++kb) {
            for (int i = 0; i < 400; ++i) {
                const ivp_query_shape_t a = random_shape(ka), b = random_shape(kb);
                ivp_transform_r_t ta, tb;
                ivp_transform_identity(&ta);
                ivp_transform_identity(&tb);
                ivp_vec3r_t delta;
                if (kb == K_FLOOR) {
                    /* Straight down onto the diagonal of the floor, upright and tilted */
                    const double x = rnd(-50.0, 50.0);
                    if (i % 2) random_rotation(&ta);
                    ta.pos = ivp_vec3r((ivp_real_t)x, IVP_REAL(-4.0),
                                       (ivp_real_t)(i % 4 < 2 ? x : -x));
                    delta = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(8.0), IVP_REAL(0.0));
                } else {
                    double d[3], n = 0.0;
                    random_rotation(&ta);
                    random_rotation(&tb);
                    for (int k = 0; k < 3; ++k) { d[k] = rnd(-1.0, 1.0); n += d[k] * d[k]; }
                    n = sqrt(n);
                    const double back = rnd(4.0, 6.0) / n;
                    for (int k = 0; k < 3; ++k) {
                        ta.pos.k[k] = (ivp_real_t)(-d[k] * back + rnd(-1.0, 1.0));
                        delta.k[k] = (ivp_real_t)(d[k] * 10.0 / n);
                    }
                }
                ivp_convex_shapecast_result_t s;
                if (ivp_convex_shapecast(&a, &ta, &delta, &b, &tb, &s)) {
                    const double t = (double)s.toi;
                    hits++;
                    if (s.initially_overlapping) continue;
                    /* A tenth of a millimetre before the contact the shapes are apart. */
                    const double near = swept_distance(&a, &ta, &delta, t - 1.0e-5, &b, &tb);
                    if (near < -1.0e-5 || near > 2.0e-4) not_touching++;
                    if (swept_distance(&a, &ta, &delta, 0.98 * t, &b, &tb) < -1.0e-6) late++;
                    continue;
                }
                misses++;
                double lo = 0.0, hi = 1.0;
                for (int k = 0; k < 40; ++k) {
                    const double m1 = lo + (hi - lo) / 3.0, m2 = hi - (hi - lo) / 3.0;
                    if (swept_distance(&a, &ta, &delta, m1, &b, &tb) <=
                        swept_distance(&a, &ta, &delta, m2, &b, &tb)) hi = m2;
                    else lo = m1;
                }
                if (swept_distance(&a, &ta, &delta, lo, &b, &tb) < -1.0e-4) missed++;
            }
        }
    }
    IVP_ASSERT_TRUE(hits > 5000);
    IVP_ASSERT_TRUE(misses > 1000);
    IVP_ASSERT_EQ(missed, 0);
    IVP_ASSERT_EQ(not_touching, 0);
    IVP_ASSERT_EQ(late, 0);
}

/* ── Distances and poses that are not finite ────────────────────────────── */

IVP_TEST(queries_take_infinite_distances_but_no_nan)
{
    ivp_world_t *w = ivp_world_create(NULL, NULL);
    IVP_ASSERT_NOT_NULL(w);
    ivp_shape_t *shape = ivp_shape_create_polygon(ivp_build_box_surface(NULL, 20.0f, 0.5f, 20.0f), true, NULL);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = shape;
    bd.unmovable = true;
    (void)ivp_world_create_body(w, &bd, NULL);

    ivp_transform_r_t pose;
    ivp_transform_identity(&pose);
    pose.pos = ivp_vec3r(IVP_REAL(1.0), IVP_REAL(-4.0), IVP_REAL(2.0));
    const ivp_vec3r_t down = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
    const ivp_query_shape_t sphere = ivp_query_shape_sphere(IVP_REAL(0.25));
    const ivp_real_t k_max[2] = { IVP_REAL(10.0), (ivp_real_t)INFINITY };
    for (int i = 0; i < 2; ++i) {
        ivp_world_shapecast_hit_t h;
        IVP_ASSERT_TRUE(ivp_world_shapecast_at(w, ivp_world_time(w), &sphere, &pose, &down, k_max[i], NULL, &h));
        IVP_ASSERT_NEAR(h.distance, 3.25, 1e-3);
        IVP_ASSERT_NEAR(h.hit_normal_ws.k[1], -1.0, 1e-4);
        IVP_ASSERT_TRUE(ivp_world_raycast_at(w, ivp_world_time(w), &pose.pos, &down, k_max[i], NULL, &h));
        IVP_ASSERT_NEAR(h.distance, 3.5, 1e-3);
    }

    ivp_transform_r_t at_origin, bad = pose;
    ivp_transform_identity(&at_origin);
    bad.pos.k[1] = (ivp_real_t)NAN;
    ivp_convex_collide_result_t c;
    IVP_ASSERT_FALSE(ivp_convex_collide(&sphere, &bad, &sphere, &at_origin, &c));
    IVP_ASSERT_TRUE(c.depth <= IVP_REAL(0.0));
    ivp_convex_shapecast_result_t s;
    IVP_ASSERT_FALSE(ivp_convex_shapecast(&sphere, &bad, &down, &sphere, &at_origin, &s));
    IVP_ASSERT_FALSE(ivp_convex_shapecast(&sphere, &pose, &bad.pos, &sphere, &at_origin, &s));
    ivp_world_destroy(w);
    ivp_shape_release(shape);
}

/* ── Rounded cylinders on a large floor ─────────────────────────────────── */

IVP_TEST(rounded_cylinder_rests_on_large_floor)
{
    int fell = 0;
    ivp_result_t res;
    s_rng = 11u;
    for (int i = 0; i < 150; ++i) {
        ivp_world_config_t cfg;
        ivp_world_config_init(&cfg);
        ivp_world_t *w = ivp_world_create(&cfg, &res);
        IVP_ASSERT_TRUE(w != NULL);
        ivp_shape_t *floor_sh = ivp_shape_create_polygon(
            ivp_build_box_surface(NULL, 60.0f, 0.5f, 60.0f), true, &res);
        ivp_body_desc_t d;
        ivp_body_desc_init(&d);
        d.shape = floor_sh;
        d.unmovable = true;
        d.mass = IVP_REAL(1.0);
        d.material.friction = IVP_REAL(0.6);
        ivp_world_create_body(w, &d, &res);

        const double radius = rnd(0.2, 0.6), half_height = rnd(0.2, 0.8);
        ivp_shape_t *cyl = ivp_shape_create_cylinder((ivp_real_t)radius, (ivp_real_t)half_height,
                                                     IVP_REAL(0.04), &res);
        ivp_body_desc_init(&d);
        d.shape = cyl;
        d.mass = IVP_REAL(5.0);
        d.material.friction = IVP_REAL(0.6);
        d.position = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)(-0.7 - radius - half_height),
                               IVP_REAL(0.0));
        const ivp_body_h_t b = ivp_world_create_body(w, &d, &res);
        for (int k = 0; k < 150; ++k) {
            ivp_world_step_psi(w);
            ivp_world_body_state_t st;
            ivp_world_body_get_state(w, b, &st);
            if ((double)st.position.k[1] > -0.5 - 0.15) { fell++; break; }
        }
        ivp_world_destroy(w);
        ivp_shape_release(cyl);
        ivp_shape_release(floor_sh);
    }
    IVP_ASSERT_EQ(fell, 0);
}

int main(void)
{
    IVP_REGISTER(separated_distance_is_exact);
    IVP_REGISTER(box_penetration_is_exact_down_to_touching);
    IVP_REGISTER(sphere_box_overlap_and_sweep_match_closed_form);
    IVP_REGISTER(sweeps_stop_at_first_contact);
    IVP_REGISTER(queries_take_infinite_distances_but_no_nan);
    IVP_REGISTER(rounded_cylinder_rests_on_large_floor);
    IVP_RUN_ALL();
}
