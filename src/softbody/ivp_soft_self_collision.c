/* ivp_soft_self_collision.c -- Collisions of soft bodies with themselves and each other.
 *
 * The refitted QBVH finds the triangles that come close within a substep.
 * Tetrahedral bodies keep their nodes away from their surface triangles. Cloth also
 * keeps its edges from touching and may not pass through itself within a substep:
 * features whose straight paths cross are put back on the side they came from, and
 * what still crosses after a few passes moves as one lump.
 *
 * Cloth looks for pairs in a wider range than it needs and reuses them for the next
 * passes and substeps, while the nodes moved less than that range relative to each
 * other. If they do not fit into the list, every pass walks the tree: no pair is
 * ever left out.
 *
 * Two bodies are treated like two parts of one cloth, whatever they are made of. A
 * tetrahedral body also has an inside: bodies that already overlap may leave it, and a
 * cloth or rod is led out of it, all in one direction.
 * A rod takes part with its segments. Two rods are round: their center lines keep the
 * sum of the radii apart, and may not come much closer on their way either, since lines
 * that are parallel never cross. A rod meets itself in the same way, except where it is
 * only bent. All bodies of an island share the passes, because undoing one crossing can
 * cause another one elsewhere. */
#include "softbody/ivp_soft_internal.h"

#include <math.h>
#include <string.h>

#define SC_PUSH_PASSES   4   /* passes that push crossing features back */
#define SC_MAX_PASSES   60   /* the remaining ones move them as one lump; few need many */
#define SC_REST_GAP     0.1  /* share of the thickness kept by later passes */
/* Edges held a full thickness apart fight the weave of a crumpled sheet, which
 * then never comes to rest. The nodes keep the thickness. */
#define SC_EDGE_GAP      0.25
#define SC_FEATURE_TOL  1.0e-4
/* Pairs of cloth triangles are looked for in a wider range, by this share of the
 * thickness, and then reused until the nodes have moved that far. */
#define SC_SLACK_MIN    0.1
#define SC_SLACK_MAX    1.0
#define SC_CLEAR_GAP    0.01 /* share of the thickness that rules a crossing out */
#define SC_TOUCH_GAP    1.0e-3 /* and the one that counts as crossing */
/* How close the center lines of two rods may come on their way, as a share of the
 * distance they keep at rest: in the first pass, and in later ones, which put them
 * back a little farther */
#define SC_ROD_GAP      0.75
#define SC_ROD_LATE_GAP 0.25
#define SC_ROD_REST_GAP 0.5
#define SC_ROD_PASSES   3   /* that restore the distance; piles of rods need more than one */
/* A round rod cannot turn back within half a circle of its own thickness: parts of one
 * rod that are nearer along it, as a share of the thickness, do not collide. */
#define SC_ROD_BEND     1.5708
#define SC_ROD_REST     0.9 /* share of the distance at rest that parts of a rod keep, if they
                             * are closer than the thickness then */

typedef struct sc_ctx {
    ivp_softbody_inst_t *a, *b; /* the bodies of the first and the second triangle of a
                                 * pair; the same one for self-collision */
    int *overlap;        /* of two bodies at the start of the substep, -1 if not known yet */
    const ivp_softbody_inst_t *led; /* the cloth or rod that is led out of the other body */
    bool        led_through; /* it did not get out: nothing holds any of it back */
    double min_dist;
    double friction;
    bool   no_crossing;  /* features may not pass through each other */
    bool   keep_apart;   /* this pass also restores the thickness */
    bool   lump;         /* this pass moves crossing features as one */
    float  margin;       /* by which the node boxes are grown, on average */
} sc_ctx_t;

/* Two features: a node (4 = 1 + 3) and a triangle, or two edges (2 + 2).
 * c are the weights of the vector between the touching points. */
typedef struct sc_contact {
    double c[4];
    double n[3];
} sc_contact_t;

static inline double sc_dot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void sc_cross(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static inline double sc_det(const double a[3], const double b[3], const double c[3])
{
    double x[3];
    sc_cross(a, b, x);
    return sc_dot(x, c);
}

/* fminf and fmaxf are calls with -frounding-math. */
static inline float sc_min(float a, float b) { return a < b ? a : b; }
static inline float sc_max(float a, float b) { return a > b ? a : b; }

static inline double sc_clamp01(double v)
{
    return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
}

static inline void sc_pos(const ivp_softbody_inst_t *sb, uint32_t i, double p[3])
{
    p[0] = (double)sb->nodes.pos_x[i];
    p[1] = (double)sb->nodes.pos_y[i];
    p[2] = (double)sb->nodes.pos_z[i];
}

/* While the bus runs, the interpolation arrays hold the start of the substep. */
static inline void sc_start(const ivp_softbody_inst_t *sb, uint32_t i, double p[3])
{
    p[0] = (double)sb->nodes.interp_x[i];
    p[1] = (double)sb->nodes.interp_y[i];
    p[2] = (double)sb->nodes.interp_z[i];
}

static inline void sc_rest(const ivp_softbody_inst_t *sb, uint32_t i, double p[3])
{
    const uint32_t o = sb->nodes.orig_node_id[i];
    p[0] = (double)sb->mesh->rest_pos_x[o];
    p[1] = (double)sb->mesh->rest_pos_y[o];
    p[2] = (double)sb->mesh->rest_pos_z[o];
}

void ivp_soft_collision_begin_substep(ivp_softbody_inst_t *sb, bool alone, bool first, int substeps_left)
{
    sb->led_from_before = sb->led_from;
    sb->led_from = 0u;
    if (alone && !sb->self_collision) return;
    if (first) sb->near.valid = false;
    sb->near.this_substep = false;
    sb->near.substeps_left = substeps_left;
    const size_t bytes = (size_t)sb->nodes.count * sizeof(ivp_real_t);
    sb->cached_interp_valid = false;
    memcpy(sb->nodes.interp_x, sb->nodes.pos_x, bytes);
    memcpy(sb->nodes.interp_y, sb->nodes.pos_y, bytes);
    memcpy(sb->nodes.interp_z, sb->nodes.pos_z, bytes);
}

/* Closest points of a node and a triangle. Returns the distance, or a negative
 * value when the features have no usable direction between them. */
static double sc_node_tri_contact(const double x[4][3], sc_contact_t *ct)
{
    const float zero[3] = { 0.0f, 0.0f, 0.0f };
    float v[3][3], bary[3], close[3];
    for (int k = 0; k < 3; ++k) {
        v[0][k] = (float)(x[2][k] - x[1][k]);
        v[1][k] = (float)(x[3][k] - x[1][k]);
        v[2][k] = (float)(x[0][k] - x[1][k]);
    }
    ivp_soft_closest_pt_tri_f(v[2], zero, v[0], v[1], bary, close);
    ct->c[0] = 1.0;
    ct->c[1] = -(double)bary[0];
    ct->c[2] = -(double)bary[1];
    ct->c[3] = -(double)bary[2];
    double d[3];
    for (int k = 0; k < 3; ++k) {
        d[k] = (double)(v[2][k] - close[k]);
    }
    double len = sqrt(sc_dot(d, d));
    if (len > 1.0e-6) {
        for (int k = 0; k < 3; ++k) ct->n[k] = d[k] / len;
        return len;
    }
    double e1[3], e2[3];
    for (int k = 0; k < 3; ++k) {
        e1[k] = x[2][k] - x[1][k];
        e2[k] = x[3][k] - x[1][k];
    }
    sc_cross(e1, e2, ct->n);
    len = sqrt(sc_dot(ct->n, ct->n));
    if (len < 1.0e-9) return -1.0;
    for (int k = 0; k < 3; ++k) ct->n[k] /= len;
    return 0.0;
}

/* Closest points of two edges, both inside the edges: contacts at an end are
 * left to the node tests. Returns a negative value otherwise, and no normal for edges
 * that touch. */
static double sc_edge_edge_contact(const double x[4][3], sc_contact_t *ct)
{
    double e1[3], e2[3], r[3];
    for (int k = 0; k < 3; ++k) {
        e1[k] = x[1][k] - x[0][k];
        e2[k] = x[3][k] - x[2][k];
        r[k] = x[0][k] - x[2][k];
    }
    const double a = sc_dot(e1, e1), b = sc_dot(e1, e2), e = sc_dot(e2, e2);
    const double c = sc_dot(e1, r), f = sc_dot(e2, r);
    const double den = a * e - b * b;
    if (den <= 1.0e-6 * a * e) return -1.0;
    const double u = (b * f - c * e) / den;
    const double w = (a * f - b * c) / den;
    if (u <= 0.0 || u >= 1.0 || w <= 0.0 || w >= 1.0) return -1.0;
    ct->c[0] = 1.0 - u;
    ct->c[1] = u;
    ct->c[2] = w - 1.0;
    ct->c[3] = -w;
    double d[3];
    for (int k = 0; k < 3; ++k) d[k] = r[k] + e1[k] * u - e2[k] * w;
    const double len = sqrt(sc_dot(d, d));
    if (len <= 1.0e-9) {
        ct->n[0] = ct->n[1] = ct->n[2] = 0.0;
        return 0.0;
    }
    for (int k = 0; k < 3; ++k) ct->n[k] = d[k] / len;
    return len;
}

/* Neighbours in the mesh may lie closer than the thickness by design: holding
 * them apart would blow the body up. */
static double sc_limit_to_rest(const ivp_softbody_inst_t *sb, const uint32_t id[4],
                               bool edges, double dist)
{
    double r[4][3];
    sc_contact_t ct;
    for (int i = 0; i < 4; ++i) sc_rest(sb, id[i], r[i]);
    double rest = edges ? sc_edge_edge_contact((const double (*)[3])r, &ct)
                        : sc_node_tri_contact((const double (*)[3])r, &ct);
    if (rest < 0.0 && edges) {
        /* The nearest point is an end of an edge. */
        rest = dist;
        for (int i = 0; i < 4; ++i) {
            const int s = i < 2 ? 2 : 0;
            double e[3], p[3];
            for (int k = 0; k < 3; ++k) {
                e[k] = r[s + 1][k] - r[s][k];
                p[k] = r[i][k] - r[s][k];
            }
            const double ee = sc_dot(e, e);
            const double t = ee > 0.0 ? sc_clamp01(sc_dot(p, e) / ee) : 0.0;
            for (int k = 0; k < 3; ++k) p[k] -= t * e[k];
            const double d = sqrt(sc_dot(p, p));
            if (d < rest) rest = d;
        }
    }
    if (rest < 0.0) rest = 0.0;
    return rest < dist ? rest : dist;
}

/* Moves the two features `target` apart along the contact normal and lets friction
 * take the sliding of this substep. `of` are the bodies of the four nodes. */
static void sc_push_apart(ivp_softbody_inst_t *const of[4], const uint32_t id[4],
                          const sc_contact_t *ct, double target, const sc_ctx_t *ctx)
{
    double w[4], w_eff = 0.0, gap = 0.0, gap_prev = 0.0;
    for (int i = 0; i < 4; ++i) {
        const ivp_softbody_inst_t *sb = of[i];
        double p[3], o[3], q[3];
        w[i] = (double)sb->nodes.inv_mass[id[i]];
        w_eff += w[i] * ct->c[i] * ct->c[i];
        /* Relative to one node, for the float build */
        sc_pos(of[0], id[0], o);
        sc_pos(sb, id[i], p);
        q[0] = (double)sb->nodes.sub_prev_x[id[i]] - o[0];
        q[1] = (double)sb->nodes.sub_prev_y[id[i]] - o[1];
        q[2] = (double)sb->nodes.sub_prev_z[id[i]] - o[2];
        for (int k = 0; k < 3; ++k) p[k] -= o[k];
        gap += ct->c[i] * sc_dot(ct->n, p);
        gap_prev += ct->c[i] * sc_dot(ct->n, q);
    }
    const double pen = target - gap;
    if (pen <= 0.0 || w_eff <= 1.0e-12) return;

    /* What overlapped before the substep is moved apart without gaining speed:
     * the previous positions move along. */
    double old_share = (target - gap_prev) / pen;
    if (old_share < 0.0) old_share = 0.0;
    if (old_share > 1.0) old_share = 1.0;
    double slip[3] = { 0.0, 0.0, 0.0 };
    for (int i = 0; i < 4; ++i) {
        ivp_softbody_inst_t *sb = of[i];
        const uint32_t v = id[i];
        if (w[i] > 0.0) {
            /* Close to a pinned node the others have small weights only. */
            const double most = (double)IVP_SOFT_MAX_LEVER * pen;
            const double s = fmax(-most, fmin(most, w[i] * ct->c[i] * pen / w_eff));
            const double p = s * old_share;
            sb->nodes.pos_x[v] = ivp_soft_canon_real(sb->nodes.pos_x[v] + (ivp_real_t)(s * ct->n[0]));
            sb->nodes.pos_y[v] = ivp_soft_canon_real(sb->nodes.pos_y[v] + (ivp_real_t)(s * ct->n[1]));
            sb->nodes.pos_z[v] = ivp_soft_canon_real(sb->nodes.pos_z[v] + (ivp_real_t)(s * ct->n[2]));
            sb->nodes.sub_prev_x[v] = ivp_soft_canon_real(sb->nodes.sub_prev_x[v] + (ivp_real_t)(p * ct->n[0]));
            sb->nodes.sub_prev_y[v] = ivp_soft_canon_real(sb->nodes.sub_prev_y[v] + (ivp_real_t)(p * ct->n[1]));
            sb->nodes.sub_prev_z[v] = ivp_soft_canon_real(sb->nodes.sub_prev_z[v] + (ivp_real_t)(p * ct->n[2]));
        }
        slip[0] += ct->c[i] * (double)(sb->nodes.pos_x[v] - sb->nodes.sub_prev_x[v]);
        slip[1] += ct->c[i] * (double)(sb->nodes.pos_y[v] - sb->nodes.sub_prev_y[v]);
        slip[2] += ct->c[i] * (double)(sb->nodes.pos_z[v] - sb->nodes.sub_prev_z[v]);
    }
    of[0]->moved = of[3]->moved = true;
    if (ctx->friction <= 0.0) return;

    const double along = sc_dot(slip, ct->n);
    for (int k = 0; k < 3; ++k) slip[k] -= along * ct->n[k];
    const double len = sqrt(sc_dot(slip, slip));
    if (len <= 1.0e-7) return;
    const double max_slip = ctx->friction * pen;
    const double share = (len <= max_slip ? 1.0 : max_slip / len) / w_eff;
    for (int i = 0; i < 4; ++i) {
        if (w[i] <= 0.0) continue;
        ivp_softbody_inst_t *sb = of[i];
        const uint32_t v = id[i];
        const double most = (double)IVP_SOFT_MAX_LEVER * (len <= max_slip ? 1.0 : max_slip / len);
        const double s = fmax(-most, fmin(most, w[i] * ct->c[i] * share));
        sb->nodes.pos_x[v] = ivp_soft_canon_real(sb->nodes.pos_x[v] - (ivp_real_t)(s * slip[0]));
        sb->nodes.pos_y[v] = ivp_soft_canon_real(sb->nodes.pos_y[v] - (ivp_real_t)(s * slip[1]));
        sb->nodes.pos_z[v] = ivp_soft_canon_real(sb->nodes.pos_z[v] - (ivp_real_t)(s * slip[2]));
    }
}

/* Gives the four nodes their common motion since the start of the substep:
 * what moves as one cannot cross. */
static void sc_move_as_lump(ivp_softbody_inst_t *const of[4], const uint32_t id[4])
{
    double sum[3] = { 0.0, 0.0, 0.0 }, mass = 0.0;
    bool held = false;
    for (int i = 0; i < 4; ++i) {
        if (of[i]->nodes.inv_mass[id[i]] <= 0.0f) held = true;
    }
    for (int i = 0; i < 4; ++i) {
        const double w = (double)of[i]->nodes.inv_mass[id[i]];
        double p[3], s[3];
        if (held && w > 0.0) continue;
        const double m = held ? 1.0 : 1.0 / w;
        sc_pos(of[i], id[i], p);
        sc_start(of[i], id[i], s);
        for (int k = 0; k < 3; ++k) sum[k] += m * (p[k] - s[k]);
        mass += m;
    }
    for (int i = 0; i < 4; ++i) {
        ivp_softbody_inst_t *sb = of[i];
        const uint32_t v = id[i];
        if (sb->nodes.inv_mass[v] <= 0.0f) continue;
        sb->nodes.pos_x[v] = ivp_soft_canon_real(sb->nodes.interp_x[v] + (ivp_real_t)(sum[0] / mass));
        sb->nodes.pos_y[v] = ivp_soft_canon_real(sb->nodes.interp_y[v] + (ivp_real_t)(sum[1] / mass));
        sb->nodes.pos_z[v] = ivp_soft_canon_real(sb->nodes.interp_z[v] + (ivp_real_t)(sum[2] / mass));
    }
    of[0]->moved = of[3]->moved = true;
}

static double sc_cubic(const double k[4], double t)
{
    return ((k[3] * t + k[2]) * t + k[1]) * t + k[0];
}

/* Tests whether the features meet at time t, when their nodes are coplanar. */
static bool sc_meet_at(const double e[3][3], const double d[3][3], double t,
                       bool edges, const double rel[4][3], sc_contact_t *ct)
{
    double v[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int k = 0; k < 3; ++k) v[i][k] = e[i][k] + t * d[i][k];
    }
    sc_cross(v[0], v[1], ct->n);
    const double nn = sc_dot(ct->n, ct->n);
    const double a = sc_dot(v[0], v[0]), b = sc_dot(v[0], v[1]), c = sc_dot(v[1], v[1]);
    if (nn <= 1.0e-12 * a * c) return false;
    const double p = sc_dot(v[2], v[0]), q = sc_dot(v[2], v[1]);
    double s = (p * c - q * b) / nn; /* v2 = s v0 + r v1 */
    double r = (q * a - p * b) / nn;
    if (edges) {
        r = -r;
        if (s < -SC_FEATURE_TOL || s > 1.0 + SC_FEATURE_TOL ||
            r < -SC_FEATURE_TOL || r > 1.0 + SC_FEATURE_TOL) return false;
        s = sc_clamp01(s);
        r = sc_clamp01(r);
        ct->c[0] = 1.0 - s;
        ct->c[1] = s;
        ct->c[2] = r - 1.0;
        ct->c[3] = -r;
    } else {
        if (s < -SC_FEATURE_TOL || r < -SC_FEATURE_TOL || s + r > 1.0 + SC_FEATURE_TOL) return false;
        s = sc_clamp01(s);
        r = sc_clamp01(r);
        if (s + r > 1.0) r = 1.0 - s;
        ct->c[0] = 1.0;
        ct->c[1] = s + r - 1.0;
        ct->c[2] = -s;
        ct->c[3] = -r;
    }
    double closing = 0.0;
    for (int i = 0; i < 4; ++i) closing += ct->c[i] * sc_dot(ct->n, rel[i]);
    if (closing == 0.0) return false;
    const double inv = (closing < 0.0 ? 1.0 : -1.0) / sqrt(nn);
    for (int k = 0; k < 3; ++k) ct->n[k] *= inv;
    return true;
}

/* First time in (0, 1] at which the straight paths of the features cross */
static bool sc_find_crossing(const double x0[4][3], const double x1[4][3],
                             bool edges, sc_contact_t *ct)
{
    /* Node 0 against triangle 1 2 3: base 1. Edge 0 1 against edge 2 3: base 0. */
    const int base = edges ? 0 : 1;
    const int tip[3] = { edges ? 1 : 2, 3, edges ? 2 : 0 };
    const int from[3] = { base, edges ? 2 : 1, base };
    double e[3][3], d[3][3], rel[4][3];
    for (int i = 0; i < 4; ++i) {
        for (int k = 0; k < 3; ++k) rel[i][k] = x1[i][k] - x0[i][k];
    }
    for (int i = 0; i < 3; ++i) {
        for (int k = 0; k < 3; ++k) {
            e[i][k] = x0[tip[i]][k] - x0[from[i]][k];
            d[i][k] = rel[tip[i]][k] - rel[from[i]][k];
        }
    }
    const double k3 = sc_det(d[0], d[1], d[2]);
    const double k2 = sc_det(d[0], d[1], e[2]) + sc_det(d[0], e[1], d[2]) + sc_det(e[0], d[1], d[2]);
    const double k1 = sc_det(d[0], e[1], e[2]) + sc_det(e[0], d[1], e[2]) + sc_det(e[0], e[1], d[2]);
    const double k0 = sc_det(e[0], e[1], e[2]);
    const double b1 = k0 + k1 / 3.0;
    const double b2 = k0 + (2.0 * k1 + k2) / 3.0;
    const double b3 = k0 + k1 + k2 + k3;
    if ((k0 > 0.0 && b1 > 0.0 && b2 > 0.0 && b3 > 0.0) ||
        (k0 < 0.0 && b1 < 0.0 && b2 < 0.0 && b3 < 0.0)) return false;

    /* Between the extrema the volume is monotonic. */
    const double k[4] = { k0, k1, k2, k3 };
    double knot[4] = { 0.0, 1.0, 1.0, 1.0 };
    int knots = 1;
    const double disc = k2 * k2 - 3.0 * k3 * k1;
    if (disc > 0.0) {
        const double q = -(k2 + (k2 >= 0.0 ? sqrt(disc) : -sqrt(disc)));
        double r1 = k3 != 0.0 ? q / (3.0 * k3) : 2.0;
        double r2 = q != 0.0 ? k1 / q : 2.0;
        if (r1 > r2) { const double s = r1; r1 = r2; r2 = s; }
        if (r1 > 0.0 && r1 < 1.0) knot[knots++] = r1;
        if (r2 > 0.0 && r2 < 1.0) knot[knots++] = r2;
    }
    knot[knots++] = 1.0;

    double lo = 0.0, f_lo = k0;
    for (int i = 1; i < knots; ++i) {
        const double hi = knot[i];
        const double f_hi = sc_cubic(k, hi);
        if ((f_lo < 0.0 && f_hi >= 0.0) || (f_lo > 0.0 && f_hi <= 0.0)) {
            double a = lo, b = hi;
            for (int it = 0; it < 48 && b - a > 1.0e-13; ++it) {
                const double m = 0.5 * (a + b);
                if ((sc_cubic(k, m) > 0.0) == (f_lo > 0.0)) a = m; else b = m;
            }
            if (sc_meet_at((const double (*)[3])e, (const double (*)[3])d, b, edges,
                           (const double (*)[3])rel, ct)) return true;
        }
        lo = hi;
        f_lo = f_hi;
    }
    return false;
}

static bool sc_segment_hits_tri(const double p[3], const double q[3], const double t[3][3])
{
    double e1[3], e2[3], d[3], s[3], h[3], r[3];
    for (int k = 0; k < 3; ++k) {
        e1[k] = t[1][k] - t[0][k];
        e2[k] = t[2][k] - t[0][k];
        d[k] = q[k] - p[k];
        s[k] = p[k] - t[0][k];
    }
    sc_cross(d, e2, h);
    const double det = sc_dot(e1, h);
    if (det == 0.0) return false;
    const double u = sc_dot(s, h) / det;
    sc_cross(s, e1, r);
    const double v = sc_dot(d, r) / det;
    const double w = sc_dot(e2, r) / det;
    return u >= 0.0 && v >= 0.0 && u + v <= 1.0 && w >= 0.0 && w <= 1.0;
}

static bool sc_has_node(const uint32_t *t, uint32_t v)
{
    return t[0] == v || t[1] == v || t[2] == v;
}

/* Triangles that already cut each other must be free to come apart. A node
 * that they share is no cut. */
static bool sc_cut_at_start(const sc_ctx_t *ctx, const uint32_t *va, const uint32_t *vb)
{
    const bool same = ctx->a == ctx->b;
    double a[3][3], b[3][3], o[3];
    sc_start(ctx->a, va[0], o);
    for (int i = 0; i < 3; ++i) {
        sc_start(ctx->a, va[i], a[i]);
        sc_start(ctx->b, vb[i], b[i]);
        for (int k = 0; k < 3; ++k) {
            a[i][k] -= o[k];
            b[i][k] -= o[k];
        }
    }
    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3;
        if (!(same && (sc_has_node(vb, va[i]) || sc_has_node(vb, va[j]))) &&
            sc_segment_hits_tri(a[i], a[j], (const double (*)[3])b)) return true;
        if (!(same && (sc_has_node(va, vb[i]) || sc_has_node(va, vb[j]))) &&
            sc_segment_hits_tri(b[i], b[j], (const double (*)[3])a)) return true;
    }
    return false;
}

/* Is what touches the triangle `tri` of the tetrahedral body on the inside of it?
 * n points from the body to that. The triangle's own tetrahedron lies behind any
 * plane that touches the surface from outside. */
static bool sc_is_inside(const ivp_softbody_inst_t *sb, uint32_t tri, uint32_t node, const double n[3])
{
    if (sb->mesh->kind != IVP_SOFTBODY_TET_VOLUME || !sb->tri_owner_tet) return false;
    const uint32_t *tv = sb->tet_nodes + (size_t)sb->tri_owner_tet[tri] * 4u;
    double p[3], q[3], out = 0.0;
    sc_start(sb, node, p);
    for (int i = 0; i < 4; ++i) {
        sc_start(sb, tv[i], q);
        for (int k = 0; k < 3; ++k) out += n[k] * (p[k] - q[k]);
    }
    return out < 0.0;
}

static bool sc_same_origin(const ivp_softbody_inst_t *sb, uint32_t a, uint32_t b)
{
    return sb->nodes.orig_node_id[a] == sb->nodes.orig_node_id[b];
}

/* The direction between the nearest points of two edges, ends included */
static void sc_edge_direction(const double x[4][3], double n[3])
{
    double e1[3], e2[3], r[3];
    for (int k = 0; k < 3; ++k) {
        e1[k] = x[1][k] - x[0][k];
        e2[k] = x[3][k] - x[2][k];
        r[k] = x[0][k] - x[2][k];
    }
    const double a = sc_dot(e1, e1), b = sc_dot(e1, e2), e = sc_dot(e2, e2);
    const double c = sc_dot(e1, r), f = sc_dot(e2, r);
    const double den = a * e - b * b;
    double u = den > 0.0 ? sc_clamp01((b * f - c * e) / den) : 0.0;
    const double w = e > 0.0 ? sc_clamp01((b * u + f) / e) : 0.0;
    u = a > 0.0 ? sc_clamp01((b * w - c) / a) : 0.0;
    for (int k = 0; k < 3; ++k) n[k] = r[k] + e1[k] * u - e2[k] * w;
}

/* Shows cheaply that the paths of two features do not cross. They are straight:
 * if the first feature is beyond the second one along some direction both at the
 * start and now, it is so all the way. The direction between the nearest points
 * (`n`, when the features are `dist` >= 0 apart) mostly does. */
static bool sc_stay_apart(const double x0[4][3], const double x1[4][3], bool edges,
                          double dist, const double n[3], double gap)
{
    double dir[3] = { n[0], n[1], n[2] };
    if (dist < 0.0) {
        if (!edges) return false;
        sc_edge_direction(x1, dir);
        gap *= sqrt(sc_dot(dir, dir));
    }
    const int split = edges ? 2 : 1;
    double lo = 1.0e30, hi = -1.0e30;
    for (int i = 0; i < 4; ++i) {
        const double p = sc_dot(x0[i], dir), q = sc_dot(x1[i], dir);
        const double least = p < q ? p : q, most = p < q ? q : p;
        if (i < split) lo = least < lo ? least : lo;
        else hi = most > hi ? most : hi;
    }
    return lo - hi > gap;
}

/* By how much to grow the boxes of the nodes. Passes that only look for crossings
 * still have to find edges that touch. */
static float sc_box_margin(const ivp_softbody_inst_t *sb, bool keep_apart)
{
    return (float)((double)sb->material.thickness * (keep_apart ? 1.0 : SC_TOUCH_GAP / SC_EDGE_GAP));
}

/* Keeps nodes that were moved in their boxes. */
static void sc_grow_boxes(ivp_softbody_inst_t *const of[4], const uint32_t id[4], const double c[4],
                          const sc_ctx_t *ctx)
{
    for (int i = 0; i < 4; ++i) {
        ivp_softbody_inst_t *sb = of[i];
        const uint32_t v = id[i];
        const float margin = sc_box_margin(sb, ctx->keep_apart);
        if (c[i] == 0.0 || sb->nodes.inv_mass[v] <= 0.0f) continue;
        const float p[3] = {
            (float)sb->nodes.pos_x[v], (float)sb->nodes.pos_y[v], (float)sb->nodes.pos_z[v]
        };
        float *box = sb->qbvh.node_boxes + (size_t)v * IVP_SOFT_BOX_STRIDE;
        for (int k = 0; k < 3; ++k) {
            box[k] = sc_min(box[k], p[k] - margin);
            box[k + 4] = sc_max(box[k + 4], p[k] + margin);
        }
    }
}

/* Features that end up touching, such as layers that a floor presses into one plane,
 * may be on either side of each other after rounding. Takes the normal of the contact
 * `ct` that points to the side the first feature came from. */
static bool sc_face_start(const double x0[4][3], const double x1[4][3], bool edges,
                          const sc_contact_t *ct, sc_contact_t *out)
{
    const int base = edges ? 0 : 1;
    double u[3], v[3], side = 0.0;
    for (int k = 0; k < 3; ++k) {
        u[k] = x1[edges ? 1 : 2][k] - x1[base][k];
        v[k] = x1[3][k] - x1[edges ? 2 : 1][k];
    }
    *out = *ct;
    sc_cross(u, v, out->n);
    const double nn = sc_dot(out->n, out->n);
    if (nn <= 1.0e-12 * sc_dot(u, u) * sc_dot(v, v)) return false;
    for (int i = 0; i < 4; ++i) side += out->c[i] * sc_dot(out->n, x0[i]);
    if (side == 0.0) return false;
    const double inv = (side > 0.0 ? 1.0 : -1.0) / sqrt(nn);
    for (int k = 0; k < 3; ++k) out->n[k] *= inv;
    return true;
}

typedef enum sc_result { SC_CLEAR, SC_MOVED, SC_CUT } sc_result_t;

/* The top bits of the triangles of a pair: the place of the common node in each, or
 * SC_NO_NODE in the first one. */
#define SC_TRI_BITS 30u
#define SC_TRI_MASK ((1u << SC_TRI_BITS) - 1u)
#define SC_NO_NODE  3u

typedef struct sc_tri_pair {
    const uint32_t *va, *vb; /* nodes; for a segment of a rod, the second one twice */
    uint32_t        ta, tb;
} sc_tri_pair_t;

static inline sc_tri_pair_t sc_pair_nodes(const sc_ctx_t *ctx, const ivp_soft_tri_pair_t *pair,
                                          uint32_t segment[3])
{
    sc_tri_pair_t t;
    t.ta = pair->a & SC_TRI_MASK;
    t.tb = pair->b & SC_TRI_MASK;
    t.vb = ctx->b->tri_nodes + (size_t)t.tb * 3u;
    if (ctx->a->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        segment[0] = ctx->a->mesh->edge_indices[(size_t)t.ta * 2u];
        segment[1] = segment[2] = ctx->a->mesh->edge_indices[(size_t)t.ta * 2u + 1u];
        t.va = segment;
    } else {
        t.va = ctx->a->tri_nodes + (size_t)t.ta * 3u;
    }
    return t;
}

static void sc_find_cut(ivp_softbody_inst_t *sb, const ivp_soft_tri_pair_t *pairs,
                        uint32_t count, void *user)
{
    (void)sb;
    const sc_ctx_t *ctx = (const sc_ctx_t *)user;
    for (uint32_t p = 0u; p < count && *ctx->overlap <= 0; ++p) {
        uint32_t segment[3];
        const sc_tri_pair_t t = sc_pair_nodes(ctx, &pairs[p], segment);
        if (sc_cut_at_start(ctx, t.va, t.vb)) *ctx->overlap = 1;
    }
}

/* Was the node of `in` inside the closed surface of `sb` at the start? */
static bool sc_node_starts_inside(const ivp_softbody_inst_t *in, uint32_t node,
                                  const ivp_softbody_inst_t *sb)
{
    if (sb->mesh->kind != IVP_SOFTBODY_TET_VOLUME) return false;
    /* To a point beyond the body, in a direction that hardly hits an edge */
    const double far[3] = {
        (double)(sb->swept_box[4] - sb->swept_box[0]) * 2.0,
        (double)(sb->swept_box[5] - sb->swept_box[1]) * 0.371,
        (double)(sb->swept_box[6] - sb->swept_box[2]) * 0.217
    };
    const double zero[3] = { 0.0, 0.0, 0.0 };
    double o[3];
    bool inside = false;
    sc_start(in, node, o);
    for (int k = 0; k < 3; ++k) {
        if (o[k] < (double)sb->swept_box[k] || o[k] > (double)sb->swept_box[k + 4]) return false;
    }
    for (uint32_t i = 0u; i < sb->active_tri_count; ++i) {
        double x[3][3];
        for (int j = 0; j < 3; ++j) {
            sc_start(sb, sb->tri_nodes[(size_t)i * 3u + (size_t)j], x[j]);
            for (int k = 0; k < 3; ++k) x[j][k] -= o[k];
        }
        if (sc_segment_hits_tri(zero, far, (const double (*)[3])x)) inside = !inside;
    }
    return inside;
}

/* The boxes of the trees cover the start of the substep. */
static bool sc_overlap_at_start(const sc_ctx_t *ctx)
{
    if (*ctx->overlap >= 0) return *ctx->overlap > 0;
    sc_ctx_t c = *ctx;
    *ctx->overlap = 0;
    if (ctx->a->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        ivp_dqbvh_visit_rod_pairs(ctx->a, ctx->b, sc_find_cut, &c);
    } else {
        ivp_dqbvh_visit_body_pairs(ctx->a, ctx->b, sc_find_cut, &c);
    }
    /* If they do not cut each other, any node tells. */
    if (*ctx->overlap == 0 && (sc_node_starts_inside(ctx->a, 0u, ctx->b) ||
                               sc_node_starts_inside(ctx->b, 0u, ctx->a))) {
        *ctx->overlap = 1;
    }
    return *ctx->overlap > 0;
}

/* Are the features of bodies that overlap about to come apart? n points from the
 * second feature to the first one. */
static bool sc_leaves_inside(const sc_ctx_t *ctx, const ivp_softbody_inst_t *first,
                             const ivp_softbody_inst_t *second, const sc_tri_pair_t *t, bool swap,
                             const uint32_t id[4], bool edges, const double n[3])
{
    const double back[3] = { -n[0], -n[1], -n[2] };
    /* Two volumes are pushed apart by their nodes: their surfaces must not hold them. */
    if (first->mesh->kind == IVP_SOFTBODY_TET_VOLUME && second->mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
        return sc_overlap_at_start(ctx);
    }
    return (sc_is_inside(second, swap ? t->ta : t->tb, id[edges ? 2 : 1], n) ||
            sc_is_inside(first, swap ? t->tb : t->ta, id[0], back)) && sc_overlap_at_start(ctx);
}

/* Would moving the features apart along n, from the second to the first one, put a part
 * of a cloth or rod back that is led out of the other body? */
static bool sc_holds_back(const sc_ctx_t *ctx, const ivp_softbody_inst_t *first,
                          const uint32_t id[4], bool edges, const double n[3])
{
    const ivp_softbody_inst_t *const led = ctx->led;
    if (!led) return false;
    const int split = edges ? 2 : 1, from = led == first ? 0 : split, to = led == first ? split : 4;
    const double along = sc_dot(n, led->led_way);
    if (led == first ? along >= 0.0 : along <= 0.0) return false;
    if (ctx->led_through && fabs(along) > IVP_SOFT_LED_BLOCKED) return true;
    for (int i = from; i < to; ++i) {
        if (led->node_has_tri[id[i]]) return true;
    }
    return false;
}

/* Two features of a pair of triangles. `swap`: the first one belongs to the second
 * triangle. */
static sc_result_t sc_solve_features(const sc_ctx_t *ctx, const sc_tri_pair_t *t,
                                     const uint32_t id[4], bool edges, bool swap)
{
    const bool same = ctx->a == ctx->b;
    const int split = edges ? 2 : 1;
    ivp_softbody_inst_t *const first = swap ? ctx->b : ctx->a, *const second = swap ? ctx->a : ctx->b;
    ivp_softbody_inst_t *const of[4] = { first, edges ? first : second, second, second };
    double x0[4][3], x1[4][3], o[3];
    float w = 0.0f;
    sc_pos(first, id[0], o);
    for (int i = 0; i < 4; ++i) {
        w += of[i]->nodes.inv_mass[id[i]];
        sc_pos(of[i], id[i], x1[i]);
        sc_start(of[i], id[i], x0[i]);
        for (int k = 0; k < 3; ++k) {
            x1[i][k] -= o[k];
            x0[i][k] -= o[k];
        }
    }
    if (w <= 0.0f) return SC_CLEAR;

    sc_contact_t ct = { { 0.0 }, { 0.0 } };
    const double dist = edges ? sc_edge_edge_contact((const double (*)[3])x1, &ct)
                              : sc_node_tri_contact((const double (*)[3])x1, &ct);
    if (ctx->no_crossing) {
        /* The two halves of a torn node start at the same point. */
        for (int i = 0; same && i < split; ++i) {
            for (int j = split; j < 4; ++j) {
                if (sc_same_origin(first, id[i], id[j])) return SC_CLEAR;
            }
        }
        if (!sc_stay_apart((const double (*)[3])x0, (const double (*)[3])x1, edges, dist, ct.n,
                           ctx->min_dist * SC_CLEAR_GAP)) {
            sc_contact_t cross;
            if (sc_find_crossing((const double (*)[3])x0, (const double (*)[3])x1, edges, &cross) ||
                (dist >= 0.0 && dist < ctx->min_dist * SC_TOUCH_GAP &&
                 sc_face_start((const double (*)[3])x0, (const double (*)[3])x1, edges, &ct, &cross))) {
                if (sc_cut_at_start(ctx, t->va, t->vb)) return SC_CUT;
                if (!same && (sc_holds_back(ctx, first, id, edges, cross.n) ||
                              sc_leaves_inside(ctx, first, second, t, swap, id, edges, cross.n))) return SC_CLEAR;
                if (ctx->lump) {
                    sc_move_as_lump(of, id);
                } else {
                    const double target = ctx->min_dist * (ctx->keep_apart ? 1.0 : SC_REST_GAP);
                    sc_push_apart(of, id, &cross, same ? sc_limit_to_rest(first, id, edges, target) : target, ctx);
                }
                static const double all[4] = { 1.0, 1.0, 1.0, 1.0 };
                sc_grow_boxes(of, id, all, ctx);
                return SC_MOVED;
            }
        }
    }
    const double want = ctx->min_dist * (edges ? SC_EDGE_GAP : 1.0);
    if (!ctx->keep_apart || dist < 0.0 || (edges && dist == 0.0) || dist >= want) return SC_CLEAR;
    if (!same) {
        /* ivp_soft_push_nodes_out_of_tets does these. */
        if (!edges && second->mesh->kind == IVP_SOFTBODY_TET_VOLUME) return SC_CLEAR;
        if (sc_holds_back(ctx, first, id, edges, ct.n)) return SC_CLEAR;
        if (sc_leaves_inside(ctx, first, second, t, swap, id, edges, ct.n)) return SC_CLEAR;
    }
    const double target = same ? sc_limit_to_rest(first, id, edges, want) : want;
    if (dist >= target) return SC_CLEAR;
    sc_push_apart(of, id, &ct, target, ctx);
    sc_grow_boxes(of, id, ct.c, ctx);
    return SC_MOVED;
}

#if IVP_ARM64_NEON
typedef float32x4_t sc_f4_t;
static inline sc_f4_t sc_f4_load(const float *p) { return vld1q_f32(p); }
static inline sc_f4_t sc_f4_add(sc_f4_t a, sc_f4_t b) { return vaddq_f32(a, b); }
static inline sc_f4_t sc_f4_sub(sc_f4_t a, sc_f4_t b) { return vsubq_f32(a, b); }
static inline sc_f4_t sc_f4_mul(sc_f4_t a, sc_f4_t b) { return vmulq_f32(a, b); }
static inline sc_f4_t sc_f4_scale(sc_f4_t a, float b) { return vmulq_n_f32(a, b); }
static inline sc_f4_t sc_f4_abs(sc_f4_t a) { return vabsq_f32(a); }
static inline sc_f4_t sc_f4_min(sc_f4_t a, sc_f4_t b) { return vminq_f32(a, b); }
static inline sc_f4_t sc_f4_max(sc_f4_t a, sc_f4_t b) { return vmaxq_f32(a, b); }
static inline float sc_f4_sum(sc_f4_t a) { return vaddvq_f32(a); }
/* Whether a <= b and c <= d in all lanes */
static inline unsigned sc_f4_all_le(sc_f4_t a, sc_f4_t b, sc_f4_t c, sc_f4_t d)
{
    /* By the signs of the differences: with -frounding-math, clang splits vector
     * comparisons into scalar ones. */
    const int32x4_t ab = vreinterpretq_s32_f32(vsubq_f32(b, a));
    const int32x4_t cd = vreinterpretq_s32_f32(vsubq_f32(d, c));
    return vminvq_s32(vorrq_s32(ab, cd)) >= 0;
}
#else
typedef struct sc_f4 { float v[4]; } sc_f4_t;
#define SC_F4_OP(name, args, expr)                       \
    static inline sc_f4_t name args                      \
    {                                                    \
        sc_f4_t r;                                       \
        for (int k = 0; k < 4; ++k) r.v[k] = (expr);     \
        return r;                                        \
    }
SC_F4_OP(sc_f4_load, (const float *p), p[k])
SC_F4_OP(sc_f4_add, (sc_f4_t a, sc_f4_t b), a.v[k] + b.v[k])
SC_F4_OP(sc_f4_sub, (sc_f4_t a, sc_f4_t b), a.v[k] - b.v[k])
SC_F4_OP(sc_f4_mul, (sc_f4_t a, sc_f4_t b), a.v[k] * b.v[k])
SC_F4_OP(sc_f4_scale, (sc_f4_t a, float b), a.v[k] * b)
SC_F4_OP(sc_f4_abs, (sc_f4_t a), fabsf(a.v[k]))
SC_F4_OP(sc_f4_min, (sc_f4_t a, sc_f4_t b), a.v[k] < b.v[k] ? a.v[k] : b.v[k])
SC_F4_OP(sc_f4_max, (sc_f4_t a, sc_f4_t b), a.v[k] > b.v[k] ? a.v[k] : b.v[k])
#undef SC_F4_OP
static inline float sc_f4_sum(sc_f4_t a) { return (a.v[0] + a.v[1]) + (a.v[2] + a.v[3]); }
static inline unsigned sc_f4_all_le(sc_f4_t a, sc_f4_t b, sc_f4_t c, sc_f4_t d)
{
    unsigned r = 1u;
    for (int k = 0; k < 4; ++k) r &= (unsigned)(a.v[k] <= b.v[k]) & (unsigned)(c.v[k] <= d.v[k]);
    return r;
}
#endif

typedef struct sc_box {
    sc_f4_t lo, hi;
} sc_box_t;

static inline sc_box_t sc_load_box(const float *p)
{
    const sc_box_t b = { sc_f4_load(p), sc_f4_load(p + 4) };
    return b;
}

static inline sc_box_t sc_join_boxes(sc_box_t a, sc_box_t b)
{
    const sc_box_t r = { sc_f4_min(a.lo, b.lo), sc_f4_max(a.hi, b.hi) };
    return r;
}

static inline sc_box_t sc_shrink_box(sc_box_t a, sc_f4_t by)
{
    const sc_box_t r = { sc_f4_add(a.lo, by), sc_f4_sub(a.hi, by) };
    return r;
}

static inline unsigned sc_boxes_meet(sc_box_t a, sc_box_t b)
{
    return sc_f4_all_le(a.lo, b.hi, b.lo, a.hi);
}

#define SC_NODES_CLEAR 1u
#define SC_EDGES_CLEAR 2u

static bool sc_turned(const double a[3], const double b[3])
{
    const double d = sc_dot(a, b);
    return d <= 0.0 || 4.0 * d * d <= sc_dot(a, a) * sc_dot(b, b); /* by 60 degrees */
}

/* Triangles with a common edge cannot cut each other while they open away from it to
 * different sides. Did they fold onto each other at the start or now, or turn so far
 * that they may have in between? */
static bool sc_may_fold_over(const ivp_softbody_inst_t *sb, const uint32_t *va, const uint32_t *vb,
                             bool swept)
{
    uint32_t edge[2] = { va[0], va[0] }, tip[2] = { va[0], vb[0] };
    int n = 0;
    for (int i = 0; i < 3; ++i) {
        if (sc_has_node(vb, va[i])) edge[n++ & 1] = va[i];
        else tip[0] = va[i];
        if (!sc_has_node(va, vb[i])) tip[1] = vb[i];
    }
    double e[2][3], w[2][2][3]; /* now and at the start: the edge, and from it to the tips */
    for (int when = 0; when < (swept ? 2 : 1); ++when) {
        double o[3];
        if (when) sc_start(sb, edge[0], o); else sc_pos(sb, edge[0], o);
        if (when) sc_start(sb, edge[1], e[when]); else sc_pos(sb, edge[1], e[when]);
        for (int k = 0; k < 3; ++k) e[when][k] -= o[k];
        const double ee = sc_dot(e[when], e[when]);
        if (ee <= 0.0) return true;
        for (int i = 0; i < 2; ++i) {
            double *v = w[when][i];
            if (when) sc_start(sb, tip[i], v); else sc_pos(sb, tip[i], v);
            for (int k = 0; k < 3; ++k) v[k] -= o[k];
            const double t = sc_dot(v, e[when]) / ee;
            for (int k = 0; k < 3; ++k) v[k] -= t * e[when][k];
        }
        if (sc_dot(w[when][0], w[when][1]) > 0.0) return true;
    }
    return swept && (sc_turned(e[0], e[1]) || sc_turned(w[0][0], w[1][0]) || sc_turned(w[0][1], w[1][1]));
}

/* How far apart are the boxes of the nodes of two triangles, without the margin,
 * along the line between the triangles? Tells which features need no test; those
 * with a common node (a and b are its places in the triangles) never do. Which case
 * applies is hard to predict: hardly any branches here. */
static unsigned sc_clear_features(const float *const na[3], const float *const nb[3],
                                  bool common, int a, int b, float margin)
{
    static const int next[3] = { 1, 2, 0 }, prev[3] = { 2, 0, 1 };
    sc_f4_t mid[2][3], ext[2][3]; /* twice the middle and the extent */
    for (int i = 0; i < 3; ++i) {
        const sc_f4_t a0 = sc_f4_load(na[i]), a1 = sc_f4_load(na[i] + 4);
        const sc_f4_t b0 = sc_f4_load(nb[i]), b1 = sc_f4_load(nb[i] + 4);
        mid[0][i] = sc_f4_add(a0, a1);
        ext[0][i] = sc_f4_sub(a1, a0);
        mid[1][i] = sc_f4_add(b0, b1);
        ext[1][i] = sc_f4_sub(b1, b0);
    }
    /* From the middle of b to that of a. Triangles that start at a common node:
     * roughly the direction that splits their angle. */
    const sc_f4_t o = mid[0][a], o3 = sc_f4_scale(o, 3.0f);
    const sc_f4_t da = sc_f4_sub(sc_f4_add(sc_f4_add(mid[0][0], mid[0][1]), mid[0][2]), o3);
    const sc_f4_t db = sc_f4_sub(sc_f4_add(sc_f4_add(mid[1][0], mid[1][1]), mid[1][2]), o3);
    const float la = sc_f4_sum(sc_f4_abs(da)), lb = sc_f4_sum(sc_f4_abs(db));
    const sc_f4_t dir = sc_f4_sub(sc_f4_scale(da, common ? lb : 1.0f), sc_f4_scale(db, common ? la : 1.0f));
    const sc_f4_t mag = sc_f4_abs(dir);
    const float sum = sc_f4_sum(mag);
    const float len2 = sc_f4_sum(sc_f4_mul(dir, dir));
    float lo[3], hi[3];
    for (int i = 0; i < 3; ++i) {
        const sc_f4_t ca = sc_f4_mul(dir, sc_f4_sub(mid[0][i], o));
        const sc_f4_t cb = sc_f4_mul(dir, sc_f4_sub(mid[1][i], o));
        lo[i] = sc_f4_sum(sc_f4_sub(ca, sc_f4_mul(mag, ext[0][i])));
        hi[i] = sc_f4_sum(sc_f4_add(cb, sc_f4_mul(mag, ext[1][i])));
    }
    const float l = sc_min(lo[next[a]], lo[prev[a]]), l_all = sc_min(l, lo[a]);
    const float h = sc_max(hi[next[b]], hi[prev[b]]), h_all = sc_max(h, hi[b]);
    const float gap = (common ? sc_min(l - h_all, l_all - h) : l_all - h_all) +
                      (4.0f * margin - 2.0e-5f) * sum;
    const float need2 = 16.0f * margin * margin * len2;
    const float edge_need2 = need2 * (float)(SC_EDGE_GAP * SC_EDGE_GAP);
    const unsigned far = gap > 0.0f;
    return ((far & (unsigned)(gap * gap > need2)) * SC_NODES_CLEAR) |
           ((far & (unsigned)(gap * gap > edge_need2)) * SC_EDGES_CLEAR);
}

/* Adds the common node to a pair. Returns whether they have a common edge. */
static bool sc_tag_pair(const ivp_softbody_inst_t *sb, ivp_soft_tri_pair_t *pair)
{
    /* By the bits of the common nodes: the place of a single one */
    static const uint8_t place[8] = { SC_NO_NODE, 0, 1, SC_NO_NODE, 2, SC_NO_NODE, SC_NO_NODE, SC_NO_NODE };
    static const uint8_t two[8] = { 0, 0, 0, 1, 0, 1, 1, 0 };
    const uint32_t *va = sb->tri_nodes + (size_t)pair->a * 3u;
    const uint32_t *vb = sb->tri_nodes + (size_t)pair->b * 3u;
    const uint32_t a0 = va[0], a1 = va[1], a2 = va[2], b0 = vb[0], b1 = vb[1], b2 = vb[2];
    const unsigned in_a = (unsigned)((a0 == b0) | (a0 == b1) | (a0 == b2)) |
                          (unsigned)((a1 == b0) | (a1 == b1) | (a1 == b2)) << 1 |
                          (unsigned)((a2 == b0) | (a2 == b1) | (a2 == b2)) << 2;
    const unsigned in_b = (unsigned)((b1 == a0) | (b1 == a1) | (b1 == a2)) |
                          (unsigned)((b2 == a0) | (b2 == a1) | (b2 == a2)) << 1;
    pair->a |= (uint32_t)place[in_a] << SC_TRI_BITS;
    pair->b |= in_b << SC_TRI_BITS; /* no bit: the first node */
    return two[in_a] != 0u;
}

static unsigned sc_pair_clear(const sc_ctx_t *ctx, const ivp_soft_tri_pair_t *pair, float margin)
{
    uint32_t segment[3];
    const sc_tri_pair_t t = sc_pair_nodes(ctx, pair, segment);
    const float *na[3], *nb[3];
    for (int i = 0; i < 3; ++i) {
        na[i] = ctx->a->qbvh.node_boxes + (size_t)t.va[i] * IVP_SOFT_BOX_STRIDE;
        nb[i] = ctx->b->qbvh.node_boxes + (size_t)t.vb[i] * IVP_SOFT_BOX_STRIDE;
    }
    const bool common = (pair->a >> SC_TRI_BITS) != SC_NO_NODE;
    return sc_clear_features(na, nb, common, common ? (int)(pair->a >> SC_TRI_BITS) : 0,
                             common ? (int)(pair->b >> SC_TRI_BITS) : 0, margin);
}

static void sc_solve_tri_pair(const sc_ctx_t *ctx, const ivp_soft_tri_pair_t *pair, unsigned clear)
{
    static const int next[3] = { 1, 2, 0 };
    const bool same = ctx->a == ctx->b;
    const bool rod = !same && ctx->a->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD;
    uint32_t segment[3];
    const sc_tri_pair_t t = sc_pair_nodes(ctx, pair, segment);
    const uint32_t *const va = t.va, *const vb = t.vb;
    /* A segment tests its two nodes and itself. */
    const unsigned own_a = rod ? 0x0bu : ctx->a->tri_features[t.ta];
    const unsigned own_b = rod ? ctx->b->tri_features[t.tb] & 0x38u : ctx->b->tri_features[t.tb];
    sc_box_t na[3], nb[3];
    for (int k = 0; k < 3; ++k) {
        na[k] = sc_load_box(ctx->a->qbvh.node_boxes + (size_t)va[k] * IVP_SOFT_BOX_STRIDE);
        nb[k] = sc_load_box(ctx->b->qbvh.node_boxes + (size_t)vb[k] * IVP_SOFT_BOX_STRIDE);
    }
    const sc_box_t box_a = sc_join_boxes(sc_join_boxes(na[0], na[1]), na[2]);
    const sc_box_t box_b = sc_join_boxes(sc_join_boxes(nb[0], nb[1]), nb[2]);
    if (!sc_boxes_meet(box_a, box_b)) return;
    /* Bits as in tri_features: nodes and edges that reach the other triangle.
     * Most do not, and which ones is hard to predict: no early outs here. */
    unsigned fa = 0u, fb = 0u;
    for (int k = 0; k < 3; ++k) {
        fa |= sc_boxes_meet(na[k], box_b) << k;
        fb |= sc_boxes_meet(nb[k], box_a) << k;
    }
    fa &= own_a;
    fb &= own_b;
    for (int k = 0; k < 3 && (fa | fb); ++k) {
        if ((fa & (1u << k)) && !(same && sc_has_node(vb, va[k]))) {
            const uint32_t id[4] = { va[k], vb[0], vb[1], vb[2] };
            if (sc_solve_features(ctx, &t, id, false, false) == SC_CUT) return;
        }
        if ((fb & (1u << k)) && !(same && sc_has_node(va, vb[k]))) {
            const uint32_t id[4] = { vb[k], va[0], va[1], va[2] };
            if (sc_solve_features(ctx, &t, id, false, true) == SC_CUT) return;
        }
    }
    if (!ctx->no_crossing || (clear & SC_EDGES_CLEAR)) return;

    /* Edges may come closer than nodes. */
    const float less = 2.0f * ctx->margin * (float)(1.0 - SC_EDGE_GAP);
    const float by[4] = { less, less, less, 0.0f };
    const sc_f4_t shrink = sc_f4_load(by);
    const sc_box_t near_a = sc_shrink_box(box_a, shrink);
    if (!sc_boxes_meet(near_a, box_b)) return;
    sc_box_t ea[3], eb[3];
    fa = fb = 0u;
    for (int k = 0; k < 3; ++k) {
        ea[k] = sc_shrink_box(sc_join_boxes(na[k], na[next[k]]), shrink);
        eb[k] = sc_join_boxes(nb[k], nb[next[k]]);
        fa |= sc_boxes_meet(ea[k], box_b) << (k + 3);
        fb |= sc_boxes_meet(eb[k], near_a) << (k + 3);
    }
    fa &= own_a;
    fb &= own_b;
    if (!fa || !fb) return;
    for (int i = 0; i < 3; ++i) {
        if (!(fa & (8u << i))) continue;
        for (int j = 0; j < 3; ++j) {
            const uint32_t id[4] = { va[i], va[next[i]], vb[j], vb[next[j]] };
            if (!(fb & (8u << j)) || !sc_boxes_meet(ea[i], eb[j]) ||
                (same && (id[0] == id[2] || id[0] == id[3] || id[1] == id[2] || id[1] == id[3]))) continue;
            if (sc_solve_features(ctx, &t, id, true, false) == SC_CUT) return;
        }
    }
}

/* Pairs without a common edge. Which ones are clear is hard to predict: sort them
 * out first, without a branch on it. */
static void sc_solve_pairs(const sc_ctx_t *ctx, const ivp_soft_tri_pair_t *pairs, uint32_t count)
{
    uint32_t near[IVP_SOFT_PAIR_BATCH];
    uint8_t clear[IVP_SOFT_PAIR_BATCH];
    for (uint32_t from = 0u; from < count; from += IVP_SOFT_PAIR_BATCH) {
        const uint32_t left = count - from;
        const uint32_t end = from + (left < IVP_SOFT_PAIR_BATCH ? left : IVP_SOFT_PAIR_BATCH);
        uint32_t kept = 0u;
        for (uint32_t p = from; p < end; ++p) {
            const unsigned c = sc_pair_clear(ctx, &pairs[p], ctx->margin);
            near[kept] = p;
            clear[kept] = (uint8_t)c;
            kept += !(c & SC_NODES_CLEAR);
        }
        for (uint32_t p = 0u; p < kept; ++p) sc_solve_tri_pair(ctx, &pairs[near[p]], clear[p]);
    }
}

/* Pairs with a common edge */
static void sc_solve_wings(const sc_ctx_t *ctx, const ivp_soft_tri_pair_t *pairs, uint32_t count)
{
    const ivp_softbody_inst_t *sb = ctx->a;
    for (uint32_t p = 0u; p < count; ++p) {
        const uint32_t *va = sb->tri_nodes + (size_t)(pairs[p].a & SC_TRI_MASK) * 3u;
        const uint32_t *vb = sb->tri_nodes + (size_t)(pairs[p].b & SC_TRI_MASK) * 3u;
        if (sc_may_fold_over(sb, va, vb, ctx->no_crossing)) sc_solve_tri_pair(ctx, &pairs[p], 0u);
    }
}

static void sc_solve_found_pairs(ivp_softbody_inst_t *sb, const ivp_soft_tri_pair_t *pairs,
                                 uint32_t count, void *user)
{
    ivp_soft_tri_pair_t near[IVP_SOFT_PAIR_BATCH], wings[IVP_SOFT_PAIR_BATCH];
    uint32_t near_count = 0u, wing_count = 0u;
    for (uint32_t p = 0u; p < count; ++p) {
        ivp_soft_tri_pair_t pair = pairs[p];
        if (sc_tag_pair(sb, &pair)) wings[wing_count++] = pair;
        else near[near_count++] = pair;
    }
    if (near_count) sc_solve_pairs((const sc_ctx_t *)user, near, near_count);
    if (wing_count) sc_solve_wings((const sc_ctx_t *)user, wings, wing_count);
}

/* Between two bodies */
static void sc_solve_found_body_pairs(ivp_softbody_inst_t *sb, const ivp_soft_tri_pair_t *pairs,
                                      uint32_t count, void *user)
{
    (void)sb;
    ivp_soft_tri_pair_t tagged[IVP_SOFT_PAIR_BATCH];
    for (uint32_t p = 0u; p < count; ++p) {
        tagged[p].a = pairs[p].a | SC_NO_NODE << SC_TRI_BITS;
        tagged[p].b = pairs[p].b;
    }
    sc_solve_pairs((const sc_ctx_t *)user, tagged, count);
}

/* ── Reusing the pairs ── */

static void sc_keep_found_pairs(ivp_softbody_inst_t *sb, const ivp_soft_tri_pair_t *pairs,
                                uint32_t count, void *user)
{
    const float margin = *(const float *)user;
    sc_ctx_t ctx; /* only for its bodies */
    ctx.a = ctx.b = sb;
    ivp_soft_near_pairs_t *near = &sb->near;
    if (!near->valid) return;
    if (near->cap - near->count - near->wing_count < count) {
        near->valid = false;
        return;
    }
    for (uint32_t p = 0u; p < count; ++p) {
        ivp_soft_tri_pair_t pair = pairs[p];
        if (sc_tag_pair(sb, &pair)) {
            near->pairs[near->cap - ++near->wing_count] = pair;
        } else {
            near->pairs[near->count] = pair;
            near->count += !(sc_pair_clear(&ctx, &pair, margin) & SC_NODES_CLEAR);
        }
    }
}

/* How far did any node get from `from`, apart from what all nodes did together? */
static double sc_drift(const ivp_softbody_inst_t *sb, const ivp_real_t *const from[3],
                       const ivp_real_t *const to[3])
{
    double sum = 0.0;
    for (int k = 0; k < 3; ++k) {
        ivp_real_t lo = to[k][0] - from[k][0], hi = lo;
        for (uint32_t i = 1u; i < sb->nodes.count; ++i) {
            const ivp_real_t d = to[k][i] - from[k][i];
            lo = d < lo ? d : lo;
            hi = d > hi ? d : hi;
        }
        const double r = 0.5 * (double)(hi - lo);
        sum += r * r;
    }
    return sqrt(sum);
}

/* Makes sure that sb->near holds all pairs that can touch in this substep, which `keep`
 * adds to it. Returns false if there are too many. */
static bool sc_update_near_pairs(ivp_softbody_inst_t *sb, ivp_soft_tri_pairs_fn keep)
{
    ivp_soft_near_pairs_t *near = &sb->near;
    const size_t nc = sb->nodes.count;
    const double thickness = (double)sb->material.thickness;
    const ivp_real_t *const pos[3] = { sb->nodes.pos_x, sb->nodes.pos_y, sb->nodes.pos_z };
    const ivp_real_t *const start[3] = { sb->nodes.interp_x, sb->nodes.interp_y, sb->nodes.interp_z };
    const ivp_real_t *const at[3] = { near->at, near->at + nc, near->at + 2u * nc };
    if (near->valid && !sb->qbvh_topology_dirty && 2.0 * sc_drift(sb, at, pos) <= near->slack &&
        (near->this_substep || 2.0 * sc_drift(sb, at, start) <= near->slack)) return true;

    /* Enough for the rest of the PSI at this pace, if that is not too much */
    double slack = 2.0 * sc_drift(sb, start, pos) * (double)near->substeps_left;
    if (slack < SC_SLACK_MIN * thickness) slack = SC_SLACK_MIN * thickness;
    if (slack > SC_SLACK_MAX * thickness) slack = SC_SLACK_MAX * thickness;
    float margin = (float)(thickness + 0.5 * slack);
    near->slack = 0.98 * slack; /* leaves room for rounding */
    near->count = near->wing_count = 0u;
    near->valid = near->this_substep = true;
    for (int k = 0; k < 3; ++k) memcpy(near->at + (size_t)k * nc, pos[k], nc * sizeof(ivp_real_t));
    ivp_dqbvh_visit_self_pairs(sb, margin, true, keep, &margin);
    return near->valid;
}

static bool sc_tet_is_inverted(const ivp_softbody_inst_t *sb, uint32_t t)
{
    const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
    double o[3], e[3][3];
    sc_pos(sb, tv[0], o);
    for (int i = 0; i < 3; ++i) {
        sc_pos(sb, tv[i + 1], e[i]);
        for (int k = 0; k < 3; ++k) e[i][k] -= o[k];
    }
    return sc_det(e[0], e[1], e[2]) <= 0.0;
}

static bool sc_may_collide(const ivp_softbody_inst_t *a, const ivp_softbody_inst_t *b)
{
    if (a->collision_group != 0 && a->collision_group == b->collision_group) return false;
    if ((a->layer_mask & b->layer_mask) == 0u) return false;
    return a->material.thickness + b->material.thickness > IVP_REAL(0.0);
}

static void sc_update_swept_box(ivp_softbody_inst_t *sb)
{
    const ivp_real_t *const pos[3] = { sb->nodes.pos_x, sb->nodes.pos_y, sb->nodes.pos_z };
    const ivp_real_t *const start[3] = { sb->nodes.interp_x, sb->nodes.interp_y, sb->nodes.interp_z };
    /* Tetrahedral bodies push nodes out from a little deeper. */
    const float margin = 3.0f * (float)sb->material.thickness;
    memset(sb->swept_box, 0, sizeof(sb->swept_box));
    for (int k = 0; k < 3; ++k) {
        ivp_real_t lo = pos[k][0], hi = lo;
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
            const ivp_real_t p = pos[k][i], q = start[k][i];
            lo = p < lo ? p : lo;
            lo = q < lo ? q : lo;
            hi = p > hi ? p : hi;
            hi = q > hi ? q : hi;
        }
        sb->swept_box[k] = (float)lo - margin;
        sb->swept_box[k + 4] = (float)hi + margin;
    }
}

/* Nearest points of two segments, ends included, or the middle of where they run side
 * by side. Returns the distance; no normal for segments that touch. */
static double sc_segment_contact(const double x[4][3], sc_contact_t *ct)
{
    double e1[3], e2[3], r[3];
    for (int k = 0; k < 3; ++k) {
        e1[k] = x[1][k] - x[0][k];
        e2[k] = x[3][k] - x[2][k];
        r[k] = x[0][k] - x[2][k];
    }
    const double a = sc_dot(e1, e1), b = sc_dot(e1, e2), e = sc_dot(e2, e2);
    const double c = sc_dot(e1, r), f = sc_dot(e2, r);
    const double den = a * e - b * b;
    double u = 0.0;
    if (den > 1.0e-8 * a * e) {
        u = sc_clamp01((b * f - c * e) / den);
    } else if (a > 0.0) {
        u = 0.5 * (sc_clamp01(-c / a) + sc_clamp01((b - c) / a));
    }
    const double w = e > 0.0 ? sc_clamp01((b * u + f) / e) : 0.0;
    u = a > 0.0 ? sc_clamp01((b * w - c) / a) : 0.0;
    ct->c[0] = 1.0 - u;
    ct->c[1] = u;
    ct->c[2] = w - 1.0;
    ct->c[3] = -w;
    double d[3];
    for (int k = 0; k < 3; ++k) d[k] = r[k] + e1[k] * u - e2[k] * w;
    const double len = sqrt(sc_dot(d, d));
    for (int k = 0; k < 3; ++k) ct->n[k] = len > 1.0e-9 ? d[k] / len : 0.0;
    return len > 1.0e-9 ? len : 0.0;
}

/* Do two segments come closer than `gap` on their straight paths? Never steps farther
 * than they can approach. Segments that start closer may come half as close. */
static bool sc_segments_meet(const double x0[4][3], const double x1[4][3], double gap, sc_contact_t *ct)
{
    double speed2 = 0.0;
    for (int i = 0; i < 2; ++i) {
        for (int j = 2; j < 4; ++j) {
            double v[3];
            for (int k = 0; k < 3; ++k) v[k] = (x1[i][k] - x0[i][k]) - (x1[j][k] - x0[j][k]);
            const double vv = sc_dot(v, v);
            if (vv > speed2) speed2 = vv;
        }
    }
    double dist = sc_segment_contact(x0, ct);
    if (gap > 0.5 * dist) gap = 0.5 * dist;
    const double speed = sqrt(speed2);
    if (dist <= 0.0 || dist - speed > gap) return false;
    double t = 0.0;
    for (int it = 0; it < 64; ++it) {
        t += (dist - gap) / speed;
        if (t >= 1.0) return false;
        double x[4][3];
        for (int i = 0; i < 4; ++i) {
            for (int k = 0; k < 3; ++k) x[i][k] = x0[i][k] + t * (x1[i][k] - x0[i][k]);
        }
        dist = sc_segment_contact((const double (*)[3])x, ct);
        if (dist <= 1.05 * gap) break;
    }
    return dist > 0.0;
}

/* A direction to part segments that touch */
static void sc_part_segments(const double x[4][3], double n[3])
{
    double e1[3], e2[3];
    for (int k = 0; k < 3; ++k) {
        e1[k] = x[1][k] - x[0][k];
        e2[k] = x[3][k] - x[2][k];
    }
    sc_cross(e1, e2, n);
    if (sc_dot(n, n) <= 1.0e-8 * sc_dot(e1, e1) * sc_dot(e2, e2)) {
        const double y[3] = { 0.0, 1.0, 0.0 }, z[3] = { 0.0, 0.0, 1.0 };
        sc_cross(e1, fabs(e1[1]) < fabs(e1[2]) ? y : z, n);
    }
    const double len = sqrt(sc_dot(n, n));
    for (int k = 0; k < 3; ++k) n[k] = len > 0.0 ? n[k] / len : 0.0;
}

static void sc_solve_segments(const sc_ctx_t *ctx, const uint32_t *ea, const uint32_t *eb)
{
    ivp_softbody_inst_t *const of[4] = { ctx->a, ctx->a, ctx->b, ctx->b };
    const uint32_t id[4] = { ea[0], ea[1], eb[0], eb[1] };
    static const double all[4] = { 1.0, 1.0, 1.0, 1.0 };
    double x0[4][3], x1[4][3], o[3];
    sc_pos(ctx->a, id[0], o);
    for (int i = 0; i < 4; ++i) {
        sc_pos(of[i], id[i], x1[i]);
        sc_start(of[i], id[i], x0[i]);
        for (int k = 0; k < 3; ++k) {
            x1[i][k] -= o[k];
            x0[i][k] -= o[k];
        }
    }
    sc_contact_t ct;
    const double gap = ctx->min_dist * (ctx->keep_apart ? SC_ROD_GAP : SC_ROD_LATE_GAP);
    if (sc_segments_meet((const double (*)[3])x0, (const double (*)[3])x1, gap, &ct)) {
        if (ctx->lump) sc_move_as_lump(of, id);
        else sc_push_apart(of, id, &ct, ctx->min_dist * (ctx->keep_apart ? 1.0 : SC_ROD_REST_GAP), ctx);
        sc_grow_boxes(of, id, all, ctx);
        return;
    }
    if (!ctx->keep_apart) return;
    const double dist = sc_segment_contact((const double (*)[3])x1, &ct);
    if (dist >= ctx->min_dist) return;
    if (dist <= 0.0) sc_part_segments((const double (*)[3])x1, ct.n);
    sc_push_apart(of, id, &ct, ctx->min_dist, ctx);
    /* Segments that run side by side also touch at the ends. */
    for (int i = 0; i < 4; ++i) {
        const int s = i < 2 ? 2 : 0;
        double p[3], q[3], r[3], e[3], d[3];
        sc_pos(of[i], id[i], p);
        sc_pos(of[s], id[s], q);
        sc_pos(of[s], id[s + 1], r);
        for (int k = 0; k < 3; ++k) {
            e[k] = r[k] - q[k];
            d[k] = p[k] - q[k];
        }
        const double ee = sc_dot(e, e);
        const double t = ee > 0.0 ? sc_clamp01(sc_dot(d, e) / ee) : 0.0;
        for (int k = 0; k < 3; ++k) d[k] -= t * e[k];
        const double len = sqrt(sc_dot(d, d));
        if (len <= 1.0e-9 || len >= ctx->min_dist) continue;
        memset(&ct, 0, sizeof(ct));
        ct.c[i] = 1.0;
        ct.c[s] = t - 1.0;
        ct.c[s + 1] = -t;
        for (int k = 0; k < 3; ++k) ct.n[k] = d[k] / len;
        sc_push_apart(of, id, &ct, ctx->min_dist, ctx);
    }
    sc_grow_boxes(of, id, all, ctx);
}

/* The box of a segment, from those of its nodes */
static void sc_segment_box(const ivp_softbody_inst_t *rod, const uint32_t *ends, float *box)
{
    const float *p = rod->qbvh.node_boxes + (size_t)ends[0] * IVP_SOFT_BOX_STRIDE;
    const float *q = rod->qbvh.node_boxes + (size_t)ends[1] * IVP_SOFT_BOX_STRIDE;
    box[3] = box[7] = 0.0f;
    for (int k = 0; k < 3; ++k) {
        box[k] = sc_min(p[k], q[k]);
        box[k + 4] = sc_max(p[k + 4], q[k + 4]);
    }
}

/* Of two rods */
static void sc_solve_found_rod_pairs(ivp_softbody_inst_t *a, const ivp_soft_tri_pair_t *pairs,
                                     uint32_t count, void *user)
{
    const sc_ctx_t *const ctx = (const sc_ctx_t *)user;
    const uint32_t *const ea = a->mesh->edge_indices, *const eb = ctx->b->mesh->edge_indices;
    for (uint32_t p = 0u; p < count; ++p) {
        sc_solve_segments(ctx, ea + (size_t)pairs[p].a * 2u, eb + (size_t)pairs[p].b * 2u);
    }
}

/* Do segments e and e + 1 follow each other? A mesh may hold several rods. */
static inline bool sc_joined(const ivp_soft_mesh_t *mesh, uint32_t e)
{
    const uint32_t *const ends = mesh->edge_indices + (size_t)e * 2u;
    return e + 1u < mesh->edge_count && ends[1] == ends[2];
}

/* Is the rod between the segments a < b too short to turn back? */
static bool sc_only_bent(const ivp_soft_mesh_t *mesh, uint32_t a, uint32_t b, double min_dist)
{
    const double reach = SC_ROD_BEND * min_dist;
    double way = 0.0;
    for (uint32_t e = a; way < reach && sc_joined(mesh, e); way += (double)mesh->edge_rest_len[e]) {
        if (++e == b) return true;
    }
    /* The other way round a closed rod */
    way = 0.0;
    while (way < reach && sc_joined(mesh, b)) way += (double)mesh->edge_rest_len[++b];
    while (way < reach && a > 0u && sc_joined(mesh, a - 1u)) way += (double)mesh->edge_rest_len[--a];
    return way < reach && mesh->edge_indices[(size_t)b * 2u + 1u] == mesh->edge_indices[(size_t)a * 2u];
}

/* Set in the first segment of a pair that is closer than the thickness at rest */
#define SC_CLOSE_AT_REST (1u << 31)

static double sc_rest_distance(const ivp_softbody_inst_t *sb, const uint32_t *ea, const uint32_t *eb)
{
    double rest[4][3];
    for (int i = 0; i < 2; ++i) {
        sc_rest(sb, ea[i], rest[i]);
        sc_rest(sb, eb[i], rest[i + 2]);
    }
    sc_contact_t ct;
    return SC_ROD_REST * sc_segment_contact((const double (*)[3])rest, &ct);
}

/* Can the two segments of a pair touch? Marks the pair, too. */
static bool sc_tag_segments(const ivp_softbody_inst_t *sb, ivp_soft_tri_pair_t *pair)
{
    const double min_dist = 2.0 * (double)sb->material.thickness;
    const uint32_t a = pair->a < pair->b ? pair->a : pair->b;
    const uint32_t b = pair->a < pair->b ? pair->b : pair->a;
    const uint32_t *const ea = sb->mesh->edge_indices + (size_t)a * 2u;
    const uint32_t *const eb = sb->mesh->edge_indices + (size_t)b * 2u;
    if (ea[0] == eb[0] || ea[0] == eb[1] || ea[1] == eb[0] || ea[1] == eb[1]) return false;
    if (sc_only_bent(sb->mesh, a, b, min_dist)) return false;
    const double rest = sc_rest_distance(sb, ea, eb);
    pair->a = rest < min_dist ? a | SC_CLOSE_AT_REST : a;
    pair->b = b;
    return rest > 0.0;
}

static void sc_solve_own_segments(const sc_ctx_t *ctx, const ivp_soft_tri_pair_t *pairs, uint32_t count)
{
    const uint32_t *const ends = ctx->a->mesh->edge_indices;
    float box_a[IVP_SOFT_BOX_STRIDE], box_b[IVP_SOFT_BOX_STRIDE];
    for (uint32_t p = 0u; p < count; ++p) {
        const uint32_t *const ea = ends + (size_t)(pairs[p].a & ~SC_CLOSE_AT_REST) * 2u;
        const uint32_t *const eb = ends + (size_t)pairs[p].b * 2u;
        sc_segment_box(ctx->a, ea, box_a);
        sc_segment_box(ctx->a, eb, box_b);
        if (!ivp_soft_boxes_meet(box_a, box_b)) continue;
        if (pairs[p].a & SC_CLOSE_AT_REST) {
            sc_ctx_t own = *ctx;
            own.min_dist = sc_rest_distance(ctx->a, ea, eb);
            sc_solve_segments(&own, ea, eb);
        } else {
            sc_solve_segments(ctx, ea, eb);
        }
    }
}

static void sc_solve_found_segments(ivp_softbody_inst_t *sb, const ivp_soft_tri_pair_t *pairs,
                                    uint32_t count, void *user)
{
    for (uint32_t p = 0u; p < count; ++p) {
        ivp_soft_tri_pair_t pair = pairs[p];
        if (sc_tag_segments(sb, &pair)) sc_solve_own_segments((const sc_ctx_t *)user, &pair, 1u);
    }
}

static void sc_keep_found_segments(ivp_softbody_inst_t *sb, const ivp_soft_tri_pair_t *pairs,
                                   uint32_t count, void *user)
{
    (void)user;
    ivp_soft_near_pairs_t *near = &sb->near;
    for (uint32_t p = 0u; p < count && near->valid; ++p) {
        ivp_soft_tri_pair_t pair = pairs[p];
        if (!sc_tag_segments(sb, &pair)) continue;
        if (near->count < near->cap) near->pairs[near->count++] = pair;
        else near->valid = false;
    }
}

static void sc_collide_with_itself(ivp_softbody_inst_t *sb, int pass, bool crossings_only)
{
    if (!sb->self_collision) return;
    sc_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.a = ctx.b = sb;
    ctx.min_dist = (double)sb->material.thickness * 2.0;
    ctx.friction = (double)(sb->material.surface.friction * sb->material.surface.friction);
    ctx.keep_apart = pass == 0 && !crossings_only;
    if (ctx.min_dist <= 0.0) return;
    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        ctx.no_crossing = true;
        ctx.keep_apart = pass < SC_ROD_PASSES;
        ctx.lump = pass >= SC_PUSH_PASSES;
        ctx.margin = (float)((double)sb->material.thickness * (ctx.keep_apart ? 1.0 : SC_ROD_LATE_GAP));
        if (sc_update_near_pairs(sb, sc_keep_found_segments)) {
            ivp_dqbvh_refit_node_boxes(sb, ctx.margin, true);
            sc_solve_own_segments(&ctx, sb->near.pairs, sb->near.count);
        } else {
            ivp_dqbvh_visit_self_pairs(sb, ctx.margin, true, sc_solve_found_segments, &ctx);
        }
        return;
    }
    if (sb->mesh->kind != IVP_SOFTBODY_CLOTH_SHELL) {
        if (!ctx.keep_apart) return;
        /* An inverted part has to pass through the rest of the body to unfold. */
        for (uint32_t t = 0u; sb->tet_nodes && t < sb->mesh->tet_count; ++t) {
            if (sb->tet_alive[t] && sc_tet_is_inverted(sb, t)) return;
        }
        ctx.margin = (float)sb->material.thickness;
        ivp_dqbvh_visit_self_pairs(sb, ctx.margin, false, sc_solve_found_pairs, &ctx);
        return;
    }

    ctx.no_crossing = true;
    ctx.lump = pass >= SC_PUSH_PASSES;
    ctx.margin = sc_box_margin(sb, ctx.keep_apart);
    if (sc_update_near_pairs(sb, sc_keep_found_pairs)) {
        const ivp_soft_near_pairs_t *near = &sb->near;
        ivp_dqbvh_refit_node_boxes(sb, ctx.margin, true);
        sc_solve_pairs(&ctx, near->pairs, near->count);
        sc_solve_wings(&ctx, near->pairs + near->cap - near->wing_count, near->wing_count);
    } else {
        ivp_dqbvh_visit_self_pairs(sb, ctx.margin, true, sc_solve_found_pairs, &ctx);
    }
}

/* ── Cloth and rods that are stuck in a tetrahedral body ── */

/* Each node by itself would leave through the nearest face, some of them on one side
 * and some on the other, and the cloth or rod would stay in between. All of what is
 * inside goes the same way instead: the one of the outward normals of the surface along
 * which the way out is the shortest. The nodes that move are marked in node_has_tri.
 *
 * In a hollow body the rest of it can be stopped by another part of the body, or
 * the shortest way changes to and fro. If it is still inside after the distance
 * that it had to go, it keeps to one way, and all of it passes through the body. If that
 * takes as long again, something else is in the way, such as the floor: the next shortest
 * way is tried. Other bodies that it is stuck in let it pass all the while. */
#define SC_WAYS         48
#define SC_WAY_SPREAD   0.95 /* cosine between normals that count as the same */
#define SC_WAY_KEPT     0.5  /* times shorter, if it is the one of the last substep */
#define SC_WAY_SAME     0.9  /* cosine between the two, as the body may turn */
#define SC_WAY_TRIED    1.5  /* times the way out, before it passes through */
#define SC_LEAVE_STEP   0.1  /* share of the distance to keep, in a substep */

typedef struct sc_way_out {
    sc_ctx_t        ctx; /* what is stuck is the first body */
    double          way[SC_WAYS][3];
    double          inner[SC_WAYS]; /* where it starts along it, */
    double          outer[SC_WAYS]; /* and where the body ends */
    int             count;
    double          o[3];
} sc_way_out_t;

static void sc_add_inner_point(sc_way_out_t *w, const double p[3])
{
    for (int i = 0; i < w->count; ++i) {
        const double at = sc_dot(w->way[i], p);
        if (at < w->inner[i]) w->inner[i] = at;
    }
}

/* The point where the segment pq goes through the triangle, if it does */
static bool sc_add_cut(sc_way_out_t *w, const double p[3], const double q[3], const double t[3][3])
{
    if (!sc_segment_hits_tri(p, q, t)) return false;
    double e1[3], e2[3], n[3], d[3], r[3];
    for (int k = 0; k < 3; ++k) {
        e1[k] = t[1][k] - t[0][k];
        e2[k] = t[2][k] - t[0][k];
        d[k] = q[k] - p[k];
        r[k] = t[0][k] - p[k];
    }
    sc_cross(e1, e2, n);
    const double at = sc_dot(n, r) / sc_dot(n, d);
    for (int k = 0; k < 3; ++k) r[k] = p[k] + at * d[k];
    sc_add_inner_point(w, r);
    return true;
}

static void sc_mark_cut(ivp_softbody_inst_t *thin, const ivp_soft_tri_pair_t *pairs,
                        uint32_t count, void *user)
{
    sc_way_out_t *const w = (sc_way_out_t *)user;
    for (uint32_t p = 0u; p < count; ++p) {
        uint32_t segment[3];
        const sc_tri_pair_t t = sc_pair_nodes(&w->ctx, &pairs[p], segment);
        double a[3][3], b[3][3];
        for (int i = 0; i < 3; ++i) {
            sc_start(thin, t.va[i], a[i]);
            sc_start(w->ctx.b, t.vb[i], b[i]);
            for (int k = 0; k < 3; ++k) {
                a[i][k] -= w->o[k];
                b[i][k] -= w->o[k];
            }
        }
        bool cut = false;
        for (int i = 0; i < 3; ++i) {
            const int j = (i + 1) % 3;
            cut |= sc_add_cut(w, a[i], a[j], (const double (*)[3])b);
            cut |= sc_add_cut(w, b[i], b[j], (const double (*)[3])a);
        }
        for (int i = 0; cut && i < 3; ++i) thin->node_has_tri[t.va[i]] = 1u;
    }
}

/* Outward normals of the surface that differ, and how far the body reaches along them */
static void sc_find_ways(sc_way_out_t *w)
{
    const ivp_softbody_inst_t *const sb = w->ctx.b;
    for (uint32_t i = 0u; i < sb->active_tri_count && w->count < SC_WAYS; ++i) {
        const uint32_t *const t = sb->tri_nodes + (size_t)i * 3u;
        double x[3][3], n[3];
        for (int j = 0; j < 3; ++j) sc_start(sb, t[j], x[j]);
        for (int k = 0; k < 3; ++k) {
            x[1][k] -= x[0][k];
            x[2][k] -= x[0][k];
        }
        sc_cross(x[2], x[1], n);
        const double len = sqrt(sc_dot(n, n));
        if (len <= 0.0) continue;
        for (int k = 0; k < 3; ++k) n[k] /= len;
        int same = 0;
        while (same < w->count && sc_dot(n, w->way[same]) < SC_WAY_SPREAD) ++same;
        if (same < w->count) continue;
        memcpy(w->way[w->count], n, sizeof(n));
        w->inner[w->count] = 1.0e30;
        w->outer[w->count++] = -1.0e30;
    }
    for (uint32_t v = 0u; v < sb->nodes.count; ++v) {
        double p[3];
        sc_start(sb, v, p);
        for (int k = 0; k < 3; ++k) p[k] -= w->o[k];
        for (int i = 0; i < w->count; ++i) {
            const double at = sc_dot(w->way[i], p);
            if (at > w->outer[i]) w->outer[i] = at;
        }
    }
}

/* The motion of the nodes in this substep along the way, and their mass, which is
 * negative if one of them is held */
static double sc_mean_motion(const ivp_softbody_inst_t *sb, const uint8_t *marks,
                             const double way[3], double *mass)
{
    double sum = 0.0, m = 0.0, held = 0.0;
    int held_count = 0;
    for (uint32_t v = 0u; v < sb->nodes.count; ++v) {
        if (marks && !marks[v]) continue;
        const double d[3] = {
            (double)(sb->nodes.pos_x[v] - sb->nodes.sub_prev_x[v]),
            (double)(sb->nodes.pos_y[v] - sb->nodes.sub_prev_y[v]),
            (double)(sb->nodes.pos_z[v] - sb->nodes.sub_prev_z[v])
        };
        const double w = (double)sb->nodes.inv_mass[v], along = sc_dot(d, way);
        if (w > 0.0) {
            sum += along / w;
            m += 1.0 / w;
        } else {
            held += along;
            ++held_count;
        }
    }
    *mass = held_count ? -1.0 : m;
    return held_count ? held / held_count : m > 0.0 ? sum / m : 0.0;
}

/* Moves the nodes by `step` along the way without a change of speed, and by `push` with */
static void sc_move_along(ivp_softbody_inst_t *sb, const uint8_t *marks, const double way[3],
                          double step, double push)
{
    for (uint32_t v = 0u; v < sb->nodes.count; ++v) {
        if ((marks && !marks[v]) || sb->nodes.inv_mass[v] <= 0.0f) continue;
        ivp_real_t *const pos[3] = { sb->nodes.pos_x + v, sb->nodes.pos_y + v, sb->nodes.pos_z + v };
        ivp_real_t *const prev[3] = {
            sb->nodes.sub_prev_x + v, sb->nodes.sub_prev_y + v, sb->nodes.sub_prev_z + v
        };
        for (int k = 0; k < 3; ++k) {
            *pos[k] = ivp_soft_canon_real(*pos[k] + (ivp_real_t)((step + push) * way[k]));
            *prev[k] = ivp_soft_canon_real(*prev[k] + (ivp_real_t)(step * way[k]));
        }
    }
    sb->moved = true;
}

/* The shortest way, or after n tries in vain the one that n others are shorter than.
 * `keep`: stay with the one of the last substep, but in the first try only once it passes
 * through the body, and unless another one is much shorter. */
static int sc_choose_way(const sc_way_out_t *w, const ivp_softbody_inst_t *thin, bool keep, double *length)
{
    const int rank = (int)(thin->led_tries % (uint32_t)w->count);
    double len[SC_WAYS];
    int best = 0;
    for (int i = 0; i < w->count; ++i) len[i] = w->outer[i] - w->inner[i];
    if (keep && rank > 0) {
        for (int i = 1; i < w->count; ++i) {
            if (sc_dot(w->way[i], thin->led_way) > sc_dot(w->way[best], thin->led_way)) best = i;
        }
        *length = len[best];
        return best;
    }
    for (int i = 0; keep && thin->led_left < 0.0 && i < w->count; ++i) {
        if (sc_dot(w->way[i], thin->led_way) > SC_WAY_SAME) len[i] *= SC_WAY_KEPT;
    }
    for (int r = 0;; ++r) {
        for (int i = 0; i < w->count; ++i) {
            if (len[i] < len[best]) best = i;
        }
        *length = len[best];
        if (r == rank) return best;
        len[best] = 1.0e30;
    }
}

/* Leads what is inside of a cloth or rod a step out of the body. The boxes of both trees
 * cover the start of the substep. */
static void sc_lead_out(const sc_ctx_t *ctx, ivp_softbody_inst_t *thin, ivp_softbody_inst_t *body)
{
    sc_way_out_t w;
    w.ctx = *ctx;
    w.ctx.a = thin;
    w.ctx.b = body;
    w.count = 0;
    sc_start(body, 0u, w.o);
    sc_find_ways(&w);
    uint8_t *const marks = thin->node_has_tri;
    memset(marks, 0, (size_t)thin->nodes.count);
    if (thin->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        ivp_dqbvh_visit_rod_pairs(thin, body, sc_mark_cut, &w);
    } else {
        ivp_dqbvh_visit_body_pairs(thin, body, sc_mark_cut, &w);
    }
    for (uint32_t v = 0u; v < thin->nodes.count; ++v) {
        if (!sc_node_starts_inside(thin, v, body)) continue;
        double p[3];
        sc_start(thin, v, p);
        for (int k = 0; k < 3; ++k) p[k] -= w.o[k];
        sc_add_inner_point(&w, p);
        marks[v] = 1u;
    }
    if (w.count == 0) return;
    const bool again = thin->led_from_before == body->slot + 1u;
    /* It passed through for long enough, but something else stops it. */
    const bool blocked = again && thin->led_left < -thin->led_far;
    if (!again) thin->led_tries = 0u;
    else if (blocked) ++thin->led_tries;
    double length;
    const int best = sc_choose_way(&w, thin, again && !blocked, &length);
    const double step = SC_LEAVE_STEP * ctx->min_dist;
    if (!again || blocked) thin->led_left = thin->led_far = SC_WAY_TRIED * length;
    else thin->led_left -= step;
    const double *const way = w.way[best];
    thin->led_from = body->slot + 1u;
    memcpy(thin->led_way, way, sizeof(thin->led_way));

    double mc, mb;
    const double uc = sc_mean_motion(thin, marks, way, &mc);
    const double ub = sc_mean_motion(body, NULL, way, &mb);
    double share; /* of the thin one in what they move apart */
    if (mc > 0.0) share = mb > 0.0 ? mb / (mc + mb) : 1.0;
    else if (mb > 0.0) share = 0.0;
    else return;
    const double push = uc < ub ? ub - uc : 0.0; /* it does not go farther in */
    if (share > 0.0) sc_move_along(thin, marks, way, step * share, push * share);
    if (share < 1.0) sc_move_along(body, NULL, way, -step * (1.0 - share), -push * (1.0 - share));
}

/* Boxes of the trees of two bodies for this pass */
static void sc_update_boxes(ivp_softbody_inst_t *const both[2], bool rods, bool keep_apart)
{
    for (int i = 0; i < 2; ++i) {
        /* Another pair may have needed less. */
        const float margin = rods && !keep_apart
            ? (float)(SC_ROD_LATE_GAP * (double)both[i]->material.thickness)
            : sc_box_margin(both[i], keep_apart);
        if (both[i]->boxes_margin >= margin) continue;
        ivp_dqbvh_refit_substep(both[i], margin);
        both[i]->boxes_margin = margin;
    }
}

static void sc_collide_bodies(ivp_softbody_inst_t *a, ivp_softbody_inst_t *b, int pass, bool crossings_only)
{
    /* A rod goes first. */
    if (b->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        ivp_softbody_inst_t *const rod = b;
        b = a;
        a = rod;
    }
    sc_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.a = a;
    ctx.b = b;
    ctx.min_dist = (double)(a->material.thickness + b->material.thickness);
    ctx.friction = (double)(a->material.surface.friction * b->material.surface.friction);
    ctx.no_crossing = true;
    /* Rods also where a floor pushed them together, or piles of them creep. */
    const bool rods = b->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD; /* the first one is, too */
    ctx.keep_apart = rods ? pass < SC_ROD_PASSES : pass == 0 && !crossings_only;
    ctx.lump = pass >= SC_PUSH_PASSES;
    int overlap = -1;
    ctx.overlap = &overlap;
    ctx.margin = 0.5f * (sc_box_margin(a, ctx.keep_apart) + sc_box_margin(b, ctx.keep_apart));
    ivp_softbody_inst_t *const both[2] = { a, b };
    const int thin = a->mesh->kind != IVP_SOFTBODY_TET_VOLUME ? 0 : 1;
    if (both[thin]->mesh->kind != IVP_SOFTBODY_TET_VOLUME &&
        both[1 - thin]->mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
        /* Out of one body after the other */
        if (ctx.keep_apart && both[thin]->led_from == 0u) {
            sc_update_boxes(both, false, true);
            if (sc_overlap_at_start(&ctx)) {
                sc_lead_out(&ctx, both[thin], both[1 - thin]);
                a->boxes_margin = b->boxes_margin = -1.0f;
            }
        }
        if (both[thin]->led_from == both[1 - thin]->slot + 1u) {
            ctx.led = both[thin];
            ctx.led_through = both[thin]->led_left < 0.0;
        } else if (both[thin]->led_from != 0u) {
            /* The others that it is stuck in let it pass. They would bend it, and it would
             * whip out of them. */
            sc_update_boxes(both, false, ctx.keep_apart);
            ctx.led_through = sc_overlap_at_start(&ctx);
            ctx.led = ctx.led_through ? both[thin] : NULL;
        }
    }
    if (ctx.keep_apart) {
        const double *const through = ctx.led_through ? ctx.led->led_way : NULL;
        bool moved = false;
        if (b->mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
            moved |= ivp_soft_push_nodes_out_of_tets(a, b, (float)ctx.min_dist, (float)ctx.friction,
                                                     !ctx.led, through);
        }
        if (a->mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
            moved |= ivp_soft_push_nodes_out_of_tets(b, a, (float)ctx.min_dist, (float)ctx.friction,
                                                     !ctx.led, through);
        }
        if (moved) {
            a->moved = b->moved = true;
            a->boxes_margin = b->boxes_margin = -1.0f;
        }
    }
    sc_update_boxes(both, rods, ctx.keep_apart);
    if (rods) {
        ivp_dqbvh_visit_body_pairs(a, b, sc_solve_found_rod_pairs, &ctx);
    } else if (a->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        ivp_dqbvh_visit_rod_pairs(a, b, sc_solve_found_body_pairs, &ctx);
    } else {
        ivp_dqbvh_visit_body_pairs(a, b, sc_solve_found_body_pairs, &ctx);
    }
}

void ivp_soft_solve_collisions(ivp_softbody_inst_t *const *sbs, uint32_t count, bool crossings_only)
{
    for (uint32_t i = 0u; i < count; ++i) sbs[i]->moved = true;
    /* Moving nodes can make others cross: look again until nothing moves. */
    for (int pass = 0; pass < SC_MAX_PASSES; ++pass) {
        bool any = false;
        for (uint32_t i = 0u; i < count; ++i) {
            any |= sbs[i]->moved;
            sbs[i]->moved_before = sbs[i]->moved;
            sbs[i]->moved = false;
        }
        if (!any) return;
        for (uint32_t i = 0u; i < count; ++i) {
            if (sbs[i]->moved_before) sc_collide_with_itself(sbs[i], pass, crossings_only);
        }
        if (count == 1u) continue;
        for (uint32_t i = 0u; i < count; ++i) {
            sbs[i]->boxes_margin = -1.0f;
            if (sbs[i]->moved || sbs[i]->moved_before) sc_update_swept_box(sbs[i]);
        }
        for (uint32_t i = 0u; i < count; ++i) {
            for (uint32_t j = i + 1u; j < count; ++j) {
                ivp_softbody_inst_t *const a = sbs[i], *const b = sbs[j];
                if (!(a->moved || a->moved_before || b->moved || b->moved_before)) continue;
                if (!ivp_soft_boxes_meet(a->swept_box, b->swept_box) || !sc_may_collide(a, b)) continue;
                sc_collide_bodies(a, b, pass, crossings_only);
            }
        }
    }
}
