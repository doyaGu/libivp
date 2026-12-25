/* ivp_qbvh.c — 4-way conservative QBVH accelerator for compact surfaces
 *
 * Collapses pairs of binary levels in an ivp_compact_ledgetree_node_t hierarchy
 * into a single 64-byte-aligned, 128-byte-per-node 4-wide SoA AABB array for
 * ARM64 NEON / x86 SSE2 culling.
 *
 * Exactness contract:
 *   1. Each lane's float32 AABB is rounded strictly outward at build time around
 *      the binary ledgetree node's exact double-precision box extents.
 *   2. Query AABBs are widened strictly outward in ~2 ns with zero libm calls.
 *   3. A 4-wide SIMD AABB test (11 NEON/SSE2 ops) runs before any compact_surface
 *      access; if all 4 lanes miss, the node is discarded immediately without
 *      touching compact_surface.
 *   4. Surviving lanes lazily verify their skipped binary mid-node (if not
 *      unconditionally enclosing) and exact double sphere+box predicate, emitting
 *      leaf-only nodes directly in left-to-right DFS order and pushing mixed
 *      children in reverse lane order onto a fixed LIFO stack.
 */
#include <ivp/geometry/ivp_qbvh.h>
#include <ivp/geometry/ivp_compact_ledge_geom.h>
#include <ivp/base/ivp_assert.h>

#include "base/ivp_le_stream.h"
#include "base/ivp_simd_internal.h"
#include "geometry/ivp_qbvh_internal.h"

#include <float.h>
#include <limits.h>
#include "math/ivp_finite.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define QBVH_STACK_CAP 256u
#define QBVH_CHILD_EMPTY INT32_MIN
#define QBVH_MID_NONE 0x03u
#define QBVH_MID_MASK 0x03u
#define QBVH_FLAG_HAS_MID 0x40u
#define QBVH_FLAG_ALL_LEAVES 0x80u
#define QBVH_FAST_COORD_LIMIT 1.0e6

typedef struct ivp_qbvh_node {
    /* Cache line 0 (64 B): X and Y outward float32 AABBs for 4 lanes */
    _Alignas(64) float min_x[4];
    float   max_x[4];
    float   min_y[4];
    float   max_y[4];
    /* Cache line 1 (64 B): Z outward AABBs + topology + mid/self offsets */
    float   min_z[4];
    float   max_z[4];
    int32_t child[4];    /* >= 0: child QBVH node; < 0 (!= INT32_MIN): -leaf_off */
    int32_t self_off;    /* byte offset of this QBVH node's ledgetree node (0=root) */
    int32_t mid_off[2];  /* byte offset of collapsed L/R mid-node (0 if none) */
    uint8_t lane_meta[4];/* bits 0..1: mid id (0, 1, or 3=NONE);
                            lane_meta[0] bit 7: all valid children are leaves */
} ivp_qbvh_node_t;
_Static_assert(sizeof(ivp_qbvh_node_t) == 128u, "ivp_qbvh_node_t must be 128 bytes");

typedef struct ivp_qbvh_subtree {
    int32_t ledgetree_off; /* byte offset of hull-bearing non-terminal node */
    int32_t qbvh_index;    /* root QBVH node covering its left/right subtrees */
} ivp_qbvh_subtree_t;

struct ivp_qbvh {
    const ivp_compact_surface_t *surface;
    ivp_qbvh_node_t             *nodes;
    ivp_qbvh_subtree_t          *subtrees;
    uint32_t                     node_count;
    uint32_t                     subtree_count;
    int32_t                      root_index; /* -1 if surface root is a leaf */
    uint32_t                     max_stack;
    bool                         use_fallback;
    size_t                       nodes_bytes;
    size_t                       subtrees_bytes;
};

/* ── Exact reference predicate & leaf emission ──────────────────────────── */

static inline const ivp_compact_ledgetree_node_t *qbvh_node_at(
    const ivp_compact_surface_t *surface, int32_t byte_off)
{
    return (const ivp_compact_ledgetree_node_t *)((const char *)surface + byte_off);
}

static inline int32_t qbvh_node_offset(const ivp_compact_surface_t *surface,
                                       const ivp_compact_ledgetree_node_t *node)
{
    return (int32_t)((const char *)node - (const char *)surface);
}

static inline bool qbvh_is_leaf(const ivp_compact_ledgetree_node_t *node)
{
    return ivp_ledgetree_is_terminal(node) || node->offset_compact_ledge != 0;
}

static inline bool qbvh_node_matches_exact(const ivp_compact_ledgetree_node_t *node,
                                           const double pos[3], double radius)
{
    const double work = (double)IVP_COMPACT_BOUNDINGBOX_STEP_SIZE;
    const double dx = (double)node->center[0] - pos[0];
    const double dy = (double)node->center[1] - pos[1];
    const double dz = (double)node->center[2] - pos[2];
    const double check_dist = radius + (double)node->radius;
    if (dx * dx + dy * dy + dz * dz > check_dist * check_dist) {
        return false;
    }
    const float work2 = (float)(work * (double)node->radius);
    if (fabs(dx) >= (double)((float)node->box_sizes[0] * work2) + radius) return false;
    if (fabs(dy) >= (double)((float)node->box_sizes[1] * work2) + radius) return false;
    if (fabs(dz) >= (double)((float)node->box_sizes[2] * work2) + radius) return false;
    return true;
}

static inline void qbvh_emit_leaf(const ivp_compact_ledgetree_node_t *node,
                                  const double pos[3], double radius,
                                  ivp_surman_ledge_fn add_fn, void *ctx)
{
    const ivp_compact_ledge_t *hull = ivp_ledgetree_get_compact_hull(node);
    if (hull) {
        add_fn(ctx, hull);
        return;
    }
    if (ivp_ledgetree_is_terminal(node)) {
        const ivp_compact_ledge_t *ledge = ivp_ledgetree_get_compact_ledge(node);
        if (ivp_ledge_get_n_triangles(ledge) == 2) {
            double qdist = ivp_ledge_calc_qlen_pf(
                ledge, ivp_ledge_get_first_triangle(ledge), pos);
            if (qdist > radius * radius) return;
        }
        add_fn(ctx, ledge);
    }
}

/* ── Conservative outward float32 AABB rounding (build-time only) ───────── */

static inline float round_down_f32(double value)
{
    if (!ivp_is_finite_double(value)) return -FLT_MAX;
    float f = (float)value;
    if (!isfinite(f)) return -FLT_MAX;
    if ((double)f > value) {
        f = nextafterf(f, -INFINITY);
        if (!isfinite(f)) return -FLT_MAX;
    }
    float widened = nextafterf(f, -INFINITY);
    return isfinite(widened) ? widened : -FLT_MAX;
}

static inline float round_up_f32(double value)
{
    if (!ivp_is_finite_double(value)) return FLT_MAX;
    float f = (float)value;
    if (!isfinite(f)) return FLT_MAX;
    if ((double)f < value) {
        f = nextafterf(f, INFINITY);
        if (!isfinite(f)) return FLT_MAX;
    }
    float widened = nextafterf(f, INFINITY);
    return isfinite(widened) ? widened : FLT_MAX;
}

static void fill_lane_bounds(ivp_qbvh_node_t *qnode, uint8_t lane,
                             const ivp_compact_ledgetree_node_t *c)
{
    const double work = (double)IVP_COMPACT_BOUNDINGBOX_STEP_SIZE;
    const float work2 = (float)(work * (double)c->radius);
    const double hx = (double)((float)c->box_sizes[0] * work2);
    const double hy = (double)((float)c->box_sizes[1] * work2);
    const double hz = (double)((float)c->box_sizes[2] * work2);

    qnode->min_x[lane] = round_down_f32((double)c->center[0] - hx);
    qnode->max_x[lane] = round_up_f32((double)c->center[0] + hx);
    qnode->min_y[lane] = round_down_f32((double)c->center[1] - hy);
    qnode->max_y[lane] = round_up_f32((double)c->center[1] + hy);
    qnode->min_z[lane] = round_down_f32((double)c->center[2] - hz);
    qnode->max_z[lane] = round_up_f32((double)c->center[2] + hz);
}

static bool mid_unconditionally_encloses(const ivp_compact_ledgetree_node_t *mid,
                                         const ivp_compact_ledgetree_node_t *c)
{
    const double work = (double)IVP_COMPACT_BOUNDINGBOX_STEP_SIZE;
    const double dcx = fabs((double)c->center[0] - (double)mid->center[0]);
    const double dcy = fabs((double)c->center[1] - (double)mid->center[1]);
    const double dcz = fabs((double)c->center[2] - (double)mid->center[2]);
    const double dist = sqrt(dcx * dcx + dcy * dcy + dcz * dcz);
    const double smargin = 1.0e-6 * (double)mid->radius + 1.0e-7;
    if (dist + (double)c->radius + smargin > (double)mid->radius) {
        return false;
    }

    const float mw = (float)(work * (double)mid->radius);
    const float cw = (float)(work * (double)c->radius);
    const double mhx = (double)((float)mid->box_sizes[0] * mw);
    const double mhy = (double)((float)mid->box_sizes[1] * mw);
    const double mhz = (double)((float)mid->box_sizes[2] * mw);
    const double chx = (double)((float)c->box_sizes[0] * cw);
    const double chy = (double)((float)c->box_sizes[1] * cw);
    const double chz = (double)((float)c->box_sizes[2] * cw);

    if (dcx == 0.0) {
        if (chx > mhx) return false;
    } else if (dcx + chx + (1.0e-6 * mhx + 1.0e-7) > mhx) {
        return false;
    }
    if (dcy == 0.0) {
        if (chy > mhy) return false;
    } else if (dcy + chy + (1.0e-6 * mhy + 1.0e-7) > mhy) {
        return false;
    }
    if (dcz == 0.0) {
        if (chz > mhz) return false;
    } else if (dcz + chz + (1.0e-6 * mhz + 1.0e-7) > mhz) {
        return false;
    }
    return true;
}

typedef struct qbvh_vbounds {
    double vmin[3];
    double vmax[3];
    bool   exact_2tri;
} qbvh_vbounds_t;

static void vbounds_merge(qbvh_vbounds_t *dst,
                          const qbvh_vbounds_t *a,
                          const qbvh_vbounds_t *b)
{
    const bool exact = a->exact_2tri && b->exact_2tri;
    if (!exact) {
        /* Inexact bounds are never read; keep them defined like leaf_vbounds */
        memset(dst, 0, sizeof(*dst));
        return;
    }
    dst->exact_2tri = true;
    for (int i = 0; i < 3; ++i) {
        dst->vmin[i] = a->vmin[i] < b->vmin[i] ? a->vmin[i] : b->vmin[i];
        dst->vmax[i] = a->vmax[i] > b->vmax[i] ? a->vmax[i] : b->vmax[i];
    }
}

static qbvh_vbounds_t leaf_vbounds(const ivp_compact_ledgetree_node_t *node)
{
    qbvh_vbounds_t vb;
    memset(&vb, 0, sizeof(vb));
    if (!ivp_ledgetree_is_terminal(node) || ivp_ledgetree_get_compact_hull(node) != NULL) {
        return vb;
    }
    const ivp_compact_ledge_t *ledge = ivp_ledgetree_get_compact_ledge(node);
    if (!ledge || ivp_ledge_get_n_triangles(ledge) != 2) {
        return vb;
    }
    const ivp_compact_triangle_t *tri = ivp_ledge_get_first_triangle(ledge);
    double pts[3][3];
    for (int i = 0; i < 3; ++i) {
        const ivp_compact_poly_point_t *pt =
            ivp_edge_get_start_point(&tri->edges[i], ledge);
        for (int a = 0; a < 3; ++a) {
            if (!isfinite(pt->k[a]) || fabs((double)pt->k[a]) > QBVH_FAST_COORD_LIMIT) {
                return vb;
            }
            pts[i][a] = (double)pt->k[a];
        }
    }
    /* Reject degenerate triangles where ivp_ledge_calc_qlen_pf short-circuits. */
    for (int i = 0; i < 3; ++i) {
        int j = (i + 1) % 3;
        double dx = pts[j][0] - pts[i][0];
        double dy = pts[j][1] - pts[i][1];
        double dz = pts[j][2] - pts[i][2];
        if (dx * dx + dy * dy + dz * dz < 1.0e-8) return vb;
    }
    double e1[3] = {pts[1][0] - pts[0][0], pts[1][1] - pts[0][1], pts[1][2] - pts[0][2]};
    double e2[3] = {pts[2][0] - pts[0][0], pts[2][1] - pts[0][1], pts[2][2] - pts[0][2]};
    double nx = e1[1] * e2[2] - e1[2] * e2[1];
    double ny = e1[2] * e2[0] - e1[0] * e2[2];
    double nz = e1[0] * e2[1] - e1[1] * e2[0];
    if (nx * nx + ny * ny + nz * nz < 1.0e-8) return vb;

    for (int a = 0; a < 3; ++a) {
        double lo = pts[0][a], hi = pts[0][a];
        if (pts[1][a] < lo) lo = pts[1][a];
        if (pts[1][a] > hi) hi = pts[1][a];
        if (pts[2][a] < lo) lo = pts[2][a];
        if (pts[2][a] > hi) hi = pts[2][a];
        vb.vmin[a] = lo;
        vb.vmax[a] = hi;
    }
    vb.exact_2tri = true;
    return vb;
}

static bool node_strictly_encloses_vbounds(const ivp_compact_ledgetree_node_t *u,
                                           const qbvh_vbounds_t *vb)
{
    if (!vb->exact_2tri) return false;
    double d[3];
    for (int a = 0; a < 3; ++a) {
        double d0 = fabs(vb->vmin[a] - (double)u->center[a]);
        double d1 = fabs(vb->vmax[a] - (double)u->center[a]);
        d[a] = d0 > d1 ? d0 : d1;
    }
    double max_dist = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (max_dist + (1.0e-5 * (double)u->radius + 1.0e-6) > (double)u->radius) {
        return false;
    }
    const double work = (double)IVP_COMPACT_BOUNDINGBOX_STEP_SIZE;
    const float work2 = (float)(work * (double)u->radius);
    for (int a = 0; a < 3; ++a) {
        double h = (double)((float)u->box_sizes[a] * work2);
        if (d[a] == 0.0) {
            if (h <= 1.0e-6) return false;
        } else if (d[a] + (1.0e-5 * h + 1.0e-6) > h) {
            return false;
        }
    }
    return true;
}

static bool node_within_fast_range(const ivp_compact_ledgetree_node_t *c)
{
    return isfinite(c->center[0]) && isfinite(c->center[1]) &&
           isfinite(c->center[2]) && isfinite(c->radius) &&
           fabs((double)c->center[0]) <= QBVH_FAST_COORD_LIMIT &&
           fabs((double)c->center[1]) <= QBVH_FAST_COORD_LIMIT &&
           fabs((double)c->center[2]) <= QBVH_FAST_COORD_LIMIT &&
           (double)c->radius >= 0.0 &&
           (double)c->radius <= QBVH_FAST_COORD_LIMIT;
}

static void init_empty_qnode(ivp_qbvh_node_t *qnode)
{
    for (int i = 0; i < 4; ++i) {
        qnode->min_x[i] = FLT_MAX;
        qnode->max_x[i] = -FLT_MAX;
        qnode->min_y[i] = FLT_MAX;
        qnode->max_y[i] = -FLT_MAX;
        qnode->min_z[i] = FLT_MAX;
        qnode->max_z[i] = -FLT_MAX;
        qnode->child[i] = QBVH_CHILD_EMPTY;
        qnode->lane_meta[i] = QBVH_MID_NONE;
    }
    qnode->self_off = 0;
    qnode->mid_off[0] = 0;
    qnode->mid_off[1] = 0;
}

/* ── Builder ────────────────────────────────────────────────────────────── */

typedef struct qbvh_builder {
    const ivp_compact_surface_t *surface;
    const ivp_allocator_t       *alloc;
    ivp_qbvh_node_t             *nodes;
    uint32_t                     node_count;
    uint32_t                     node_cap;
    ivp_qbvh_subtree_t          *subtrees;
    uint32_t                     subtree_count;
    uint32_t                     subtree_cap;
    uint32_t                     max_stack;
    bool                         use_fallback;
    bool                         failed;
} qbvh_builder_t;

static uint32_t subtree_max_depth(const ivp_compact_ledgetree_node_t *node,
                                  uint32_t limit)
{
    if (qbvh_is_leaf(node) || limit == 0u) return 0u;
    uint32_t dl = subtree_max_depth(ivp_ledgetree_left_son(node), limit - 1u);
    uint32_t dr = subtree_max_depth(ivp_ledgetree_right_son(node), limit - 1u);
    return 1u + (dl > dr ? dl : dr);
}

/* Whether count elements of elem_size bytes fit in a size_t.  Takes size_t
 * so the check, which only bites on 32-bit targets, is not "always false"
 * for GCC's -Wtype-limits on 64-bit ones. */
static bool qbvh_array_fits(size_t count, size_t elem_size)
{
    return count <= SIZE_MAX / elem_size;
}

static int32_t builder_alloc_node(qbvh_builder_t *b)
{
    if (b->failed) return -1;
    if (b->node_count == b->node_cap) {
        uint32_t new_cap = b->node_cap ? b->node_cap * 2u : 16u;
        if (new_cap < b->node_cap ||
            !qbvh_array_fits(new_cap, sizeof(ivp_qbvh_node_t))) {
            b->failed = true;
            return -1;
        }
        ivp_qbvh_node_t *next = (ivp_qbvh_node_t *)ivp_alloc_aligned(
            b->alloc, (size_t)new_cap * sizeof(ivp_qbvh_node_t), 64u);
        if (!next) {
            b->failed = true;
            return -1;
        }
        if (b->nodes) {
            memcpy(next, b->nodes, (size_t)b->node_count * sizeof(ivp_qbvh_node_t));
            ivp_free_aligned(b->alloc, b->nodes);
        }
        b->nodes = next;
        b->node_cap = new_cap;
    }
    int32_t idx = (int32_t)b->node_count++;
    init_empty_qnode(&b->nodes[idx]);
    return idx;
}

static bool builder_add_subtree(qbvh_builder_t *b, int32_t ledgetree_off,
                                int32_t qbvh_index)
{
    if (b->failed) return false;
    if (b->subtree_count == b->subtree_cap) {
        uint32_t new_cap = b->subtree_cap ? b->subtree_cap * 2u : 8u;
        if (new_cap < b->subtree_cap ||
            !qbvh_array_fits(new_cap, sizeof(ivp_qbvh_subtree_t))) {
            b->failed = true;
            return false;
        }
        ivp_qbvh_subtree_t *next = (ivp_qbvh_subtree_t *)ivp_realloc(
            b->alloc, b->subtrees,
            (size_t)b->subtree_cap * sizeof(ivp_qbvh_subtree_t),
            (size_t)new_cap * sizeof(ivp_qbvh_subtree_t));
        if (!next) {
            b->failed = true;
            return false;
        }
        b->subtrees = next;
        b->subtree_cap = new_cap;
    }
    b->subtrees[b->subtree_count].ledgetree_off = ledgetree_off;
    b->subtrees[b->subtree_count].qbvh_index = qbvh_index;
    b->subtree_count++;
    return true;
}

static int32_t builder_build_children(qbvh_builder_t *b,
                                      const ivp_compact_ledgetree_node_t *parent,
                                      int32_t self_off,
                                      uint32_t depth,
                                      bool collapse_two_levels,
                                      qbvh_vbounds_t *out_vb)
{
    /* Inexact until the children are built, so a failed build leaves the
     * caller's bounds defined too. */
    if (out_vb) memset(out_vb, 0, sizeof(*out_vb));
    if (b->failed) return -1;
    uint32_t stack_needed = depth * 3u + 4u;
    if (stack_needed > b->max_stack) b->max_stack = stack_needed;

    int32_t qidx = builder_alloc_node(b);
    if (qidx < 0) return -1;

    const ivp_compact_ledgetree_node_t *left  = ivp_ledgetree_left_son(parent);
    const ivp_compact_ledgetree_node_t *right = ivp_ledgetree_right_son(parent);
    const ivp_compact_ledgetree_node_t *lanes[4] = {NULL, NULL, NULL, NULL};
    uint8_t lane_mid[4] = {QBVH_MID_NONE, QBVH_MID_NONE, QBVH_MID_NONE, QBVH_MID_NONE};
    int32_t mid_off[2] = {0, 0};
    bool left_collapsed = false;
    bool right_collapsed = false;
    uint8_t count = 0u;

    if (!collapse_two_levels || qbvh_is_leaf(left)) {
        lanes[count] = left;
        lane_mid[count] = QBVH_MID_NONE;
        count++;
    } else {
        const ivp_compact_ledgetree_node_t *ll = ivp_ledgetree_left_son(left);
        const ivp_compact_ledgetree_node_t *lr = ivp_ledgetree_right_son(left);
        left_collapsed = true;
        mid_off[0] = qbvh_node_offset(b->surface, left);
        lanes[count] = ll;
        lane_mid[count] = mid_unconditionally_encloses(left, ll) ? QBVH_MID_NONE : 0u;
        count++;
        lanes[count] = lr;
        lane_mid[count] = mid_unconditionally_encloses(left, lr) ? QBVH_MID_NONE : 0u;
        count++;
    }

    if (!collapse_two_levels || qbvh_is_leaf(right)) {
        lanes[count] = right;
        lane_mid[count] = QBVH_MID_NONE;
        count++;
    } else {
        const ivp_compact_ledgetree_node_t *rl = ivp_ledgetree_left_son(right);
        const ivp_compact_ledgetree_node_t *rr = ivp_ledgetree_right_son(right);
        right_collapsed = true;
        mid_off[1] = qbvh_node_offset(b->surface, right);
        lanes[count] = rl;
        lane_mid[count] = mid_unconditionally_encloses(right, rl) ? QBVH_MID_NONE : 1u;
        count++;
        lanes[count] = rr;
        lane_mid[count] = mid_unconditionally_encloses(right, rr) ? QBVH_MID_NONE : 1u;
        count++;
    }

    int32_t child_indices[4] = {
        QBVH_CHILD_EMPTY, QBVH_CHILD_EMPTY, QBVH_CHILD_EMPTY, QBVH_CHILD_EMPTY
    };
    qbvh_vbounds_t lane_vb[4];
    bool all_leaves = true;
    for (uint8_t k = 0; k < count; ++k) {
        const ivp_compact_ledgetree_node_t *c = lanes[k];
        if (!node_within_fast_range(c)) {
            b->use_fallback = true;
        }
        int32_t coff = qbvh_node_offset(b->surface, c);
        if (!qbvh_is_leaf(c)) {
            all_leaves = false;
            child_indices[k] = builder_build_children(b, c, coff, depth + 1u, true, &lane_vb[k]);
            if (b->failed) return -1;
        } else {
            IVP_ASSERT(coff > 0);
            child_indices[k] = -coff;
            lane_vb[k] = leaf_vbounds(c);
            if (!ivp_ledgetree_is_terminal(c)) {
                qbvh_vbounds_t sub_vb;
                uint32_t sub_depth = subtree_max_depth(c, 64u);
                bool sub_collapse = (sub_depth < 2u) || ((sub_depth & 1u) == 0u);
                int32_t sub_qidx = builder_build_children(b, c, 0, 0u, sub_collapse, &sub_vb);
                if (b->failed) return -1;
                if (!builder_add_subtree(b, coff, sub_qidx)) {
                    return -1;
                }
            }
        }
    }

    /* Check bottom-up exact 2-triangle vertex enclosure for skipped mid-nodes
     * and this QBVH node itself. When proven strictly enclosed, skipping the
     * internal sphere+box check cannot change any emitted leaf. */
    qbvh_vbounds_t left_vb, right_vb, total_vb;
    uint8_t lane_idx = 0u;
    if (left_collapsed) {
        vbounds_merge(&left_vb, &lane_vb[0], &lane_vb[1]);
        if (node_strictly_encloses_vbounds(left, &lane_vb[0])) {
            lane_mid[0] = QBVH_MID_NONE;
        }
        if (node_strictly_encloses_vbounds(left, &lane_vb[1])) {
            lane_mid[1] = QBVH_MID_NONE;
        }
        lane_idx = 2u;
    } else {
        left_vb = lane_vb[0];
        lane_idx = 1u;
    }
    if (right_collapsed) {
        vbounds_merge(&right_vb, &lane_vb[lane_idx], &lane_vb[lane_idx + 1u]);
        if (node_strictly_encloses_vbounds(right, &lane_vb[lane_idx])) {
            lane_mid[lane_idx] = QBVH_MID_NONE;
        }
        if (node_strictly_encloses_vbounds(right, &lane_vb[lane_idx + 1u])) {
            lane_mid[lane_idx + 1u] = QBVH_MID_NONE;
        }
    } else {
        right_vb = lane_vb[lane_idx];
    }
    vbounds_merge(&total_vb, &left_vb, &right_vb);
    if (self_off != 0 && node_strictly_encloses_vbounds(parent, &total_vb)) {
        self_off = 0;
    }
    if (out_vb) {
        *out_vb = total_vb;
    }

    bool has_mid = false;
    ivp_qbvh_node_t *qnode = &b->nodes[qidx];
    qnode->self_off = self_off;
    qnode->mid_off[0] = mid_off[0];
    qnode->mid_off[1] = mid_off[1];
    for (uint8_t k = 0; k < count; ++k) {
        fill_lane_bounds(qnode, k, lanes[k]);
        qnode->child[k] = child_indices[k];
        qnode->lane_meta[k] = lane_mid[k];
        if (lane_mid[k] != QBVH_MID_NONE) has_mid = true;
    }
    if (all_leaves) {
        qnode->lane_meta[0] |= QBVH_FLAG_ALL_LEAVES;
    }
    if (has_mid) {
        qnode->lane_meta[0] |= QBVH_FLAG_HAS_MID;
    }
    return qidx;
}

static int compare_subtree_by_offset(const void *a, const void *b)
{
    const ivp_qbvh_subtree_t *sa = (const ivp_qbvh_subtree_t *)a;
    const ivp_qbvh_subtree_t *sb = (const ivp_qbvh_subtree_t *)b;
    return (sa->ledgetree_off > sb->ledgetree_off) -
           (sa->ledgetree_off < sb->ledgetree_off);
}

ivp_qbvh_t *ivp_qbvh_build(const ivp_compact_surface_t *surface,
                           const ivp_allocator_t *allocator)
{
    if (!surface) return NULL;
    const ivp_compact_ledgetree_node_t *root = ivp_surface_get_ledgetree_root(surface);
    if (!root) return NULL;

    const ivp_allocator_t *alloc = allocator ? allocator : ivp_default_allocator();
    qbvh_builder_t b;
    memset(&b, 0, sizeof(b));
    b.surface = surface;
    b.alloc = alloc;
    if (!node_within_fast_range(root)) {
        b.use_fallback = true;
    }

    int32_t root_index = -1;
    qbvh_vbounds_t root_vb;
    if (!qbvh_is_leaf(root)) {
        uint32_t max_depth = subtree_max_depth(root, 64u);
        bool collapse_root = (max_depth < 2u) || ((max_depth & 1u) == 0u);
        root_index = builder_build_children(&b, root, 0, 0u, collapse_root, &root_vb);
    } else if (!ivp_ledgetree_is_terminal(root)) {
        uint32_t max_depth = subtree_max_depth(root, 64u);
        bool collapse_root = (max_depth < 2u) || ((max_depth & 1u) == 0u);
        int32_t sub_qidx = builder_build_children(&b, root, 0, 0u, collapse_root, &root_vb);
        if (!b.failed) {
            (void)builder_add_subtree(&b, qbvh_node_offset(surface, root), sub_qidx);
        }
    }

    if (b.failed) {
        if (b.nodes) ivp_free_aligned(alloc, b.nodes);
        if (b.subtrees) {
            ivp_free(alloc, b.subtrees,
                     (size_t)b.subtree_cap * sizeof(ivp_qbvh_subtree_t));
        }
        return NULL;
    }

    ivp_qbvh_node_t *final_nodes = NULL;
    size_t final_nodes_bytes = (size_t)b.node_count * sizeof(ivp_qbvh_node_t);
    if (b.node_count > 0u) {
        final_nodes = (ivp_qbvh_node_t *)ivp_alloc_aligned(alloc, final_nodes_bytes, 64u);
        if (!final_nodes) {
            ivp_free_aligned(alloc, b.nodes);
            if (b.subtrees) {
                ivp_free(alloc, b.subtrees,
                         (size_t)b.subtree_cap * sizeof(ivp_qbvh_subtree_t));
            }
            return NULL;
        }
        memcpy(final_nodes, b.nodes, final_nodes_bytes);
        ivp_free_aligned(alloc, b.nodes);
        b.nodes = NULL;
    }

    ivp_qbvh_subtree_t *final_subtrees = NULL;
    size_t final_subtrees_bytes = (size_t)b.subtree_count * sizeof(ivp_qbvh_subtree_t);
    if (b.subtree_count > 0u) {
        if (b.subtree_count > 1u) {
            qsort(b.subtrees, b.subtree_count, sizeof(ivp_qbvh_subtree_t),
                  compare_subtree_by_offset);
        }
        final_subtrees = (ivp_qbvh_subtree_t *)ivp_alloc(alloc, final_subtrees_bytes);
        if (!final_subtrees) {
            if (final_nodes) ivp_free_aligned(alloc, final_nodes);
            ivp_free(alloc, b.subtrees,
                     (size_t)b.subtree_cap * sizeof(ivp_qbvh_subtree_t));
            return NULL;
        }
        memcpy(final_subtrees, b.subtrees, final_subtrees_bytes);
        ivp_free(alloc, b.subtrees,
                 (size_t)b.subtree_cap * sizeof(ivp_qbvh_subtree_t));
        b.subtrees = NULL;
    }

    ivp_qbvh_t *qbvh = (ivp_qbvh_t *)ivp_alloc(alloc, sizeof(*qbvh));
    if (!qbvh) {
        if (final_nodes) ivp_free_aligned(alloc, final_nodes);
        if (final_subtrees) ivp_free(alloc, final_subtrees, final_subtrees_bytes);
        return NULL;
    }
    qbvh->surface = surface;
    qbvh->nodes = final_nodes;
    qbvh->subtrees = final_subtrees;
    qbvh->node_count = b.node_count;
    qbvh->subtree_count = b.subtree_count;
    qbvh->root_index = root_index;
    qbvh->max_stack = b.max_stack;
    qbvh->use_fallback = b.use_fallback;
    qbvh->nodes_bytes = final_nodes_bytes;
    qbvh->subtrees_bytes = final_subtrees_bytes;
    return qbvh;
}

void ivp_qbvh_destroy(ivp_qbvh_t *qbvh, const ivp_allocator_t *allocator)
{
    if (!qbvh) return;
    const ivp_allocator_t *alloc = allocator ? allocator : ivp_default_allocator();
    if (qbvh->nodes) {
        ivp_free_aligned(alloc, qbvh->nodes);
    }
    if (qbvh->subtrees) {
        ivp_free(alloc, qbvh->subtrees, qbvh->subtrees_bytes);
    }
    ivp_free(alloc, qbvh, sizeof(*qbvh));
}

uint32_t ivp_qbvh_node_count(const ivp_qbvh_t *qbvh)
{
    return qbvh ? qbvh->node_count : 0u;
}

size_t ivp_qbvh_memory_bytes(const ivp_qbvh_t *qbvh)
{
    if (!qbvh) return 0u;
    return sizeof(*qbvh) + qbvh->nodes_bytes + qbvh->subtrees_bytes;
}

/* ── 4-wide SIMD conservative AABB overlap test (11 ops) ────────────────── */

typedef struct qbvh_aabb_query {
#if IVP_ARM64_NEON
    float32x4_t vmin_x, vmax_x;
    float32x4_t vmin_y, vmax_y;
    float32x4_t vmin_z, vmax_z;
    uint32x4_t  vbits;
#elif IVP_X86_SSE2
    __m128 vmin_x, vmax_x;
    __m128 vmin_y, vmax_y;
    __m128 vmin_z, vmax_z;
#else
    float min_x, max_x;
    float min_y, max_y;
    float min_z, max_z;
#endif
} qbvh_aabb_query_t;

static inline void qbvh_aabb_query_init(qbvh_aabb_query_t *q,
                                        const double pos[3], double radius)
{
    const double lox = pos[0] - radius;
    const double hix = pos[0] + radius;
    const double loy = pos[1] - radius;
    const double hiy = pos[1] + radius;
    const double loz = pos[2] - radius;
    const double hiz = pos[2] + radius;

    const float min_x = (float)(lox - fabs(lox) * 1.0e-6 - 1.0e-30);
    const float max_x = (float)(hix + fabs(hix) * 1.0e-6 + 1.0e-30);
    const float min_y = (float)(loy - fabs(loy) * 1.0e-6 - 1.0e-30);
    const float max_y = (float)(hiy + fabs(hiy) * 1.0e-6 + 1.0e-30);
    const float min_z = (float)(loz - fabs(loz) * 1.0e-6 - 1.0e-30);
    const float max_z = (float)(hiz + fabs(hiz) * 1.0e-6 + 1.0e-30);

#if IVP_ARM64_NEON
    static const uint32_t lane_bits[4] = {1u, 2u, 4u, 8u};
    q->vmin_x = vdupq_n_f32(min_x);
    q->vmax_x = vdupq_n_f32(max_x);
    q->vmin_y = vdupq_n_f32(min_y);
    q->vmax_y = vdupq_n_f32(max_y);
    q->vmin_z = vdupq_n_f32(min_z);
    q->vmax_z = vdupq_n_f32(max_z);
    q->vbits = vld1q_u32(lane_bits);
#elif IVP_X86_SSE2
    q->vmin_x = _mm_set1_ps(min_x);
    q->vmax_x = _mm_set1_ps(max_x);
    q->vmin_y = _mm_set1_ps(min_y);
    q->vmax_y = _mm_set1_ps(max_y);
    q->vmin_z = _mm_set1_ps(min_z);
    q->vmax_z = _mm_set1_ps(max_z);
#else
    q->min_x = min_x;
    q->max_x = max_x;
    q->min_y = min_y;
    q->max_y = max_y;
    q->min_z = min_z;
    q->max_z = max_z;
#endif
}

static inline uint32_t qbvh_test_aabb4(const ivp_qbvh_node_t *node,
                                       const qbvh_aabb_query_t *q)
{
#if IVP_ARM64_NEON
    uint32x4_t hit = vandq_u32(vcleq_f32(vld1q_f32(node->min_x), q->vmax_x),
                               vcgeq_f32(vld1q_f32(node->max_x), q->vmin_x));
    hit = vandq_u32(hit, vcleq_f32(vld1q_f32(node->min_y), q->vmax_y));
    hit = vandq_u32(hit, vcgeq_f32(vld1q_f32(node->max_y), q->vmin_y));
    hit = vandq_u32(hit, vcleq_f32(vld1q_f32(node->min_z), q->vmax_z));
    hit = vandq_u32(hit, vcgeq_f32(vld1q_f32(node->max_z), q->vmin_z));
    return vaddvq_u32(vandq_u32(hit, q->vbits));
#elif IVP_X86_SSE2
    __m128 hit = _mm_and_ps(_mm_cmple_ps(_mm_load_ps(node->min_x), q->vmax_x),
                            _mm_cmpge_ps(_mm_load_ps(node->max_x), q->vmin_x));
    hit = _mm_and_ps(hit, _mm_cmple_ps(_mm_load_ps(node->min_y), q->vmax_y));
    hit = _mm_and_ps(hit, _mm_cmpge_ps(_mm_load_ps(node->max_y), q->vmin_y));
    hit = _mm_and_ps(hit, _mm_cmple_ps(_mm_load_ps(node->min_z), q->vmax_z));
    hit = _mm_and_ps(hit, _mm_cmpge_ps(_mm_load_ps(node->max_z), q->vmin_z));
    return (uint32_t)_mm_movemask_ps(hit);
#else
    uint32_t mask = 0u;
    for (uint32_t k = 0; k < 4u; ++k) {
        if (node->min_x[k] <= q->max_x && node->max_x[k] >= q->min_x &&
            node->min_y[k] <= q->max_y && node->max_y[k] >= q->min_y &&
            node->min_z[k] <= q->max_z && node->max_z[k] >= q->min_z) {
            mask |= (1u << k);
        }
    }
    return mask;
#endif
}

static int32_t qbvh_find_subtree(const ivp_qbvh_t *qbvh, int32_t ledgetree_off)
{
    uint32_t lo = 0u;
    uint32_t hi = qbvh->subtree_count;
    while (lo < hi) {
        uint32_t mid = lo + ((hi - lo) >> 1u);
        int32_t off = qbvh->subtrees[mid].ledgetree_off;
        if (off == ledgetree_off) return qbvh->subtrees[mid].qbvh_index;
        if (off < ledgetree_off) lo = mid + 1u;
        else hi = mid;
    }
    return -1;
}

static void qbvh_traverse_from(const ivp_qbvh_t *qbvh, int32_t start_qidx,
                               const double pos[3], double radius,
                               ivp_surman_ledge_fn add_fn, void *ctx)
{
    qbvh_aabb_query_t q;
    qbvh_aabb_query_init(&q, pos, radius);

    const ivp_compact_surface_t *surface = qbvh->surface;
    const ivp_qbvh_node_t *nodes = qbvh->nodes;

    int32_t stack[QBVH_STACK_CAP];
    uint32_t sp = 0u;
    stack[sp++] = start_qidx;

    while (sp > 0u) {
        int32_t item = stack[--sp];
        if (item < 0) {
            const ivp_compact_ledgetree_node_t *leaf = qbvh_node_at(surface, -item);
            if (qbvh_node_matches_exact(leaf, pos, radius)) {
                qbvh_emit_leaf(leaf, pos, radius, add_fn, ctx);
            }
            continue;
        }

        const ivp_qbvh_node_t *qnode = &nodes[item];
        uint32_t mask = qbvh_test_aabb4(qnode, &q);
        if (mask == 0u) continue;

        /* Verify this internal node's exact predicate only if at least one of
         * its 4 children passed the fast AABB overlap test and enclosure wasn't
         * proven at build time. */
        if (qnode->self_off != 0) {
            if (!qbvh_node_matches_exact(qbvh_node_at(surface, qnode->self_off),
                                         pos, radius)) {
                continue;
            }
        }

        const uint8_t flags = qnode->lane_meta[0];
        if ((flags & QBVH_FLAG_HAS_MID) == 0u) {
            if ((flags & QBVH_FLAG_ALL_LEAVES) != 0u) {
                for (uint32_t k = 0u; mask != 0u; ++k, mask >>= 1u) {
                    if ((mask & 1u) == 0u) continue;
                    const ivp_compact_ledgetree_node_t *leaf =
                        qbvh_node_at(surface, -qnode->child[k]);
                    if (qbvh_node_matches_exact(leaf, pos, radius)) {
                        qbvh_emit_leaf(leaf, pos, radius, add_fn, ctx);
                    }
                }
            } else {
                if (mask & 8u) stack[sp++] = qnode->child[3];
                if (mask & 4u) stack[sp++] = qnode->child[2];
                if (mask & 2u) stack[sp++] = qnode->child[1];
                if (mask & 1u) stack[sp++] = qnode->child[0];
            }
            continue;
        }

        uint8_t mid_state[2] = {0u, 0u}; /* 0=untested, 1=passed, 2=failed */

        /* Fast path for leaf-only bottom QBVH nodes: emit directly in forward
         * left-to-right DFS order without touching the traversal stack. */
        if ((flags & QBVH_FLAG_ALL_LEAVES) != 0u) {
            for (uint32_t k = 0u; mask != 0u; ++k, mask >>= 1u) {
                if ((mask & 1u) == 0u) continue;
                const uint8_t mid_id = qnode->lane_meta[k] & QBVH_MID_MASK;
                if (mid_id != QBVH_MID_NONE) {
                    if (mid_state[mid_id] == 0u) {
                        const ivp_compact_ledgetree_node_t *mid_node =
                            qbvh_node_at(surface, qnode->mid_off[mid_id]);
                        mid_state[mid_id] =
                            qbvh_node_matches_exact(mid_node, pos, radius) ? 1u : 2u;
                    }
                    if (mid_state[mid_id] != 1u) continue;
                }
                const ivp_compact_ledgetree_node_t *leaf =
                    qbvh_node_at(surface, -qnode->child[k]);
                if (qbvh_node_matches_exact(leaf, pos, radius)) {
                    qbvh_emit_leaf(leaf, pos, radius, add_fn, ctx);
                }
            }
            continue;
        }

        /* Mixed/internal QBVH node: push surviving children in reverse lane
         * order so LIFO pops them in exact left-to-right DFS order. */
        for (int k = 3; k >= 0; --k) {
            if ((mask & (1u << (unsigned)k)) == 0u) continue;
            const uint8_t mid_id = qnode->lane_meta[k] & QBVH_MID_MASK;
            if (mid_id != QBVH_MID_NONE) {
                if (mid_state[mid_id] == 0u) {
                    const ivp_compact_ledgetree_node_t *mid_node =
                        qbvh_node_at(surface, qnode->mid_off[mid_id]);
                    mid_state[mid_id] =
                        qbvh_node_matches_exact(mid_node, pos, radius) ? 1u : 2u;
                }
                if (mid_state[mid_id] != 1u) continue;
            }
            stack[sp++] = qnode->child[k];
        }
    }
}

void ivp_qbvh_query_ledges_within_radius(
    const ivp_qbvh_t *qbvh,
    const double visitor_position_os[3],
    double radius,
    const ivp_compact_ledge_t *root_ledge,
    ivp_surman_ledge_fn add_fn,
    void *ctx)
{
    if (!qbvh || !add_fn || !visitor_position_os) return;

    if (qbvh->use_fallback ||
        !ivp_is_finite_double(visitor_position_os[0]) || !ivp_is_finite_double(visitor_position_os[1]) ||
        !ivp_is_finite_double(visitor_position_os[2]) || !ivp_is_finite_double(radius) || radius < 0.0 ||
        fabs(visitor_position_os[0]) > QBVH_FAST_COORD_LIMIT ||
        fabs(visitor_position_os[1]) > QBVH_FAST_COORD_LIMIT ||
        fabs(visitor_position_os[2]) > QBVH_FAST_COORD_LIMIT ||
        radius > QBVH_FAST_COORD_LIMIT ||
        qbvh->max_stack > QBVH_STACK_CAP) {
        ivp_surman_polygon_surface_ledges_within_radius(
            qbvh->surface, visitor_position_os, radius, root_ledge, add_fn, ctx);
        return;
    }

    if (!root_ledge) {
        const ivp_compact_ledgetree_node_t *root_node =
            ivp_surface_get_ledgetree_root(qbvh->surface);
        if (!root_node) return;
        if (!qbvh_node_matches_exact(root_node, visitor_position_os, radius)) return;
        if (qbvh->root_index < 0) {
            qbvh_emit_leaf(root_node, visitor_position_os, radius, add_fn, ctx);
            return;
        }
        qbvh_traverse_from(qbvh, qbvh->root_index, visitor_position_os, radius,
                           add_fn, ctx);
        return;
    }

    if (ivp_ledge_is_terminal(root_ledge)) {
        if (ivp_ledge_get_n_triangles(root_ledge) == 2) {
            double qdist = ivp_ledge_calc_qlen_pf(
                root_ledge, ivp_ledge_get_first_triangle(root_ledge),
                visitor_position_os);
            if (qdist > radius * radius) return;
        }
        add_fn(ctx, root_ledge);
        return;
    }

    const ivp_compact_ledgetree_node_t *root_node =
        (const ivp_compact_ledgetree_node_t *)((const char *)root_ledge +
                                               root_ledge->node_or_client);
    if (ivp_ledgetree_is_terminal(root_node)) {
        if (qbvh_node_matches_exact(root_node, visitor_position_os, radius)) {
            qbvh_emit_leaf(root_node, visitor_position_os, radius, add_fn, ctx);
        }
        return;
    }

    int32_t sub_qidx = qbvh_find_subtree(qbvh, qbvh_node_offset(qbvh->surface, root_node));
    if (sub_qidx >= 0) {
        qbvh_traverse_from(qbvh, sub_qidx, visitor_position_os, radius, add_fn, ctx);
        return;
    }

    ivp_surman_polygon_surface_ledges_within_radius(
        qbvh->surface, visitor_position_os, radius, root_ledge, add_fn, ctx);
}

/* ── Canonical little-endian serialization (.ivpasset zero-build load) ─── */

size_t ivp_qbvh_serialized_bytes(const ivp_qbvh_t *qbvh)
{
    if (!qbvh) return 0u;
    return 20u + (size_t)qbvh->node_count * 128u + (size_t)qbvh->subtree_count * 8u;
}

bool ivp_qbvh_write_le(const ivp_qbvh_t *qbvh, uint8_t *out, size_t cap)
{
    if (!qbvh || !out) return false;
    const size_t need = ivp_qbvh_serialized_bytes(qbvh);
    if (cap < need) return false;

    ivp_le_writer_t w = { out, cap, 0u, false, false };
    ivp_le_write_u32(&w, qbvh->node_count);
    ivp_le_write_u32(&w, qbvh->subtree_count);
    ivp_le_write_i32(&w, qbvh->root_index);
    ivp_le_write_u32(&w, qbvh->max_stack);
    ivp_le_write_u32(&w, qbvh->use_fallback ? 1u : 0u);

    for (uint32_t i = 0u; i < qbvh->node_count; ++i) {
        const ivp_qbvh_node_t *n = &qbvh->nodes[i];
        for (int k = 0; k < 4; ++k) ivp_le_write_f32(&w, n->min_x[k]);
        for (int k = 0; k < 4; ++k) ivp_le_write_f32(&w, n->max_x[k]);
        for (int k = 0; k < 4; ++k) ivp_le_write_f32(&w, n->min_y[k]);
        for (int k = 0; k < 4; ++k) ivp_le_write_f32(&w, n->max_y[k]);
        for (int k = 0; k < 4; ++k) ivp_le_write_f32(&w, n->min_z[k]);
        for (int k = 0; k < 4; ++k) ivp_le_write_f32(&w, n->max_z[k]);
        for (int k = 0; k < 4; ++k) ivp_le_write_i32(&w, n->child[k]);
        ivp_le_write_i32(&w, n->self_off);
        ivp_le_write_i32(&w, n->mid_off[0]);
        ivp_le_write_i32(&w, n->mid_off[1]);
        ivp_le_write_bytes(&w, n->lane_meta, 4u);
    }

    for (uint32_t i = 0u; i < qbvh->subtree_count; ++i) {
        ivp_le_write_i32(&w, qbvh->subtrees[i].ledgetree_off);
        ivp_le_write_i32(&w, qbvh->subtrees[i].qbvh_index);
    }
    return !w.failed && w.pos == need;
}

static bool qbvh_valid_lt_off(int32_t off, size_t surface_bytes)
{
    if (off < (int32_t)sizeof(ivp_compact_surface_t)) return false;
    return ivp_span_in_bounds((size_t)off, sizeof(ivp_compact_ledgetree_node_t), surface_bytes);
}

/* Linear-time DFS cycle & worst-case traversal stack depth validator so
 * untrusted QBVH trees can never loop or overflow qbvh_traverse_from's stack. */
static bool qbvh_validate_dag_and_stack(const ivp_qbvh_node_t *nodes,
                                        uint32_t node_count,
                                        int32_t start_idx,
                                        uint8_t *visit_state,
                                        uint16_t *stack_need)
{
    if (start_idx < 0 || (uint32_t)start_idx >= node_count) return false;

    typedef struct dfs_frame {
        uint32_t idx;
        int      lane;
        uint32_t pushed_above;
        uint16_t worst;
        bool     inited;
    } dfs_frame_t;

    dfs_frame_t stk[QBVH_STACK_CAP + 2u];
    uint32_t sp = 0u;

    if (visit_state[start_idx] == 2u) return stack_need[start_idx] <= QBVH_STACK_CAP;

    visit_state[start_idx] = 1u;
    stk[sp++] = (dfs_frame_t){ (uint32_t)start_idx, 0, 0u, 1u, false };

    while (sp > 0u) {
        dfs_frame_t *fr = &stk[sp - 1u];
        const ivp_qbvh_node_t *n = &nodes[fr->idx];

        if ((n->lane_meta[0] & QBVH_FLAG_ALL_LEAVES) != 0u) {
            visit_state[fr->idx] = 2u;
            stack_need[fr->idx] = 1u;
            sp--;
            continue;
        }

        /* Count total non-empty lanes on first entry to compute worst-case siblings
         * pushed alongside each child in qbvh_traverse_from (pushed k=3..0). */
        if (!fr->inited) {
            fr->inited = true;
            uint32_t valid_cnt = 0u;
            for (int k = 0; k < 4; ++k) {
                if (n->child[k] != QBVH_CHILD_EMPTY) valid_cnt++;
            }
            fr->pushed_above = valid_cnt;
            fr->worst = (uint16_t)(valid_cnt > 0u ? valid_cnt : 1u);
        }

        bool descended = false;
        while (fr->lane < 4) {
            const int k = fr->lane++;
            const int32_t c = n->child[k];
            if (c == QBVH_CHILD_EMPTY) continue;
            if (fr->pushed_above > 0u) fr->pushed_above--;
            const uint32_t siblings_below = fr->pushed_above;

            if (c < 0) {
                const uint32_t need = siblings_below + 1u;
                if (need > QBVH_STACK_CAP) return false;
                if (need > fr->worst) fr->worst = (uint16_t)need;
                continue;
            }
            const uint32_t ci = (uint32_t)c;
            if (visit_state[ci] == 1u) return false; /* cycle! */
            if (visit_state[ci] == 0u) {
                if (sp >= QBVH_STACK_CAP) return false; /* depth overflow! */
                visit_state[ci] = 1u;
                /* Re-evaluate lane k after child finishes */
                fr->lane = k;
                fr->pushed_above = siblings_below + 1u;
                stk[sp++] = (dfs_frame_t){ ci, 0, 0u, 1u, false };
                descended = true;
                break;
            }
            const uint32_t need = siblings_below + (uint32_t)stack_need[ci];
            if (need > QBVH_STACK_CAP) return false;
            if (need > fr->worst) fr->worst = (uint16_t)need;
        }
        if (!descended) {
            visit_state[fr->idx] = 2u;
            stack_need[fr->idx] = fr->worst;
            sp--;
        }
    }
    return stack_need[start_idx] <= QBVH_STACK_CAP;
}

ivp_qbvh_t *ivp_qbvh_read_le(const ivp_compact_surface_t *surface,
                             const uint8_t *in,
                             size_t size,
                             const ivp_allocator_t *allocator)
{
    if (!surface || !in || size < 20u) return NULL;
    const int surf_bytes_i = ivp_surface_get_byte_size(surface);
    if (surf_bytes_i < (int)sizeof(ivp_compact_surface_t)) return NULL;
    const size_t surf_bytes = (size_t)surf_bytes_i;

    ivp_le_reader_t r = { in, size, 0u, false };
    const uint32_t node_count = ivp_le_read_u32(&r);
    const uint32_t subtree_count = ivp_le_read_u32(&r);
    const int32_t root_index = ivp_le_read_i32(&r);
    const uint32_t max_stack = ivp_le_read_u32(&r);
    const uint32_t use_fallback_u = ivp_le_read_u32(&r);

    if (r.failed || use_fallback_u > 1u || node_count > (1u << 22) ||
        subtree_count > (1u << 22) || max_stack > QBVH_STACK_CAP) {
        return NULL;
    }
    if (root_index != -1 && (root_index < 0 || (uint32_t)root_index >= node_count)) {
        return NULL;
    }
    size_t nodes_stream = 0u, subtrees_stream = 0u, expected = 0u;
    if (ivp_mul_overflow_size((size_t)node_count, 128u, &nodes_stream) ||
        ivp_mul_overflow_size((size_t)subtree_count, 8u, &subtrees_stream) ||
        ivp_add_overflow_size(20u, nodes_stream, &expected) ||
        ivp_add_overflow_size(expected, subtrees_stream, &expected) ||
        size != expected) {
        return NULL;
    }

    const ivp_allocator_t *alloc = allocator ? allocator : ivp_default_allocator();
    ivp_qbvh_node_t *nodes = NULL;
    size_t nodes_bytes = 0u;
    if (ivp_mul_overflow_size((size_t)node_count, sizeof(ivp_qbvh_node_t), &nodes_bytes)) {
        return NULL;
    }
    if (node_count > 0u) {
        nodes = (ivp_qbvh_node_t *)ivp_alloc_aligned(alloc, nodes_bytes, 64u);
        if (!nodes) return NULL;
        for (uint32_t i = 0u; i < node_count; ++i) {
            ivp_qbvh_node_t *n = &nodes[i];
            for (int k = 0; k < 4; ++k) n->min_x[k] = ivp_le_read_f32(&r);
            for (int k = 0; k < 4; ++k) n->max_x[k] = ivp_le_read_f32(&r);
            for (int k = 0; k < 4; ++k) n->min_y[k] = ivp_le_read_f32(&r);
            for (int k = 0; k < 4; ++k) n->max_y[k] = ivp_le_read_f32(&r);
            for (int k = 0; k < 4; ++k) n->min_z[k] = ivp_le_read_f32(&r);
            for (int k = 0; k < 4; ++k) n->max_z[k] = ivp_le_read_f32(&r);
            for (int k = 0; k < 4; ++k) n->child[k] = ivp_le_read_i32(&r);
            n->self_off = ivp_le_read_i32(&r);
            n->mid_off[0] = ivp_le_read_i32(&r);
            n->mid_off[1] = ivp_le_read_i32(&r);
            ivp_le_read_bytes(&r, n->lane_meta, 4u);

            bool ok = !r.failed;
            if (n->self_off != 0 && !qbvh_valid_lt_off(n->self_off, surf_bytes)) ok = false;
            if ((n->mid_off[0] != 0 && !qbvh_valid_lt_off(n->mid_off[0], surf_bytes)) ||
                (n->mid_off[1] != 0 && !qbvh_valid_lt_off(n->mid_off[1], surf_bytes))) {
                ok = false;
            }
            const uint8_t flags = n->lane_meta[0];
            const unsigned known_flags =
                QBVH_MID_MASK | QBVH_FLAG_HAS_MID | QBVH_FLAG_ALL_LEAVES;
            if ((flags & ~known_flags) != 0u) {
                ok = false;
            }
            const bool has_mid = (flags & QBVH_FLAG_HAS_MID) != 0u;
            const bool all_leaves = (flags & QBVH_FLAG_ALL_LEAVES) != 0u;

            for (int k = 0; ok && k < 4; ++k) {
                if (k > 0 && (n->lane_meta[k] & ~(unsigned)QBVH_MID_MASK) != 0u) {
                    ok = false;
                    break;
                }
                if (!isfinite(n->min_x[k]) || !isfinite(n->max_x[k]) ||
                    !isfinite(n->min_y[k]) || !isfinite(n->max_y[k]) ||
                    !isfinite(n->min_z[k]) || !isfinite(n->max_z[k])) {
                    ok = false;
                    break;
                }
                const uint8_t mid_id = n->lane_meta[k] & QBVH_MID_MASK;
                if (mid_id == 2u) { /* only 0, 1, or QBVH_MID_NONE(3) are valid */
                    ok = false;
                    break;
                }
                const int32_t c = n->child[k];
                if (c == QBVH_CHILD_EMPTY) continue;
                if (n->min_x[k] > n->max_x[k] || n->min_y[k] > n->max_y[k] || n->min_z[k] > n->max_z[k]) {
                    ok = false;
                    break;
                }
                if (has_mid && mid_id < 2u && n->mid_off[mid_id] == 0) {
                    ok = false;
                    break;
                }
                if (c >= 0) {
                    if (all_leaves || (uint32_t)c >= node_count) {
                        ok = false;
                        break;
                    }
                } else {
                    if (c == INT32_MIN || !qbvh_valid_lt_off(-c, surf_bytes)) {
                        ok = false;
                        break;
                    }
                }
            }
            if (!ok) {
                ivp_free_aligned(alloc, nodes);
                return NULL;
            }
        }
    }

    ivp_qbvh_subtree_t *subtrees = NULL;
    size_t subtrees_bytes = 0u;
    if (ivp_mul_overflow_size((size_t)subtree_count, sizeof(ivp_qbvh_subtree_t), &subtrees_bytes)) {
        if (nodes) ivp_free_aligned(alloc, nodes);
        return NULL;
    }
    if (subtree_count > 0u) {
        subtrees = (ivp_qbvh_subtree_t *)ivp_alloc(alloc, subtrees_bytes);
        if (!subtrees) {
            if (nodes) ivp_free_aligned(alloc, nodes);
            return NULL;
        }
        for (uint32_t i = 0u; i < subtree_count; ++i) {
            subtrees[i].ledgetree_off = ivp_le_read_i32(&r);
            subtrees[i].qbvh_index = ivp_le_read_i32(&r);
            if (r.failed ||
                !qbvh_valid_lt_off(subtrees[i].ledgetree_off, surf_bytes) ||
                subtrees[i].qbvh_index < 0 ||
                (uint32_t)subtrees[i].qbvh_index >= node_count ||
                (i > 0u && subtrees[i].ledgetree_off < subtrees[i - 1u].ledgetree_off)) {
                ivp_free(alloc, subtrees, subtrees_bytes);
                if (nodes) ivp_free_aligned(alloc, nodes);
                return NULL;
            }
        }
    }

    /* Verify graph acyclicity and bounded traversal stack depth for root & all subtrees */
    if (node_count > 0u && (root_index >= 0 || subtree_count > 0u)) {
        uint8_t *vstate = (uint8_t *)ivp_alloc(alloc, (size_t)node_count * sizeof(uint8_t));
        uint16_t *sneed = (uint16_t *)ivp_alloc(alloc, (size_t)node_count * sizeof(uint16_t));
        if (!vstate || !sneed) {
            if (vstate) ivp_free(alloc, vstate, (size_t)node_count * sizeof(uint8_t));
            if (sneed) ivp_free(alloc, sneed, (size_t)node_count * sizeof(uint16_t));
            if (subtrees) ivp_free(alloc, subtrees, subtrees_bytes);
            if (nodes) ivp_free_aligned(alloc, nodes);
            return NULL;
        }
        memset(vstate, 0, (size_t)node_count * sizeof(uint8_t));
        memset(sneed, 0, (size_t)node_count * sizeof(uint16_t));
        bool topo_ok = true;
        if (root_index >= 0) {
            topo_ok = qbvh_validate_dag_and_stack(nodes, node_count, root_index, vstate, sneed);
        }
        for (uint32_t i = 0u; topo_ok && i < subtree_count; ++i) {
            topo_ok = qbvh_validate_dag_and_stack(
                nodes, node_count, subtrees[i].qbvh_index, vstate, sneed);
        }
        ivp_free(alloc, vstate, (size_t)node_count * sizeof(uint8_t));
        ivp_free(alloc, sneed, (size_t)node_count * sizeof(uint16_t));
        if (!topo_ok) {
            if (subtrees) ivp_free(alloc, subtrees, subtrees_bytes);
            if (nodes) ivp_free_aligned(alloc, nodes);
            return NULL;
        }
    }

    ivp_qbvh_t *qbvh = (ivp_qbvh_t *)ivp_alloc(alloc, sizeof(*qbvh));
    if (!qbvh) {
        if (subtrees) ivp_free(alloc, subtrees, subtrees_bytes);
        if (nodes) ivp_free_aligned(alloc, nodes);
        return NULL;
    }
    qbvh->surface = surface;
    qbvh->nodes = nodes;
    qbvh->subtrees = subtrees;
    qbvh->node_count = node_count;
    qbvh->subtree_count = subtree_count;
    qbvh->root_index = root_index;
    qbvh->max_stack = max_stack;
    qbvh->use_fallback = (use_fallback_u != 0u);
    qbvh->nodes_bytes = nodes_bytes;
    qbvh->subtrees_bytes = subtrees_bytes;
    return qbvh;
}
