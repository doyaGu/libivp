/* ivp_surman_mutable_tiles.c -- Dynamic chunked mutable terrain surface manager
 * with fixed-topology 4-way SIMD Tile QBVH and O(log_4 N) refit.
 */
#include "geometry/ivp_surman_mutable_tiles_internal.h"

#include <ivp/base/ivp_assert.h>
#include <ivp/collision/ivp_ray_solver.h>
#include <ivp/geometry/ivp_compact_edge.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/geometry/ivp_ledgetree.h>

#include "base/ivp_le_stream.h"
#include "base/ivp_simd_internal.h"
#include "geometry/ivp_compact_surface_internal.h"
#include "geometry/ivp_edge_weld_internal.h"
#include "geometry/ivp_ledgetree_query_internal.h"
#include "math/ivp_finite.h"

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdalign.h>
#include <stdatomic.h>
#include <string.h>
#include <stdlib.h>

_Static_assert(sizeof(ivp_tile_qbvh_node_t) == 128u, "ivp_tile_qbvh_node_t must be 128 bytes");

#define MT_QBVH_CHILD_EMPTY INT32_MIN
#define MT_QBVH_STACK_CAP   128u
#define MT_MAX_TOTAL_TILES  65536u

/* ── Immutable refcounted tile asset ────────────────────────────────────── */

struct ivp_terrain_tile_asset {
    _Alignas(64) atomic_uint_fast32_t refcount;
    ivp_compact_surface_t *surface;
    ivp_qbvh_t            *qbvh;
    ivp_edge_weld_t       *edge_weld;
    bool                   owns_surface;
    float                  aabb_min[3];
    float                  aabb_max[3];
    uint32_t               ledge_count;
    size_t                 surface_bytes;
    uint64_t               content_hash;
};

static uint64_t mt_fnv1a_bytes(const void *data, size_t size)
{
    const uint8_t *p = (const uint8_t *)data;
    uint64_t h = UINT64_C(14695981039346656037);
    for (size_t i = 0u; i < size; ++i) {
        h ^= (uint64_t)p[i];
        h *= UINT64_C(1099511628211);
    }
    return h;
}

typedef struct tile_bounds_ctx {
    float    bmin[3];
    float    bmax[3];
    uint32_t ledges;
} tile_bounds_ctx_t;

static void tile_accum_ledge_bounds(void *opaque, const ivp_compact_ledge_t *ledge)
{
    tile_bounds_ctx_t *ctx = (tile_bounds_ctx_t *)opaque;
    if (!ledge) return;
    ctx->ledges++;
    const int n_tris = ivp_ledge_get_n_triangles(ledge);
    const ivp_compact_triangle_t *ft = ivp_ledge_get_first_triangle(ledge);
    for (int t = 0; t < n_tris; ++t) {
        for (int e = 0; e < 3; ++e) {
            const ivp_compact_poly_point_t *pt = ivp_edge_get_start_point(&ft[t].edges[e], ledge);
            if (!pt) continue;
            for (int k = 0; k < 3; ++k) {
                if (pt->k[k] < ctx->bmin[k]) ctx->bmin[k] = pt->k[k];
                if (pt->k[k] > ctx->bmax[k]) ctx->bmax[k] = pt->k[k];
            }
        }
    }
}

ivp_terrain_tile_asset_t *ivp_terrain_tile_create_from_surface(
    ivp_compact_surface_t *surface,
    bool take_ownership,
    bool build_qbvh,
    bool weld_internal_edges,
    ivp_result_t *result)
{
    if (!surface) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    tile_bounds_ctx_t bctx;
    bctx.bmin[0] = bctx.bmin[1] = bctx.bmin[2] = FLT_MAX;
    bctx.bmax[0] = bctx.bmax[1] = bctx.bmax[2] = -FLT_MAX;
    bctx.ledges = 0u;
    const ivp_compact_ledgetree_node_t *root = ivp_surface_get_ledgetree_root(surface);
    if (surface->offset_ledgetree_root < (int32_t)sizeof(ivp_compact_surface_t)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    ivp_ledgetree_walk_terminal(root, tile_accum_ledge_bounds, &bctx);
    if (bctx.ledges == 0u || bctx.bmin[0] > bctx.bmax[0]) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    ivp_terrain_tile_asset_t *tile =
        (ivp_terrain_tile_asset_t *)ivp_host_aligned64_alloc(sizeof(*tile));
    if (!tile) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    atomic_init(&tile->refcount, 1u);
    tile->surface = surface;
    tile->owns_surface = take_ownership;
    tile->surface_bytes = ivp_compact_surface_extent(surface);
    tile->ledge_count = bctx.ledges;
    for (int k = 0; k < 3; ++k) {
        tile->aabb_min[k] = bctx.bmin[k];
        tile->aabb_max[k] = bctx.bmax[k];
    }
    tile->content_hash = mt_fnv1a_bytes(surface, tile->surface_bytes);

    const ivp_allocator_t *host = ivp_default_allocator();
    if (build_qbvh && !ivp_surface_get_single_convex(surface)) {
        tile->qbvh = ivp_qbvh_build(surface, host);
    }
    if (weld_internal_edges) {
        ivp_result_t wrc = IVP_OK;
        tile->edge_weld = ivp_edge_weld_build(surface, host, &wrc);
        if (!tile->edge_weld) {
            if (tile->qbvh) ivp_qbvh_destroy(tile->qbvh, host);
            ivp_host_aligned64_free(tile, sizeof(*tile));
            ivp_result_set(result, wrc == IVP_OK ? IVP_ERR_OUT_OF_MEMORY : wrc);
            return NULL;
        }
    }

    ivp_result_set(result, IVP_OK);
    return tile;
}

ivp_terrain_tile_asset_t *ivp_terrain_tile_retain(ivp_terrain_tile_asset_t *tile)
{
    if (!tile) return NULL;
    atomic_fetch_add_explicit(&tile->refcount, 1u, memory_order_relaxed);
    return tile;
}

void ivp_terrain_tile_release(ivp_terrain_tile_asset_t *tile)
{
    if (!tile) return;
    if (atomic_fetch_sub_explicit(&tile->refcount, 1u, memory_order_acq_rel) == 1u) {
        const ivp_allocator_t *host = ivp_default_allocator();
        if (tile->edge_weld) ivp_edge_weld_destroy(tile->edge_weld, host);
        if (tile->qbvh) ivp_qbvh_destroy(tile->qbvh, host);
        if (tile->owns_surface && tile->surface) {
            ivp_compact_surface_free(host, tile->surface);
        }
        ivp_host_aligned64_free(tile, sizeof(*tile));
    }
}

const ivp_compact_surface_t *ivp_terrain_tile_surface(const ivp_terrain_tile_asset_t *tile)
{
    return tile ? tile->surface : NULL;
}

const ivp_qbvh_t *ivp_terrain_tile_qbvh(const ivp_terrain_tile_asset_t *tile)
{
    return tile ? tile->qbvh : NULL;
}

const ivp_edge_weld_t *ivp_terrain_tile_edge_weld(const ivp_terrain_tile_asset_t *tile)
{
    return tile ? tile->edge_weld : NULL;
}

uint32_t ivp_terrain_tile_ledge_count(const ivp_terrain_tile_asset_t *tile)
{
    return tile ? tile->ledge_count : 0u;
}

size_t ivp_terrain_tile_memory_bytes(const ivp_terrain_tile_asset_t *tile)
{
    if (!tile) return 0u;
    size_t total = sizeof(*tile);
    if (tile->owns_surface) total += tile->surface_bytes;
    if (tile->qbvh) total += ivp_qbvh_memory_bytes(tile->qbvh);
    if (tile->edge_weld) total += ivp_edge_weld_memory_bytes(tile->edge_weld);
    return total;
}

uint64_t ivp_terrain_tile_content_hash(const ivp_terrain_tile_asset_t *tile)
{
    return tile ? tile->content_hash : 0u;
}

void ivp_terrain_tile_get_aabb(const ivp_terrain_tile_asset_t *tile,
                               float out_min_os[3],
                               float out_max_os[3])
{
    if (!tile) {
        if (out_min_os) out_min_os[0] = out_min_os[1] = out_min_os[2] = FLT_MAX;
        if (out_max_os) out_max_os[0] = out_max_os[1] = out_max_os[2] = -FLT_MAX;
        return;
    }
    if (out_min_os) {
        out_min_os[0] = tile->aabb_min[0];
        out_min_os[1] = tile->aabb_min[1];
        out_min_os[2] = tile->aabb_min[2];
    }
    if (out_max_os) {
        out_max_os[0] = tile->aabb_max[0];
        out_max_os[1] = tile->aabb_max[1];
        out_max_os[2] = tile->aabb_max[2];
    }
}

uint32_t ivp_terrain_tile_reference_count(const ivp_terrain_tile_asset_t *tile)
{
    return tile ? (uint32_t)atomic_load_explicit(&tile->refcount, memory_order_relaxed) : 0u;
}

bool ivp_terrain_tile_owns_edge(const ivp_terrain_tile_asset_t *tile,
                                const ivp_compact_edge_t *edge)
{
    if (!tile || !tile->surface || !edge) return false;
    const uintptr_t base = (uintptr_t)tile->surface;
    const uintptr_t ptr = (uintptr_t)edge;
    return ptr >= base && (ptr - base) < tile->surface_bytes;
}

/* ── Fixed-topology 4-way Tile QBVH construction & O(log_4 N) refit ─────── */

static inline void mt_node_init_empty(ivp_tile_qbvh_node_t *n, int32_t parent, int32_t parent_lane)
{
    for (int k = 0; k < 4; ++k) {
        n->min_x[k] = FLT_MAX;  n->max_x[k] = -FLT_MAX;
        n->min_y[k] = FLT_MAX;  n->max_y[k] = -FLT_MAX;
        n->min_z[k] = FLT_MAX;  n->max_z[k] = -FLT_MAX;
        n->child[k] = MT_QBVH_CHILD_EMPTY;
    }
    n->parent = parent;
    n->parent_lane = parent_lane;
    n->pad[0] = 0u;
    n->pad[1] = 0u;
}

typedef struct mt_grid_box {
    uint32_t x0, x1;
    uint32_t y0, y1;
    uint32_t z0, z1;
} mt_grid_box_t;

static inline uint32_t mt_box_count(mt_grid_box_t b)
{
    return (b.x1 - b.x0) * (b.y1 - b.y0) * (b.z1 - b.z0);
}

static void mt_split_box_2(mt_grid_box_t b, mt_grid_box_t out[2], int *out_n)
{
    const uint32_t dx = b.x1 - b.x0;
    const uint32_t dy = b.y1 - b.y0;
    const uint32_t dz = b.z1 - b.z0;
    if (dx >= dy && dx >= dz && dx > 1u) {
        const uint32_t mid = b.x0 + dx / 2u;
        out[0] = b; out[0].x1 = mid;
        out[1] = b; out[1].x0 = mid;
        *out_n = 2;
    } else if (dz >= dy && dz > 1u) {
        const uint32_t mid = b.z0 + dz / 2u;
        out[0] = b; out[0].z1 = mid;
        out[1] = b; out[1].z0 = mid;
        *out_n = 2;
    } else if (dy > 1u) {
        const uint32_t mid = b.y0 + dy / 2u;
        out[0] = b; out[0].y1 = mid;
        out[1] = b; out[1].y0 = mid;
        *out_n = 2;
    } else {
        out[0] = b;
        *out_n = 1;
    }
}

static int32_t mt_build_qbvh_rec(ivp_surman_mutable_tiles_t *sm,
                                 mt_grid_box_t box,
                                 int32_t parent,
                                 int32_t parent_lane,
                                 uint32_t *next_node,
                                 uint32_t max_nodes)
{
    const uint32_t cnt = mt_box_count(box);
    if (cnt == 0u || *next_node >= max_nodes) return MT_QBVH_CHILD_EMPTY;

    const int32_t my_idx = (int32_t)(*next_node)++;
    ivp_tile_qbvh_node_t *node = &sm->nodes[my_idx];
    mt_node_init_empty(node, parent, parent_lane);

    if (cnt <= 4u) {
        uint8_t lane = 0u;
        for (uint32_t z = box.z0; z < box.z1; ++z) {
            for (uint32_t y = box.y0; y < box.y1; ++y) {
                for (uint32_t x = box.x0; x < box.x1; ++x) {
                    const uint32_t tid = ivp_mutable_tile_index(sm, x, y, z);
                    node->child[lane] = -(int32_t)(tid + 1u);
                    sm->leaf_node[tid] = my_idx;
                    sm->leaf_lane[tid] = lane;
                    lane++;
                }
            }
        }
        return my_idx;
    }

    /* Split spatially into up to 4 sub-boxes */
    mt_grid_box_t halves[2];
    int n_halves = 0;
    mt_split_box_2(box, halves, &n_halves);

    mt_grid_box_t quads[4];
    int n_quads = 0;
    for (int h = 0; h < n_halves; ++h) {
        mt_grid_box_t sub[2];
        int n_sub = 0;
        mt_split_box_2(halves[h], sub, &n_sub);
        for (int s = 0; s < n_sub && n_quads < 4; ++s) {
            quads[n_quads++] = sub[s];
        }
    }

    for (int k = 0; k < n_quads; ++k) {
        const uint32_t qcnt = mt_box_count(quads[k]);
        if (qcnt == 1u) {
            const uint32_t tid = ivp_mutable_tile_index(sm, quads[k].x0, quads[k].y0, quads[k].z0);
            node->child[k] = -(int32_t)(tid + 1u);
            sm->leaf_node[tid] = my_idx;
            sm->leaf_lane[tid] = (uint8_t)k;
        } else {
            node->child[k] = mt_build_qbvh_rec(sm, quads[k], my_idx, k, next_node, max_nodes);
        }
    }
    return my_idx;
}

static void mt_refresh_domain_radius(ivp_surman_mutable_tiles_t *sm)
{
    double rad = (double)sm->nominal_domain_radius;
    double pmin[3], pmax[3];
    if (ivp_surman_mutable_tiles_get_populated_bounds_os(&sm->base, pmin, pmax)) {
        double max_d2 = 0.0;
        for (int c = 0; c < 3; ++c) {
            const double d0 = fabs(pmin[c] - (double)sm->domain_center[c]);
            const double d1 = fabs(pmax[c] - (double)sm->domain_center[c]);
            const double dm = d0 > d1 ? d0 : d1;
            max_d2 += dm * dm;
        }
        const double pop_rad = sqrt(max_d2);
        if (pop_rad > rad) rad = pop_rad;
    }
    sm->domain_radius = (float)rad;
}

static void mt_refit_tile_path(ivp_surman_mutable_tiles_t *sm, uint32_t tid)
{
    int32_t node_idx = sm->leaf_node[tid];
    int32_t lane = (int32_t)sm->leaf_lane[tid];
    const ivp_terrain_tile_asset_t *tile = sm->tiles[tid];

    float bmin[3] = { FLT_MAX, FLT_MAX, FLT_MAX };
    float bmax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
    if (tile) {
        bmin[0] = tile->aabb_min[0]; bmin[1] = tile->aabb_min[1]; bmin[2] = tile->aabb_min[2];
        bmax[0] = tile->aabb_max[0]; bmax[1] = tile->aabb_max[1]; bmax[2] = tile->aabb_max[2];
    }

    while (node_idx >= 0) {
        ivp_tile_qbvh_node_t *n = &sm->nodes[node_idx];
        const bool same = (n->min_x[lane] == bmin[0] && n->max_x[lane] == bmax[0] &&
                           n->min_y[lane] == bmin[1] && n->max_y[lane] == bmax[1] &&
                           n->min_z[lane] == bmin[2] && n->max_z[lane] == bmax[2]);
        n->min_x[lane] = bmin[0]; n->max_x[lane] = bmax[0];
        n->min_y[lane] = bmin[1]; n->max_y[lane] = bmax[1];
        n->min_z[lane] = bmin[2]; n->max_z[lane] = bmax[2];
        if (same || n->parent < 0) break;

        /* Recompute tight union of all 4 lanes of node `n` for its parent lane */
        bmin[0] = bmin[1] = bmin[2] = FLT_MAX;
        bmax[0] = bmax[1] = bmax[2] = -FLT_MAX;
        for (int k = 0; k < 4; ++k) {
            if (n->min_x[k] <= n->max_x[k]) {
                if (n->min_x[k] < bmin[0]) bmin[0] = n->min_x[k];
                if (n->max_x[k] > bmax[0]) bmax[0] = n->max_x[k];
                if (n->min_y[k] < bmin[1]) bmin[1] = n->min_y[k];
                if (n->max_y[k] > bmax[1]) bmax[1] = n->max_y[k];
                if (n->min_z[k] < bmin[2]) bmin[2] = n->min_z[k];
                if (n->max_z[k] > bmax[2]) bmax[2] = n->max_z[k];
            }
        }
        lane = n->parent_lane;
        node_idx = n->parent;
    }
    mt_refresh_domain_radius(sm);
}

/* ── SIMD 4-lane AABB & ray-slab predicates ─────────────────────────────── */

static inline uint32_t mt_aabb_overlap_mask4(const ivp_tile_qbvh_node_t *n,
                                             const float qmin[3],
                                             const float qmax[3])
{
#if IVP_ARM64_NEON
    const float32x4_t qminx = vdupq_n_f32(qmin[0]);
    const float32x4_t qmaxx = vdupq_n_f32(qmax[0]);
    const float32x4_t qminy = vdupq_n_f32(qmin[1]);
    const float32x4_t qmaxy = vdupq_n_f32(qmax[1]);
    const float32x4_t qminz = vdupq_n_f32(qmin[2]);
    const float32x4_t qmaxz = vdupq_n_f32(qmax[2]);

    uint32x4_t hit = vandq_u32(vcleq_f32(vld1q_f32(n->min_x), qmaxx),
                               vcgeq_f32(vld1q_f32(n->max_x), qminx));
    hit = vandq_u32(hit, vcleq_f32(vld1q_f32(n->min_y), qmaxy));
    hit = vandq_u32(hit, vcgeq_f32(vld1q_f32(n->max_y), qminy));
    hit = vandq_u32(hit, vcleq_f32(vld1q_f32(n->min_z), qmaxz));
    hit = vandq_u32(hit, vcgeq_f32(vld1q_f32(n->max_z), qminz));

    uint32_t lanes[4];
    vst1q_u32(lanes, hit);
    return (lanes[0] ? 1u : 0u) | (lanes[1] ? 2u : 0u) |
           (lanes[2] ? 4u : 0u) | (lanes[3] ? 8u : 0u);
#elif IVP_X86_SSE2
    const __m128 qminx = _mm_set1_ps(qmin[0]);
    const __m128 qmaxx = _mm_set1_ps(qmax[0]);
    const __m128 qminy = _mm_set1_ps(qmin[1]);
    const __m128 qmaxy = _mm_set1_ps(qmax[1]);
    const __m128 qminz = _mm_set1_ps(qmin[2]);
    const __m128 qmaxz = _mm_set1_ps(qmax[2]);

    __m128 hit = _mm_and_ps(_mm_cmple_ps(_mm_load_ps(n->min_x), qmaxx),
                            _mm_cmpge_ps(_mm_load_ps(n->max_x), qminx));
    hit = _mm_and_ps(hit, _mm_cmple_ps(_mm_load_ps(n->min_y), qmaxy));
    hit = _mm_and_ps(hit, _mm_cmpge_ps(_mm_load_ps(n->max_y), qminy));
    hit = _mm_and_ps(hit, _mm_cmple_ps(_mm_load_ps(n->min_z), qmaxz));
    hit = _mm_and_ps(hit, _mm_cmpge_ps(_mm_load_ps(n->max_z), qminz));
    return (uint32_t)_mm_movemask_ps(hit);
#else
    uint32_t mask = 0u;
    for (int k = 0; k < 4; ++k) {
        if (n->min_x[k] <= qmax[0] && n->max_x[k] >= qmin[0] &&
            n->min_y[k] <= qmax[1] && n->max_y[k] >= qmin[1] &&
            n->min_z[k] <= qmax[2] && n->max_z[k] >= qmin[2]) {
            mask |= (1u << (unsigned)k);
        }
    }
    return mask;
#endif
}

/* ── ivp_surman_vtable_t implementation ─────────────────────────────────── */

static const ivp_compact_ledge_t *mt_get_single_convex(const ivp_surman_t *sm)
{
    (void)sm;
    return NULL; /* always multi-tile: triggers IVP_OO_Watcher */
}

static void mt_get_mass_center(const ivp_surman_t *sm, float out[3])
{
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    out[0] = mt->domain_center[0];
    out[1] = mt->domain_center[1];
    out[2] = mt->domain_center[2];
}

static void mt_get_rotation_inertia(const ivp_surman_t *sm, float out[3])
{
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    const float r2 = mt->domain_radius * mt->domain_radius;
    out[0] = r2;
    out[1] = r2;
    out[2] = r2;
}

static void mt_get_radius_and_deviation(const ivp_surman_t *sm,
                                        const float center[3],
                                        float *out_radius,
                                        float *out_deviation)
{
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    const double dx = (double)mt->domain_center[0] - (double)center[0];
    const double dy = (double)mt->domain_center[1] - (double)center[1];
    const double dz = (double)mt->domain_center[2] - (double)center[2];
    const double shift = sqrt(dx * dx + dy * dy + dz * dz);
    const float rad = (float)((double)mt->domain_radius + shift);
    *out_radius = rad;
    *out_deviation = rad;
}

static ivp_surman_type_t mt_get_type(const ivp_surman_t *sm)
{
    (void)sm;
    return IVP_SURMAN_POLYGON;
}

static void mt_destroy_vtable(ivp_surman_t *sm)
{
    ivp_surman_mutable_tiles_destroy((ivp_surman_mutable_tiles_t *)sm);
}

static void mt_ledges_within_radius(const ivp_surman_t *sm,
                                    const double pos[3],
                                    double radius,
                                    const ivp_compact_ledge_t *root_ledge,
                                    const ivp_compact_ledge_t *other_reference_ledge,
                                    ivp_surman_ledge_fn add_fn,
                                    void *ctx)
{
    (void)root_ledge;
    (void)other_reference_ledge;
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    if (!mt || !add_fn || mt->populated_tiles == 0u || mt->node_count == 0u) return;

    /* Compute query bounds in double and widen by 1 float32 ULP + 1e-4 so large
     * coordinates (>= 2048) never round inward and falsely cull an overlapping tile. */
    float qmin[3], qmax[3];
    for (int k = 0; k < 3; ++k) {
        const double lo = pos[k] - radius - 1.0e-4;
        const double hi = pos[k] + radius + 1.0e-4;
        float flo = (float)lo;
        float fhi = (float)hi;
        if ((double)flo > lo) flo = nextafterf(flo, -INFINITY);
        if ((double)fhi < hi) fhi = nextafterf(fhi, INFINITY);
        qmin[k] = flo;
        qmax[k] = fhi;
    }

    int32_t stack[MT_QBVH_STACK_CAP];
    uint32_t sp = 0u;
    stack[sp++] = 0;

    while (sp > 0u) {
        const ivp_tile_qbvh_node_t *n = &mt->nodes[stack[--sp]];
        const uint32_t mask = mt_aabb_overlap_mask4(n, qmin, qmax);
        if (mask == 0u) continue;
        /* Push lanes 3..0 so deterministic tile order is preserved */
        for (int k = 3; k >= 0; --k) {
            if ((mask & (1u << (unsigned)k)) == 0u) continue;
            const int32_t ch = n->child[k];
            if (ch == MT_QBVH_CHILD_EMPTY) continue;
            if (ch >= 0) {
                if (sp < MT_QBVH_STACK_CAP) stack[sp++] = ch;
            } else {
                const uint32_t tid = (uint32_t)(-(ch + 1));
                const ivp_terrain_tile_asset_t *tile = mt->tiles[tid];
                if (!tile || !tile->surface) continue;
                if (tile->qbvh) {
                    ivp_qbvh_query_ledges_within_radius(tile->qbvh, pos, radius, NULL, add_fn, ctx);
                } else {
                    ivp_surman_polygon_surface_ledges_within_radius(
                        tile->surface, pos, radius, NULL, add_fn, ctx);
                }
            }
        }
    }
}

static void mt_terminal_ledges(const ivp_surman_t *sm, ivp_surman_ledge_fn fn, void *ctx)
{
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    if (!mt || !fn || mt->populated_tiles == 0u) return;
    for (uint32_t t = 0u; t < mt->tile_count; ++t) {
        const ivp_terrain_tile_asset_t *tile = mt->tiles[t];
        if (!tile || !tile->surface) continue;
        ivp_ledgetree_walk_terminal(ivp_surface_get_ledgetree_root(tile->surface), fn, ctx);
    }
}

static void mt_ray_visit_for_solver(void *opaque, const ivp_terrain_tile_asset_t *tile)
{
    ivp_ray_solver_os_t *os = (ivp_ray_solver_os_t *)opaque;
    if (tile && tile->surface) {
        ivp_ray_solver_os_check_compact_surface(os, tile->surface);
    }
}

static void mt_insert_ledges_hitting_ray(const ivp_surman_t *sm,
                                         struct ivp_ray_solver *ray_solver,
                                         struct ivp_object *object)
{
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    if (!mt || !ray_solver || !object || mt->populated_tiles == 0u) return;

    ivp_ray_solver_os_t os;
    ivp_ray_solver_os_init(&os, ray_solver, object);
    const double rd[3] = {
        (double)os.ray_direction[0],
        (double)os.ray_direction[1],
        (double)os.ray_direction[2]
    };
    ivp_surman_mutable_tiles_visit_ray_os(sm, os.ray_start_point, rd, (double)os.ray_length,
                                          mt_ray_visit_for_solver, &os);
}

static inline const struct ivp_edge_weld *mt_tile_weld_at(
    const ivp_surman_mutable_tiles_t *mt,
    uint32_t tid)
{
    if (mt->seam_welds && mt->seam_welds[tid]) return mt->seam_welds[tid];
    return mt->tiles[tid] ? mt->tiles[tid]->edge_weld : NULL;
}

static inline int mt_clamp_cell_coord(double v, uint32_t dim)
{
    if (!ivp_is_finite_double(v) || dim == 0u) return 0;
    const double fl = floor(v);
    if (fl <= 0.0) return 0;
    if (fl >= (double)(dim - 1u)) return (int)(dim - 1u);
    return (int)fl;
}

typedef void (*mt_visit_id_fn)(void *, uint32_t);

static void mt_visit_aabb(const ivp_surman_mutable_tiles_t *mt,
                          const double bmin_os[3], const double bmax_os[3],
                          mt_visit_id_fn visit, void *ctx);

typedef struct mt_edge_query {
    const ivp_surman_mutable_tiles_t *mt;
    const ivp_compact_edge_t *edge;
    uint32_t owner;
} mt_edge_query_t;

static void mt_find_edge_owner(void *opaque, uint32_t id)
{
    mt_edge_query_t *q = opaque;
    /* Shared assets retain the previous lowest-index fallback order. */
    if (id < q->owner && ivp_terrain_tile_owns_edge(q->mt->tiles[id], q->edge)) q->owner = id;
}

static const struct ivp_edge_weld *mt_get_edge_weld_for_edge(const ivp_surman_t *sm,
                                                             const ivp_compact_edge_t *edge)
{
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    if (!mt || !edge || mt->populated_tiles == 0u) return NULL;

    /* O(1) spatial hash via the edge's object-space vertex position */
    const ivp_compact_ledge_t *ledge = ivp_edge_get_compact_ledge(edge);
    if (ledge) {
        const ivp_compact_poly_point_t *pt = ivp_edge_get_start_point(edge, ledge);
        if (pt) {
            const int gx = mt_clamp_cell_coord(
                ((double)pt->k[0] - (double)mt->origin_os[0]) * (double)mt->inv_tile_size[0],
                mt->tiles_x);
            const int gy = mt_clamp_cell_coord(
                ((double)pt->k[1] - (double)mt->origin_os[1]) * (double)mt->inv_tile_size[1],
                mt->tiles_y);
            const int gz = mt_clamp_cell_coord(
                ((double)pt->k[2] - (double)mt->origin_os[2]) * (double)mt->inv_tile_size[2],
                mt->tiles_z);

            const uint32_t home_tid = ivp_mutable_tile_index(mt, (uint32_t)gx, (uint32_t)gy, (uint32_t)gz);
            if (ivp_terrain_tile_owns_edge(mt->tiles[home_tid], edge)) {
                return mt_tile_weld_at(mt, home_tid);
            }
            /* Check immediate +/-1 tile boundary neighbors (for vertices lying on faces) */
            for (int dz = -1; dz <= 1; ++dz) {
                const int nz = gz + dz;
                if (nz < 0 || nz >= (int)mt->tiles_z) continue;
                for (int dy = -1; dy <= 1; ++dy) {
                    const int ny = gy + dy;
                    if (ny < 0 || ny >= (int)mt->tiles_y) continue;
                    for (int dx = -1; dx <= 1; ++dx) {
                        const int nx = gx + dx;
                        if (nx < 0 || nx >= (int)mt->tiles_x) continue;
                        if (dx == 0 && dy == 0 && dz == 0) continue;
                        const uint32_t nb_tid = ivp_mutable_tile_index(
                            mt, (uint32_t)nx, (uint32_t)ny, (uint32_t)nz);
                        if (ivp_terrain_tile_owns_edge(mt->tiles[nb_tid], edge)) {
                            return mt_tile_weld_at(mt, nb_tid);
                        }
                    }
                }
            }
            /* Out-of-cell geometry is indexed by its actual bounds. */
            const double p[3] = { (double)pt->k[0], (double)pt->k[1], (double)pt->k[2] };
            mt_edge_query_t q = { mt, edge, UINT32_MAX };
            mt_visit_aabb(mt, p, p, mt_find_edge_owner, &q);
            if (q.owner != UINT32_MAX) return mt_tile_weld_at(mt, q.owner);
        }
    }
    return NULL;
}

static const ivp_surman_vtable_t s_mutable_tiles_vtable = {
    .get_single_convex            = mt_get_single_convex,
    .get_mass_center              = mt_get_mass_center,
    .get_rotation_inertia         = mt_get_rotation_inertia,
    .get_radius_and_deviation     = mt_get_radius_and_deviation,
    .get_type                     = mt_get_type,
    .get_ledgetree_root           = NULL,
    .destroy                      = mt_destroy_vtable,
    .get_all_ledges_within_radius = mt_ledges_within_radius,
    .get_all_terminal_ledges      = mt_terminal_ledges,
    .insert_all_ledges_hitting_ray = mt_insert_ledges_hitting_ray,
    .add_reference_to_ledge       = NULL,
    .remove_reference_to_ledge    = NULL,
    .get_edge_weld_for_edge       = mt_get_edge_weld_for_edge
};

/* ── Public mutable tiles API ───────────────────────────────────────────── */

void ivp_surman_mutable_tiles_desc_init(ivp_surman_mutable_tiles_desc_t *desc)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    desc->tiles_x = 4u;
    desc->tiles_y = 1u;
    desc->tiles_z = 4u;
    desc->tile_size[0] = 16.0f;
    desc->tile_size[1] = 16.0f;
    desc->tile_size[2] = 16.0f;
}

ivp_result_t ivp_surman_mutable_tiles_init(ivp_surman_mutable_tiles_t *sm,
                                           const ivp_surman_mutable_tiles_desc_t *desc,
                                           const ivp_allocator_t *alloc)
{
    if (!sm || !desc || desc->tiles_x == 0u || desc->tiles_y == 0u || desc->tiles_z == 0u) {
        return IVP_ERR_INVALID_ARG;
    }
    for (int k = 0; k < 3; ++k) {
        if (!ivp_is_finite_float(desc->origin_os[k]) ||
            !ivp_is_finite_float(desc->tile_size[k]) ||
            !(desc->tile_size[k] > 0.0f)) {
            return IVP_ERR_INVALID_ARG;
        }
    }
    size_t total_sz = 0u;
    if (ivp_mul_overflow_size((size_t)desc->tiles_x, (size_t)desc->tiles_y, &total_sz) ||
        ivp_mul_overflow_size(total_sz, (size_t)desc->tiles_z, &total_sz) ||
        total_sz == 0u || total_sz > MT_MAX_TOTAL_TILES) {
        return IVP_ERR_CAPACITY_EXCEEDED;
    }

    const ivp_allocator_t *a = alloc ? alloc : ivp_default_allocator();
    memset(sm, 0, sizeof(*sm));
    sm->base.vtable = &s_mutable_tiles_vtable;
    sm->allocator = a;
    sm->tiles_x = desc->tiles_x;
    sm->tiles_y = desc->tiles_y;
    sm->tiles_z = desc->tiles_z;
    sm->tile_count = (uint32_t)total_sz;

    double half_ext[3];
    for (int k = 0; k < 3; ++k) {
        sm->origin_os[k] = desc->origin_os[k];
        sm->tile_size[k] = desc->tile_size[k];
        sm->inv_tile_size[k] = 1.0f / desc->tile_size[k];
    }
    const double extent[3] = {
        (double)sm->tiles_x * (double)sm->tile_size[0],
        (double)sm->tiles_y * (double)sm->tile_size[1],
        (double)sm->tiles_z * (double)sm->tile_size[2]
    };
    for (int k = 0; k < 3; ++k) {
        half_ext[k] = 0.5 * extent[k];
        sm->domain_center[k] = (float)((double)sm->origin_os[k] + half_ext[k]);
    }
    sm->nominal_domain_radius = (float)sqrt(half_ext[0] * half_ext[0] +
                                            half_ext[1] * half_ext[1] +
                                            half_ext[2] * half_ext[2]);
    sm->domain_radius = sm->nominal_domain_radius;

    /* Worst-case internal node count for 4-way spatial tree over N tiles is <= N + 1 */
    const uint32_t max_nodes = sm->tile_count + 1u;
    const size_t tiles_bytes = (size_t)sm->tile_count * sizeof(ivp_terrain_tile_asset_t *);
    const size_t seam_bytes = (size_t)sm->tile_count * sizeof(ivp_edge_weld_t *);
    const size_t nodes_bytes = (size_t)max_nodes * sizeof(ivp_tile_qbvh_node_t) + 32u;
    const size_t leaf_node_bytes = (size_t)sm->tile_count * sizeof(int32_t);
    const size_t leaf_lane_bytes = (size_t)sm->tile_count * sizeof(uint8_t);

    sm->tiles = (ivp_terrain_tile_asset_t **)ivp_alloc(a, tiles_bytes);
    sm->seam_welds = (ivp_edge_weld_t **)ivp_alloc(a, seam_bytes);
    sm->nodes_raw = ivp_alloc(a, nodes_bytes);
    sm->leaf_node = (int32_t *)ivp_alloc(a, leaf_node_bytes);
    sm->leaf_lane = (uint8_t *)ivp_alloc(a, leaf_lane_bytes);
    if (!sm->tiles || !sm->seam_welds || !sm->nodes_raw || !sm->leaf_node || !sm->leaf_lane) {
        if (sm->tiles) ivp_free(a, sm->tiles, tiles_bytes);
        if (sm->seam_welds) ivp_free(a, sm->seam_welds, seam_bytes);
        if (sm->nodes_raw) ivp_free(a, sm->nodes_raw, nodes_bytes);
        if (sm->leaf_node) ivp_free(a, sm->leaf_node, leaf_node_bytes);
        if (sm->leaf_lane) ivp_free(a, sm->leaf_lane, leaf_lane_bytes);
        memset(sm, 0, sizeof(*sm));
        return IVP_ERR_OUT_OF_MEMORY;
    }

    memset(sm->tiles, 0, tiles_bytes);
    memset(sm->seam_welds, 0, seam_bytes);
    memset(sm->nodes_raw, 0, nodes_bytes);
    sm->nodes_alloc_bytes = nodes_bytes;
    uintptr_t aligned = ((uintptr_t)sm->nodes_raw + 31u) & ~(uintptr_t)31u;
    sm->nodes = (ivp_tile_qbvh_node_t *)(void *)aligned;
    for (uint32_t i = 0u; i < sm->tile_count; ++i) {
        sm->leaf_node[i] = -1;
        sm->leaf_lane[i] = 0u;
    }

    uint32_t next_node = 0u;
    const mt_grid_box_t root_box = { 0u, sm->tiles_x, 0u, sm->tiles_y, 0u, sm->tiles_z };
    (void)mt_build_qbvh_rec(sm, root_box, -1, 0, &next_node, max_nodes);
    sm->node_count = next_node;
    return IVP_OK;
}

void ivp_surman_mutable_tiles_destroy(ivp_surman_mutable_tiles_t *sm)
{
    if (!sm || !sm->allocator) return;
    const ivp_allocator_t *a = sm->allocator;
    if (sm->seam_welds) {
        for (uint32_t i = 0u; i < sm->tile_count; ++i) {
            if (sm->seam_welds[i]) {
                ivp_edge_weld_destroy(sm->seam_welds[i], a);
                sm->seam_welds[i] = NULL;
            }
        }
        ivp_free(a, sm->seam_welds, (size_t)sm->tile_count * sizeof(ivp_edge_weld_t *));
    }
    if (sm->tiles) {
        if (!sm->external_tile_pinning) {
            for (uint32_t i = 0u; i < sm->tile_count; ++i) {
                if (sm->tiles[i]) {
                    ivp_terrain_tile_release(sm->tiles[i]);
                    sm->tiles[i] = NULL;
                }
            }
        }
        ivp_free(a, sm->tiles, (size_t)sm->tile_count * sizeof(ivp_terrain_tile_asset_t *));
    }
    if (sm->nodes_raw) ivp_free(a, sm->nodes_raw, sm->nodes_alloc_bytes);
    if (sm->leaf_node) ivp_free(a, sm->leaf_node, (size_t)sm->tile_count * sizeof(int32_t));
    if (sm->leaf_lane) ivp_free(a, sm->leaf_lane, (size_t)sm->tile_count * sizeof(uint8_t));
    memset(sm, 0, sizeof(*sm));
}

void ivp_surman_mutable_tiles_set_external_pinning(ivp_surman_mutable_tiles_t *sm,
                                                   bool enabled)
{
    if (sm) sm->external_tile_pinning = enabled;
}

static size_t mt_neighbors(const ivp_surman_mutable_tiles_t *sm, uint32_t id, uint32_t nb[6])
{
    const uint32_t stride = sm->tiles_x * sm->tiles_y;
    const uint32_t x = id % sm->tiles_x, y = (id / sm->tiles_x) % sm->tiles_y;
    size_t n = 0;
    if (x) nb[n++] = id - 1u;
    if (x + 1u < sm->tiles_x) nb[n++] = id + 1u;
    if (y) nb[n++] = id - sm->tiles_x;
    if (y + 1u < sm->tiles_y) nb[n++] = id + sm->tiles_x;
    if (id >= stride) nb[n++] = id - stride;
    if (id + stride < sm->tile_count) nb[n++] = id + stride;
    return n;
}

static int mt_cmp_id(const void *a, const void *b)
{
    const uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}

static const ivp_terrain_tile_asset_t *mt_proposed_tile(
    const ivp_surman_mutable_tiles_t *sm, uint32_t id, const uint32_t *ids,
    ivp_terrain_tile_asset_t *const *tiles, size_t count)
{
    const uint32_t *found = bsearch(&id, ids, count, sizeof(*ids), mt_cmp_id);
    return found ? tiles[found - ids] : sm->tiles[id];
}

void ivp_mutable_commit_seams(ivp_surman_mutable_tiles_t *sm,
                               const ivp_seam_patch_t *patch, size_t npatch)
{
    for (size_t i = 0; i < npatch; ++i) {
        const uint32_t id = patch[i].tid;
        if (sm->seam_welds[id]) ivp_edge_weld_destroy(sm->seam_welds[id], sm->allocator);
        sm->seam_welds[id] = patch[i].weld;
    }
}

ivp_result_t ivp_mutable_prepare_seams(const ivp_surman_mutable_tiles_t *sm,
                                       const uint32_t *ids, ivp_terrain_tile_asset_t *const *tiles,
                                       size_t count, ivp_seam_patch_t *patch, size_t *npatch)
{
    size_t n = 0;
    uint32_t nb[6];
    for (size_t i = 0; i < count; ++i) {
        if (sm->tiles[ids[i]] == tiles[i]) continue;
        patch[n++].tid = ids[i];
        const size_t nn = mt_neighbors(sm, ids[i], nb);
        for (size_t j = 0; j < nn; ++j) patch[n++].tid = nb[j];
    }
    /* tid is the first field. Sort and collapse overlapping face halos. */
    qsort(patch, n, sizeof(*patch), mt_cmp_id);
    *npatch = 0;
    for (size_t i = 0; i < n; ++i) {
        const uint32_t id = patch[i].tid;
        if (i && id == patch[i - 1u].tid) continue;
        const ivp_terrain_tile_asset_t *tile = mt_proposed_tile(sm, id, ids, tiles, count);
        ivp_edge_weld_t *weld = NULL;
        if (tile && tile->edge_weld) {
            const ivp_compact_surface_t *neighbors[6];
            uint32_t populated = 0;
            const size_t nn = mt_neighbors(sm, id, nb);
            for (size_t j = 0; j < nn; ++j) {
                const ivp_terrain_tile_asset_t *other = mt_proposed_tile(sm, nb[j], ids, tiles, count);
                if (other && other->surface) neighbors[populated++] = other->surface;
            }
            if (populated) {
                ivp_result_t rc = IVP_OK;
                weld = ivp_edge_weld_build_with_neighbors(tile->surface, neighbors, populated,
                                                          sm->allocator, &rc);
                if (!weld) {
                    for (size_t j = 0; j < *npatch; ++j) {
                        if (patch[j].weld) ivp_edge_weld_destroy(patch[j].weld, sm->allocator);
                    }
                    return rc == IVP_OK ? IVP_ERR_OUT_OF_MEMORY : rc;
                }
            }
        }
        if (weld || sm->seam_welds[id]) {
            patch[*npatch].tid = id;
            patch[*npatch].weld = weld;
            ++*npatch;
        }
    }
    return IVP_OK;
}

ivp_terrain_tile_asset_t *ivp_surman_mutable_tiles_swap_tile_raw(
    ivp_surman_mutable_tiles_t *sm, uint32_t tid, ivp_terrain_tile_asset_t *new_tile)
{
    ivp_terrain_tile_asset_t *old_tile = sm->tiles[tid];
    if (old_tile == new_tile) {
        if (sm->external_tile_pinning) return old_tile;
        return new_tile ? ivp_terrain_tile_retain(new_tile) : NULL;
    }

    if (old_tile) {
        if (sm->populated_tiles > 0u) sm->populated_tiles--;
        if (sm->total_ledges >= old_tile->ledge_count) {
            sm->total_ledges -= old_tile->ledge_count;
        }
    }
    if (new_tile) {
        if (!sm->external_tile_pinning) {
            ivp_terrain_tile_retain(new_tile);
        }
        sm->populated_tiles++;
        sm->total_ledges += new_tile->ledge_count;
    }
    sm->tiles[tid] = new_tile;
    mt_refit_tile_path(sm, tid);
    return old_tile;
}

ivp_result_t ivp_surman_mutable_tiles_set_tile(ivp_surman_mutable_tiles_t *sm,
                                               uint32_t tx,
                                               uint32_t ty,
                                               uint32_t tz,
                                               ivp_terrain_tile_asset_t *tile)
{
    if (!sm || tx >= sm->tiles_x || ty >= sm->tiles_y || tz >= sm->tiles_z) {
        return IVP_ERR_INVALID_ARG;
    }
    const uint32_t id = ivp_mutable_tile_index(sm, tx, ty, tz);
    ivp_seam_patch_t patch[7];
    size_t npatch;
    const ivp_result_t rc = ivp_mutable_prepare_seams(sm, &id, &tile, 1u, patch, &npatch);
    if (rc != IVP_OK) return rc;
    ivp_terrain_tile_asset_t *old = ivp_surman_mutable_tiles_swap_tile_raw(sm, id, tile);
    ivp_mutable_commit_seams(sm, patch, npatch);
    if (old && !sm->external_tile_pinning) ivp_terrain_tile_release(old);
    return IVP_OK;
}

ivp_terrain_tile_asset_t *ivp_surman_mutable_tiles_get_tile(
    const ivp_surman_mutable_tiles_t *sm,
    uint32_t tx,
    uint32_t ty,
    uint32_t tz)
{
    if (!sm || !sm->tiles || tx >= sm->tiles_x || ty >= sm->tiles_y || tz >= sm->tiles_z) {
        return NULL;
    }
    return sm->tiles[ivp_mutable_tile_index(sm, tx, ty, tz)];
}

bool ivp_surman_mutable_tiles_tile_bounds_os(const ivp_surman_mutable_tiles_t *sm,
                                             uint32_t tx,
                                             uint32_t ty,
                                             uint32_t tz,
                                             float out_min_os[3],
                                             float out_max_os[3])
{
    if (!sm || tx >= sm->tiles_x || ty >= sm->tiles_y || tz >= sm->tiles_z) return false;
    if (out_min_os) {
        out_min_os[0] = sm->origin_os[0] + (float)tx * sm->tile_size[0];
        out_min_os[1] = sm->origin_os[1] + (float)ty * sm->tile_size[1];
        out_min_os[2] = sm->origin_os[2] + (float)tz * sm->tile_size[2];
    }
    if (out_max_os) {
        out_max_os[0] = sm->origin_os[0] + (float)(tx + 1u) * sm->tile_size[0];
        out_max_os[1] = sm->origin_os[1] + (float)(ty + 1u) * sm->tile_size[1];
        out_max_os[2] = sm->origin_os[2] + (float)(tz + 1u) * sm->tile_size[2];
    }
    return true;
}

uint32_t ivp_surman_mutable_tiles_populated_count(const ivp_surman_mutable_tiles_t *sm)
{
    return sm ? sm->populated_tiles : 0u;
}

uint32_t ivp_surman_mutable_tiles_total_ledge_count(const ivp_surman_mutable_tiles_t *sm)
{
    return sm ? sm->total_ledges : 0u;
}

/* ── Internal hooks for spatial query & CoW snapshots ───────────────────── */

bool ivp_surman_is_mutable_tiles(const ivp_surman_t *sm)
{
    return sm && sm->vtable == &s_mutable_tiles_vtable;
}

bool ivp_surman_mutable_tiles_get_populated_bounds_os(const ivp_surman_t *sm,
                                                      double out_min_os[3],
                                                      double out_max_os[3])
{
    if (!ivp_surman_is_mutable_tiles(sm)) return false;
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    if (mt->populated_tiles == 0u || mt->node_count == 0u) return false;

    const ivp_tile_qbvh_node_t *root = &mt->nodes[0];
    double bmin[3] = { DBL_MAX, DBL_MAX, DBL_MAX };
    double bmax[3] = { -DBL_MAX, -DBL_MAX, -DBL_MAX };
    bool any = false;
    for (int k = 0; k < 4; ++k) {
        if (root->min_x[k] <= root->max_x[k]) {
            any = true;
            if ((double)root->min_x[k] < bmin[0]) bmin[0] = (double)root->min_x[k];
            if ((double)root->max_x[k] > bmax[0]) bmax[0] = (double)root->max_x[k];
            if ((double)root->min_y[k] < bmin[1]) bmin[1] = (double)root->min_y[k];
            if ((double)root->max_y[k] > bmax[1]) bmax[1] = (double)root->max_y[k];
            if ((double)root->min_z[k] < bmin[2]) bmin[2] = (double)root->min_z[k];
            if ((double)root->max_z[k] > bmax[2]) bmax[2] = (double)root->max_z[k];
        }
    }
    if (!any) return false;
    for (int k = 0; k < 3; ++k) {
        out_min_os[k] = bmin[k];
        out_max_os[k] = bmax[k];
    }
    return true;
}

void ivp_surman_mutable_tiles_get_domain_bounds_os(const ivp_surman_t *sm,
                                                   double out_min_os[3],
                                                   double out_max_os[3])
{
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    out_min_os[0] = (double)mt->origin_os[0];
    out_min_os[1] = (double)mt->origin_os[1];
    out_min_os[2] = (double)mt->origin_os[2];
    out_max_os[0] = (double)mt->origin_os[0] + (double)mt->tiles_x * (double)mt->tile_size[0];
    out_max_os[1] = (double)mt->origin_os[1] + (double)mt->tiles_y * (double)mt->tile_size[1];
    out_max_os[2] = (double)mt->origin_os[2] + (double)mt->tiles_z * (double)mt->tile_size[2];
}

bool ivp_surman_mutable_tiles_tile_dirty_bounds_os(const ivp_surman_mutable_tiles_t *sm,
                                                   uint32_t tx,
                                                   uint32_t ty,
                                                   uint32_t tz,
                                                   const ivp_terrain_tile_asset_t *old_tile,
                                                   const ivp_terrain_tile_asset_t *new_tile,
                                                   double out_min_os[3],
                                                   double out_max_os[3])
{
    float nmin[3], nmax[3];
    if (!ivp_surman_mutable_tiles_tile_bounds_os(sm, tx, ty, tz, nmin, nmax)) return false;
    for (int k = 0; k < 3; ++k) {
        double lo = (double)nmin[k];
        double hi = (double)nmax[k];
        if (old_tile && old_tile->aabb_min[k] <= old_tile->aabb_max[k]) {
            if ((double)old_tile->aabb_min[k] < lo) lo = (double)old_tile->aabb_min[k];
            if ((double)old_tile->aabb_max[k] > hi) hi = (double)old_tile->aabb_max[k];
        }
        if (new_tile && new_tile->aabb_min[k] <= new_tile->aabb_max[k]) {
            if ((double)new_tile->aabb_min[k] < lo) lo = (double)new_tile->aabb_min[k];
            if ((double)new_tile->aabb_max[k] > hi) hi = (double)new_tile->aabb_max[k];
        }
        out_min_os[k] = lo;
        out_max_os[k] = hi;
    }
    return true;
}

static void mt_visit_aabb(const ivp_surman_mutable_tiles_t *mt,
                          const double bmin_os[3], const double bmax_os[3],
                          mt_visit_id_fn visit, void *ctx)
{
    if (mt->populated_tiles == 0u || mt->node_count == 0u) return;

    const float qmin[3] = {
        (float)bmin_os[0] - 1.0e-4f,
        (float)bmin_os[1] - 1.0e-4f,
        (float)bmin_os[2] - 1.0e-4f
    };
    const float qmax[3] = {
        (float)bmax_os[0] + 1.0e-4f,
        (float)bmax_os[1] + 1.0e-4f,
        (float)bmax_os[2] + 1.0e-4f
    };

    int32_t stack[MT_QBVH_STACK_CAP];
    uint32_t sp = 0u;
    stack[sp++] = 0;

    while (sp > 0u) {
        const ivp_tile_qbvh_node_t *n = &mt->nodes[stack[--sp]];
        const uint32_t mask = mt_aabb_overlap_mask4(n, qmin, qmax);
        if (mask == 0u) continue;
        for (int k = 3; k >= 0; --k) {
            if ((mask & (1u << (unsigned)k)) == 0u) continue;
            const int32_t ch = n->child[k];
            if (ch == MT_QBVH_CHILD_EMPTY) continue;
            if (ch >= 0) {
                if (sp < MT_QBVH_STACK_CAP) stack[sp++] = ch;
            } else {
                const uint32_t tid = (uint32_t)(-(ch + 1));
                if (mt->tiles[tid]) visit(ctx, tid);
            }
        }
    }
}

typedef struct mt_ledge_query {
    const ivp_surman_mutable_tiles_t *mt;
    const double *lo, *hi;
    ivp_surman_ledge_fn add;
    void *ctx;
} mt_ledge_query_t;

static void mt_visit_ledges(void *opaque, uint32_t id)
{
    const mt_ledge_query_t *q = opaque;
    const ivp_compact_surface_t *surface = q->mt->tiles[id]->surface;
    if (surface) ivp_ledgetree_collect_aabb_os(ivp_surface_get_ledgetree_root(surface),
                                                q->lo, q->hi, q->add, q->ctx);
}

void ivp_surman_mutable_tiles_collect_ledges_aabb_os(const ivp_surman_t *sm,
                                                     const double lo[3], const double hi[3],
                                                     ivp_surman_ledge_fn add_fn, void *ctx)
{
    if (!ivp_surman_is_mutable_tiles(sm) || !add_fn) return;
    mt_ledge_query_t q = { (const ivp_surman_mutable_tiles_t *)sm, lo, hi, add_fn, ctx };
    mt_visit_aabb(q.mt, lo, hi, mt_visit_ledges, &q);
}

typedef struct mt_dirty_query {
    const ivp_surman_mutable_tiles_t *sm;
    const double *lo, *hi;
    uint32_t *ids;
    size_t count;
    bool has_range;
    uint32_t min[3], max[3];
} mt_dirty_query_t;

static void mt_add_outlying_tile(void *opaque, uint32_t id)
{
    mt_dirty_query_t *q = opaque;
    const ivp_surman_mutable_tiles_t *sm = q->sm;
    const uint32_t coord[3] = { id % sm->tiles_x, (id / sm->tiles_x) % sm->tiles_y,
                                id / (sm->tiles_x * sm->tiles_y) };
    const ivp_terrain_tile_asset_t *tile = sm->tiles[id];
    bool nominal = q->has_range;
    for (int k = 0; k < 3; ++k) {
        if (coord[k] < q->min[k] || coord[k] > q->max[k]) nominal = false;
        const double a = (double)tile->aabb_min[k], b = (double)tile->aabb_max[k];
        if (a > q->hi[k] || b < q->lo[k]) return;
        /* Preserve half-open cell boundaries for adjacent solids. */
        if (a < b && q->lo[k] < q->hi[k] && (a == q->hi[k] || b == q->lo[k])) return;
    }
    if (nominal) return;
    if (q->ids) q->ids[q->count] = id;
    ++q->count;
}

size_t ivp_mutable_dirty_ids(const ivp_surman_mutable_tiles_t *sm,
                             const double lo[3], const double hi[3], uint32_t *ids)
{
    mt_dirty_query_t q = { .sm = sm, .lo = lo, .hi = hi, .ids = ids };
    q.has_range = ivp_surman_mutable_tiles_aabb_to_tile_range(sm, lo, hi, q.min, q.max);
    if (q.has_range) {
        for (uint32_t z = q.min[2]; z <= q.max[2]; ++z) {
            for (uint32_t y = q.min[1]; y <= q.max[1]; ++y) {
                for (uint32_t x = q.min[0]; x <= q.max[0]; ++x) {
                    if (ids) ids[q.count] = ivp_mutable_tile_index(sm, x, y, z);
                    ++q.count;
                }
            }
        }
    }
    const size_t nominal = q.count;
    mt_visit_aabb(sm, lo, hi, mt_add_outlying_tile, &q);
    if (ids && q.count > nominal) qsort(ids, q.count, sizeof(*ids), mt_cmp_id);
    return q.count;
}

void ivp_surman_mutable_tiles_visit_ray_os(const ivp_surman_t *sm,
                                           const double ro_os[3],
                                           const double rd_os[3],
                                           double max_d,
                                           ivp_mutable_tile_visit_fn visit_fn,
                                           void *ctx)
{
    if (!ivp_surman_is_mutable_tiles(sm) || !visit_fn) return;
    const ivp_surman_mutable_tiles_t *mt = (const ivp_surman_mutable_tiles_t *)sm;
    if (mt->populated_tiles == 0u || mt->node_count == 0u || !(max_d > 0.0)) return;

    int32_t stack[MT_QBVH_STACK_CAP];
    uint32_t sp = 0u;
    stack[sp++] = 0;

    while (sp > 0u) {
        const ivp_tile_qbvh_node_t *n = &mt->nodes[stack[--sp]];
        for (int k = 3; k >= 0; --k) {
            const int32_t ch = n->child[k];
            if (ch == MT_QBVH_CHILD_EMPTY) continue;
            if (n->min_x[k] > n->max_x[k]) continue;
            const double nbmin[3] = { (double)n->min_x[k], (double)n->min_y[k], (double)n->min_z[k] };
            const double nbmax[3] = { (double)n->max_x[k], (double)n->max_y[k], (double)n->max_z[k] };
            if (!ivp_ray_hits_aabb_os(ro_os, rd_os, max_d, nbmin, nbmax)) {
                continue;
            }
            if (ch >= 0) {
                if (sp < MT_QBVH_STACK_CAP) stack[sp++] = ch;
            } else {
                const uint32_t tid = (uint32_t)(-(ch + 1));
                const ivp_terrain_tile_asset_t *tile = mt->tiles[tid];
                if (tile) visit_fn(ctx, tile);
            }
        }
    }
}

bool ivp_surman_mutable_tiles_aabb_to_tile_range(const ivp_surman_mutable_tiles_t *sm,
                                                 const double min_os[3],
                                                 const double max_os[3],
                                                 uint32_t out_min[3],
                                                 uint32_t out_max[3])
{
    if (!sm || !min_os || !max_os) return false;
    const uint32_t dims[3] = { sm->tiles_x, sm->tiles_y, sm->tiles_z };
    for (int k = 0; k < 3; ++k) {
        if (!ivp_is_finite_double(min_os[k]) || !ivp_is_finite_double(max_os[k]) ||
            min_os[k] > max_os[k]) {
            return false;
        }
        const double dom_min = (double)sm->origin_os[k];
        const double dom_max = dom_min + (double)dims[k] * (double)sm->tile_size[k];
        if (max_os[k] < dom_min || min_os[k] > dom_max) return false;

        /* Clamp in double before casting to int to prevent signed float-to-int UB */
        const double tsize = (double)sm->tile_size[k];
        double lo_d = floor((min_os[k] - dom_min) / tsize);
        double hi_d = floor((max_os[k] - dom_min) / tsize);
        if (max_os[k] > min_os[k] && hi_d > lo_d) {
            const double boundary = dom_min + hi_d * tsize;
            if (max_os[k] <= boundary) {
                hi_d -= 1.0;
            }
        }
        if (lo_d < 0.0) lo_d = 0.0;
        if (hi_d < 0.0) return false;
        if (lo_d >= (double)dims[k]) return false;
        if (hi_d >= (double)dims[k]) hi_d = (double)(dims[k] - 1u);
        if (lo_d > hi_d) return false;
        out_min[k] = (uint32_t)lo_d;
        out_max[k] = (uint32_t)hi_d;
    }
    return true;
}

static void mt_push_span_if_in_arena(uintptr_t ptr,
                                     size_t bytes,
                                     uintptr_t arena_base,
                                     size_t arena_used,
                                     ivp_no_reloc_span_t *out,
                                     size_t cap,
                                     size_t *count)
{
    if (!ptr || bytes == 0u || ptr < arena_base) return;
    const size_t off = (size_t)(ptr - arena_base);
    if (off >= arena_used) return;
    size_t end = off + bytes;
    if (end > arena_used) end = arena_used;
    if (out && *count < cap) {
        out[*count].start = off;
        out[*count].end = end;
    }
    (*count)++;
}

size_t ivp_surman_mutable_tiles_collect_no_reloc_spans(
    const ivp_surman_mutable_tiles_t *sm,
    uintptr_t arena_base,
    size_t arena_used,
    ivp_no_reloc_span_t *out,
    size_t cap)
{
    if (!sm) return 0u;
    size_t count = 0u;
    mt_push_span_if_in_arena((uintptr_t)sm->nodes_raw, sm->nodes_alloc_bytes,
                             arena_base, arena_used, out, cap, &count);
    mt_push_span_if_in_arena((uintptr_t)sm->leaf_node, (size_t)sm->tile_count * sizeof(int32_t),
                             arena_base, arena_used, out, cap, &count);
    mt_push_span_if_in_arena((uintptr_t)sm->leaf_lane, (size_t)sm->tile_count * sizeof(uint8_t),
                             arena_base, arena_used, out, cap, &count);
    if (sm->seam_welds) {
        for (uint32_t i = 0u; i < sm->tile_count; ++i) {
            if (!sm->seam_welds[i]) continue;
            const size_t rem = (out && count < cap) ? (cap - count) : 0u;
            ivp_no_reloc_span_t *dst = (out && count < cap) ? (out + count) : NULL;
            count += ivp_edge_weld_collect_no_reloc_spans(
                sm->seam_welds[i], arena_base, arena_used, dst, rem);
        }
    }
    return count;
}
