/* ivp_surman_mutable_tiles.h -- Dynamic chunked mutable terrain surface manager
 *
 * Organizes large static voxel or heightfield worlds into a 3D grid of
 * immutable, atomically refcounted tile assets (ivp_terrain_tile_asset_t),
 * indexed by a fixed-topology 4-way SIMD Tile QBVH with O(log_4 N) refit.
 *
 * Design guarantees:
 *   - Immutable tile assets (64-byte aligned atomic refcount) are safe to
 *     share read-only across worlds, threads, and 4 KiB CoW snapshots.
 *   - Updating a dirty tile refits only the O(log_4 N) path to the QBVH root
 *     with zero heap allocation and minimal CoW page churn.
 *   - Per-tile QBVH + optional Voronoi internal edge welding (ivp_edge_weld_t)
 *     use O(1) lookup in the home cell and its neighbours. Outlying edges
 *     use a point query on the tile QBVH (linear worst case for overlapping bounds).
 */
#ifndef IVP_SURMAN_MUTABLE_TILES_H
#define IVP_SURMAN_MUTABLE_TILES_H

#ifndef IVP_ENABLE_TERRAIN
#define IVP_ENABLE_TERRAIN 1
#endif

#include <ivp/base/ivp_allocator.h>
#include <ivp/base/ivp_result.h>
#include <ivp/base/ivp_types.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_qbvh.h>
#include <ivp/geometry/ivp_surman.h>

#if IVP_ENABLE_TERRAIN

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Immutable refcounted terrain tile asset ────────────────────────────── */

typedef struct ivp_terrain_tile_asset ivp_terrain_tile_asset_t;

/* Wrap an ivp_compact_surface_t (in terrain object space) into an immutable
 * atomically refcounted tile asset, optionally building a per-tile 4-way QBVH
 * and Voronoi internal edge weld table.
 * If take_ownership is true, ownership transfers ONLY on success (caller keeps
 * surface if NULL is returned). */
ivp_terrain_tile_asset_t *ivp_terrain_tile_create_from_surface(
    ivp_compact_surface_t *surface,
    bool take_ownership,
    bool build_qbvh,
    bool weld_internal_edges,
    ivp_result_t *result);

ivp_terrain_tile_asset_t *ivp_terrain_tile_retain(ivp_terrain_tile_asset_t *tile);
void                      ivp_terrain_tile_release(ivp_terrain_tile_asset_t *tile);

const ivp_compact_surface_t *ivp_terrain_tile_surface(const ivp_terrain_tile_asset_t *tile);
const ivp_qbvh_t            *ivp_terrain_tile_qbvh(const ivp_terrain_tile_asset_t *tile);
const ivp_edge_weld_t       *ivp_terrain_tile_edge_weld(const ivp_terrain_tile_asset_t *tile);
uint32_t                     ivp_terrain_tile_ledge_count(const ivp_terrain_tile_asset_t *tile);
size_t                       ivp_terrain_tile_memory_bytes(const ivp_terrain_tile_asset_t *tile);
uint64_t                     ivp_terrain_tile_content_hash(const ivp_terrain_tile_asset_t *tile);
void                         ivp_terrain_tile_get_aabb(const ivp_terrain_tile_asset_t *tile,
                                                       float out_min_os[3],
                                                       float out_max_os[3]);

/* ── Fixed-topology 4-way SIMD Tile QBVH node (128 bytes, pure numeric) ─── */

typedef struct ivp_tile_qbvh_node {
    float    min_x[4];
    float    max_x[4];
    float    min_y[4];
    float    max_y[4];
    float    min_z[4];
    float    max_z[4];
    int32_t  child[4];     /* >= 0: child node; < 0: -(tile_idx + 1); INT32_MIN: empty */
    int32_t  parent;       /* parent node index, or -1 for root */
    int32_t  parent_lane;  /* 0..3 lane inside parent */
    uint32_t pad[2];
} ivp_tile_qbvh_node_t;

/* ── Mutable tiled terrain surface manager ──────────────────────────────── */

typedef struct ivp_surman_mutable_tiles_desc {
    uint32_t tiles_x;      /* number of tiles along X (>= 1) */
    uint32_t tiles_y;      /* number of tiles along Y (>= 1; 1 for heightfields) */
    uint32_t tiles_z;      /* number of tiles along Z (>= 1) */
    float    origin_os[3]; /* object-space minimum corner of tile (0,0,0) */
    float    tile_size[3]; /* object-space extent of one tile along X, Y, Z (> 0) */
} ivp_surman_mutable_tiles_desc_t;

void ivp_surman_mutable_tiles_desc_init(ivp_surman_mutable_tiles_desc_t *desc);

typedef struct ivp_surman_mutable_tiles {
    ivp_surman_t               base;
    const ivp_allocator_t     *allocator;
    uint32_t                   tiles_x;
    uint32_t                   tiles_y;
    uint32_t                   tiles_z;
    uint32_t                   tile_count;
    float                      origin_os[3];
    float                      tile_size[3];
    float                      inv_tile_size[3];
    float                      domain_center[3];
    float                      nominal_domain_radius;
    float                      domain_radius;

    /* Arena-compatible tile table (host pointers to immutable refcounted tiles) */
    ivp_terrain_tile_asset_t **tiles;

    /* Per-tile cross-tile seam-welded overlay tables (arena-allocated; NULL falls
     * back to tile->edge_weld when a tile has no populated face neighbors). */
    ivp_edge_weld_t          **seam_welds;

    /* Pure-numeric fixed-topology 4-way Tile QBVH (no_reloc_span eligible) */
    ivp_tile_qbvh_node_t      *nodes;
    void                      *nodes_raw;
    size_t                     nodes_alloc_bytes;
    uint32_t                   node_count;
    int32_t                   *leaf_node;     /* [tile_count] QBVH node index per tile */
    uint8_t                   *leaf_lane;     /* [tile_count] 0..3 lane inside leaf_node */

    uint32_t                   populated_tiles;
    uint32_t                   total_ledges;
    bool                       external_tile_pinning; /* host world pins tile refs for CoW safety */
} ivp_surman_mutable_tiles_t;

/* Initialize a mutable tiled terrain surface manager using `alloc` for its
 * internal tile grid and QBVH arrays (may be the world arena allocator).
 * `alloc == NULL` uses ivp_default_allocator(). */
ivp_result_t ivp_surman_mutable_tiles_init(ivp_surman_mutable_tiles_t *sm,
                                           const ivp_surman_mutable_tiles_desc_t *desc,
                                           const ivp_allocator_t *alloc);

/* Release all retained tiles and free internal grid / QBVH arrays. */
void ivp_surman_mutable_tiles_destroy(ivp_surman_mutable_tiles_t *sm);

/* Replace tile (tx, ty, tz) with `tile` (retained; NULL clears the tile) and
 * refit the 4-way Tile QBVH in O(log_4 N).  Releases any previous tile asset.
 * NOTE: If an ivp_object_t already references this surface manager inside a live
 * environment (or active character controllers may stand on it), prefer
 * ivp_environment_mutable_terrain_set_tile / ivp_world_terrain_set_tile, which
 * automatically invalidate dirty mindist synapses and character support edges. */
ivp_result_t ivp_surman_mutable_tiles_set_tile(ivp_surman_mutable_tiles_t *sm,
                                               uint32_t tx,
                                               uint32_t ty,
                                               uint32_t tz,
                                               ivp_terrain_tile_asset_t *tile);

/* Borrowed pointer to the current immutable tile asset at (tx, ty, tz), or NULL. */
ivp_terrain_tile_asset_t *ivp_surman_mutable_tiles_get_tile(
    const ivp_surman_mutable_tiles_t *sm,
    uint32_t tx,
    uint32_t ty,
    uint32_t tz);

/* Compute the object-space bounding box of tile coordinate (tx, ty, tz). */
bool ivp_surman_mutable_tiles_tile_bounds_os(const ivp_surman_mutable_tiles_t *sm,
                                             uint32_t tx,
                                             uint32_t ty,
                                             uint32_t tz,
                                             float out_min_os[3],
                                             float out_max_os[3]);

uint32_t ivp_surman_mutable_tiles_populated_count(const ivp_surman_mutable_tiles_t *sm);
uint32_t ivp_surman_mutable_tiles_total_ledge_count(const ivp_surman_mutable_tiles_t *sm);

#ifdef __cplusplus
}
#endif

#endif /* IVP_ENABLE_TERRAIN */

#endif /* IVP_SURMAN_MUTABLE_TILES_H */
