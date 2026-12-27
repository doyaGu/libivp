/* ivp_surman_mutable_tiles_internal.h -- Private hooks for mutable tiled terrain
 * shared by spatial queries, dynamics/world CoW snapshots, and region updates.
 */
#ifndef IVP_SURMAN_MUTABLE_TILES_INTERNAL_H
#define IVP_SURMAN_MUTABLE_TILES_INTERNAL_H

#include <ivp/geometry/ivp_surman_mutable_tiles.h>
#include "base/ivp_reloc_internal.h"

#if IVP_ENABLE_TERRAIN

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Fast predicate: true iff `sm` is an ivp_surman_mutable_tiles_t. */
bool ivp_surman_is_mutable_tiles(const ivp_surman_t *sm);

/* Tight current populated bounds (or empty inverted box if 0 populated tiles)
 * in terrain object space, read directly from the 4-way Tile QBVH root in O(1). */
bool ivp_surman_mutable_tiles_get_populated_bounds_os(const ivp_surman_t *sm,
                                                      double out_min_os[3],
                                                      double out_max_os[3]);

/* Full configured domain bounds in object space. */
void ivp_surman_mutable_tiles_get_domain_bounds_os(const ivp_surman_t *sm,
                                                   double out_min_os[3],
                                                   double out_max_os[3]);

/* Compute union of nominal tile bounds, old_tile AABB, and new_tile AABB in OS
 * so sculpted heightfield peaks outside nominal cell bounds are always covered. */
bool ivp_surman_mutable_tiles_tile_dirty_bounds_os(const ivp_surman_mutable_tiles_t *sm,
                                                   uint32_t tx,
                                                   uint32_t ty,
                                                   uint32_t tz,
                                                   const ivp_terrain_tile_asset_t *old_tile,
                                                   const ivp_terrain_tile_asset_t *new_tile,
                                                   double out_min_os[3],
                                                   double out_max_os[3]);

/* O(log_4 N) 4-way Tile QBVH AABB query collecting terminal ledges from all
 * populated tiles overlapping [bmin_os, bmax_os]. */
void ivp_surman_mutable_tiles_collect_ledges_aabb_os(const ivp_surman_t *sm,
                                                     const double bmin_os[3],
                                                     const double bmax_os[3],
                                                     ivp_surman_ledge_fn add_fn,
                                                     void *ctx);

/* O(log_4 N) 4-way Tile QBVH ray-slab query visiting populated tiles hit by
 * ray (ro_os + t * rd_os, t in [0, max_d]). */
typedef void (*ivp_mutable_tile_visit_fn)(void *ctx, const ivp_terrain_tile_asset_t *tile);

void ivp_surman_mutable_tiles_visit_ray_os(const ivp_surman_t *sm,
                                           const double ro_os[3],
                                           const double rd_os[3],
                                           double max_d,
                                           ivp_mutable_tile_visit_fn visit_fn,
                                           void *ctx);

/* References held on `tile`, for ownership checks in tests. */
uint32_t ivp_terrain_tile_reference_count(const ivp_terrain_tile_asset_t *tile);

/* O(1) pointer range test: true iff `edge` lies inside `tile`'s compact surface. */
bool ivp_terrain_tile_owns_edge(const ivp_terrain_tile_asset_t *tile,
                                const ivp_compact_edge_t *edge);

/* Compute inclusive tile index range [min_tx..max_tx] x [min_ty..max_ty] x [min_tz..max_tz]
 * overlapping object-space AABB [min_os, max_os]. Returns false if disjoint. */
bool ivp_surman_mutable_tiles_aabb_to_tile_range(const ivp_surman_mutable_tiles_t *sm,
                                                 const double min_os[3],
                                                 const double max_os[3],
                                                 uint32_t out_min[3],
                                                 uint32_t out_max[3]);

/* Toggle external host tile pinning (used by ivp_world_t for CoW snapshots). */
void ivp_surman_mutable_tiles_set_external_pinning(ivp_surman_mutable_tiles_t *sm,
                                                   bool enabled);

/* Sorted tile IDs include empty grid cells and out-of-cell geometry. */
size_t ivp_mutable_dirty_ids(const ivp_surman_mutable_tiles_t *sm,
                             const double lo[3], const double hi[3], uint32_t *ids);

typedef struct ivp_seam_patch {
    uint32_t tid;
    ivp_edge_weld_t *weld;
} ivp_seam_patch_t;

/* Prepare all replacement welds against the proposed tile set before
 * invalidating contacts. Caller provides space for 7 patches per edit. */
ivp_result_t ivp_mutable_prepare_seams(const ivp_surman_mutable_tiles_t *sm,
                                       const uint32_t *ids, ivp_terrain_tile_asset_t *const *tiles,
                                       size_t count, ivp_seam_patch_t *patch, size_t *npatch);
void ivp_mutable_commit_seams(ivp_surman_mutable_tiles_t *sm,
                               const ivp_seam_patch_t *patch, size_t npatch);
ivp_terrain_tile_asset_t *ivp_surman_mutable_tiles_swap_tile_raw(
    ivp_surman_mutable_tiles_t *sm, uint32_t tid, ivp_terrain_tile_asset_t *tile);

static inline uint32_t ivp_mutable_tile_index(const ivp_surman_mutable_tiles_t *sm,
                                               uint32_t x, uint32_t y, uint32_t z)
{
    return (z * sm->tiles_y + y) * sm->tiles_x + x;
}

/* Collect pure-numeric QBVH/index/seam-weld arena byte spans into `out` for
 * CoW no-reloc. Returns total spans needed (writes up to `cap`). */
size_t ivp_surman_mutable_tiles_collect_no_reloc_spans(
    const ivp_surman_mutable_tiles_t *sm,
    uintptr_t arena_base,
    size_t arena_used,
    ivp_no_reloc_span_t *out,
    size_t cap);

#endif /* IVP_ENABLE_TERRAIN */

#endif /* IVP_SURMAN_MUTABLE_TILES_INTERNAL_H */
