/* ivp_mindist_region_internal.h -- Two-phase surgical local synapse & contact
 * invalidation for mutable tiled terrain updates.
 *
 * Deletes ONLY friction contact points and mindists whose terrain-side edge
 * belongs to a dirty tile (or whose contact point falls inside a dirty tile),
 * preserving static friction manifolds and sleeping state of distant resting
 * rigid towers bit-for-bit untouched.
 */
#ifndef IVP_MINDIST_REGION_INTERNAL_H
#define IVP_MINDIST_REGION_INTERNAL_H

#include <ivp/base/ivp_types.h>
#include <ivp/collision/ivp_collision_core.h>
#include <ivp/dynamics/ivp_handle.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/geometry/ivp_compact_edge.h>
#include <ivp/math/ivp_transform.h>

#include <float.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef bool (*ivp_edge_is_dirty_fn)(const ivp_compact_edge_t *edge, void *ctx);

#define IVP_REGION_INLINE_WATCHERS 32u

/* Borrowed until the update finishes. The union AABB prunes the OV tree
 * only. Keep the individual boxes in terrain space for all final tests. */
typedef struct ivp_dirty_tile_box {
    double min_os[3];
    double max_os[3];
} ivp_dirty_tile_box_t;

typedef struct ivp_dirty_region {
    const ivp_transform_r_t *pose;
    const ivp_dirty_tile_box_t *boxes;
    size_t count;
} ivp_dirty_region_t;

bool ivp_region_tile_overlaps_aabb(const ivp_transform_r_t *pose,
                                  const ivp_dirty_tile_box_t *tile,
                                  const double min_ws[3], const double max_ws[3]);

/* Rechecking a growing terrain can delete a collision and its watcher.
 * Keep partner identities across that callback boundary, in creation order. */
typedef struct ivp_region_partner {
    ivp_object_handle_t handle;
    uint64_t order;
} ivp_region_partner_t;

typedef struct ivp_region_partners {
    ivp_region_partner_t local[IVP_REGION_INLINE_WATCHERS];
    ivp_region_partner_t *items;
    uint32_t count, capacity;
    bool oom;
} ivp_region_partners_t;

typedef struct ivp_region_invalidation {
    ivp_object_t      *terrain_obj;
    const ivp_dirty_region_t *region;
    double             margin;
    double             dirty_min_ws[3];
    double             dirty_max_ws[3];
    ivp_region_partners_t refresh;
    ivp_region_partners_t wake;
    uint32_t           invalidated_contacts;
    uint32_t           invalidated_mindists;
    uint32_t           woken_bodies;
    bool               defers_deletion; /* begin_deferred_deletion was called */
} ivp_region_invalidation_t;

/* Shared 8-corner OS -> WS AABB transform for terrain updates. */
static inline void ivp_region_aabb_os_to_ws(const ivp_transform_r_t *pose,
                                            const double min_os[3],
                                            const double max_os[3],
                                            double out_min_ws[3],
                                            double out_max_ws[3])
{
    double rmin[3] = { DBL_MAX, DBL_MAX, DBL_MAX };
    double rmax[3] = { -DBL_MAX, -DBL_MAX, -DBL_MAX };
    for (int mask = 0; mask < 8; ++mask) {
        const ivp_vec3r_t p_os = ivp_vec3r(
            (ivp_real_t)((mask & 1) ? max_os[0] : min_os[0]),
            (ivp_real_t)((mask & 2) ? max_os[1] : min_os[1]),
            (ivp_real_t)((mask & 4) ? max_os[2] : min_os[2]));
        ivp_vec3r_t p_ws;
        ivp_transform_point(&p_ws, pose, &p_os);
        for (int k = 0; k < 3; ++k) {
            const double v = (double)p_ws.k[k];
            if (v < rmin[k]) rmin[k] = v;
            if (v > rmax[k]) rmax[k] = v;
        }
    }
    for (int k = 0; k < 3; ++k) {
        out_min_ws[k] = rmin[k];
        out_max_ws[k] = rmax[k];
    }
}

/* Phase 1 (BEFORE swapping dirty tile geometry):
 *   - Deletes friction contact points on terrain_obj touching dirty edges or
 *     falling inside a dirty tile (expanded by collision margin).
 *   - Deletes exact/invalid/hull mindists inside terrain_obj's OO watchers
 *     referencing dirty edges.
 *   - Records affected OO watchers (whose partner body overlaps the dirty region
 *     or lost a contact/mindist) for Phase 2 re-querying and selective wake. */
void ivp_mindist_region_begin_invalidation(ivp_region_invalidation_t *inv,
                                           ivp_object_t *terrain_obj,
                                           const ivp_dirty_region_t *region,
                                           ivp_edge_is_dirty_fn edge_dirty_fn,
                                           void *edge_dirty_ctx);

/* Phase 2 (AFTER swapping dirty tile geometry & refitting the Tile QBVH):
 *   - Expands terrain_obj broadphase radius if geometry grew past upper_limit_radius.
 *   - Re-queries new ledges for recorded affected watchers in deterministic order.
 *   - Wakes ONLY those affected movable partner bodies (resetting calm timers).
 *   - Frees any temporary watcher/body lists. */
void ivp_mindist_region_end_invalidation(ivp_region_invalidation_t *inv);

#endif /* IVP_MINDIST_REGION_INTERNAL_H */
