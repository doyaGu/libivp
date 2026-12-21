/* ivp_world_shape_internal.h -- Private layout and serialization hooks for
 * immutable refcounted ivp_shape_t (shared between ivp_world.c,
 * ivp_world_shape.c, and src/serialize/ivp_serialize.c).
 */
#ifndef IVP_WORLD_SHAPE_INTERNAL_H
#define IVP_WORLD_SHAPE_INTERNAL_H

#include <ivp/dynamics/ivp_world.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_qbvh.h>
#include <ivp/geometry/ivp_surman.h>

#include <stdalign.h>
#include <stdatomic.h>

struct ivp_shape {
    _Alignas(64) atomic_uint_fast32_t refcount;
    ivp_shape_kind_t       kind;
    ivp_real_t             ball_radius;
    ivp_real_t             analytic_radius;
    ivp_real_t             analytic_half_height;
    ivp_real_t             convex_radius;
    bool                   owns_surface;
    ivp_compact_surface_t *surface;
    ivp_qbvh_t            *qbvh;
    ivp_edge_weld_t       *edge_weld;
    ivp_surman_ball_t      ball_surman;
    ivp_surman_polygon_t   poly_surman;
};

typedef struct ivp_shape_raw_desc {
    ivp_shape_kind_t       kind;
    ivp_real_t             ball_radius;
    ivp_real_t             analytic_radius;
    ivp_real_t             analytic_half_height;
    ivp_real_t             convex_radius;
    ivp_compact_surface_t *surface_owned;
    ivp_qbvh_t            *qbvh_owned;
    ivp_edge_weld_t       *weld_owned;
} ivp_shape_raw_desc_t;

/* Portable 64-byte aligned host allocation shared by shapes and snapshots. */
void *ivp_world_aligned64_alloc(size_t size);
void  ivp_world_aligned64_free(void *ptr, size_t size);

const ivp_qbvh_t *ivp_shape_get_qbvh_internal(const ivp_shape_t *shape);

/* Construct an immutable ivp_shape_t taking ownership of desc->surface_owned,
 * desc->qbvh_owned, and desc->weld_owned (freed automatically on failure). */
ivp_shape_t *ivp_shape_create_from_raw_internal(const ivp_shape_raw_desc_t *desc,
                                                ivp_result_t *result);

#endif /* IVP_WORLD_SHAPE_INTERNAL_H */
