/* ivp_qbvh.h — 4-way conservative QBVH accelerator for compact surfaces
 *
 * Builds an immutable, read-only, thread-safe 4-way bounding-volume hierarchy
 * over an ivp_compact_surface_t ledgetree without altering the compact surface
 * binary layout.  Every internal node stores conservative float32 AABB bounds
 * (rounded outward) for up to 4 children in SoA layout for 4-wide SIMD culling
 * (ARM64 NEON / x86 SSE2 / portable C17 fallback), while verifying surviving
 * candidates with the exact reference sphere+box double predicate and emitting
 * ledges in exact left-to-right DFS order.
 */
#ifndef IVP_QBVH_H
#define IVP_QBVH_H

#include <ivp/base/ivp_allocator.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_surman.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ivp_qbvh ivp_qbvh_t;

/* Build an immutable 4-way conservative QBVH over `surface`.
 * `surface` must outlive the returned QBVH and must not be mutated.
 * Returns NULL on invalid input or allocation failure (or when `surface` has
 * no ledgetree root).  Safe to share read-only across threads and snapshots. */
ivp_qbvh_t *ivp_qbvh_build(const ivp_compact_surface_t *surface,
                           const ivp_allocator_t *allocator);

/* Destroy a QBVH using the same allocator passed to ivp_qbvh_build (NULL for
 * the default allocator). */
void ivp_qbvh_destroy(ivp_qbvh_t *qbvh, const ivp_allocator_t *allocator);

/* Number of 4-way internal QBVH nodes and total bytes owned by the accelerator. */
uint32_t ivp_qbvh_node_count(const ivp_qbvh_t *qbvh);
size_t   ivp_qbvh_memory_bytes(const ivp_qbvh_t *qbvh);

/* Exact-parity zero-allocation query equivalent to
 * ivp_surman_polygon_surface_ledges_within_radius().  Emits the exact same
 * compact ledges in the exact same left-to-right DFS order. */
void ivp_qbvh_query_ledges_within_radius(
    const ivp_qbvh_t *qbvh,
    const double visitor_position_os[3],
    double radius,
    const ivp_compact_ledge_t *root_ledge,
    ivp_surman_ledge_fn add_fn,
    void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* IVP_QBVH_H */
