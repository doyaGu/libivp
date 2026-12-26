/* ivp_edge_weld_internal.h -- Private canonical LE codec for ivp_edge_weld_t */
#ifndef IVP_EDGE_WELD_INTERNAL_H
#define IVP_EDGE_WELD_INTERNAL_H

#include <ivp/geometry/ivp_edge_weld.h>
#include "base/ivp_le_stream.h"
#include "base/ivp_reloc_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Write canonical little-endian representation of `weld` into `w`. */
bool ivp_edge_weld_write_le(const ivp_edge_weld_t *weld, ivp_le_writer_t *w);

/* Read and bounds-validate a canonical little-endian edge-weld table bound to
 * `surface` (`surf_bytes` bytes) from `r`. */
ivp_edge_weld_t *ivp_edge_weld_read_le(const ivp_compact_surface_t *surface,
                                       size_t surf_bytes,
                                       ivp_le_reader_t *r,
                                       const ivp_allocator_t *alloc);

/* Build an internal + cross-tile boundary Voronoi weld table for `surface`,
 * consulting up to `neighbor_count` adjacent tile compact surfaces (in the
 * same terrain object space) so abutting tile seams weld seamlessly.
 * Temporary scratch uses host heap; only the final compact table uses `allocator`. */
ivp_edge_weld_t *ivp_edge_weld_build_with_neighbors(
    const ivp_compact_surface_t *surface,
    const ivp_compact_surface_t *const *neighbors,
    uint32_t neighbor_count,
    const ivp_allocator_t *allocator,
    ivp_result_t *result);

/* Register pure-numeric record arrays of an arena-allocated weld table in
 * CoW no_reloc_spans. Returns total spans needed (writes up to `cap`). */
size_t ivp_edge_weld_collect_no_reloc_spans(const ivp_edge_weld_t *weld,
                                            uintptr_t arena_base,
                                            size_t arena_used,
                                            ivp_no_reloc_span_t *out,
                                            size_t cap);

#endif /* IVP_EDGE_WELD_INTERNAL_H */
