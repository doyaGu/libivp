/* ivp_edge_weld_internal.h -- Private canonical LE codec for ivp_edge_weld_t */
#ifndef IVP_EDGE_WELD_INTERNAL_H
#define IVP_EDGE_WELD_INTERNAL_H

#include <ivp/geometry/ivp_edge_weld.h>
#include "base/ivp_le_stream.h"

#include <stdbool.h>

/* Write canonical little-endian representation of `weld` into `w`. */
bool ivp_edge_weld_write_le(const ivp_edge_weld_t *weld, ivp_le_writer_t *w);

/* Read and bounds-validate a canonical little-endian edge-weld table bound to
 * `surface` (`surf_bytes` bytes) from `r`. */
ivp_edge_weld_t *ivp_edge_weld_read_le(const ivp_compact_surface_t *surface,
                                       size_t surf_bytes,
                                       ivp_le_reader_t *r,
                                       const ivp_allocator_t *alloc);

#endif /* IVP_EDGE_WELD_INTERNAL_H */
