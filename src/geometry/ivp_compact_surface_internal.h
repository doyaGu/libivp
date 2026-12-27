/* ivp_compact_surface_internal.h -- Private canonical little-endian codec &
 * untrusted-input structural validator for ivp_compact_surface_t (.ivpasset).
 */
#ifndef IVP_COMPACT_SURFACE_INTERNAL_H
#define IVP_COMPACT_SURFACE_INTERNAL_H

#include <ivp/geometry/ivp_compact_surface.h>
#include "base/ivp_le_stream.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Bytes `surf` occupies, header included. The header stores its size in 24
 * signed bits, which surfaces of 8 MB and more do not fit: there the size is
 * measured from the ledge tree. The surface must be well formed. */
size_t ivp_compact_surface_extent(const ivp_compact_surface_t *surf);

/* Write `surf` (of `surf_bytes` bytes) in canonical little-endian form into `w`. */
bool ivp_compact_surface_write_le(const ivp_compact_surface_t *surf,
                                  size_t surf_bytes,
                                  ivp_le_writer_t *w);

/* Allocate, byte-swap safely (validating raw LE bounds before any BE deref),
 * and fully validate an untrusted canonical little-endian compact surface blob. */
ivp_compact_surface_t *ivp_compact_surface_read_le(const uint8_t *raw_le,
                                                   size_t surf_bytes,
                                                   const ivp_allocator_t *alloc);

#endif /* IVP_COMPACT_SURFACE_INTERNAL_H */
