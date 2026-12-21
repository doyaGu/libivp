/* ivp_qbvh_internal.h -- Private canonical little-endian serialization
 * helpers for immutable 4-way QBVH accelerators (.ivpasset zero-build load).
 */
#ifndef IVP_QBVH_INTERNAL_H
#define IVP_QBVH_INTERNAL_H

#include <ivp/geometry/ivp_qbvh.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Exact byte count needed to serialize `qbvh` in canonical little-endian form. */
size_t ivp_qbvh_serialized_bytes(const ivp_qbvh_t *qbvh);

/* Write canonical little-endian QBVH payload into `out[0..cap)`. */
bool ivp_qbvh_write_le(const ivp_qbvh_t *qbvh, uint8_t *out, size_t cap);

/* Reconstruct an immutable ivp_qbvh_t bound to `surface` from canonical
 * little-endian bytes, validating every offset and index against `surface`. */
ivp_qbvh_t *ivp_qbvh_read_le(const ivp_compact_surface_t *surface,
                             const uint8_t *in,
                             size_t size,
                             const ivp_allocator_t *allocator);

#endif /* IVP_QBVH_INTERNAL_H */
