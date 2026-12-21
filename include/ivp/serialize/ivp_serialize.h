/* ivp_serialize.h -- Canonical offline binary asset serialization (.ivpasset)
 *
 * Provides deterministic, endian-neutral, CRC-32C-verified binary codecs for
 * pre-baked immutable physics assets so runtime loading requires zero Qhull,
 * ledgetree, QBVH, Voronoi edge-weld, or soft-mesh graph-coloring work:
 *
 *   - ivp_shape_t     (Ball, Polygon, Capsule, Cylinder, Trimesh + pre-baked
 *                      ivp_compact_surface_t + ivp_qbvh_t + ivp_edge_weld_t)
 *   - ivp_soft_mesh_t (Tet Volume, Cloth Shell, Cosserat Rod + pre-baked rest
 *                      metrics, coloring tables, and cohesive embedded mesh)
 *
 * Wire format: little-endian IEEE-754 (binary32 / binary64), 32-byte header
 * followed by payload bytes checksummed with Castagnoli CRC-32C.
 */
#ifndef IVP_SERIALIZE_H
#define IVP_SERIALIZE_H

#include <ivp/base/ivp_result.h>
#include <ivp/dynamics/ivp_world.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef IVP_ENABLE_SOFTBODY
#define IVP_ENABLE_SOFTBODY 1
#endif
#if IVP_ENABLE_SOFTBODY
#include <ivp/softbody/ivp_softbody.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define IVP_ASSET_MAGIC       "IVPASSET"
#define IVP_ASSET_HEADER_SIZE 32u
#define IVP_ASSET_VERSION     1u

typedef enum ivp_asset_kind {
    IVP_ASSET_NONE      = 0u,
    IVP_ASSET_SHAPE     = 1u,
    IVP_ASSET_SOFT_MESH = 2u
} ivp_asset_kind_t;

typedef struct ivp_asset_header {
    char     magic[8];      /* "IVPASSET" */
    uint32_t version;       /* IVP_ASSET_VERSION */
    uint32_t kind;          /* ivp_asset_kind_t */
    uint32_t flags;         /* format flags (0) */
    uint32_t payload_bytes; /* payload length after header */
    uint32_t crc32c;        /* Castagnoli CRC-32C over payload */
    uint32_t reserved;      /* 0 */
} ivp_asset_header_t;

/* Castagnoli CRC-32C checksum (reflected polynomial 0x82F63B78). */
uint32_t ivp_crc32c(const void *data, size_t size);

/* Validate header magic, version, size, and payload CRC-32C without decoding. */
ivp_result_t ivp_asset_inspect(const void *data,
                               size_t size,
                               ivp_asset_header_t *out_header);

/* Serialize an immutable ivp_shape_t into a canonical .ivpasset buffer.
 * Pass out_buf == NULL to query the exact required size in *out_size.
 * Returns IVP_ERR_CAPACITY_EXCEEDED if out_buf != NULL and buf_capacity is
 * smaller than required (still writing required bytes into *out_size). */
ivp_result_t ivp_asset_serialize_shape(const ivp_shape_t *shape,
                                       void *out_buf,
                                       size_t buf_capacity,
                                       size_t *out_size);

/* Deserialize an immutable ivp_shape_t with zero geometry/QBVH/weld rebuilds.
 * Returned shape has refcount 1; release with ivp_shape_release(). */
ivp_shape_t *ivp_asset_deserialize_shape(const void *data,
                                         size_t size,
                                         ivp_result_t *result);

ivp_result_t ivp_asset_save_shape_file(const ivp_shape_t *shape, const char *path);
ivp_shape_t *ivp_asset_load_shape_file(const char *path, ivp_result_t *result);

#if IVP_ENABLE_SOFTBODY
/* Serialize an immutable ivp_soft_mesh_t into a canonical .ivpasset buffer.
 * Pass out_buf == NULL to query the exact required size in *out_size. */
ivp_result_t ivp_asset_serialize_soft_mesh(const ivp_soft_mesh_t *mesh,
                                           void *out_buf,
                                           size_t buf_capacity,
                                           size_t *out_size);

/* Deserialize an immutable ivp_soft_mesh_t with zero coloring/metric rebuilds.
 * Returned mesh has refcount 1; release with ivp_soft_mesh_release(). */
ivp_soft_mesh_t *ivp_asset_deserialize_soft_mesh(const void *data,
                                                 size_t size,
                                                 ivp_result_t *result);

ivp_result_t     ivp_asset_save_soft_mesh_file(const ivp_soft_mesh_t *mesh, const char *path);
ivp_soft_mesh_t *ivp_asset_load_soft_mesh_file(const char *path, ivp_result_t *result);
#endif

#ifdef __cplusplus
}
#endif

#endif /* IVP_SERIALIZE_H */
