/* ivp_serialize.c -- L3 Canonical offline binary asset container (.ivpasset)
 *
 * Orchestrates container framing, Castagnoli CRC-32C checksums, and file I/O
 * while delegating payload codecs to each owning module (compact_surface,
 * qbvh, edge_weld, soft_mesh, and world_shape).
 */
#include <ivp/serialize/ivp_serialize.h>

#include <ivp/base/ivp_allocator.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_qbvh.h>

#include "base/ivp_le_stream.h"
#include "dynamics/ivp_world_shape_internal.h"
#include "geometry/ivp_compact_surface_internal.h"
#include "geometry/ivp_edge_weld_internal.h"
#include "geometry/ivp_qbvh_internal.h"
#include "math/ivp_finite.h"
#if IVP_ENABLE_SOFTBODY
#include "softbody/ivp_soft_internal.h"
#endif

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define IVP_ASSET_MAX_FILE_BYTES    (128u * 1024u * 1024u)
#define IVP_ASSET_MAX_SURFACE_BYTES (16u * 1024u * 1024u)

/* same limit as ivp_compact_surface_check */
#define SHAPE_MAX_EXTENT 1.0e7
#define SHAPE_MIN_POS_EXTENT ((double)FLT_MIN)

#define SHAPE_FLAG_HAS_SURFACE   (1u << 0)
#define SHAPE_FLAG_HAS_QBVH      (1u << 1)
#define SHAPE_FLAG_HAS_EDGE_WELD (1u << 2)

/* ── Castagnoli CRC-32C (0x82F63B78 reflected) ──────────────────────────── */

uint32_t ivp_crc32c(const void *data, size_t size)
{
    if (!data && size > 0u) return 0u;
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0u; i < size; ++i) {
        crc ^= (uint32_t)p[i];
        for (int bit = 0; bit < 8; ++bit) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1u));
            crc = (crc >> 1) ^ (0x82F63B78u & mask);
        }
    }
    return ~crc;
}

/* ── Header framing & inspection ────────────────────────────────────────── */

static void write_header(uint8_t out[IVP_ASSET_HEADER_SIZE],
                         uint32_t kind,
                         uint32_t flags,
                         uint32_t payload_bytes,
                         uint32_t crc32c)
{
    ivp_le_writer_t w = { out, IVP_ASSET_HEADER_SIZE, 0u, false, false };
    ivp_le_write_bytes(&w, IVP_ASSET_MAGIC, 8u);
    ivp_le_write_u32(&w, IVP_ASSET_VERSION);
    ivp_le_write_u32(&w, kind);
    ivp_le_write_u32(&w, flags);
    ivp_le_write_u32(&w, payload_bytes);
    ivp_le_write_u32(&w, crc32c);
    ivp_le_write_u32(&w, 0u);
}

ivp_result_t ivp_asset_inspect(const void *data,
                               size_t size,
                               ivp_asset_header_t *out_header)
{
    if (!data || size < IVP_ASSET_HEADER_SIZE) {
        return IVP_ERR_INVALID_ARG;
    }
    ivp_le_reader_t r = { (const uint8_t *)data, size, 0u, false };
    ivp_asset_header_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    ivp_le_read_bytes(&r, hdr.magic, 8u);
    hdr.version = ivp_le_read_u32(&r);
    hdr.kind = ivp_le_read_u32(&r);
    hdr.flags = ivp_le_read_u32(&r);
    hdr.payload_bytes = ivp_le_read_u32(&r);
    hdr.crc32c = ivp_le_read_u32(&r);
    hdr.reserved = ivp_le_read_u32(&r);
    if (r.failed) return IVP_ERR_INVALID_ARG;

    if (memcmp(hdr.magic, IVP_ASSET_MAGIC, 8u) != 0) return IVP_ERR_INVALID_ARG;
    if (hdr.version != IVP_ASSET_VERSION) return IVP_ERR_INVALID_STATE;
    if (hdr.reserved != 0u || hdr.flags != 0u) return IVP_ERR_INVALID_ARG;
    if (hdr.kind != (uint32_t)IVP_ASSET_SHAPE &&
        hdr.kind != (uint32_t)IVP_ASSET_SOFT_MESH) {
        return IVP_ERR_INVALID_ARG;
    }
    if ((size_t)hdr.payload_bytes != size - IVP_ASSET_HEADER_SIZE) {
        return IVP_ERR_INVALID_ARG;
    }
    const uint32_t computed = ivp_crc32c((const uint8_t *)data + IVP_ASSET_HEADER_SIZE,
                                         (size_t)hdr.payload_bytes);
    if (computed != hdr.crc32c) {
        return IVP_ERR_INVALID_STATE;
    }
    if (out_header) *out_header = hdr;
    return IVP_OK;
}

/* ── ivp_shape_t container codec ────────────────────────────────────────── */

static bool write_shape_payload(ivp_le_writer_t *w, const ivp_shape_t *shape)
{
    const ivp_shape_kind_t kind = ivp_shape_kind(shape);
    const ivp_compact_surface_t *surf = ivp_shape_compact_surface(shape);
    const ivp_qbvh_t *qbvh = ivp_shape_get_qbvh_internal(shape);
    const ivp_edge_weld_t *weld = ivp_shape_edge_weld(shape);

    uint32_t sflags = 0u;
    if (surf) sflags |= SHAPE_FLAG_HAS_SURFACE;
    if (qbvh) sflags |= SHAPE_FLAG_HAS_QBVH;
    if (weld) sflags |= SHAPE_FLAG_HAS_EDGE_WELD;

    double analytic_r = 0.0, analytic_hh = 0.0;
    if (kind == IVP_SHAPE_CAPSULE) {
        analytic_r = (double)ivp_shape_capsule_radius(shape);
        analytic_hh = (double)ivp_shape_capsule_half_height(shape);
    } else if (kind == IVP_SHAPE_CYLINDER) {
        analytic_r = (double)ivp_shape_cylinder_radius(shape);
        analytic_hh = (double)ivp_shape_cylinder_half_height(shape);
    }

    ivp_le_write_u32(w, (uint32_t)kind);
    ivp_le_write_u32(w, sflags);
    ivp_le_write_f64(w, (double)ivp_shape_ball_radius(shape));
    ivp_le_write_f64(w, analytic_r);
    ivp_le_write_f64(w, analytic_hh);
    ivp_le_write_f64(w, (double)ivp_shape_convex_radius(shape));

    if (surf) {
        const size_t surf_bytes = ivp_shape_surface_bytes(shape);
        if (surf_bytes < sizeof(ivp_compact_surface_t) ||
            surf_bytes > IVP_ASSET_MAX_SURFACE_BYTES) {
            return false;
        }
        ivp_le_write_u32(w, (uint32_t)surf_bytes);
        if (!ivp_compact_surface_write_le(surf, surf_bytes, w)) return false;
    }

    if (qbvh) {
        const size_t qbvh_bytes = ivp_qbvh_serialized_bytes(qbvh);
        if (qbvh_bytes > UINT32_MAX) return false;
        ivp_le_write_u32(w, (uint32_t)qbvh_bytes);
        uint8_t *dst = ivp_le_claim(w, qbvh_bytes);
        if (dst && !ivp_qbvh_write_le(qbvh, dst, qbvh_bytes)) return false;
    }

    if (weld) {
        if (!ivp_edge_weld_write_le(weld, w)) return false;
    }
    return !w->failed;
}

ivp_result_t ivp_asset_serialize_shape(const ivp_shape_t *shape,
                                       void *out_buf,
                                       size_t buf_capacity,
                                       size_t *out_size)
{
    if (!shape || !out_size) return IVP_ERR_INVALID_ARG;

    ivp_le_writer_t measure = { NULL, 0u, 0u, true, false };
    if (!write_shape_payload(&measure, shape) || measure.pos > UINT32_MAX) {
        return IVP_ERR_INVALID_STATE;
    }
    size_t total = 0u;
    if (ivp_add_overflow_size(IVP_ASSET_HEADER_SIZE, measure.pos, &total)) {
        return IVP_ERR_INVALID_STATE;
    }
    *out_size = total;
    if (!out_buf) return IVP_OK;
    if (buf_capacity < total) return IVP_ERR_CAPACITY_EXCEEDED;

    uint8_t *dst = (uint8_t *)out_buf;
    ivp_le_writer_t w = { dst + IVP_ASSET_HEADER_SIZE, measure.pos, 0u, false, false };
    if (!write_shape_payload(&w, shape) || w.pos != measure.pos) {
        return IVP_ERR_INVALID_STATE;
    }
    const uint32_t crc = ivp_crc32c(dst + IVP_ASSET_HEADER_SIZE, measure.pos);
    write_header(dst, (uint32_t)IVP_ASSET_SHAPE, 0u, (uint32_t)measure.pos, crc);
    return IVP_OK;
}

/* What ivp_shape_create_capsule and ivp_shape_create_cylinder make of their
 * arguments; the tolerance allows for a float build. */
static bool shape_radii_consistent(ivp_shape_kind_t kind, double r, double hh, double rc)
{
    if (kind == IVP_SHAPE_CAPSULE) return fabs(rc - r) <= 1.0e-6 * r;
    if (kind == IVP_SHAPE_CYLINDER) return rc <= 0.49 * (r < hh ? r : hh) * (1.0 + 1.0e-6);
    return true;
}

/* The polygon core of an analytic shape must have its size.  A flat or tiny
 * capsule has a core of 1e-4 instead of its own half height. */
static bool shape_surface_matches(ivp_shape_kind_t kind, const ivp_compact_surface_t *surf,
                                  double r, double hh, double rc)
{
    double core = 0.0;
    if (kind == IVP_SHAPE_CAPSULE) {
        core = hh;
    } else if (kind == IVP_SHAPE_CYLINDER) {
        core = sqrt((r - rc) * (r - rc) + (hh - rc) * (hh - rc));
    } else {
        return true;
    }
    return fabs((double)surf->upper_limit_radius - core) <= 0.01 * (r + hh) + 2.0e-4;
}

ivp_shape_t *ivp_asset_deserialize_shape(const void *data,
                                         size_t size,
                                         ivp_result_t *result)
{
    ivp_asset_header_t hdr;
    ivp_result_t rc = ivp_asset_inspect(data, size, &hdr);
    if (rc != IVP_OK) {
        ivp_result_set(result, rc);
        return NULL;
    }
    if (hdr.kind != (uint32_t)IVP_ASSET_SHAPE) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_le_reader_t r = {
        (const uint8_t *)data + IVP_ASSET_HEADER_SIZE,
        (size_t)hdr.payload_bytes,
        0u,
        false
    };

    const uint32_t kind_u = ivp_le_read_u32(&r);
    const uint32_t sflags = ivp_le_read_u32(&r);
    const double ball_radius = ivp_le_read_f64(&r);
    const double analytic_r = ivp_le_read_f64(&r);
    const double analytic_hh = ivp_le_read_f64(&r);
    const double convex_r = ivp_le_read_f64(&r);
    if (r.failed ||
        kind_u < (uint32_t)IVP_SHAPE_BALL || kind_u > (uint32_t)IVP_SHAPE_TRIMESH ||
        (sflags & ~(SHAPE_FLAG_HAS_SURFACE | SHAPE_FLAG_HAS_QBVH | SHAPE_FLAG_HAS_EDGE_WELD)) != 0u ||
        !ivp_is_finite_double(ball_radius) || !ivp_is_finite_double(analytic_r) ||
        !ivp_is_finite_double(analytic_hh) || !ivp_is_finite_double(convex_r) ||
        ball_radius < 0.0 || analytic_r < 0.0 || analytic_hh < 0.0 || convex_r < 0.0 ||
        ball_radius > SHAPE_MAX_EXTENT || analytic_r > SHAPE_MAX_EXTENT ||
        analytic_hh > SHAPE_MAX_EXTENT || convex_r > SHAPE_MAX_EXTENT) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const ivp_shape_kind_t kind = (ivp_shape_kind_t)kind_u;
    if (kind == IVP_SHAPE_BALL) {
        if (sflags != 0u || !(ball_radius >= SHAPE_MIN_POS_EXTENT) || r.pos != r.len) {
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
        return ivp_shape_create_ball((ivp_real_t)ball_radius, result);
    }

    if (kind == IVP_SHAPE_CAPSULE && !(analytic_r >= SHAPE_MIN_POS_EXTENT)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (kind == IVP_SHAPE_CYLINDER &&
        (!(analytic_r >= SHAPE_MIN_POS_EXTENT) || !(analytic_hh >= SHAPE_MIN_POS_EXTENT))) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (!shape_radii_consistent(kind, analytic_r, analytic_hh, convex_r)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if ((sflags & SHAPE_FLAG_HAS_SURFACE) == 0u) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const uint32_t surf_bytes = ivp_le_read_u32(&r);
    if (r.failed || (size_t)surf_bytes > ivp_le_reader_remaining(&r)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    ivp_compact_surface_t *surf =
        ivp_compact_surface_read_le(r.buf + r.pos, (size_t)surf_bytes, alloc);
    r.pos += (size_t)surf_bytes;
    if (!surf) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    if (!shape_surface_matches(kind, surf, analytic_r, analytic_hh, convex_r)) {
        ivp_compact_surface_free(alloc, surf);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    ivp_qbvh_t *qbvh = NULL;
    if ((sflags & SHAPE_FLAG_HAS_QBVH) != 0u) {
        const uint32_t qbvh_bytes = ivp_le_read_u32(&r);
        if (r.failed || (size_t)qbvh_bytes > ivp_le_reader_remaining(&r)) {
            ivp_compact_surface_free(alloc, surf);
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
        qbvh = ivp_qbvh_read_le(surf, r.buf + r.pos, (size_t)qbvh_bytes, alloc);
        r.pos += (size_t)qbvh_bytes;
        if (!qbvh) {
            ivp_compact_surface_free(alloc, surf);
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
    }

    ivp_edge_weld_t *weld = NULL;
    if ((sflags & SHAPE_FLAG_HAS_EDGE_WELD) != 0u) {
        weld = ivp_edge_weld_read_le(surf, (size_t)surf_bytes, &r, alloc);
        if (!weld) {
            if (qbvh) ivp_qbvh_destroy(qbvh, alloc);
            ivp_compact_surface_free(alloc, surf);
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
    }

    if (r.failed || r.pos != r.len) {
        if (weld) ivp_edge_weld_destroy(weld, alloc);
        if (qbvh) ivp_qbvh_destroy(qbvh, alloc);
        ivp_compact_surface_free(alloc, surf);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    ivp_shape_raw_desc_t raw;
    raw.kind = kind;
    raw.ball_radius = (ivp_real_t)ball_radius;
    raw.analytic_radius = (ivp_real_t)analytic_r;
    raw.analytic_half_height = (ivp_real_t)analytic_hh;
    raw.convex_radius = (ivp_real_t)convex_r;
    raw.surface_owned = surf;
    raw.qbvh_owned = qbvh;
    raw.weld_owned = weld;
    return ivp_shape_create_from_raw_internal(&raw, result);
}

/* ── ivp_soft_mesh_t container codec ────────────────────────────────────── */

#if IVP_ENABLE_SOFTBODY

ivp_result_t ivp_asset_serialize_soft_mesh(const ivp_soft_mesh_t *mesh,
                                           void *out_buf,
                                           size_t buf_capacity,
                                           size_t *out_size)
{
    if (!mesh || !out_size) return IVP_ERR_INVALID_ARG;

    ivp_le_writer_t measure = { NULL, 0u, 0u, true, false };
    if (!ivp_soft_mesh_write_le(mesh, &measure) || measure.pos > UINT32_MAX) {
        return IVP_ERR_INVALID_STATE;
    }
    size_t total = 0u;
    if (ivp_add_overflow_size(IVP_ASSET_HEADER_SIZE, measure.pos, &total)) {
        return IVP_ERR_INVALID_STATE;
    }
    *out_size = total;
    if (!out_buf) return IVP_OK;
    if (buf_capacity < total) return IVP_ERR_CAPACITY_EXCEEDED;

    uint8_t *dst = (uint8_t *)out_buf;
    ivp_le_writer_t w = { dst + IVP_ASSET_HEADER_SIZE, measure.pos, 0u, false, false };
    if (!ivp_soft_mesh_write_le(mesh, &w) || w.pos != measure.pos) {
        return IVP_ERR_INVALID_STATE;
    }
    const uint32_t crc = ivp_crc32c(dst + IVP_ASSET_HEADER_SIZE, measure.pos);
    write_header(dst, (uint32_t)IVP_ASSET_SOFT_MESH, 0u, (uint32_t)measure.pos, crc);
    return IVP_OK;
}

ivp_soft_mesh_t *ivp_asset_deserialize_soft_mesh(const void *data,
                                                 size_t size,
                                                 ivp_result_t *result)
{
    ivp_asset_header_t hdr;
    ivp_result_t rc = ivp_asset_inspect(data, size, &hdr);
    if (rc != IVP_OK) {
        ivp_result_set(result, rc);
        return NULL;
    }
    if (hdr.kind != (uint32_t)IVP_ASSET_SOFT_MESH) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    ivp_le_reader_t r = {
        (const uint8_t *)data + IVP_ASSET_HEADER_SIZE,
        (size_t)hdr.payload_bytes,
        0u,
        false
    };
    return ivp_soft_mesh_read_le(&r, result);
}

#endif /* IVP_ENABLE_SOFTBODY */

/* ── File I/O wrappers ──────────────────────────────────────────────────── */

static ivp_result_t save_blob_to_file(const char *path, const void *buf, size_t size)
{
    if (!path || !buf || size == 0u) return IVP_ERR_INVALID_ARG;
    FILE *fp = fopen(path, "wb");
    if (!fp) return IVP_ERR_INVALID_STATE;
    const size_t written = fwrite(buf, 1u, size, fp);
    const int closed = fclose(fp);
    if (written != size || closed != 0) return IVP_ERR_INVALID_STATE;
    return IVP_OK;
}

static uint8_t *load_blob_from_file(const char *path, size_t *out_size, ivp_result_t *result)
{
    if (!path || !out_size) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        ivp_result_set(result, IVP_NOT_FOUND);
        return NULL;
    }
    if (fseek(fp, 0, SEEK_END) != 0) {
        fclose(fp);
        ivp_result_set(result, IVP_ERR_INVALID_STATE);
        return NULL;
    }
    const long fsize = ftell(fp);
    if (fsize < (long)IVP_ASSET_HEADER_SIZE || (unsigned long)fsize > IVP_ASSET_MAX_FILE_BYTES) {
        fclose(fp);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (fseek(fp, 0, SEEK_SET) != 0) {
        fclose(fp);
        ivp_result_set(result, IVP_ERR_INVALID_STATE);
        return NULL;
    }
    const size_t sz = (size_t)fsize;
    uint8_t *buf = (uint8_t *)ivp_alloc(ivp_default_allocator(), sz);
    if (!buf) {
        fclose(fp);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    const size_t got = fread(buf, 1u, sz, fp);
    fclose(fp);
    if (got != sz) {
        ivp_free(ivp_default_allocator(), buf, sz);
        ivp_result_set(result, IVP_ERR_INVALID_STATE);
        return NULL;
    }
    *out_size = sz;
    return buf;
}

ivp_result_t ivp_asset_save_shape_file(const ivp_shape_t *shape, const char *path)
{
    if (!shape || !path) return IVP_ERR_INVALID_ARG;
    size_t sz = 0u;
    ivp_result_t rc = ivp_asset_serialize_shape(shape, NULL, 0u, &sz);
    if (rc != IVP_OK) return rc;
    uint8_t *buf = (uint8_t *)ivp_alloc(ivp_default_allocator(), sz);
    if (!buf) return IVP_ERR_OUT_OF_MEMORY;
    rc = ivp_asset_serialize_shape(shape, buf, sz, &sz);
    if (rc == IVP_OK) rc = save_blob_to_file(path, buf, sz);
    ivp_free(ivp_default_allocator(), buf, sz);
    return rc;
}

ivp_shape_t *ivp_asset_load_shape_file(const char *path, ivp_result_t *result)
{
    size_t sz = 0u;
    uint8_t *buf = load_blob_from_file(path, &sz, result);
    if (!buf) return NULL;
    ivp_shape_t *shape = ivp_asset_deserialize_shape(buf, sz, result);
    ivp_free(ivp_default_allocator(), buf, sz);
    return shape;
}

#if IVP_ENABLE_SOFTBODY
ivp_result_t ivp_asset_save_soft_mesh_file(const ivp_soft_mesh_t *mesh, const char *path)
{
    if (!mesh || !path) return IVP_ERR_INVALID_ARG;
    size_t sz = 0u;
    ivp_result_t rc = ivp_asset_serialize_soft_mesh(mesh, NULL, 0u, &sz);
    if (rc != IVP_OK) return rc;
    uint8_t *buf = (uint8_t *)ivp_alloc(ivp_default_allocator(), sz);
    if (!buf) return IVP_ERR_OUT_OF_MEMORY;
    rc = ivp_asset_serialize_soft_mesh(mesh, buf, sz, &sz);
    if (rc == IVP_OK) rc = save_blob_to_file(path, buf, sz);
    ivp_free(ivp_default_allocator(), buf, sz);
    return rc;
}

ivp_soft_mesh_t *ivp_asset_load_soft_mesh_file(const char *path, ivp_result_t *result)
{
    size_t sz = 0u;
    uint8_t *buf = load_blob_from_file(path, &sz, result);
    if (!buf) return NULL;
    ivp_soft_mesh_t *mesh = ivp_asset_deserialize_soft_mesh(buf, sz, result);
    ivp_free(ivp_default_allocator(), buf, sz);
    return mesh;
}
#endif
