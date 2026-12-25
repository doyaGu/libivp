/* ivp_le_stream.h -- Private canonical little-endian binary stream & bounds helpers
 *
 * Pure base-layer inline utilities shared by geometry, softbody, dynamics,
 * and serialize modules to avoid duplicating little-endian codecs and to
 * prevent 32-bit size_t wraparound on wasm32 targets.
 */
#ifndef IVP_LE_STREAM_H
#define IVP_LE_STREAM_H

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

static inline bool ivp_host_is_big_endian(void)
{
    const uint16_t probe = 0x0102u;
    uint8_t bytes[2];
    memcpy(bytes, &probe, 2u);
    return bytes[0] == 0x01u;
}

static inline bool ivp_span_in_bounds(size_t offset, size_t len, size_t total)
{
    return len <= total && offset <= total - len;
}

static inline bool ivp_add_overflow_size(size_t a, size_t b, size_t *out)
{
    if (b > SIZE_MAX - a) return true;
    *out = a + b;
    return false;
}

static inline bool ivp_mul_overflow_size(size_t a, size_t b, size_t *out)
{
    if (a != 0u && b > SIZE_MAX / a) return true;
    *out = a * b;
    return false;
}

/* ── Unaligned raw little-endian scalar loads / stores ──────────────────── */

static inline uint16_t ivp_le_load_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t ivp_le_load_u32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline int32_t ivp_le_load_i32(const uint8_t *p)
{
    return (int32_t)ivp_le_load_u32(p);
}

static inline float ivp_le_load_f32(const uint8_t *p)
{
    uint32_t u = ivp_le_load_u32(p);
    float f = 0.0f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static inline void ivp_le_store_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void ivp_le_store_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline void ivp_le_store_f32(uint8_t *p, float f)
{
    uint32_t u = 0u;
    memcpy(&u, &f, sizeof(u));
    ivp_le_store_u32(p, u);
}

/* ── Cursor-based canonical LE writer / reader ──────────────────────────── */

typedef struct ivp_le_writer {
    uint8_t *buf;
    size_t   cap;
    size_t   pos;
    bool     measure_only;
    bool     failed;
} ivp_le_writer_t;

typedef struct ivp_le_reader {
    const uint8_t *buf;
    size_t         len;
    size_t         pos;
    bool           failed;
} ivp_le_reader_t;

/* Claim the next n bytes and return where to write them.  NULL when there is
 * nothing to write: the writer only measures, or it failed (w->failed). */
static inline uint8_t *ivp_le_claim(ivp_le_writer_t *w, size_t n)
{
    if (w->failed) return NULL;
    if (n > SIZE_MAX - w->pos ||
        (!w->measure_only && !ivp_span_in_bounds(w->pos, n, w->cap))) {
        w->failed = true;
        return NULL;
    }
    uint8_t *dst = w->measure_only ? NULL : w->buf + w->pos;
    w->pos += n;
    return dst;
}

static inline void ivp_le_write_bytes(ivp_le_writer_t *w, const void *src, size_t n)
{
    uint8_t *dst = ivp_le_claim(w, n);
    if (dst && n > 0u) memcpy(dst, src, n);
}

static inline void ivp_le_write_u8(ivp_le_writer_t *w, uint8_t v)
{
    ivp_le_write_bytes(w, &v, 1u);
}

static inline void ivp_le_write_u16(ivp_le_writer_t *w, uint16_t v)
{
    uint8_t b[2];
    ivp_le_store_u16(b, v);
    ivp_le_write_bytes(w, b, 2u);
}

static inline void ivp_le_write_u32(ivp_le_writer_t *w, uint32_t v)
{
    uint8_t b[4];
    ivp_le_store_u32(b, v);
    ivp_le_write_bytes(w, b, 4u);
}

static inline void ivp_le_write_i32(ivp_le_writer_t *w, int32_t v)
{
    ivp_le_write_u32(w, (uint32_t)v);
}

static inline void ivp_le_write_f32(ivp_le_writer_t *w, float f)
{
    uint8_t b[4];
    ivp_le_store_f32(b, f);
    ivp_le_write_bytes(w, b, 4u);
}

static inline void ivp_le_write_f64(ivp_le_writer_t *w, double d)
{
    uint64_t u = 0u;
    memcpy(&u, &d, sizeof(u));
    uint8_t b[8] = {
        (uint8_t)(u & 0xFFu),
        (uint8_t)((u >> 8) & 0xFFu),
        (uint8_t)((u >> 16) & 0xFFu),
        (uint8_t)((u >> 24) & 0xFFu),
        (uint8_t)((u >> 32) & 0xFFu),
        (uint8_t)((u >> 40) & 0xFFu),
        (uint8_t)((u >> 48) & 0xFFu),
        (uint8_t)((u >> 56) & 0xFFu)
    };
    ivp_le_write_bytes(w, b, 8u);
}

static inline size_t ivp_le_reader_remaining(const ivp_le_reader_t *r)
{
    return (r && !r->failed && r->pos <= r->len) ? (r->len - r->pos) : 0u;
}

static inline bool ivp_le_read_bytes(ivp_le_reader_t *r, void *dst, size_t n)
{
    if (r->failed || !ivp_span_in_bounds(r->pos, n, r->len)) {
        r->failed = true;
        return false;
    }
    if (n > 0u) memcpy(dst, r->buf + r->pos, n);
    r->pos += n;
    return true;
}

static inline uint8_t ivp_le_read_u8(ivp_le_reader_t *r)
{
    uint8_t v = 0u;
    ivp_le_read_bytes(r, &v, 1u);
    return v;
}

static inline uint16_t ivp_le_read_u16(ivp_le_reader_t *r)
{
    uint8_t b[2] = { 0u, 0u };
    if (!ivp_le_read_bytes(r, b, 2u)) return 0u;
    return ivp_le_load_u16(b);
}

static inline uint32_t ivp_le_read_u32(ivp_le_reader_t *r)
{
    uint8_t b[4] = { 0u, 0u, 0u, 0u };
    if (!ivp_le_read_bytes(r, b, 4u)) return 0u;
    return ivp_le_load_u32(b);
}

static inline int32_t ivp_le_read_i32(ivp_le_reader_t *r)
{
    return (int32_t)ivp_le_read_u32(r);
}

static inline float ivp_le_read_f32(ivp_le_reader_t *r)
{
    uint8_t b[4] = { 0u, 0u, 0u, 0u };
    if (!ivp_le_read_bytes(r, b, 4u)) return 0.0f;
    return ivp_le_load_f32(b);
}

static inline double ivp_le_read_f64(ivp_le_reader_t *r)
{
    uint8_t b[8] = { 0u };
    if (!ivp_le_read_bytes(r, b, 8u)) return 0.0;
    uint64_t u = (uint64_t)b[0] |
                 ((uint64_t)b[1] << 8) |
                 ((uint64_t)b[2] << 16) |
                 ((uint64_t)b[3] << 24) |
                 ((uint64_t)b[4] << 32) |
                 ((uint64_t)b[5] << 40) |
                 ((uint64_t)b[6] << 48) |
                 ((uint64_t)b[7] << 56);
    double d = 0.0;
    memcpy(&d, &u, sizeof(d));
    return d;
}

#endif /* IVP_LE_STREAM_H */
