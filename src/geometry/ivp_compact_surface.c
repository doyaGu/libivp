/* ivp_compact_surface.c — Compact surface functions */

#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/base/ivp_allocator.h>
#include <ivp/geometry/ivp_compact_edge.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/geometry/ivp_compact_ledge_geom.h>
#include <ivp/base/ivp_assert.h>
#include <ivp/base/ivp_message.h>
#include "geometry/ivp_compact_surface_internal.h"
#include "math/ivp_finite.h"
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

const ivp_compact_ledge_t *ivp_surface_get_single_convex(
    const ivp_compact_surface_t *s)
{
    const ivp_compact_ledgetree_node_t *root = ivp_surface_get_ledgetree_root(s);
    if (ivp_ledgetree_is_terminal(root)) {
        return ivp_ledgetree_get_compact_ledge(root);
    }
    return NULL;
}

void ivp_compact_surface_free(const ivp_allocator_t *alloc,
                               ivp_compact_surface_t *s)
{
    if (s) {
        if (!alloc) alloc = ivp_default_allocator();
        ivp_free_aligned(alloc, s);
    }
}

static void cs_grow_extent(size_t *extent, const ivp_compact_surface_t *surf,
                           const void *part, size_t bytes)
{
    const size_t end = (size_t)((const char *)part - (const char *)surf) + bytes;
    if (end > *extent) *extent = end;
}

static void cs_measure_ledge(const ivp_compact_surface_t *surf,
                             const ivp_compact_ledge_t *ledge, size_t *extent)
{
    cs_grow_extent(extent, surf, ledge, (size_t)ivp_ledge_get_size(ledge));
    /* merged points lie outside the ledge */
    const ivp_compact_triangle_t *tri = ivp_ledge_get_first_triangle(ledge);
    for (int t = 0; t < ivp_ledge_get_n_triangles(ledge); ++t) {
        for (int e = 0; e < 3; ++e) {
            cs_grow_extent(extent, surf, ivp_edge_get_start_point(&tri[t].edges[e], ledge),
                           sizeof(ivp_compact_poly_point_t));
        }
    }
}

static void cs_measure_tree(const ivp_compact_surface_t *surf,
                            const ivp_compact_ledgetree_node_t *node, size_t *extent)
{
    for (;;) {
        cs_grow_extent(extent, surf, node, sizeof(*node));
        if (ivp_ledgetree_is_terminal(node)) {
            cs_measure_ledge(surf, ivp_ledgetree_get_compact_ledge(node), extent);
            return;
        }
        const ivp_compact_ledge_t *hull = ivp_ledgetree_get_compact_hull(node);
        if (hull) cs_measure_ledge(surf, hull, extent);
        cs_measure_tree(surf, ivp_ledgetree_left_son(node), extent);
        node = ivp_ledgetree_right_son(node);
    }
}

size_t ivp_compact_surface_extent(const ivp_compact_surface_t *surf)
{
    size_t extent = sizeof(*surf);
    cs_measure_tree(surf, ivp_surface_get_ledgetree_root(surf), &extent);
    extent = (extent + 15u) & ~(size_t)15u;
    const int stored = ivp_surface_get_byte_size(surf);
    return stored > 0 && (size_t)stored > extent ? (size_t)stored : extent;
}

/* ── Endian conversion ─────────────────────────────────────────────────── */

static void bs32(void *p)
{
    uint32_t v;
    memcpy(&v, p, 4);
    v = ((v & 0x000000FFu) << 24) | ((v & 0x0000FF00u) << 8) |
        ((v & 0x00FF0000u) >> 8) | ((v & 0xFF000000u) >> 24);
    memcpy(p, &v, 4);
}

static void bs16(void *p)
{
    uint16_t v;
    memcpy(&v, p, 2);
    v = (uint16_t)((v << 8) | (v >> 8));
    memcpy(p, &v, 2);
}

typedef struct bs_points {
    const ivp_allocator_t *alloc;
    ivp_compact_poly_point_t **pts;
    int n;
    int cap;
    bool fail;
} bs_points_t;

static void bs_add_point(bs_points_t *l, ivp_compact_poly_point_t *p)
{
    if (l->fail) return;
    if (l->n >= l->cap) {
        int nc = l->cap ? l->cap * 2 : 64;
        ivp_compact_poly_point_t **np = (ivp_compact_poly_point_t **)ivp_alloc(
            l->alloc, (size_t)nc * sizeof(*np));
        if (!np) {
            l->fail = true;
            return;
        }
        if (l->pts) {
            memcpy(np, l->pts, (size_t)l->n * sizeof(*np));
            ivp_free(l->alloc, l->pts, (size_t)l->cap * sizeof(*np));
        }
        l->pts = np;
        l->cap = nc;
    }
    l->pts[l->n++] = p;
}

static void bs_ledge(ivp_compact_ledge_t *l, bool foreign, bs_points_t *pts)
{
    if (foreign) {
        bs32(&l->c_point_offset);
        bs32(&l->node_or_client);
        bs32(&l->flags_and_size);
        bs16(&l->n_triangles);
        bs16(&l->reserved);
    }
    int n_tri = l->n_triangles;
    ivp_compact_poly_point_t *pa = (ivp_compact_poly_point_t *)((char *)l + l->c_point_offset);
    ivp_compact_triangle_t *tri = (ivp_compact_triangle_t *)(l + 1);
    for (int t = 0; t < n_tri; t++, tri++) {
        if (foreign) {
            bs32(&tri->packed);
            for (int e = 0; e < 3; e++) bs32(&tri->edges[e].packed);
        }
        for (int e = 0; e < 3; e++) {
            bs_add_point(pts, &pa[ivp_edge_get_start_point_index(&tri->edges[e])]);
        }
        if (!foreign) {
            bs32(&tri->packed);
            for (int e = 0; e < 3; e++) bs32(&tri->edges[e].packed);
        }
    }
    if (!foreign) {
        bs32(&l->c_point_offset);
        bs32(&l->node_or_client);
        bs32(&l->flags_and_size);
        bs16(&l->n_triangles);
        bs16(&l->reserved);
    }
}

static void bs_node(ivp_compact_ledgetree_node_t *n, bool foreign, bs_points_t *pts, int depth)
{
    if (depth > 1024) return;
    if (foreign) {
        bs32(&n->offset_right_node);
        bs32(&n->offset_compact_ledge);
        for (int i = 0; i < 3; i++) bs32(&n->center[i]);
        bs32(&n->radius);
    }
    int32_t right = n->offset_right_node;
    int32_t offl = n->offset_compact_ledge;
    if (!foreign) {
        bs32(&n->offset_right_node);
        bs32(&n->offset_compact_ledge);
        for (int i = 0; i < 3; i++) bs32(&n->center[i]);
        bs32(&n->radius);
    }
    if (offl != 0) bs_ledge((ivp_compact_ledge_t *)((char *)n + offl), foreign, pts);
    if (right != 0) {
        /* IVP_Compact_Ledgetree_Node::byte_swap_all (ivp_compact_ledge.cxx:295-300) */
        ivp_compact_ledgetree_node_t *l = n + 1;
        IVP_ASSERT(l);
        bs_node(l, foreign, pts, depth + 1);
        ivp_compact_ledgetree_node_t *r = (ivp_compact_ledgetree_node_t *)((char *)n + right);
        IVP_ASSERT(r);
        bs_node(r, foreign, pts, depth + 1);
    }
}

static int bs_cmp_ptr(const void *a, const void *b)
{
    uintptr_t pa = (uintptr_t)*(ivp_compact_poly_point_t *const *)a;
    uintptr_t pb = (uintptr_t)*(ivp_compact_poly_point_t *const *)b;
    return (pa > pb) - (pa < pb);
}

static void bs_header(ivp_compact_surface_t *s)
{
    for (int i = 0; i < 3; i++) {
        bs32(&s->mass_center[i]);
        bs32(&s->rotation_inertia[i]);
    }
    bs32(&s->upper_limit_radius);
    bs32(&s->size_and_deviation);
    bs32(&s->offset_ledgetree_root);
    for (int i = 0; i < 3; i++) bs32(&s->_pad[4 * i]);
}

bool ivp_compact_surface_byte_swap_all(ivp_compact_surface_t *s, bool data_is_foreign)
{
    if (!s) return false;
    if (data_is_foreign) bs_header(s);
    int32_t root_off = s->offset_ledgetree_root;
    if (!data_is_foreign) bs_header(s);

    bs_points_t pts;
    memset(&pts, 0, sizeof(pts));
    pts.alloc = ivp_default_allocator();
    bs_node((ivp_compact_ledgetree_node_t *)((char *)s + root_off), data_is_foreign, &pts, 0);

    if (pts.n > 1) qsort(pts.pts, (size_t)pts.n, sizeof(*pts.pts), bs_cmp_ptr);
    int n_unique = 0; /* swapped_points.len() of the reference */
    for (int i = 0; i < pts.n; i++) {
        if (i > 0 && pts.pts[i] == pts.pts[i - 1]) continue;
        for (int k = 0; k < 3; k++) bs32(&pts.pts[i]->k[k]);
        bs32(&pts.pts[i]->hesse_val);
        n_unique++;
    }
    IVP_IF(1) { ivp_message("Found %d unique points\n", n_unique); }
    if (pts.pts) ivp_free(pts.alloc, pts.pts, (size_t)pts.cap * sizeof(*pts.pts));
    return !pts.fail;
}

/* ── Canonical little-endian codec & untrusted validator (.ivpasset) ────── */

#define CS_ASSET_MAX_SURFACE_BYTES (16u * 1024u * 1024u)

typedef struct cs_raw_visit {
    uint8_t *meta_bits;  /* 1 bit per 4-byte word owned by header/nodes/ledges/tris */
    uint8_t *point_bits; /* 1 bit per 4-byte word used by poly_points (may be shared) */
} cs_raw_visit_t;

static bool cs_mark_meta_span(cs_raw_visit_t *v, size_t off, size_t len)
{
    const size_t w0 = off >> 2;
    const size_t w1 = (off + len + 3u) >> 2;
    for (size_t w = w0; w < w1; ++w) {
        const uint8_t mask = (uint8_t)(1u << (w & 7u));
        if ((v->meta_bits[w >> 3] & mask) != 0u ||
            (v->point_bits[w >> 3] & mask) != 0u) {
            return false;
        }
        v->meta_bits[w >> 3] |= mask;
    }
    return true;
}

static bool cs_mark_point_span(cs_raw_visit_t *v, size_t off, size_t len)
{
    const size_t w0 = off >> 2;
    const size_t w1 = (off + len + 3u) >> 2;
    for (size_t w = w0; w < w1; ++w) {
        const uint8_t mask = (uint8_t)(1u << (w & 7u));
        if ((v->meta_bits[w >> 3] & mask) != 0u) return false;
        v->point_bits[w >> 3] |= mask;
    }
    return true;
}

static bool cs_validate_raw_le_ledge(const uint8_t *raw, size_t surf_bytes,
                                     size_t loff, cs_raw_visit_t *visit)
{
    if ((loff & 15u) != 0u ||
        loff < sizeof(ivp_compact_surface_t) ||
        !ivp_span_in_bounds(loff, sizeof(ivp_compact_ledge_t), surf_bytes)) {
        return false;
    }
    const int32_t c_point_off = ivp_le_load_i32(raw + loff + offsetof(ivp_compact_ledge_t, c_point_offset));
    const uint16_t n_tri_u = ivp_le_load_u16(raw + loff + offsetof(ivp_compact_ledge_t, n_triangles));
    if (n_tri_u == 0u || n_tri_u > (1u << 12)) return false;

    const size_t tris_bytes = (size_t)n_tri_u * sizeof(ivp_compact_triangle_t);
    size_t ledge_total = 0u;
    if (ivp_add_overflow_size(sizeof(ivp_compact_ledge_t), tris_bytes, &ledge_total) ||
        !ivp_span_in_bounds(loff, ledge_total, surf_bytes) ||
        !cs_mark_meta_span(visit, loff, ledge_total)) {
        return false;
    }

    const int64_t pts_off_s = (int64_t)loff + (int64_t)c_point_off;
    if (pts_off_s < (int64_t)sizeof(ivp_compact_surface_t) ||
        pts_off_s >= (int64_t)surf_bytes ||
        ((size_t)pts_off_s & 15u) != 0u) {
        return false;
    }
    const size_t pts_off = (size_t)pts_off_s;
    const size_t max_pts = (surf_bytes - pts_off) / sizeof(ivp_compact_poly_point_t);

    const size_t tri_base = loff + sizeof(ivp_compact_ledge_t);
    uint32_t max_pidx = 0u;
    for (uint32_t t = 0u; t < (uint32_t)n_tri_u; ++t) {
        const size_t toff = tri_base + (size_t)t * sizeof(ivp_compact_triangle_t);
        for (uint32_t e = 0u; e < 3u; ++e) {
            const size_t eoff = toff + offsetof(ivp_compact_triangle_t, edges) +
                                (size_t)e * sizeof(ivp_compact_edge_t);
            const uint32_t packed = ivp_le_load_u32(raw + eoff);
            const uint32_t pidx = packed & 0xFFFFu;
            if ((size_t)pidx >= max_pts) return false;
            if (pidx > max_pidx) max_pidx = pidx;
        }
    }
    return cs_mark_point_span(visit, pts_off,
                              ((size_t)max_pidx + 1u) * sizeof(ivp_compact_poly_point_t));
}

static bool cs_validate_raw_le_node(const uint8_t *raw,
                                    size_t surf_bytes,
                                    size_t noff,
                                    int depth,
                                    int *nodes_left,
                                    cs_raw_visit_t *visit)
{
    if (depth > 256 || --(*nodes_left) < 0) return false;
    if ((noff & 3u) != 0u ||
        noff < sizeof(ivp_compact_surface_t) ||
        !ivp_span_in_bounds(noff, sizeof(ivp_compact_ledgetree_node_t), surf_bytes) ||
        !cs_mark_meta_span(visit, noff, sizeof(ivp_compact_ledgetree_node_t))) {
        return false;
    }
    const int32_t right_off = ivp_le_load_i32(raw + noff + offsetof(ivp_compact_ledgetree_node_t, offset_right_node));
    const int32_t ledge_off = ivp_le_load_i32(raw + noff + offsetof(ivp_compact_ledgetree_node_t, offset_compact_ledge));

    if (ledge_off != 0) {
        const int64_t abs_ledge = (int64_t)noff + (int64_t)ledge_off;
        if (abs_ledge < (int64_t)sizeof(ivp_compact_surface_t) ||
            abs_ledge >= (int64_t)surf_bytes) {
            return false;
        }
        if (!cs_validate_raw_le_ledge(raw, surf_bytes, (size_t)abs_ledge, visit)) return false;
    }
    if (right_off != 0) {
        if (right_off <= (int32_t)sizeof(ivp_compact_ledgetree_node_t)) return false;
        const size_t left_abs = noff + sizeof(ivp_compact_ledgetree_node_t);
        const int64_t right_abs = (int64_t)noff + (int64_t)right_off;
        if (right_abs < (int64_t)sizeof(ivp_compact_surface_t) ||
            right_abs >= (int64_t)surf_bytes) {
            return false;
        }
        if (!cs_validate_raw_le_node(raw, surf_bytes, left_abs, depth + 1, nodes_left, visit)) return false;
        if (!cs_validate_raw_le_node(raw, surf_bytes, (size_t)right_abs, depth + 1, nodes_left, visit)) return false;
    } else if (ledge_off == 0) {
        return false;
    }
    return true;
}

static bool cs_validate_raw_le_before_swap(const uint8_t *raw, size_t surf_bytes,
                                           const ivp_allocator_t *alloc)
{
    if (!raw || surf_bytes < sizeof(ivp_compact_surface_t) + sizeof(ivp_compact_ledgetree_node_t) ||
        surf_bytes > CS_ASSET_MAX_SURFACE_BYTES || (surf_bytes & 3u) != 0u) {
        return false;
    }
    const uint32_t size_and_dev = ivp_le_load_u32(raw + offsetof(ivp_compact_surface_t, size_and_deviation));
    const int32_t declared = ((int32_t)size_and_dev) >> 8;
    if (declared <= 0 || (size_t)declared != surf_bytes) return false;
    const int32_t root_off = ivp_le_load_i32(raw + offsetof(ivp_compact_surface_t, offset_ledgetree_root));
    if (root_off < (int32_t)sizeof(ivp_compact_surface_t) ||
        !ivp_span_in_bounds((size_t)root_off, sizeof(ivp_compact_ledgetree_node_t), surf_bytes)) {
        return false;
    }

    const size_t bm_bytes = ((surf_bytes >> 2) + 7u) >> 3;
    uint8_t stack_buf[512];
    uint8_t *heap_buf = NULL;
    cs_raw_visit_t visit;
    if (bm_bytes * 2u <= sizeof(stack_buf)) {
        memset(stack_buf, 0, bm_bytes * 2u);
        visit.meta_bits = stack_buf;
        visit.point_bits = stack_buf + bm_bytes;
    } else {
        heap_buf = (uint8_t *)ivp_alloc(alloc, bm_bytes * 2u);
        if (!heap_buf) return false;
        memset(heap_buf, 0, bm_bytes * 2u);
        visit.meta_bits = heap_buf;
        visit.point_bits = heap_buf + bm_bytes;
    }
    int nodes_left = (int)(surf_bytes / sizeof(ivp_compact_ledgetree_node_t));
    const bool ok = cs_mark_meta_span(&visit, 0u, sizeof(ivp_compact_surface_t)) &&
                    cs_validate_raw_le_node(raw, surf_bytes, (size_t)root_off, 0,
                                            &nodes_left, &visit);
    if (heap_buf) ivp_free(alloc, heap_buf, bm_bytes * 2u);
    return ok;
}

/* The queries walk ledge trees with stacks of 64 (ivp_controller_raycast.c)
 * and 128 entries and skip what does not fit. */
#define CS_ASSET_MAX_TREE_DEPTH 63

static bool cs_check_node_extras(const ivp_compact_ledgetree_node_t *n, int depth)
{
    if (depth > CS_ASSET_MAX_TREE_DEPTH) return false;
    for (int i = 0; i < 3; ++i) {
        if (!ivp_is_finite_double((double)n->center[i])) return false;
    }
    if (!ivp_ledgetree_is_terminal(n)) {
        const ivp_compact_ledge_t *hull = ivp_ledgetree_get_compact_hull(n);
        if (hull) {
            const ivp_compact_ledgetree_node_t *back =
                (const ivp_compact_ledgetree_node_t *)((const char *)hull + hull->node_or_client);
            if (back != n) return false;
        }
        if (!cs_check_node_extras(ivp_ledgetree_left_son(n), depth + 1)) return false;
        if (!cs_check_node_extras(ivp_ledgetree_right_son(n), depth + 1)) return false;
    }
    return true;
}

bool ivp_compact_surface_write_le(const ivp_compact_surface_t *surf,
                                  size_t surf_bytes,
                                  ivp_le_writer_t *w)
{
    if (!surf || !w ||
        surf_bytes < sizeof(ivp_compact_surface_t) ||
        surf_bytes > CS_ASSET_MAX_SURFACE_BYTES ||
        (surf_bytes & 3u) != 0u) {
        return false;
    }
    if (!w->measure_only && ivp_host_is_big_endian()) {
        const ivp_allocator_t *alloc = ivp_default_allocator();
        ivp_compact_surface_t *tmp =
            (ivp_compact_surface_t *)ivp_alloc_aligned(alloc, surf_bytes, 16u);
        if (!tmp) return false;
        memcpy(tmp, surf, surf_bytes);
        const bool swapped = ivp_compact_surface_byte_swap_all(tmp, false);
        if (swapped) ivp_le_write_bytes(w, tmp, surf_bytes);
        ivp_free_aligned(alloc, tmp);
        return swapped && !w->failed;
    }
    ivp_le_write_bytes(w, surf, surf_bytes);
    return !w->failed;
}

ivp_compact_surface_t *ivp_compact_surface_read_le(const uint8_t *raw_le,
                                                   size_t surf_bytes,
                                                   const ivp_allocator_t *alloc)
{
    if (!raw_le ||
        surf_bytes < sizeof(ivp_compact_surface_t) + sizeof(ivp_compact_ledgetree_node_t) ||
        surf_bytes > CS_ASSET_MAX_SURFACE_BYTES ||
        (surf_bytes & 3u) != 0u) {
        return NULL;
    }
    if (!alloc) alloc = ivp_default_allocator();

    /* Validate raw little-endian offsets and span disjointness BEFORE
     * copying or byte-swapping on all hosts (prevents aliased/DAG nodes and
     * shared ledges, which would double-swap out of bounds on big-endian). */
    if (!cs_validate_raw_le_before_swap(raw_le, surf_bytes, alloc)) return NULL;

    ivp_compact_surface_t *surf =
        (ivp_compact_surface_t *)ivp_alloc_aligned(alloc, surf_bytes, 16u);
    if (!surf) return NULL;
    memcpy(surf, raw_le, surf_bytes);

    if (ivp_host_is_big_endian()) {
        if (!ivp_compact_surface_byte_swap_all(surf, true)) {
            ivp_compact_surface_free(alloc, surf);
            return NULL;
        }
    }

    if (ivp_surface_get_byte_size(surf) != (int)surf_bytes ||
        !ivp_compact_surface_check(surf, surf_bytes) ||
        !cs_check_node_extras(ivp_surface_get_ledgetree_root(surf), 0)) {
        ivp_compact_surface_free(alloc, surf);
        return NULL;
    }
    return surf;
}
