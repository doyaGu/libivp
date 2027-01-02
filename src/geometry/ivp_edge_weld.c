/* ivp_edge_weld.c -- Pre-baked Internal Edge Voronoi Welding
 *
 * Handles both:
 *   1. Static triangle meshes (2-triangle flat compact ledges sharing edges).
 *   2. Compound convex surfaces (e.g. abutting greedy-meshed voxel boxes)
 *      with fully or partially occluded opposing internal walls and collinear
 *      seam edges.
 */
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/geometry/ivp_ledgetree.h>
#include <ivp/base/ivp_assert.h>

#include "base/ivp_le_stream.h"
#include "geometry/ivp_compact_surface_internal.h"
#include "geometry/ivp_edge_weld_internal.h"
#include "math/ivp_finite.h"
#include "math/ivp_vec3d_internal.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define EW_MAX_RECORDS (1u << 22)

struct ivp_edge_weld {
    const ivp_compact_surface_t *surface;
    size_t                       surface_bytes;
    ivp_welded_edge_record_t    *edges;
    uint32_t                     edge_count;
    ivp_welded_vertex_record_t  *vertices;
    uint32_t                     vertex_count;
    ivp_welded_face_record_t    *faces;
    uint32_t                     face_count;
};

/* Build a deterministic orthonormal tangent basis (u, v) for unit normal n. */
static bool ew_build_plane_basis(const double n[3], double u[3], double v[3])
{
    if (fabs(n[0]) < 0.8) {
        const double ref[3] = { 1.0, 0.0, 0.0 };
        ivp_v3d_cross(n, ref, u);
    } else {
        const double ref[3] = { 0.0, 1.0, 0.0 };
        ivp_v3d_cross(n, ref, u);
    }
    if (!ivp_v3d_norm(u)) return false;
    ivp_v3d_cross(n, u, v);
    return true;
}

/* Outward unit normal of an IVP compact triangle:
 * IVP's lvp_set_vert_to_area_fff(p0, p2, p1) computes (p1 - p0) x (p2 - p0),
 * which points strictly outward (standard right-handed CCW). */
static bool ew_tri_outward_normal(const ivp_compact_ledge_t *ledge,
                                  const ivp_compact_triangle_t *tri,
                                  double out_n[3],
                                  double out_p[3][3],
                                  double *out_area)
{
    const ivp_compact_poly_point_t *q0 = ivp_edge_get_start_point(&tri->edges[0], ledge);
    const ivp_compact_poly_point_t *q1 = ivp_edge_get_start_point(&tri->edges[1], ledge);
    const ivp_compact_poly_point_t *q2 = ivp_edge_get_start_point(&tri->edges[2], ledge);
    for (int k = 0; k < 3; ++k) {
        out_p[0][k] = (double)q0->k[k];
        out_p[1][k] = (double)q1->k[k];
        out_p[2][k] = (double)q2->k[k];
    }
    const double e1[3] = { out_p[1][0] - out_p[0][0], out_p[1][1] - out_p[0][1], out_p[1][2] - out_p[0][2] };
    const double e2[3] = { out_p[2][0] - out_p[0][0], out_p[2][1] - out_p[0][1], out_p[2][2] - out_p[0][2] };
    ivp_v3d_cross(e1, e2, out_n);
    const double l2 = ivp_v3d_dot(out_n, out_n);
    if (!(l2 > 1.0e-20) || !ivp_is_finite_double(l2)) return false;
    const double len = sqrt(l2);
    out_n[0] /= len;
    out_n[1] /= len;
    out_n[2] /= len;
    if (out_area) *out_area = 0.5 * len;
    return true;
}

/* ── Temporary builder tables ───────────────────────────────────────────── */

typedef struct ew_tri_entry {
    const ivp_compact_ledge_t    *ledge;
    const ivp_compact_triangle_t *tri;
    uint32_t                      ledge_id;
    uint32_t                      ledge_first;   /* first triangle of its ledge */
    uint32_t                      first_edge;    /* its edges in the edge table */
    uint32_t                      n_edges;
    uint32_t                      tri_count_of_ledge;
    uint32_t                      tri_offset;
    double                        p[3][3];
    double                        n[3];
    double                        u[3];
    double                        v[3];
    double                        plane_d;
    double                        area;
    double                        bmin[3];
    double                        bmax[3];
    double                        occ_area;
    double                        occ_u_min;
    double                        occ_u_max;
    double                        occ_v_min;
    double                        occ_v_max;
    bool                          is_primary;
    bool                          is_two_tri_back;
    bool                          is_fully_internal;
    bool                          is_partially_internal;
    uint32_t                      cand_count;
    double                        cand_n[4][3];
    double                        cand_d[4];
} ew_tri_entry_t;

typedef struct ew_edge_entry {
    uint32_t tri_idx;
    uint32_t local_edge;
    uint32_t edge_offset;
    uint32_t ledge_id;
    double   a[3];
    double   b[3];
    double   dir[3];
    double   len;
    double   bmin[3];
    double   bmax[3];
} ew_edge_entry_t;

typedef struct ew_ledge_list {
    const ivp_allocator_t      *alloc;
    const ivp_compact_ledge_t **items;
    uint32_t                    count;
    uint32_t                    cap;
    bool                        oom;
} ew_ledge_list_t;

static void ew_collect_ledges_rec(const ivp_compact_ledgetree_node_t *node,
                                  ew_ledge_list_t *list)
{
    if (!node || list->oom) return;
    if (ivp_ledgetree_is_terminal(node)) {
        const ivp_compact_ledge_t *l = ivp_ledgetree_get_compact_ledge(node);
        if (list->count == list->cap) {
            uint32_t ncap = list->cap ? list->cap * 2u : 32u;
            const ivp_compact_ledge_t **arr = (const ivp_compact_ledge_t **)ivp_realloc(
                list->alloc, list->items,
                (size_t)list->cap * sizeof(*arr),
                (size_t)ncap * sizeof(*arr));
            if (!arr) {
                list->oom = true;
                return;
            }
            list->items = arr;
            list->cap = ncap;
        }
        list->items[list->count++] = l;
        return;
    }
    ew_collect_ledges_rec(ivp_ledgetree_left_son(node), list);
    ew_collect_ledges_rec(ivp_ledgetree_right_son(node), list);
}

static bool ew_aabb_overlap(const double amin[3], const double amax[3],
                            const double bmin[3], const double bmax[3],
                            double eps)
{
    return amin[0] <= bmax[0] + eps && amax[0] + eps >= bmin[0] &&
           amin[1] <= bmax[1] + eps && amax[1] + eps >= bmin[1] &&
           amin[2] <= bmax[2] + eps && amax[2] + eps >= bmin[2];
}

/* ── Finding triangles near a place ─────────────────────────────────────── */

/* A median tree over the boxes of the triangles. What it finds comes in the order of
 * the triangle table, so the result of the build does not depend on the tree. */
typedef struct ew_near_item {
    uint32_t key;
    uint32_t tri;
} ew_near_item_t;

typedef struct ew_near_node {
    double bmin[3];
    double bmax[3];
} ew_near_node_t;

typedef struct ew_near {
    const ew_tri_entry_t *tris;
    uint32_t              count;
    uint32_t              leaves;   /* power of two; node 1 is the root */
    ew_near_item_t       *items;
    ew_near_node_t       *nodes;
    uint32_t             *hits;     /* three lists of `count` */
} ew_near_t;

enum { EW_NEAR_FACES, EW_NEAR_POINT, EW_NEAR_SAMPLE, EW_NEAR_LISTS };
#define EW_NEAR_LEAF 4u
#define EW_NEAR_MARGIN 2.0e-3   /* more than every tolerance of the exact tests */

static int ew_cmp_near_item(const void *a, const void *b)
{
    const ew_near_item_t *ia = (const ew_near_item_t *)a, *ib = (const ew_near_item_t *)b;
    if (ia->key != ib->key) return ia->key < ib->key ? -1 : 1;
    return (ia->tri > ib->tri) - (ia->tri < ib->tri);
}

static int ew_cmp_u32(const void *a, const void *b)
{
    const uint32_t ua = *(const uint32_t *)a, ub = *(const uint32_t *)b;
    return (ua > ub) - (ua < ub);
}

static uint32_t ew_spread_bits(uint32_t v)   /* of 10 */
{
    v = (v | (v << 16)) & 0x030000FFu;
    v = (v | (v << 8)) & 0x0300F00Fu;
    v = (v | (v << 4)) & 0x030C30C3u;
    return (v | (v << 2)) & 0x09249249u;
}

static void ew_near_destroy(ew_near_t *near, const ivp_allocator_t *alloc)
{
    if (near->items) ivp_free(alloc, near->items, (size_t)near->count * sizeof(*near->items));
    if (near->nodes) ivp_free(alloc, near->nodes, (size_t)near->leaves * 2u * sizeof(*near->nodes));
    if (near->hits) {
        ivp_free(alloc, near->hits, (size_t)near->count * (size_t)EW_NEAR_LISTS * sizeof(*near->hits));
    }
    memset(near, 0, sizeof(*near));
}

static bool ew_near_build(ew_near_t *near, const ew_tri_entry_t *tris, uint32_t count,
                          const ivp_allocator_t *alloc)
{
    memset(near, 0, sizeof(*near));
    near->tris = tris;
    near->count = count;
    near->leaves = 1u;
    while ((uint64_t)near->leaves * EW_NEAR_LEAF < count) near->leaves *= 2u;
    near->items = (ew_near_item_t *)ivp_alloc(alloc, (size_t)count * sizeof(*near->items));
    near->nodes = (ew_near_node_t *)ivp_alloc(alloc, (size_t)near->leaves * 2u * sizeof(*near->nodes));
    near->hits = (uint32_t *)ivp_alloc(alloc, (size_t)count * (size_t)EW_NEAR_LISTS * sizeof(*near->hits));
    if (!near->items || !near->nodes || !near->hits) {
        ew_near_destroy(near, alloc);
        return false;
    }

    double lo[3] = { 1.0e300, 1.0e300, 1.0e300 }, hi[3] = { -1.0e300, -1.0e300, -1.0e300 };
    for (uint32_t i = 0u; i < count; ++i) {
        for (int c = 0; c < 3; ++c) {
            if (tris[i].bmin[c] < lo[c]) lo[c] = tris[i].bmin[c];
            if (tris[i].bmax[c] > hi[c]) hi[c] = tris[i].bmax[c];
        }
    }
    for (uint32_t i = 0u; i < count; ++i) {
        uint32_t key = 0u;
        for (int c = 0; c < 3; ++c) {
            const double size = hi[c] - lo[c];
            double at = (size > 0.0 && ivp_is_finite_double(size))
                            ? (0.5 * (tris[i].bmin[c] + tris[i].bmax[c]) - lo[c]) / size
                            : 0.0;
            if (!ivp_is_finite_double(at) || at < 0.0) at = 0.0;
            else if (at > 1.0) at = 1.0;
            key |= ew_spread_bits((uint32_t)(at * 1023.0)) << c;
        }
        near->items[i].key = key;
        near->items[i].tri = i;
    }
    qsort(near->items, (size_t)count, sizeof(*near->items), ew_cmp_near_item);

    for (uint32_t n = 2u * near->leaves; n-- > 1u;) {
        ew_near_node_t *node = &near->nodes[n];
        for (int c = 0; c < 3; ++c) {
            node->bmin[c] = 1.0e300;
            node->bmax[c] = -1.0e300;
        }
        const uint32_t first = n >= near->leaves ? (n - near->leaves) * EW_NEAR_LEAF : 0u;
        for (uint32_t k = 0u; k < (n >= near->leaves ? EW_NEAR_LEAF : 2u); ++k) {
            const double *bmin, *bmax;
            if (n < near->leaves) {
                bmin = near->nodes[2u * n + k].bmin;
                bmax = near->nodes[2u * n + k].bmax;
            } else if (first + k < count) {
                bmin = tris[near->items[first + k].tri].bmin;
                bmax = tris[near->items[first + k].tri].bmax;
            } else {
                break;
            }
            for (int c = 0; c < 3; ++c) {
                if (bmin[c] < node->bmin[c]) node->bmin[c] = bmin[c];
                if (bmax[c] > node->bmax[c]) node->bmax[c] = bmax[c];
            }
        }
    }
    return true;
}

/* The triangles whose boxes touch the given one, ascending. Each `list` keeps its
 * result until it is used again. */
static const uint32_t *ew_near_find(const ew_near_t *near, int list, const double bmin[3],
                                    const double bmax[3], uint32_t *out_count)
{
    uint32_t *out = near->hits + (size_t)list * near->count;
    uint32_t stack[64], top = 0u, n = 0u;
    stack[top++] = 1u;
    while (top > 0u) {
        const uint32_t at = stack[--top];
        const ew_near_node_t *node = &near->nodes[at];
        if (!ew_aabb_overlap(node->bmin, node->bmax, bmin, bmax, EW_NEAR_MARGIN)) continue;
        if (at < near->leaves) {
            stack[top++] = 2u * at;
            stack[top++] = 2u * at + 1u;
            continue;
        }
        const uint32_t first = (at - near->leaves) * EW_NEAR_LEAF;
        for (uint32_t k = first; k < first + EW_NEAR_LEAF && k < near->count; ++k) {
            const ew_tri_entry_t *t = &near->tris[near->items[k].tri];
            if (ew_aabb_overlap(t->bmin, t->bmax, bmin, bmax, EW_NEAR_MARGIN)) out[n++] = near->items[k].tri;
        }
    }
    qsort(out, (size_t)n, sizeof(*out), ew_cmp_u32);
    *out_count = n;
    return out;
}

/* Exact 2D polygon clip (Sutherland-Hodgman) of coplanar triangle `ta` against
 * opposing triangle `tb` in `ta`'s (u, v) tangent plane.
 * Returns true if strict positive overlap area exists, outputting exact area
 * and 2D (u, v) bounds of the intersection patch. */
static bool ew_coplanar_tris_overlap_stats(const ew_tri_entry_t *ta,
                                           const ew_tri_entry_t *tb,
                                           double *out_area,
                                           double out_uv_min[2],
                                           double out_uv_max[2])
{
    if (!ew_aabb_overlap(ta->bmin, ta->bmax, tb->bmin, tb->bmax, 1.0e-3)) return false;

    double poly[8][2];
    double clip[3][2];
    for (int i = 0; i < 3; ++i) {
        poly[i][0] = ivp_v3d_dot(ta->p[i], ta->u);
        poly[i][1] = ivp_v3d_dot(ta->p[i], ta->v);
        clip[i][0] = ivp_v3d_dot(tb->p[i], ta->u);
        clip[i][1] = ivp_v3d_dot(tb->p[i], ta->v);
    }

    /* Orient clip triangle CCW in (u, v) */
    const double ca2 = (clip[1][0] - clip[0][0]) * (clip[2][1] - clip[0][1]) -
                       (clip[1][1] - clip[0][1]) * (clip[2][0] - clip[0][0]);
    if (fabs(ca2) <= 1.0e-12) return false;
    if (ca2 < 0.0) {
        double tx = clip[1][0], ty = clip[1][1];
        clip[1][0] = clip[2][0]; clip[1][1] = clip[2][1];
        clip[2][0] = tx;         clip[2][1] = ty;
    }

    int n = 3;
    double tmp[8][2];
    for (int e = 0; e < 3 && n >= 3; ++e) {
        const double ax = clip[e][0], ay = clip[e][1];
        const double bx = clip[(e + 1) % 3][0], by = clip[(e + 1) % 3][1];
        const double ex = bx - ax, ey = by - ay;
        int out_n = 0;
        for (int i = 0; i < n; ++i) {
            const double *p0 = poly[i];
            const double *p1 = poly[(i + 1) % n];
            const double d0 = ex * (p0[1] - ay) - ey * (p0[0] - ax);
            const double d1 = ex * (p1[1] - ay) - ey * (p1[0] - ax);
            const bool in0 = (d0 >= -1.0e-9);
            const bool in1 = (d1 >= -1.0e-9);
            if (in0 && out_n < 8) {
                tmp[out_n][0] = p0[0];
                tmp[out_n][1] = p0[1];
                out_n++;
            }
            if (in0 != in1 && out_n < 8) {
                const double denom = d0 - d1;
                const double t = fabs(denom) > 1.0e-15 ? (d0 / denom) : 0.5;
                tmp[out_n][0] = p0[0] + t * (p1[0] - p0[0]);
                tmp[out_n][1] = p0[1] + t * (p1[1] - p0[1]);
                out_n++;
            }
        }
        n = out_n;
        for (int i = 0; i < n; ++i) {
            poly[i][0] = tmp[i][0];
            poly[i][1] = tmp[i][1];
        }
    }
    if (n < 3) return false;

    double area2 = 0.0;
    double umin = poly[0][0], umax = poly[0][0];
    double vmin = poly[0][1], vmax = poly[0][1];
    for (int i = 0; i < n; ++i) {
        const int j = (i + 1) % n;
        area2 += poly[i][0] * poly[j][1] - poly[j][0] * poly[i][1];
        if (poly[i][0] < umin) umin = poly[i][0];
        if (poly[i][0] > umax) umax = poly[i][0];
        if (poly[i][1] < vmin) vmin = poly[i][1];
        if (poly[i][1] > vmax) vmax = poly[i][1];
    }
    const double area = 0.5 * fabs(area2);
    if (area <= 1.0e-7) return false;
    *out_area = area;
    out_uv_min[0] = umin; out_uv_min[1] = vmin;
    out_uv_max[0] = umax; out_uv_max[1] = vmax;
    return true;
}

/* Check if two 3D segments are collinear and share a non-zero overlap > 1e-4 m.
 * Outputs the overlap length along `ea` in `*out_overlap_len` if non-NULL. */
static bool ew_edges_collinear_overlap(const ew_edge_entry_t *ea,
                                       const ew_edge_entry_t *eb,
                                       double *out_overlap_len)
{
    if (!ew_aabb_overlap(ea->bmin, ea->bmax, eb->bmin, eb->bmax, 1.0e-3)) return false;
    const double d = ivp_v3d_dot(ea->dir, eb->dir);
    if (fabs(d) < 0.9998) return false;

    /* Perpendicular distance from eb->a to line of ea */
    const double rel[3] = { eb->a[0] - ea->a[0], eb->a[1] - ea->a[1], eb->a[2] - ea->a[2] };
    const double proj = ivp_v3d_dot(rel, ea->dir);
    const double px = rel[0] - proj * ea->dir[0];
    const double py = rel[1] - proj * ea->dir[1];
    const double pz = rel[2] - proj * ea->dir[2];
    if (px * px + py * py + pz * pz > 1.0e-6) return false;

    const double rel_b[3] = { eb->b[0] - ea->a[0], eb->b[1] - ea->a[1], eb->b[2] - ea->a[2] };
    const double pb = ivp_v3d_dot(rel_b, ea->dir);
    const double lo = proj < pb ? proj : pb;
    const double hi = proj > pb ? proj : pb;
    const double ov_lo = lo > 0.0 ? lo : 0.0;
    const double ov_hi = hi < ea->len ? hi : ea->len;
    const double ov = ov_hi - ov_lo;
    if (ov <= 1.0e-4) return false;
    if (out_overlap_len) *out_overlap_len = ov;
    return true;
}

static void ew_add_face_candidate_on_plane(ew_tri_entry_t *tris,
                                           uint32_t tri_count,
                                           const ew_tri_entry_t *ta,
                                           const double cand_n[3],
                                           double cand_d)
{
    for (uint32_t ti = ta->ledge_first; ti < tri_count && tris[ti].ledge_id == ta->ledge_id; ++ti) {
        ew_tri_entry_t *tw = &tris[ti];
        if (!tw->is_fully_internal && !tw->is_partially_internal) continue;
        if (ivp_v3d_dot(tw->n, ta->n) < 0.999) continue;
        if (fabs(tw->plane_d - ta->plane_d) > 1.0e-3) continue;
        bool dup = false;
        for (uint32_t ci = 0u; ci < tw->cand_count; ++ci) {
            if (ivp_v3d_dot(tw->cand_n[ci], cand_n) > 0.999 &&
                fabs(tw->cand_d[ci] - cand_d) < 1.0e-3) {
                dup = true;
                break;
            }
        }
        if (!dup && tw->cand_count < 4u) {
            const uint32_t ci = tw->cand_count++;
            tw->cand_n[ci][0] = cand_n[0];
            tw->cand_n[ci][1] = cand_n[1];
            tw->cand_n[ci][2] = cand_n[2];
            tw->cand_d[ci] = cand_d;
        }
    }
}

static int ew_cmp_edge_rec(const void *a, const void *b)
{
    const ivp_welded_edge_record_t *ea = (const ivp_welded_edge_record_t *)a;
    const ivp_welded_edge_record_t *eb = (const ivp_welded_edge_record_t *)b;
    return ea->edge_offset < eb->edge_offset ? -1 : (ea->edge_offset > eb->edge_offset ? 1 : 0);
}

static int ew_cmp_vert_rec(const void *a, const void *b)
{
    const ivp_welded_vertex_record_t *va = (const ivp_welded_vertex_record_t *)a;
    const ivp_welded_vertex_record_t *vb = (const ivp_welded_vertex_record_t *)b;
    if (va->ledge_offset != vb->ledge_offset) {
        return va->ledge_offset < vb->ledge_offset ? -1 : 1;
    }
    return va->point_index < vb->point_index ? -1 : (va->point_index > vb->point_index ? 1 : 0);
}

static int ew_cmp_face_rec(const void *a, const void *b)
{
    const ivp_welded_face_record_t *fa = (const ivp_welded_face_record_t *)a;
    const ivp_welded_face_record_t *fb = (const ivp_welded_face_record_t *)b;
    return fa->tri_offset < fb->tri_offset ? -1 : (fa->tri_offset > fb->tri_offset ? 1 : 0);
}

/* ── Weld table construction ────────────────────────────────────────────── */

ivp_edge_weld_t *ivp_edge_weld_create_from_raw(
    const ivp_compact_surface_t *surface,
    const ivp_welded_edge_record_t *edges,
    uint32_t edge_count,
    const ivp_welded_vertex_record_t *vertices,
    uint32_t vertex_count,
    const ivp_welded_face_record_t *faces,
    uint32_t face_count,
    const ivp_allocator_t *allocator,
    ivp_result_t *result)
{
    if (!surface) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (surface->offset_ledgetree_root < (int32_t)sizeof(ivp_compact_surface_t)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (!allocator) allocator = ivp_default_allocator();

    ivp_edge_weld_t *w = (ivp_edge_weld_t *)ivp_alloc(allocator, sizeof(*w));
    if (!w) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    memset(w, 0, sizeof(*w));
    w->surface = surface;
    w->surface_bytes = ivp_compact_surface_extent(surface);

    if (edge_count > 0u) {
        if (!edges) {
            ivp_edge_weld_destroy(w, allocator);
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
        w->edges = (ivp_welded_edge_record_t *)ivp_alloc(
            allocator, (size_t)edge_count * sizeof(*w->edges));
        if (!w->edges) {
            ivp_edge_weld_destroy(w, allocator);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
        memcpy(w->edges, edges, (size_t)edge_count * sizeof(*w->edges));
        w->edge_count = edge_count;
        qsort(w->edges, (size_t)edge_count, sizeof(*w->edges), ew_cmp_edge_rec);
    }

    if (vertex_count > 0u) {
        if (!vertices) {
            ivp_edge_weld_destroy(w, allocator);
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
        w->vertices = (ivp_welded_vertex_record_t *)ivp_alloc(
            allocator, (size_t)vertex_count * sizeof(*w->vertices));
        if (!w->vertices) {
            ivp_edge_weld_destroy(w, allocator);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
        memcpy(w->vertices, vertices, (size_t)vertex_count * sizeof(*w->vertices));
        w->vertex_count = vertex_count;
        qsort(w->vertices, (size_t)vertex_count, sizeof(*w->vertices), ew_cmp_vert_rec);
    }

    if (face_count > 0u) {
        if (!faces) {
            ivp_edge_weld_destroy(w, allocator);
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
        w->faces = (ivp_welded_face_record_t *)ivp_alloc(
            allocator, (size_t)face_count * sizeof(*w->faces));
        if (!w->faces) {
            ivp_edge_weld_destroy(w, allocator);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
        memcpy(w->faces, faces, (size_t)face_count * sizeof(*w->faces));
        w->face_count = face_count;
        qsort(w->faces, (size_t)face_count, sizeof(*w->faces), ew_cmp_face_rec);
    }

    ivp_result_set(result, IVP_OK);
    return w;
}

static bool ew_find_twin_exterior(const ew_tri_entry_t *tris,
                                  uint32_t primary_tri_count,
                                  const ew_edge_entry_t *ea,
                                  const ew_tri_entry_t *ta,
                                  const char *surf_base,
                                  double out_n[3])
{
    const ivp_compact_edge_t *opp = ivp_edge_get_opposite(&ta->tri->edges[ea->local_edge]);
    const ivp_compact_triangle_t *opp_tri = ivp_edge_get_triangle(opp);
    double opp_p[3][3];
    if (!ew_tri_outward_normal(ta->ledge, opp_tri, out_n, opp_p, NULL)) return false;

    const uint32_t opp_off = (uint32_t)((const char *)opp_tri - surf_base);
    /* its twin is on the same ledge */
    for (uint32_t ti = ta->ledge_first; ti < primary_tri_count && tris[ti].ledge_id == ta->ledge_id; ++ti) {
        if (tris[ti].tri_offset == opp_off) {
            return !tris[ti].is_fully_internal && !tris[ti].is_two_tri_back;
        }
    }
    return true;
}

/* The directions which lead from `p` into triangle `t`: the arc of `sweep`
 * radians which starts at `from` and turns around the normal of `t`.
 * Returns false when `p` is not on the triangle. */
static bool ew_tri_sector_at(const ew_tri_entry_t *t, const double p[3],
                             double from[3], double *sweep)
{
    const double tol = 1.0e-3;
    for (int k = 0; k < 3; ++k) {
        if (p[k] < t->bmin[k] - tol || p[k] > t->bmax[k] + tol) return false;
    }
    if (fabs(ivp_v3d_dot(t->n, p) - t->plane_d) > tol) return false;

    for (int i = 0; i < 3; ++i) {
        const double *a = t->p[i], *b = t->p[(i + 1) % 3], *c = t->p[(i + 2) % 3];
        const double rel[3] = { p[0] - a[0], p[1] - a[1], p[2] - a[2] };
        if (ivp_v3d_dot(rel, rel) > tol * tol) continue;
        double to_c[3], side[3];
        for (int k = 0; k < 3; ++k) {
            from[k] = b[k] - a[k];
            to_c[k] = c[k] - a[k];
        }
        if (!ivp_v3d_norm(from) || !ivp_v3d_norm(to_c)) return false;
        ivp_v3d_cross(from, to_c, side);
        *sweep = atan2(sqrt(ivp_v3d_dot(side, side)), ivp_v3d_dot(from, to_c));
        return true;
    }

    int on_edge = -1;
    for (int i = 0; i < 3; ++i) {
        const double *a = t->p[i], *b = t->p[(i + 1) % 3];
        double dir[3], inward[3];
        const double rel[3] = { p[0] - a[0], p[1] - a[1], p[2] - a[2] };
        for (int k = 0; k < 3; ++k) dir[k] = b[k] - a[k];
        if (!ivp_v3d_norm(dir)) return false;
        ivp_v3d_cross(t->n, dir, inward);
        const double dist = ivp_v3d_dot(rel, inward);
        if (dist < -tol) return false;
        if (dist <= tol) {
            on_edge = i;
            for (int k = 0; k < 3; ++k) from[k] = dir[k];
        }
    }
    if (on_edge < 0) {
        for (int k = 0; k < 3; ++k) from[k] = t->u[k];
        *sweep = 2.0 * (double)IVP_PI;
    } else {
        *sweep = (double)IVP_PI;
    }
    return true;
}

/* Is `p`, a point of the plane of `t`, covered by a face of another ledge
 * which looks the other way? */
static bool ew_point_is_occluded(const ew_near_t *near, const ew_tri_entry_t *t, const double p[3])
{
    uint32_t n_near;
    const uint32_t *list = ew_near_find(near, EW_NEAR_SAMPLE, p, p, &n_near);
    for (uint32_t i = 0u; i < n_near; ++i) {
        const ew_tri_entry_t *o = &near->tris[list[i]];
        double from[3], sweep;
        if (o->ledge_id == t->ledge_id || o->is_two_tri_back) continue;
        if (ivp_v3d_dot(o->n, t->n) > -0.999) continue;
        if (ew_tri_sector_at(o, p, from, &sweep)) return true;
    }
    return false;
}

/* May every contact at the surface point `p` use the normal `n`? Only if no
 * exposed face around the point falls away below the plane, and the faces
 * in the plane do not end there. Seams also run into real corners and rims,
 * whose contacts must keep their own direction. `above` -1 asks for the back of a
 * sheet, where faces must not rise above the plane. */
static bool ew_vertex_is_flat(const ew_near_t *near, const double p[3], const double n[3], double above)
{
    enum { SAMPLES = 16 };
    uint32_t n_near;
    const uint32_t *list = ew_near_find(near, EW_NEAR_POINT, p, p, &n_near);
    for (uint32_t i = 0u; i < n_near; ++i) {
        const ew_tri_entry_t *t = &near->tris[list[i]];
        double from[3], turned[3], sweep;
        if (t->is_two_tri_back || t->is_fully_internal) continue;
        if (!ew_tri_sector_at(t, p, from, &sweep)) continue;
        ivp_v3d_cross(t->n, from, turned);

        if (ivp_v3d_dot(t->n, n) < 0.999) {
            double reach = 0.01;
            for (int k = 0; k < 3; ++k) {
                double e[3];
                for (int c = 0; c < 3; ++c) e[c] = 0.25 * (t->p[(k + 1) % 3][c] - t->p[k][c]);
                const double len = sqrt(ivp_v3d_dot(e, e));
                if (len < reach) reach = len;
            }
            for (int k = 0; k < SAMPLES; ++k) {
                const double angle = sweep * ((double)k + 0.5) / (double)(int)SAMPLES;
                const double ca = cos(angle), sa = sin(angle);
                double d[3], q[3];
                for (int c = 0; c < 3; ++c) {
                    d[c] = ca * from[c] + sa * turned[c];
                    q[c] = p[c] + reach * d[c];
                }
                if (above * ivp_v3d_dot(d, n) < -0.02 &&
                    !ew_point_is_occluded(near, t, q)) {
                    return false;
                }
            }
            continue;
        }

        /* In the plane: something must continue the surface at both sides */
        if (sweep > 1.5 * (double)IVP_PI) continue;
        for (int side = 0; side < 2; ++side) {
            const double angle = side ? sweep : 0.0;
            double d[3];
            for (int c = 0; c < 3; ++c) d[c] = cos(angle) * from[c] + sin(angle) * turned[c];
            bool continued = false;
            for (uint32_t j = 0u; j < n_near && !continued; ++j) {
                const ew_tri_entry_t *o = &near->tris[list[j]];
                double ofrom[3], oturned[3], osweep;
                if (j == i || o->is_two_tri_back || o->is_fully_internal) continue;
                if (!ew_tri_sector_at(o, p, ofrom, &osweep)) continue;
                if (fabs(ivp_v3d_dot(d, o->n)) > 0.05) continue;
                ivp_v3d_cross(o->n, ofrom, oturned);
                double at = atan2(ivp_v3d_dot(d, oturned), ivp_v3d_dot(d, ofrom));
                if (at < -0.02) at += 2.0 * (double)IVP_PI;
                continued = at <= osweep + 0.02;
            }
            if (!continued) return false;
        }
    }
    return true;
}

static ivp_edge_weld_t *ew_build_impl(const ivp_compact_surface_t *surface,
                                      const ivp_compact_surface_t *const *neighbors,
                                      uint32_t neighbor_count,
                                      const ivp_allocator_t *allocator,
                                      ivp_result_t *result)
{
    if (!surface) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (!allocator) allocator = ivp_default_allocator();
    const ivp_allocator_t *scratch = ivp_default_allocator();
    const ivp_compact_ledgetree_node_t *root = ivp_surface_get_ledgetree_root(surface);
    if (!root) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    ew_ledge_list_t ledges;
    memset(&ledges, 0, sizeof(ledges));
    ledges.alloc = scratch;
    ew_collect_ledges_rec(root, &ledges);
    const uint32_t primary_ledge_count = ledges.count;
    for (uint32_t ni = 0u; ni < neighbor_count && !ledges.oom; ++ni) {
        if (!neighbors || !neighbors[ni]) continue;
        const ivp_compact_ledgetree_node_t *nroot = ivp_surface_get_ledgetree_root(neighbors[ni]);
        if (nroot) ew_collect_ledges_rec(nroot, &ledges);
    }
    if (ledges.oom) {
        if (ledges.items) ivp_free(scratch, ledges.items, (size_t)ledges.cap * sizeof(*ledges.items));
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    if (primary_ledge_count == 0u || ledges.count <= 1u) {
        if (ledges.items) ivp_free(scratch, ledges.items, (size_t)ledges.cap * sizeof(*ledges.items));
        return ivp_edge_weld_create_from_raw(surface, NULL, 0u, NULL, 0u, NULL, 0u, allocator, result);
    }

    uint32_t total_tris = 0u;
    for (uint32_t li = 0u; li < ledges.count; ++li) {
        int nt = ivp_ledge_get_n_triangles(ledges.items[li]);
        if (nt > 0) total_tris += (uint32_t)nt;
    }
    if (total_tris == 0u) {
        ivp_free(scratch, ledges.items, (size_t)ledges.cap * sizeof(*ledges.items));
        return ivp_edge_weld_create_from_raw(surface, NULL, 0u, NULL, 0u, NULL, 0u, allocator, result);
    }

    ew_tri_entry_t *tris = (ew_tri_entry_t *)ivp_alloc(scratch, (size_t)total_tris * sizeof(*tris));
    ew_edge_entry_t *edges = (ew_edge_entry_t *)ivp_alloc(scratch, (size_t)total_tris * 3u * sizeof(*edges));
    if (!tris || !edges) {
        if (tris) ivp_free(scratch, tris, (size_t)total_tris * sizeof(*tris));
        if (edges) ivp_free(scratch, edges, (size_t)total_tris * 3u * sizeof(*edges));
        ivp_free(scratch, ledges.items, (size_t)ledges.cap * sizeof(*ledges.items));
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    uint32_t tri_count = 0u;
    uint32_t edge_count = 0u;
    uint32_t primary_tri_count = 0u;
    uint32_t primary_edge_count = 0u;
    double prim_bmin[3] = {  1.0e30,  1.0e30,  1.0e30 };
    double prim_bmax[3] = { -1.0e30, -1.0e30, -1.0e30 };
    const char *surf_base = (const char *)surface;

    for (uint32_t li = 0u; li < ledges.count; ++li) {
        const bool is_prim = (li < primary_ledge_count);
        const ivp_compact_ledge_t *l = ledges.items[li];
        const int nt = ivp_ledge_get_n_triangles(l);
        const ivp_compact_triangle_t *ft = ivp_ledge_get_first_triangle(l);
        const uint32_t ledge_first = tri_count;
        for (int ti = 0; ti < nt; ++ti) {
            ew_tri_entry_t *te = &tris[tri_count];
            memset(te, 0, sizeof(*te));
            te->ledge = l;
            te->tri = &ft[ti];
            te->ledge_id = li;
            te->ledge_first = ledge_first;
            te->first_edge = edge_count;
            te->tri_count_of_ledge = (uint32_t)nt;
            te->is_primary = is_prim;
            te->tri_offset = is_prim ? (uint32_t)((const char *)&ft[ti] - surf_base) : 0u;
            te->is_two_tri_back = (nt == 2 && ti == 1);
            te->occ_u_min =  1.0e30;
            te->occ_u_max = -1.0e30;
            te->occ_v_min =  1.0e30;
            te->occ_v_max = -1.0e30;
            if (!ew_tri_outward_normal(l, &ft[ti], te->n, te->p, &te->area)) continue;
            if (!ew_build_plane_basis(te->n, te->u, te->v)) continue;
            te->plane_d = ivp_v3d_dot(te->n, te->p[0]);
            for (int c = 0; c < 3; ++c) {
                double mn = te->p[0][c], mx = te->p[0][c];
                if (te->p[1][c] < mn) mn = te->p[1][c];
                if (te->p[2][c] < mn) mn = te->p[2][c];
                if (te->p[1][c] > mx) mx = te->p[1][c];
                if (te->p[2][c] > mx) mx = te->p[2][c];
                te->bmin[c] = mn;
                te->bmax[c] = mx;
            }
            if (is_prim) {
                for (int c = 0; c < 3; ++c) {
                    if (te->bmin[c] < prim_bmin[c]) prim_bmin[c] = te->bmin[c];
                    if (te->bmax[c] > prim_bmax[c]) prim_bmax[c] = te->bmax[c];
                }
            } else {
                /* Skip neighbor triangles far from the primary surface boundary */
                if (!ew_aabb_overlap(te->bmin, te->bmax, prim_bmin, prim_bmax, 1.0e-2)) {
                    continue;
                }
            }
            const uint32_t cur_t = tri_count++;
            for (uint32_t ei = 0u; ei < 3u; ++ei) {
                const uint32_t en = (ei + 1u) % 3u;
                ew_edge_entry_t *ee = &edges[edge_count];
                ee->tri_idx = cur_t;
                ee->local_edge = ei;
                ee->edge_offset = is_prim ? (uint32_t)((const char *)&ft[ti].edges[ei] - surf_base) : 0u;
                ee->ledge_id = li;
                for (int c = 0; c < 3; ++c) {
                    ee->a[c] = te->p[ei][c];
                    ee->b[c] = te->p[en][c];
                    ee->dir[c] = ee->b[c] - ee->a[c];
                    ee->bmin[c] = ee->a[c] < ee->b[c] ? ee->a[c] : ee->b[c];
                    ee->bmax[c] = ee->a[c] > ee->b[c] ? ee->a[c] : ee->b[c];
                }
                const double l2 = ivp_v3d_dot(ee->dir, ee->dir);
                if (l2 > 1.0e-14) {
                    ee->len = sqrt(l2);
                    ee->dir[0] /= ee->len;
                    ee->dir[1] /= ee->len;
                    ee->dir[2] /= ee->len;
                    edge_count++;
                    te->n_edges++;
                }
            }
        }
        if (li + 1u == primary_ledge_count) {
            primary_tri_count = tri_count;
            primary_edge_count = edge_count;
        }
    }

    if (primary_tri_count == 0u || primary_edge_count == 0u) {
        ivp_free(scratch, tris, (size_t)total_tris * sizeof(*tris));
        ivp_free(scratch, edges, (size_t)total_tris * 3u * sizeof(*edges));
        ivp_free(scratch, ledges.items, (size_t)ledges.cap * sizeof(*ledges.items));
        return ivp_edge_weld_create_from_raw(surface, NULL, 0u, NULL, 0u, NULL, 0u, allocator, result);
    }

    ew_near_t near;
    if (!ew_near_build(&near, tris, tri_count, scratch)) {
        ivp_free(scratch, tris, (size_t)total_tris * sizeof(*tris));
        ivp_free(scratch, edges, (size_t)total_tris * 3u * sizeof(*edges));
        ivp_free(scratch, ledges.items, (size_t)ledges.cap * sizeof(*ledges.items));
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    /* Step 1: Compute exact 2D overlap area against opposing faces on different
     * ledges (including cross-tile neighbor ledges) to detect hidden internal
     * walls and partially occluded cliff/step faces. */
    for (uint32_t i = 0u; i < tri_count; ++i) {
        if (tris[i].is_two_tri_back) continue;
        uint32_t n_near;
        const uint32_t *list = ew_near_find(&near, EW_NEAR_FACES, tris[i].bmin, tris[i].bmax, &n_near);
        for (uint32_t k = 0u; k < n_near; ++k) {
            const uint32_t j = list[k];
            if (i == j || tris[j].is_two_tri_back || tris[i].ledge_id == tris[j].ledge_id) continue;
            if (ivp_v3d_dot(tris[i].n, tris[j].n) > -0.999) continue;
            if (fabs(tris[i].plane_d + tris[j].plane_d) > 1.0e-3) continue;
            double ov_area = 0.0, uv_min[2], uv_max[2];
            if (ew_coplanar_tris_overlap_stats(&tris[i], &tris[j], &ov_area, uv_min, uv_max)) {
                tris[i].occ_area += ov_area;
                if (uv_min[0] < tris[i].occ_u_min) tris[i].occ_u_min = uv_min[0];
                if (uv_max[0] > tris[i].occ_u_max) tris[i].occ_u_max = uv_max[0];
                if (uv_min[1] < tris[i].occ_v_min) tris[i].occ_v_min = uv_min[1];
                if (uv_max[1] > tris[i].occ_v_max) tris[i].occ_v_max = uv_max[1];
            }
        }
        if (tris[i].occ_area >= tris[i].area * 0.995) {
            tris[i].is_fully_internal = true;
        } else if (tris[i].occ_area > 1.0e-7) {
            tris[i].is_partially_internal = true;
        }
    }

    /* Step 2: Build welded edge records & propagate exterior flush plane candidates
     * strictly for primary surface edges/faces, matching against all (primary + neighbor). */
    ivp_welded_edge_record_t *out_edges = (ivp_welded_edge_record_t *)ivp_alloc(
        scratch, (size_t)primary_edge_count * sizeof(*out_edges));
    ivp_welded_vertex_record_t *out_verts = (ivp_welded_vertex_record_t *)ivp_alloc(
        scratch, (size_t)primary_edge_count * 2u * sizeof(*out_verts));
    ivp_welded_face_record_t *out_faces = (ivp_welded_face_record_t *)ivp_alloc(
        scratch, (size_t)primary_tri_count * sizeof(*out_faces));
    if (!out_edges || !out_verts || !out_faces) {
        if (out_edges) ivp_free(scratch, out_edges, (size_t)primary_edge_count * sizeof(*out_edges));
        if (out_verts) ivp_free(scratch, out_verts, (size_t)primary_edge_count * 2u * sizeof(*out_verts));
        if (out_faces) ivp_free(scratch, out_faces, (size_t)primary_tri_count * sizeof(*out_faces));
        ew_near_destroy(&near, scratch);
        ivp_free(scratch, tris, (size_t)total_tris * sizeof(*tris));
        ivp_free(scratch, edges, (size_t)total_tris * 3u * sizeof(*edges));
        ivp_free(scratch, ledges.items, (size_t)ledges.cap * sizeof(*ledges.items));
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    uint32_t n_out_edges = 0u;
    uint32_t n_out_verts = 0u;
    uint32_t n_out_faces = 0u;

    for (uint32_t i = 0u; i < primary_edge_count; ++i) {
        const ew_edge_entry_t *ea = &edges[i];
        const ew_tri_entry_t *ta = &tris[ea->tri_idx];

        /* On a partially occluded wall (e.g. a taller voxel cliff sharing a flush
         * bottom/side seam with a shorter neighbor), check whether ea's twin face
         * forms a flush coplanar seam with the neighbor and register that flush
         * plane on the partially occluded wall's clipped candidate list. */
        if (ta->is_partially_internal) {
            double twin_n[3];
            if (ew_find_twin_exterior(tris, primary_tri_count, ea, ta, surf_base, twin_n)) {
                double best_coplanar_ov = 0.0;
                uint32_t n_near;
                const uint32_t *list = ew_near_find(&near, EW_NEAR_FACES, ea->bmin, ea->bmax, &n_near);
                for (uint32_t k = 0u; k < n_near; ++k) {
                    const ew_tri_entry_t *tb = &tris[list[k]];
                    if (tb->ledge_id == ea->ledge_id || tb->is_two_tri_back || tb->is_fully_internal) continue;
                    if (ivp_v3d_dot(twin_n, tb->n) < 0.999) continue;
                    for (uint32_t j = tb->first_edge; j < tb->first_edge + tb->n_edges; ++j) {
                        double ov = 0.0;
                        if (!ew_edges_collinear_overlap(ea, &edges[j], &ov)) continue;
                        if (ov > best_coplanar_ov) best_coplanar_ov = ov;
                    }
                }
                if (best_coplanar_ov > 1.0e-4) {
                    const double ext_d = ivp_v3d_dot(twin_n, ea->a);
                    ew_add_face_candidate_on_plane(tris, primary_tri_count, ta, twin_n, ext_d);
                    /* Only weld the edge itself as COPLANAR if the flush neighbor
                     * covers the entire edge (never overwrite an exposed cliff corner!). */
                    if (best_coplanar_ov >= ea->len - 1.0e-3) {
                        ivp_welded_edge_record_t *rec = &out_edges[n_out_edges++];
                        rec->edge_offset = ea->edge_offset;
                        rec->flags = IVP_WELD_FLAG_COPLANAR;
                        rec->edge_dir[0] = ivp_v3d_canon_f((float)ea->dir[0]);
                        rec->edge_dir[1] = ivp_v3d_canon_f((float)ea->dir[1]);
                        rec->edge_dir[2] = ivp_v3d_canon_f((float)ea->dir[2]);
                        rec->n_a[0] = rec->n_b[0] = ivp_v3d_canon_f((float)twin_n[0]);
                        rec->n_a[1] = rec->n_b[1] = ivp_v3d_canon_f((float)twin_n[1]);
                        rec->n_a[2] = rec->n_b[2] = ivp_v3d_canon_f((float)twin_n[2]);
                    }
                }
            }
            continue;
        }

        const bool a_is_front = !ta->is_two_tri_back && !ta->is_fully_internal;

        /* Find exterior normal of edge ea on its OWN ledge and its matching CCW
         * directed edge tangent (`+ea->dir` for ta; `-ea->dir` when using twin
         * `opp_tri`, whose edge runs opposite to `ea`). */
        double own_n[3] = { ta->n[0], ta->n[1], ta->n[2] };
        double own_dir[3] = { ea->dir[0], ea->dir[1], ea->dir[2] };
        bool has_own = a_is_front;
        if (!has_own) {
            if (ew_find_twin_exterior(tris, primary_tri_count, ea, ta, surf_base, own_n)) {
                own_dir[0] = -ea->dir[0];
                own_dir[1] = -ea->dir[1];
                own_dir[2] = -ea->dir[2];
                has_own = true;
            }
        }
        if (!has_own) continue;

        /* Find the best exterior neighbor face on a DIFFERENT ledge sharing this edge */
        bool found_nb = false;
        double nb_n[3] = { own_n[0], own_n[1], own_n[2] };
        double best_dot = -2.0;
        double best_ov = 0.0;

        uint32_t n_near;
        const uint32_t *list = ew_near_find(&near, EW_NEAR_FACES, ea->bmin, ea->bmax, &n_near);
        for (uint32_t k = 0u; k < n_near; ++k) {
            const ew_tri_entry_t *tb = &tris[list[k]];
            if (tb->ledge_id == ea->ledge_id || tb->is_two_tri_back || tb->is_fully_internal) continue;
            for (uint32_t j = tb->first_edge; j < tb->first_edge + tb->n_edges; ++j) {
                double ov = 0.0;
                if (!ew_edges_collinear_overlap(ea, &edges[j], &ov)) continue;
                const double d = ivp_v3d_dot(own_n, tb->n);
                if (!found_nb || d > best_dot) {
                    found_nb = true;
                    best_dot = d;
                    best_ov = ov;
                    nb_n[0] = tb->n[0];
                    nb_n[1] = tb->n[1];
                    nb_n[2] = tb->n[2];
                }
            }
        }
        if (!found_nb) continue;

        /* Classify seam: coplanar, concave valley, or convex ridge */
        uint32_t flags = 0u;
        if (best_dot >= 0.999) {
            flags = IVP_WELD_FLAG_COPLANAR;
            double avg[3] = { own_n[0] + nb_n[0], own_n[1] + nb_n[1], own_n[2] + nb_n[2] };
            if (ivp_v3d_norm(avg)) {
                own_n[0] = nb_n[0] = avg[0];
                own_n[1] = nb_n[1] = avg[1];
                own_n[2] = nb_n[2] = avg[2];
            }
        } else {
            /* For CCW triangles (out_n = e1 x e2), cross(own_n, own_dir) points INTO
             * the owning exterior face. Neighbor bending toward own_n has side > 0 (CONCAVE). */
            double inward[3];
            ivp_v3d_cross(own_n, own_dir, inward);
            const double side = ivp_v3d_dot(nb_n, inward);
            if (side >= -1.0e-4) {
                flags = IVP_WELD_FLAG_CONCAVE;
            } else {
                flags = IVP_WELD_FLAG_CONVEX;
            }
        }

        /* Propagate bordering exterior surface planes onto 100%-occluded hidden walls
         * (including concave step borders so buried walls never push backward). */
        if (ta->is_fully_internal &&
            (flags & (IVP_WELD_FLAG_COPLANAR | IVP_WELD_FLAG_CONCAVE)) != 0u) {
            const double ext_d = ivp_v3d_dot(own_n, ea->a);
            ew_add_face_candidate_on_plane(tris, primary_tri_count, ta, own_n, ext_d);
        }

        /* Guard against welding an edge that extends past the neighbor (e.g. a long
         * box edge bordering a shorter box only along part of its length). */
        if (best_ov < ea->len - 1.0e-3) continue;

        ivp_welded_edge_record_t *rec = &out_edges[n_out_edges++];
        rec->edge_offset = ea->edge_offset;
        rec->flags = flags;
        rec->edge_dir[0] = ivp_v3d_canon_f((float)own_dir[0]);
        rec->edge_dir[1] = ivp_v3d_canon_f((float)own_dir[1]);
        rec->edge_dir[2] = ivp_v3d_canon_f((float)own_dir[2]);
        rec->n_a[0] = ivp_v3d_canon_f((float)own_n[0]);
        rec->n_a[1] = ivp_v3d_canon_f((float)own_n[1]);
        rec->n_a[2] = ivp_v3d_canon_f((float)own_n[2]);
        rec->n_b[0] = ivp_v3d_canon_f((float)nb_n[0]);
        rec->n_b[1] = ivp_v3d_canon_f((float)nb_n[1]);
        rec->n_b[2] = ivp_v3d_canon_f((float)nb_n[2]);

        /* For coplanar seams, also register the edge endpoints inside the flat
         * surface as welded vertices so IVP_ST_POINT contacts on multi-tile
         * corners get the clean floor normal. */
        if ((flags & IVP_WELD_FLAG_COPLANAR) != 0u) {
            const uint32_t ledge_off = (uint32_t)((const char *)ta->ledge - surf_base);
            const ivp_compact_edge_t *ce = &ta->tri->edges[ea->local_edge];
            const uint16_t pids[2] = {
                (uint16_t)ivp_edge_get_start_point_index(ce),
                (uint16_t)ivp_edge_get_start_point_index(ivp_edge_get_next(ce))
            };
            for (int k = 0; k < 2; ++k) {
                if (!ew_vertex_is_flat(&near, k ? ea->b : ea->a, own_n, 1.0)) continue;
                ivp_welded_vertex_record_t *vr = &out_verts[n_out_verts++];
                vr->ledge_offset = ledge_off;
                vr->point_index = pids[k];
                vr->flags = (uint16_t)IVP_WELD_FLAG_COPLANAR;
                if (ta->tri_count_of_ledge == 2u && ew_vertex_is_flat(&near, k ? ea->b : ea->a, own_n, -1.0)) {
                    vr->flags |= (uint16_t)IVP_WELD_FLAG_FLAT_BEHIND;
                }
                vr->normal[0] = rec->n_a[0];
                vr->normal[1] = rec->n_a[1];
                vr->normal[2] = rec->n_a[2];
            }
        }
    }

    /* Collect hidden internal-wall and partially-occluded wall face overrides */
    for (uint32_t ti = 0u; ti < primary_tri_count; ++ti) {
        const ew_tri_entry_t *tw = &tris[ti];
        if ((tw->is_fully_internal || tw->is_partially_internal) && tw->cand_count > 0u) {
            ivp_welded_face_record_t *fr = &out_faces[n_out_faces++];
            memset(fr, 0, sizeof(*fr));
            fr->tri_offset = tw->tri_offset;
            fr->flags = tw->is_fully_internal ? IVP_WELD_FLAG_INTERNAL
                                              : IVP_WELD_FLAG_PARTIAL_INTERNAL;
            fr->candidate_count = tw->cand_count;
            for (uint32_t ci = 0u; ci < tw->cand_count; ++ci) {
                fr->cand_normal[ci][0] = ivp_v3d_canon_f((float)tw->cand_n[ci][0]);
                fr->cand_normal[ci][1] = ivp_v3d_canon_f((float)tw->cand_n[ci][1]);
                fr->cand_normal[ci][2] = ivp_v3d_canon_f((float)tw->cand_n[ci][2]);
                fr->cand_plane_d[ci] = ivp_v3d_canon_f((float)tw->cand_d[ci]);
            }
            if (tw->is_partially_internal) {
                for (int k = 0; k < 3; ++k) {
                    fr->occ_u[k] = ivp_v3d_canon_f((float)tw->u[k]);
                    fr->occ_v[k] = ivp_v3d_canon_f((float)tw->v[k]);
                }
                fr->occ_uv_bounds[0] = ivp_v3d_canon_f((float)tw->occ_u_min);
                fr->occ_uv_bounds[1] = ivp_v3d_canon_f((float)tw->occ_u_max);
                fr->occ_uv_bounds[2] = ivp_v3d_canon_f((float)tw->occ_v_min);
                fr->occ_uv_bounds[3] = ivp_v3d_canon_f((float)tw->occ_v_max);
            }
        }
    }

    /* Deduplicate vertices: keep only vertices whose coplanar welded seams agree */
    uint32_t unique_verts = 0u;
    if (n_out_verts > 0u) {
        qsort(out_verts, (size_t)n_out_verts, sizeof(*out_verts), ew_cmp_vert_rec);
        uint32_t idx = 0u;
        while (idx < n_out_verts) {
            uint32_t end = idx + 1u;
            bool consistent = true;
            while (end < n_out_verts &&
                   out_verts[end].ledge_offset == out_verts[idx].ledge_offset &&
                   out_verts[end].point_index == out_verts[idx].point_index) {
                const float dot = out_verts[end].normal[0] * out_verts[idx].normal[0] +
                                  out_verts[end].normal[1] * out_verts[idx].normal[1] +
                                  out_verts[end].normal[2] * out_verts[idx].normal[2];
                if (dot < 0.99f) consistent = false;
                out_verts[idx].flags &= out_verts[end].flags;
                end++;
            }
            if (consistent) {
                out_verts[unique_verts++] = out_verts[idx];
            }
            idx = end;
        }
    }

    ivp_edge_weld_t *weld = ivp_edge_weld_create_from_raw(
        surface,
        out_edges, n_out_edges,
        out_verts, unique_verts,
        out_faces, n_out_faces,
        allocator, result);

    ivp_free(scratch, out_edges, (size_t)primary_edge_count * sizeof(*out_edges));
    ivp_free(scratch, out_verts, (size_t)primary_edge_count * 2u * sizeof(*out_verts));
    ivp_free(scratch, out_faces, (size_t)primary_tri_count * sizeof(*out_faces));
    ew_near_destroy(&near, scratch);
    ivp_free(scratch, tris, (size_t)total_tris * sizeof(*tris));
    ivp_free(scratch, edges, (size_t)total_tris * 3u * sizeof(*edges));
    ivp_free(scratch, ledges.items, (size_t)ledges.cap * sizeof(*ledges.items));
    return weld;
}

ivp_edge_weld_t *ivp_edge_weld_build(const ivp_compact_surface_t *surface,
                                     const ivp_allocator_t *allocator,
                                     ivp_result_t *result)
{
    return ew_build_impl(surface, NULL, 0u, allocator, result);
}

ivp_edge_weld_t *ivp_edge_weld_build_with_neighbors(
    const ivp_compact_surface_t *surface,
    const ivp_compact_surface_t *const *neighbors,
    uint32_t neighbor_count,
    const ivp_allocator_t *allocator,
    ivp_result_t *result)
{
    return ew_build_impl(surface, neighbors, neighbor_count, allocator, result);
}

static void ew_push_no_reloc_span(uintptr_t ptr,
                                  size_t bytes,
                                  uintptr_t arena_base,
                                  size_t arena_used,
                                  ivp_no_reloc_span_t *out,
                                  size_t cap,
                                  size_t *count)
{
    if (!ptr || bytes == 0u || ptr < arena_base) return;
    const size_t off = (size_t)(ptr - arena_base);
    if (off >= arena_used) return;
    size_t end = off + bytes;
    if (end > arena_used) end = arena_used;
    if (out && *count < cap) {
        out[*count].start = off;
        out[*count].end = end;
    }
    (*count)++;
}

size_t ivp_edge_weld_collect_no_reloc_spans(const ivp_edge_weld_t *weld,
                                            uintptr_t arena_base,
                                            size_t arena_used,
                                            ivp_no_reloc_span_t *out,
                                            size_t cap)
{
    if (!weld) return 0u;
    size_t count = 0u;
    if (weld->edges && weld->edge_count > 0u) {
        ew_push_no_reloc_span((uintptr_t)weld->edges,
                              (size_t)weld->edge_count * sizeof(*weld->edges),
                              arena_base, arena_used, out, cap, &count);
    }
    if (weld->vertices && weld->vertex_count > 0u) {
        ew_push_no_reloc_span((uintptr_t)weld->vertices,
                              (size_t)weld->vertex_count * sizeof(*weld->vertices),
                              arena_base, arena_used, out, cap, &count);
    }
    if (weld->faces && weld->face_count > 0u) {
        ew_push_no_reloc_span((uintptr_t)weld->faces,
                              (size_t)weld->face_count * sizeof(*weld->faces),
                              arena_base, arena_used, out, cap, &count);
    }
    return count;
}

void ivp_edge_weld_destroy(ivp_edge_weld_t *weld, const ivp_allocator_t *allocator)
{
    if (!weld) return;
    if (!allocator) allocator = ivp_default_allocator();
    if (weld->edges) ivp_free(allocator, weld->edges, (size_t)weld->edge_count * sizeof(*weld->edges));
    if (weld->vertices) ivp_free(allocator, weld->vertices, (size_t)weld->vertex_count * sizeof(*weld->vertices));
    if (weld->faces) ivp_free(allocator, weld->faces, (size_t)weld->face_count * sizeof(*weld->faces));
    ivp_free(allocator, weld, sizeof(*weld));
}

uint32_t ivp_edge_weld_edge_count(const ivp_edge_weld_t *weld) { return weld ? weld->edge_count : 0u; }
uint32_t ivp_edge_weld_vertex_count(const ivp_edge_weld_t *weld) { return weld ? weld->vertex_count : 0u; }
uint32_t ivp_edge_weld_face_count(const ivp_edge_weld_t *weld) { return weld ? weld->face_count : 0u; }

size_t ivp_edge_weld_memory_bytes(const ivp_edge_weld_t *weld)
{
    if (!weld) return 0u;
    return sizeof(*weld)
         + (size_t)weld->edge_count * sizeof(*weld->edges)
         + (size_t)weld->vertex_count * sizeof(*weld->vertices)
         + (size_t)weld->face_count * sizeof(*weld->faces);
}

const ivp_welded_edge_record_t *ivp_edge_weld_edges(const ivp_edge_weld_t *weld)
{
    return weld ? weld->edges : NULL;
}

const ivp_welded_vertex_record_t *ivp_edge_weld_vertices(const ivp_edge_weld_t *weld)
{
    return weld ? weld->vertices : NULL;
}

const ivp_welded_face_record_t *ivp_edge_weld_faces(const ivp_edge_weld_t *weld)
{
    return weld ? weld->faces : NULL;
}

/* ── Runtime O(log N) lookup and active Voronoi normal-cone clamping ────── */

static const ivp_welded_edge_record_t *ew_find_edge(const ivp_edge_weld_t *weld,
                                                    uint32_t offset)
{
    uint32_t lo = 0u, hi = weld->edge_count;
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2u;
        const uint32_t key = weld->edges[mid].edge_offset;
        if (key == offset) return &weld->edges[mid];
        if (key < offset) lo = mid + 1u;
        else hi = mid;
    }
    return NULL;
}

static const ivp_welded_vertex_record_t *ew_find_vertex(const ivp_edge_weld_t *weld,
                                                        uint32_t ledge_off,
                                                        uint16_t point_idx)
{
    uint32_t lo = 0u, hi = weld->vertex_count;
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2u;
        const ivp_welded_vertex_record_t *v = &weld->vertices[mid];
        if (v->ledge_offset == ledge_off && v->point_index == point_idx) return v;
        if (v->ledge_offset < ledge_off ||
            (v->ledge_offset == ledge_off && v->point_index < point_idx)) {
            lo = mid + 1u;
        } else {
            hi = mid;
        }
    }
    return NULL;
}

static const ivp_welded_face_record_t *ew_find_face(const ivp_edge_weld_t *weld,
                                                    uint32_t tri_off)
{
    uint32_t lo = 0u, hi = weld->face_count;
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2u;
        const uint32_t key = weld->faces[mid].tri_offset;
        if (key == tri_off) return &weld->faces[mid];
        if (key < tri_off) lo = mid + 1u;
        else hi = mid;
    }
    return NULL;
}

/* A ledge of two triangles is a sheet which is touched from both sides, but its
 * records describe only the front. */
static bool ew_behind_sheet(const ivp_compact_edge_t *edge,
                            const ivp_welded_edge_record_t *rec,
                            const double n[3])
{
    if (ivp_ledge_get_n_triangles(ivp_tri_get_compact_ledge(ivp_edge_get_triangle(edge))) != 2) return false;
    double front[3] = {
        (double)rec->n_a[0] + (double)rec->n_b[0],
        (double)rec->n_a[1] + (double)rec->n_b[1],
        (double)rec->n_a[2] + (double)rec->n_b[2]
    };
    return ivp_v3d_norm(front) && ivp_v3d_dot(n, front) < -0.25;
}

bool ivp_edge_weld_clamp_edge_normal(const ivp_edge_weld_t *weld,
                                     const ivp_compact_edge_t *edge,
                                     const float in_normal_os[3],
                                     float out_normal_os[3])
{
    if (!weld || !edge || weld->edge_count == 0u) return false;
    const uintptr_t base = (uintptr_t)weld->surface;
    const uintptr_t ptr = (uintptr_t)edge;
    if (ptr < base || (ptr - base) >= (uintptr_t)weld->surface_bytes) return false;

    const ivp_welded_edge_record_t *rec = ew_find_edge(weld, (uint32_t)(ptr - base));
    if (!rec) return false;

    const double n[3] = { (double)in_normal_os[0], (double)in_normal_os[1], (double)in_normal_os[2] };
    float fa[3], fb[3];
    uint32_t flags = rec->flags;
    const double side = ew_behind_sheet(edge, rec, n) ? -1.0 : 1.0;
    for (int k = 0; k < 3; ++k) {
        fa[k] = ivp_v3d_canon_f((float)(side * (double)rec->n_a[k]));
        fb[k] = ivp_v3d_canon_f((float)(side * (double)rec->n_b[k]));
    }
    if (side < 0.0) {   /* from there a ridge is a valley */
        if (flags & IVP_WELD_FLAG_CONVEX) flags = IVP_WELD_FLAG_CONCAVE;
        else if (flags & IVP_WELD_FLAG_CONCAVE) flags = IVP_WELD_FLAG_CONVEX;
    }
    const double na[3] = { (double)fa[0], (double)fa[1], (double)fa[2] };
    const double nb[3] = { (double)fb[0], (double)fb[1], (double)fb[2] };

    /* Coplanar and concave internal edges have no exterior Voronoi fan: snap
     * any tilted ghost edge normal onto the owning exterior face normal n_a. */
    if ((flags & (IVP_WELD_FLAG_COPLANAR | IVP_WELD_FLAG_CONCAVE)) != 0u) {
        const double d = ivp_v3d_dot(n, na);
        if (d > 0.9999999 || d < -0.25) return false;
        out_normal_os[0] = fa[0];
        out_normal_os[1] = fa[1];
        out_normal_os[2] = fa[2];
        return true;
    }

    /* Convex ridge: project n onto plane perpendicular to edge_dir */
    const double ed[3] = { (double)rec->edge_dir[0], (double)rec->edge_dir[1], (double)rec->edge_dir[2] };
    const double dn = ivp_v3d_dot(n, ed);
    double np[3] = { n[0] - dn * ed[0], n[1] - dn * ed[1], n[2] - dn * ed[2] };
    if (!ivp_v3d_norm(np)) {
        out_normal_os[0] = fa[0];
        out_normal_os[1] = fa[1];
        out_normal_os[2] = fa[2];
        return true;
    }

    /* Inside convex Voronoi arc [na, nb]? */
    double c1[3], c2[3];
    ivp_v3d_cross(na, np, c1);
    ivp_v3d_cross(np, nb, c2);
    const double sum_dot = ivp_v3d_dot(np, na) + ivp_v3d_dot(np, nb);
    if (ivp_v3d_dot(c1, c2) >= -1.0e-5 && sum_dot > 0.0) {
        if (fabs(dn) < 1.0e-4) return false;
        out_normal_os[0] = ivp_v3d_canon_f((float)np[0]);
        out_normal_os[1] = ivp_v3d_canon_f((float)np[1]);
        out_normal_os[2] = ivp_v3d_canon_f((float)np[2]);
        return true;
    }

    /* Outside active convex Voronoi cone: clamp to nearer exterior face normal */
    if (ivp_v3d_dot(np, na) >= ivp_v3d_dot(np, nb)) {
        out_normal_os[0] = fa[0];
        out_normal_os[1] = fa[1];
        out_normal_os[2] = fa[2];
    } else {
        out_normal_os[0] = fb[0];
        out_normal_os[1] = fb[1];
        out_normal_os[2] = fb[2];
    }
    return true;
}

bool ivp_edge_weld_clamp_vertex_normal(const ivp_edge_weld_t *weld,
                                       const ivp_compact_edge_t *edge,
                                       const float in_normal_os[3],
                                       float out_normal_os[3])
{
    if (!weld || !edge || weld->vertex_count == 0u) return false;
    const ivp_compact_triangle_t *tri = ivp_edge_get_triangle(edge);
    const ivp_compact_ledge_t *ledge = ivp_tri_get_compact_ledge(tri);
    const uintptr_t base = (uintptr_t)weld->surface;
    const uintptr_t lptr = (uintptr_t)ledge;
    if (lptr < base || (lptr - base) >= (uintptr_t)weld->surface_bytes) return false;

    const uint32_t ledge_off = (uint32_t)(lptr - base);
    const uint16_t pid = (uint16_t)ivp_edge_get_start_point_index(edge);
    const ivp_welded_vertex_record_t *vr = ew_find_vertex(weld, ledge_off, pid);
    if (!vr) return false;

    const float dot = in_normal_os[0] * vr->normal[0] +
                      in_normal_os[1] * vr->normal[1] +
                      in_normal_os[2] * vr->normal[2];
    if (dot > 0.9999999f || dot < -0.9999999f) return false;
    const bool behind = dot < -0.25f;
    if (behind && (vr->flags & IVP_WELD_FLAG_FLAT_BEHIND) == 0u) return false;
    for (int k = 0; k < 3; ++k) {
        out_normal_os[k] = ivp_v3d_canon_f(behind ? -vr->normal[k] : vr->normal[k]);
    }
    return true;
}

bool ivp_edge_weld_clamp_face_normal(const ivp_edge_weld_t *weld,
                                     const ivp_compact_edge_t *edge,
                                     const float contact_pt_os[3],
                                     const float in_normal_os[3],
                                     float out_normal_os[3])
{
    if (!weld || !edge || weld->face_count == 0u) return false;
    const ivp_compact_triangle_t *tri = ivp_edge_get_triangle(edge);
    const uintptr_t base = (uintptr_t)weld->surface;
    const uintptr_t tptr = (uintptr_t)tri;
    if (tptr < base || (tptr - base) >= (uintptr_t)weld->surface_bytes) return false;

    const ivp_welded_face_record_t *fr = ew_find_face(weld, (uint32_t)(tptr - base));
    if (!fr || fr->candidate_count == 0u || fr->candidate_count > 4u) return false;

    const bool is_partial = (fr->flags & IVP_WELD_FLAG_PARTIAL_INTERNAL) != 0u;
    if (is_partial) {
        /* Partially occluded wall (e.g. exposed cliff above a lower abutting block):
         * NEVER clamp contacts on the exposed region outside occ_uv_bounds! */
        if (!contact_pt_os) return false;
        const double pu = (double)contact_pt_os[0] * (double)fr->occ_u[0] +
                          (double)contact_pt_os[1] * (double)fr->occ_u[1] +
                          (double)contact_pt_os[2] * (double)fr->occ_u[2];
        const double pv = (double)contact_pt_os[0] * (double)fr->occ_v[0] +
                          (double)contact_pt_os[1] * (double)fr->occ_v[1] +
                          (double)contact_pt_os[2] * (double)fr->occ_v[2];
        if (pu < (double)fr->occ_uv_bounds[0] - 1.0e-3 ||
            pu > (double)fr->occ_uv_bounds[1] + 1.0e-3 ||
            pv < (double)fr->occ_uv_bounds[2] - 1.0e-3 ||
            pv > (double)fr->occ_uv_bounds[3] + 1.0e-3) {
            return false;
        }
    }

    uint32_t best_ci = 0u;
    double best_sd = -1.0e30;
    if (contact_pt_os) {
        for (uint32_t ci = 0u; ci < fr->candidate_count; ++ci) {
            const double sd = (double)contact_pt_os[0] * (double)fr->cand_normal[ci][0] +
                              (double)contact_pt_os[1] * (double)fr->cand_normal[ci][1] +
                              (double)contact_pt_os[2] * (double)fr->cand_normal[ci][2] -
                              (double)fr->cand_plane_d[ci];
            if (sd > best_sd) {
                best_sd = sd;
                best_ci = ci;
            }
        }
        /* For partially occluded walls, only clamp contacts actually near a flush
         * exterior seam plane (never redirect an interior step corner contact). */
        if (is_partial && fabs(best_sd) > 0.05) {
            return false;
        }
    }

    const float *rn = fr->cand_normal[best_ci];
    const float dot = in_normal_os[0] * rn[0] +
                      in_normal_os[1] * rn[1] +
                      in_normal_os[2] * rn[2];
    if (dot > 0.9999999f || dot < -0.25f) return false;
    out_normal_os[0] = rn[0];
    out_normal_os[1] = rn[1];
    out_normal_os[2] = rn[2];
    return true;
}

/* ── Canonical little-endian codec (.ivpasset zero-build load) ──────────── */

bool ivp_edge_weld_write_le(const ivp_edge_weld_t *weld, ivp_le_writer_t *w)
{
    if (!weld || !w) return false;
    ivp_le_write_u32(w, weld->edge_count);
    ivp_le_write_u32(w, weld->vertex_count);
    ivp_le_write_u32(w, weld->face_count);

    for (uint32_t i = 0u; i < weld->edge_count; ++i) {
        const ivp_welded_edge_record_t *e = &weld->edges[i];
        ivp_le_write_u32(w, e->edge_offset);
        ivp_le_write_u32(w, e->flags);
        for (int k = 0; k < 3; ++k) ivp_le_write_f32(w, e->edge_dir[k]);
        for (int k = 0; k < 3; ++k) ivp_le_write_f32(w, e->n_a[k]);
        for (int k = 0; k < 3; ++k) ivp_le_write_f32(w, e->n_b[k]);
    }
    for (uint32_t i = 0u; i < weld->vertex_count; ++i) {
        const ivp_welded_vertex_record_t *v = &weld->vertices[i];
        ivp_le_write_u32(w, v->ledge_offset);
        ivp_le_write_u16(w, v->point_index);
        ivp_le_write_u16(w, v->flags);
        for (int k = 0; k < 3; ++k) ivp_le_write_f32(w, v->normal[k]);
    }
    for (uint32_t i = 0u; i < weld->face_count; ++i) {
        const ivp_welded_face_record_t *f = &weld->faces[i];
        ivp_le_write_u32(w, f->tri_offset);
        ivp_le_write_u32(w, f->flags);
        ivp_le_write_u32(w, f->candidate_count);
        for (int c = 0; c < 4; ++c) {
            for (int k = 0; k < 3; ++k) ivp_le_write_f32(w, f->cand_normal[c][k]);
            ivp_le_write_f32(w, f->cand_plane_d[c]);
        }
        for (int k = 0; k < 3; ++k) ivp_le_write_f32(w, f->occ_u[k]);
        for (int k = 0; k < 3; ++k) ivp_le_write_f32(w, f->occ_v[k]);
        for (int k = 0; k < 4; ++k) ivp_le_write_f32(w, f->occ_uv_bounds[k]);
    }
    return !w->failed;
}

static inline bool ew_f32_finite(float f)
{
    return ivp_is_finite_double((double)f);
}

ivp_edge_weld_t *ivp_edge_weld_read_le(const ivp_compact_surface_t *surface,
                                       size_t surf_bytes,
                                       ivp_le_reader_t *r,
                                       const ivp_allocator_t *alloc)
{
    if (!surface || !r) return NULL;
    if (!alloc) alloc = ivp_default_allocator();

    const uint32_t ec = ivp_le_read_u32(r);
    const uint32_t vc = ivp_le_read_u32(r);
    const uint32_t fc = ivp_le_read_u32(r);
    if (r->failed || ec > EW_MAX_RECORDS || vc > EW_MAX_RECORDS || fc > EW_MAX_RECORDS) {
        return NULL;
    }

    /* Overflow-safe serialized size check BEFORE allocating (wasm32 safe) */
    size_t b_edges = 0u, b_verts = 0u, b_faces = 0u, need_bytes = 0u;
    if (ivp_mul_overflow_size((size_t)ec, 44u, &b_edges) ||
        ivp_mul_overflow_size((size_t)vc, 20u, &b_verts) ||
        ivp_mul_overflow_size((size_t)fc, 116u, &b_faces) ||
        ivp_add_overflow_size(b_edges, b_verts, &need_bytes) ||
        ivp_add_overflow_size(need_bytes, b_faces, &need_bytes) ||
        need_bytes > ivp_le_reader_remaining(r)) {
        return NULL;
    }

    ivp_welded_edge_record_t *edges = NULL;
    ivp_welded_vertex_record_t *verts = NULL;
    ivp_welded_face_record_t *faces = NULL;
    bool ok = true;

    if (ec > 0u) {
        edges = (ivp_welded_edge_record_t *)ivp_alloc(alloc, (size_t)ec * sizeof(*edges));
        if (!edges) ok = false;
    }
    if (ok && vc > 0u) {
        verts = (ivp_welded_vertex_record_t *)ivp_alloc(alloc, (size_t)vc * sizeof(*verts));
        if (!verts) ok = false;
    }
    if (ok && fc > 0u) {
        faces = (ivp_welded_face_record_t *)ivp_alloc(alloc, (size_t)fc * sizeof(*faces));
        if (!faces) ok = false;
    }

    const uint32_t all_flags = IVP_WELD_FLAG_COPLANAR | IVP_WELD_FLAG_CONCAVE |
                               IVP_WELD_FLAG_CONVEX | IVP_WELD_FLAG_INTERNAL |
                               IVP_WELD_FLAG_PARTIAL_INTERNAL;

    for (uint32_t i = 0u; ok && i < ec; ++i) {
        edges[i].edge_offset = ivp_le_read_u32(r);
        edges[i].flags = ivp_le_read_u32(r);
        for (int k = 0; k < 3; ++k) edges[i].edge_dir[k] = ivp_le_read_f32(r);
        for (int k = 0; k < 3; ++k) edges[i].n_a[k] = ivp_le_read_f32(r);
        for (int k = 0; k < 3; ++k) edges[i].n_b[k] = ivp_le_read_f32(r);
        if (!ivp_span_in_bounds((size_t)edges[i].edge_offset, sizeof(ivp_compact_edge_t), surf_bytes) ||
            (edges[i].flags & ~all_flags) != 0u) {
            ok = false;
        }
        for (int k = 0; k < 3; ++k) {
            if (!ew_f32_finite(edges[i].edge_dir[k]) ||
                !ew_f32_finite(edges[i].n_a[k]) ||
                !ew_f32_finite(edges[i].n_b[k])) {
                ok = false;
            }
        }
        if (ok) {
            const float dl2 = edges[i].edge_dir[0] * edges[i].edge_dir[0] +
                              edges[i].edge_dir[1] * edges[i].edge_dir[1] +
                              edges[i].edge_dir[2] * edges[i].edge_dir[2];
            const float al2 = edges[i].n_a[0] * edges[i].n_a[0] +
                              edges[i].n_a[1] * edges[i].n_a[1] +
                              edges[i].n_a[2] * edges[i].n_a[2];
            const float bl2 = edges[i].n_b[0] * edges[i].n_b[0] +
                              edges[i].n_b[1] * edges[i].n_b[1] +
                              edges[i].n_b[2] * edges[i].n_b[2];
            if (!(fabsf(dl2 - 1.0f) <= 2.0e-2f) ||
                !(fabsf(al2 - 1.0f) <= 2.0e-2f) ||
                !(fabsf(bl2 - 1.0f) <= 2.0e-2f)) {
                ok = false;
            }
        }
    }
    for (uint32_t i = 0u; ok && i < vc; ++i) {
        verts[i].ledge_offset = ivp_le_read_u32(r);
        verts[i].point_index = ivp_le_read_u16(r);
        verts[i].flags = ivp_le_read_u16(r);
        for (int k = 0; k < 3; ++k) verts[i].normal[k] = ivp_le_read_f32(r);
        if (!ivp_span_in_bounds((size_t)verts[i].ledge_offset, sizeof(ivp_compact_ledge_t), surf_bytes) ||
            ((uint32_t)verts[i].flags & ~(all_flags | IVP_WELD_FLAG_FLAT_BEHIND)) != 0u) {
            ok = false;
        }
        for (int k = 0; k < 3; ++k) {
            if (!ew_f32_finite(verts[i].normal[k])) ok = false;
        }
        if (ok) {
            const float nl2 = verts[i].normal[0] * verts[i].normal[0] +
                              verts[i].normal[1] * verts[i].normal[1] +
                              verts[i].normal[2] * verts[i].normal[2];
            if (!(fabsf(nl2 - 1.0f) <= 2.0e-2f)) ok = false;
        }
    }
    for (uint32_t i = 0u; ok && i < fc; ++i) {
        faces[i].tri_offset = ivp_le_read_u32(r);
        faces[i].flags = ivp_le_read_u32(r);
        faces[i].candidate_count = ivp_le_read_u32(r);
        if (!ivp_span_in_bounds((size_t)faces[i].tri_offset, sizeof(ivp_compact_triangle_t), surf_bytes) ||
            (faces[i].flags & ~all_flags) != 0u ||
            faces[i].candidate_count == 0u || faces[i].candidate_count > 4u) {
            ok = false;
        }
        for (int c = 0; c < 4; ++c) {
            for (int k = 0; k < 3; ++k) {
                faces[i].cand_normal[c][k] = ivp_le_read_f32(r);
                if (!ew_f32_finite(faces[i].cand_normal[c][k])) ok = false;
            }
            faces[i].cand_plane_d[c] = ivp_le_read_f32(r);
            if (!ew_f32_finite(faces[i].cand_plane_d[c])) ok = false;
            if (ok && (uint32_t)c < faces[i].candidate_count) {
                const float cl2 = faces[i].cand_normal[c][0] * faces[i].cand_normal[c][0] +
                                  faces[i].cand_normal[c][1] * faces[i].cand_normal[c][1] +
                                  faces[i].cand_normal[c][2] * faces[i].cand_normal[c][2];
                if (!(fabsf(cl2 - 1.0f) <= 2.0e-2f)) ok = false;
            }
        }
        for (int k = 0; k < 3; ++k) {
            faces[i].occ_u[k] = ivp_le_read_f32(r);
            if (!ew_f32_finite(faces[i].occ_u[k])) ok = false;
        }
        for (int k = 0; k < 3; ++k) {
            faces[i].occ_v[k] = ivp_le_read_f32(r);
            if (!ew_f32_finite(faces[i].occ_v[k])) ok = false;
        }
        for (int k = 0; k < 4; ++k) {
            faces[i].occ_uv_bounds[k] = ivp_le_read_f32(r);
            if (!ew_f32_finite(faces[i].occ_uv_bounds[k])) ok = false;
        }
    }

    ivp_edge_weld_t *weld = NULL;
    if (ok && !r->failed) {
        ivp_result_t wrc = IVP_OK;
        weld = ivp_edge_weld_create_from_raw(surface, edges, ec, verts, vc, faces, fc, alloc, &wrc);
    }
    if (edges) ivp_free(alloc, edges, (size_t)ec * sizeof(*edges));
    if (verts) ivp_free(alloc, verts, (size_t)vc * sizeof(*verts));
    if (faces) ivp_free(alloc, faces, (size_t)fc * sizeof(*faces));
    return weld;
}
