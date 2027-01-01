/* ivp_deform_qbvh.c -- Dynamic 4-way SoA SIMD QBVH with O(N) bottom-up refit,
 * self-collision pair traversal, and AT raycast.
 *
 * All node and primitive buffers reside inside the softbody's pure-numeric
 * no_reloc slab so cross-world CoW restores never touch a single byte.
 */
#include "softbody/ivp_soft_internal.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define DQBVH_LEAF_MAX      4u
#define DQBVH_STACK_CAP   128u

uint32_t ivp_dqbvh_calc_max_nodes(uint32_t prim_cap)
{
    if (prim_cap == 0u) return 1u;
    /* Conservative upper bound for 4-way tree with leaf size <= 4 */
    uint32_t n = (prim_cap / 2u) + 8u;
    return n < 8u ? 8u : n;
}

/* ── Primitive AABB helpers ────────────────────────────────────── */

/* Boxes (min, max) of the nodes, grown by the margin. With `from` they also
 * cover those positions. */
static void dqbvh_refit_nodes(ivp_softbody_inst_t *sb, float margin,
                              const ivp_real_t *const from[3])
{
    const ivp_real_t *const pos[3] = { sb->nodes.pos_x, sb->nodes.pos_y, sb->nodes.pos_z };
    for (int d = 0; d < 3; ++d) {
        const ivp_real_t *p = pos[d];
        const ivp_real_t *f = from ? from[d] : p;
        float *box = sb->qbvh.node_boxes + d;
        for (uint32_t i = 0u; i < sb->nodes.count; ++i, box += IVP_SOFT_BOX_STRIDE) {
            const float a = (float)p[i], b = (float)f[i];
            box[0] = ivp_soft_canon_f32((a < b ? a : b) - margin);
            box[4] = ivp_soft_canon_f32((a > b ? a : b) + margin);
        }
    }
}

static inline void dqbvh_prim_bounds(const ivp_softbody_inst_t *sb, uint32_t prim_id, float *box)
{
    const bool rod = sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD;
    const uint32_t n = rod ? 2u : 3u;
    const uint32_t *v = (rod ? sb->mesh->edge_indices : sb->tri_nodes) + (size_t)prim_id * n;
    memcpy(box, sb->qbvh.node_boxes + (size_t)v[0] * IVP_SOFT_BOX_STRIDE, IVP_SOFT_BOX_STRIDE * sizeof(float));
    for (uint32_t i = 1u; i < n; ++i) {
        const float *nb = sb->qbvh.node_boxes + (size_t)v[i] * IVP_SOFT_BOX_STRIDE;
        for (int d = 0; d < 3; ++d) {
            if (nb[d] < box[d]) box[d] = nb[d];
            if (nb[d + 4] > box[d + 4]) box[d + 4] = nb[d + 4];
        }
    }
}

static inline float dqbvh_prim_centroid_axis(const ivp_softbody_inst_t *sb,
                                             uint32_t prim_id,
                                             int axis)
{
    const ivp_real_t *p = axis == 0 ? sb->nodes.pos_x
                        : axis == 1 ? sb->nodes.pos_y
                                    : sb->nodes.pos_z;
    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        const uint32_t a = sb->mesh->edge_indices[(size_t)prim_id * 2u + 0u];
        const uint32_t b = sb->mesh->edge_indices[(size_t)prim_id * 2u + 1u];
        return 0.5f * ((float)p[a] + (float)p[b]);
    }
    const uint32_t v0 = sb->tri_nodes[(size_t)prim_id * 3u + 0u];
    const uint32_t v1 = sb->tri_nodes[(size_t)prim_id * 3u + 1u];
    const uint32_t v2 = sb->tri_nodes[(size_t)prim_id * 3u + 2u];
    return ((float)p[v0] + (float)p[v1] + (float)p[v2]) * (1.0f / 3.0f);
}

/* Partition prims[start..end) into 2 halves along longest centroid axis. */
static uint32_t dqbvh_partition_range(const ivp_softbody_inst_t *sb,
                                      uint32_t *prims,
                                      uint32_t start,
                                      uint32_t end)
{
    float cmin[3] = { FLT_MAX, FLT_MAX, FLT_MAX };
    float cmax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
    for (uint32_t i = start; i < end; ++i) {
        const uint32_t pid = prims[i];
        for (int a = 0; a < 3; ++a) {
            float c = dqbvh_prim_centroid_axis(sb, pid, a);
            if (c < cmin[a]) cmin[a] = c;
            if (c > cmax[a]) cmax[a] = c;
        }
    }
    int axis = 0;
    float ext = cmax[0] - cmin[0];
    if (cmax[1] - cmin[1] > ext) { axis = 1; ext = cmax[1] - cmin[1]; }
    if (cmax[2] - cmin[2] > ext) { axis = 2; ext = cmax[2] - cmin[2]; }

    const uint32_t mid_fallback = start + (end - start) / 2u;
    if (ext < 1.0e-7f) return mid_fallback;

    const float pivot = 0.5f * (cmin[axis] + cmax[axis]);
    uint32_t lo = start;
    uint32_t hi = end;
    while (lo < hi) {
        if (dqbvh_prim_centroid_axis(sb, prims[lo], axis) < pivot) {
            lo++;
        } else {
            hi--;
            uint32_t tmp = prims[lo];
            prims[lo] = prims[hi];
            prims[hi] = tmp;
        }
    }
    if (lo == start || lo == end) return mid_fallback;
    return lo;
}

static void dqbvh_init_node_empty(ivp_dqbvh_node_t *node, int32_t parent, int32_t parent_lane)
{
    for (int k = 0; k < 4; ++k) {
        node->min_x[k] = FLT_MAX;
        node->max_x[k] = -FLT_MAX;
        node->min_y[k] = FLT_MAX;
        node->max_y[k] = -FLT_MAX;
        node->min_z[k] = FLT_MAX;
        node->max_z[k] = -FLT_MAX;
        node->child[k] = IVP_DQBVH_CHILD_EMPTY;
        node->leaf_count[k] = 0;
    }
    node->parent = parent;
    node->parent_lane = parent_lane;
    node->pad[0] = 0u;
    node->pad[1] = 0u;
}

typedef struct dqbvh_build_task {
    int32_t  node_idx;
    uint32_t start;
    uint32_t end;
} dqbvh_build_task_t;

/* Which side k, k + 1 of the triangle runs between the nodes, or -1 */
static int dqbvh_tri_edge(const ivp_softbody_inst_t *sb, uint32_t t, uint32_t v0, uint32_t v1)
{
    const uint32_t *tv = sb->tri_nodes + (size_t)t * 3u;
    for (int k = 0; k < 3; ++k) {
        const uint32_t p = tv[k], r = tv[(k + 1) % 3];
        if ((p == v0 && r == v1) || (p == v1 && r == v0)) return k;
    }
    return -1;
}

/* Triangles share nodes and edges: let one of them test each for collision. */
static void dqbvh_assign_features(ivp_softbody_inst_t *sb)
{
    const ivp_dqbvh_t *q = &sb->qbvh;
    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD || sb->tri_cap == 0u) return;
    memset(sb->node_has_tri, 0, (size_t)sb->nodes.count);
    for (uint32_t i = 0u; i < q->prim_count; ++i) {
        const uint32_t t = q->prim_indices[i];
        uint8_t bits = 0x38u;
        for (uint32_t k = 0u; k < 3u; ++k) {
            const uint32_t v = sb->tri_nodes[(size_t)t * 3u + k];
            if (!sb->node_has_tri[v]) bits |= (uint8_t)(1u << k);
            sb->node_has_tri[v] = 1u;
        }
        sb->tri_features[t] = bits;
    }
    if (sb->mesh->kind != IVP_SOFTBODY_CLOTH_SHELL) return;
    for (uint32_t b = 0u; b < sb->mesh->bend_count; ++b) {
        if (!sb->bend_alive[b]) continue;
        const uint32_t v0 = sb->bend_nodes[(size_t)b * 4u + 0u];
        const uint32_t v1 = sb->bend_nodes[(size_t)b * 4u + 1u];
        const uint32_t ta = sb->mesh->bends[b].tri_a;
        const uint32_t tb = sb->mesh->bends[b].tri_b;
        if (!sb->tri_alive[ta] || dqbvh_tri_edge(sb, ta, v0, v1) < 0) continue;
        const int k = dqbvh_tri_edge(sb, tb, v0, v1);
        if (k >= 0) sb->tri_features[tb] &= (uint8_t)~(8u << k);
    }
}

void ivp_dqbvh_build(ivp_softbody_inst_t *sb)
{
    ivp_dqbvh_t *q = &sb->qbvh;
    q->node_count = 0u;
    q->root_index = -1;

    uint32_t pcount = 0u;
    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        for (uint32_t e = 0u; e < sb->mesh->edge_count && pcount < q->prim_cap; ++e) {
            if (sb->rod_edge_alive[e]) q->prim_indices[pcount++] = e;
        }
    } else if (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL) {
        for (uint32_t t = 0u; t < sb->active_tri_count && pcount < q->prim_cap; ++t) {
            if (sb->tri_alive[t]) q->prim_indices[pcount++] = t;
        }
    } else {
        for (uint32_t t = 0u; t < sb->active_tri_count && pcount < q->prim_cap; ++t) {
            q->prim_indices[pcount++] = t;
        }
    }
    q->prim_count = pcount;
    dqbvh_assign_features(sb);
    if (pcount == 0u || q->node_cap == 0u) {
        sb->qbvh_topology_dirty = false;
        return;
    }

    dqbvh_build_task_t stack[DQBVH_STACK_CAP];
    uint32_t sp = 0u;

    q->root_index = 0;
    q->node_count = 1u;
    dqbvh_init_node_empty(&q->nodes[0], -1, -1);
    stack[sp].node_idx = 0;
    stack[sp].start = 0u;
    stack[sp].end = pcount;
    sp++;

    while (sp > 0u) {
        dqbvh_build_task_t cur = stack[--sp];
        ivp_dqbvh_node_t *node = &q->nodes[cur.node_idx];

        /* Split [start, end) into up to 4 child spans */
        uint32_t s[4], e[4];
        uint32_t n_children = 0u;
        const uint32_t len = cur.end - cur.start;
        if (len <= DQBVH_LEAF_MAX) {
            s[0] = cur.start; e[0] = cur.end;
            n_children = 1u;
        } else {
            uint32_t mid = dqbvh_partition_range(sb, q->prim_indices, cur.start, cur.end);
            uint32_t l_len = mid - cur.start;
            uint32_t r_len = cur.end - mid;
            if (l_len > DQBVH_LEAF_MAX) {
                uint32_t lm = dqbvh_partition_range(sb, q->prim_indices, cur.start, mid);
                s[n_children] = cur.start; e[n_children] = lm; n_children++;
                s[n_children] = lm;        e[n_children] = mid; n_children++;
            } else {
                s[n_children] = cur.start; e[n_children] = mid; n_children++;
            }
            if (r_len > DQBVH_LEAF_MAX) {
                uint32_t rm = dqbvh_partition_range(sb, q->prim_indices, mid, cur.end);
                s[n_children] = mid;       e[n_children] = rm; n_children++;
                s[n_children] = rm;        e[n_children] = cur.end; n_children++;
            } else {
                s[n_children] = mid;       e[n_children] = cur.end; n_children++;
            }
        }

        for (uint32_t k = 0u; k < n_children; ++k) {
            uint32_t clen = e[k] - s[k];
            if (clen <= DQBVH_LEAF_MAX || q->node_count >= q->node_cap || sp >= DQBVH_STACK_CAP) {
                node->child[k] = -(int32_t)(s[k] + 1u);
                node->leaf_count[k] = (int32_t)clen;
            } else {
                int32_t child_idx = (int32_t)(q->node_count++);
                dqbvh_init_node_empty(&q->nodes[child_idx], cur.node_idx, (int32_t)k);
                node->child[k] = child_idx;
                node->leaf_count[k] = 0;
                stack[sp].node_idx = child_idx;
                stack[sp].start = s[k];
                stack[sp].end = e[k];
                sp++;
            }
        }
    }

    sb->qbvh_topology_dirty = false;
    ivp_dqbvh_refit(sb, (float)sb->material.thickness);
}

/* ── O(N) bottom-up 4-wide SIMD refit ───────────────── */

/* Because nodes are allocated in strict top-down parent-before-child order,
 * iterating i = node_count - 1 down to 0 guarantees every child is refitted
 * before its parent with zero recursion and zero stack allocations! */
static void dqbvh_refit_impl(ivp_softbody_inst_t *sb, float fat_margin,
                             const ivp_real_t *const from[3])
{
    ivp_dqbvh_t *q = &sb->qbvh;
    if (sb->qbvh_topology_dirty || q->root_index < 0 || q->node_count == 0u) {
        ivp_dqbvh_build(sb);
        if (q->root_index < 0 || q->node_count == 0u) return;
    }

    dqbvh_refit_nodes(sb, fat_margin > 0.0f ? fat_margin : 0.0f, from);
    for (int32_t ni = (int32_t)q->node_count - 1; ni >= 0; --ni) {
        ivp_dqbvh_node_t *node = &q->nodes[ni];
        for (int k = 0; k < 4; ++k) {
            int32_t ch = node->child[k];
            if (ch == IVP_DQBVH_CHILD_EMPTY) continue;

            if (ch < 0) {
                /* Leaf lane: compute union AABB */
                const uint32_t start = (uint32_t)(-ch - 1);
                const uint32_t count = (uint32_t)node->leaf_count[k];
                float bmin[3] = { FLT_MAX, FLT_MAX, FLT_MAX };
                float bmax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
                for (uint32_t i = start; i < start + count; ++i) {
                    float *box = q->prim_boxes + (size_t)i * IVP_SOFT_BOX_STRIDE;
                    dqbvh_prim_bounds(sb, q->prim_indices[i], box);
                    for (int d = 0; d < 3; ++d) {
                        if (box[d] < bmin[d]) bmin[d] = box[d];
                        if (box[d + 4] > bmax[d]) bmax[d] = box[d + 4];
                    }
                }
                node->min_x[k] = bmin[0];
                node->min_y[k] = bmin[1];
                node->min_z[k] = bmin[2];
                node->max_x[k] = bmax[0];
                node->max_y[k] = bmax[1];
                node->max_z[k] = bmax[2];
            } else {
                /* Internal child: 4-wide SIMD horizontal min/max reduction */
                const ivp_dqbvh_node_t *cn = &q->nodes[ch];
#if IVP_ARM64_NEON
                float32x4_t vx0 = vld1q_f32(cn->min_x);
                float32x4_t vx1 = vld1q_f32(cn->max_x);
                float32x4_t vy0 = vld1q_f32(cn->min_y);
                float32x4_t vy1 = vld1q_f32(cn->max_y);
                float32x4_t vz0 = vld1q_f32(cn->min_z);
                float32x4_t vz1 = vld1q_f32(cn->max_z);
                node->min_x[k] = vminvq_f32(vx0);
                node->max_x[k] = vmaxvq_f32(vx1);
                node->min_y[k] = vminvq_f32(vy0);
                node->max_y[k] = vmaxvq_f32(vy1);
                node->min_z[k] = vminvq_f32(vz0);
                node->max_z[k] = vmaxvq_f32(vz1);
#else
                float mn_x = FLT_MAX, mx_x = -FLT_MAX;
                float mn_y = FLT_MAX, mx_y = -FLT_MAX;
                float mn_z = FLT_MAX, mx_z = -FLT_MAX;
                for (int c = 0; c < 4; ++c) {
                    if (cn->child[c] == IVP_DQBVH_CHILD_EMPTY) continue;
                    if (cn->min_x[c] < mn_x) mn_x = cn->min_x[c];
                    if (cn->max_x[c] > mx_x) mx_x = cn->max_x[c];
                    if (cn->min_y[c] < mn_y) mn_y = cn->min_y[c];
                    if (cn->max_y[c] > mx_y) mx_y = cn->max_y[c];
                    if (cn->min_z[c] < mn_z) mn_z = cn->min_z[c];
                    if (cn->max_z[c] > mx_z) mx_z = cn->max_z[c];
                }
                node->min_x[k] = mn_x; node->max_x[k] = mx_x;
                node->min_y[k] = mn_y; node->max_y[k] = mx_y;
                node->min_z[k] = mn_z; node->max_z[k] = mx_z;
#endif
            }
        }
    }

    /* Update root AABB summary */
    const ivp_dqbvh_node_t *root = &q->nodes[0];
    float rmin[3] = { FLT_MAX, FLT_MAX, FLT_MAX };
    float rmax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
    for (int k = 0; k < 4; ++k) {
        if (root->child[k] == IVP_DQBVH_CHILD_EMPTY) continue;
        if (root->min_x[k] < rmin[0]) rmin[0] = root->min_x[k];
        if (root->min_y[k] < rmin[1]) rmin[1] = root->min_y[k];
        if (root->min_z[k] < rmin[2]) rmin[2] = root->min_z[k];
        if (root->max_x[k] > rmax[0]) rmax[0] = root->max_x[k];
        if (root->max_y[k] > rmax[1]) rmax[1] = root->max_y[k];
        if (root->max_z[k] > rmax[2]) rmax[2] = root->max_z[k];
    }
    q->root_min[0] = rmin[0]; q->root_min[1] = rmin[1]; q->root_min[2] = rmin[2];
    q->root_max[0] = rmax[0]; q->root_max[1] = rmax[1]; q->root_max[2] = rmax[2];
}

void ivp_dqbvh_refit(ivp_softbody_inst_t *sb, float fat_margin)
{
    dqbvh_refit_impl(sb, fat_margin, NULL);
}

void ivp_dqbvh_refit_swept(ivp_softbody_inst_t *sb, float fat_margin)
{
    const ivp_real_t *const from[3] = {
        sb->nodes.last_psi_x, sb->nodes.last_psi_y, sb->nodes.last_psi_z
    };
    dqbvh_refit_impl(sb, fat_margin, from);
}

/* ── Pair traversal, within a body or between two ─ */

static inline uint32_t dqbvh_overlap_mask_4(const ivp_dqbvh_node_t *node,
                                            float bmin_x, float bmax_x,
                                            float bmin_y, float bmax_y,
                                            float bmin_z, float bmax_z)
{
#if IVP_ARM64_NEON
    /* A lane misses where one of these is negative, see ivp_soft_boxes_meet. */
    const float32x4_t x0 = vsubq_f32(vdupq_n_f32(bmax_x), vld1q_f32(node->min_x));
    const float32x4_t x1 = vsubq_f32(vld1q_f32(node->max_x), vdupq_n_f32(bmin_x));
    const float32x4_t y0 = vsubq_f32(vdupq_n_f32(bmax_y), vld1q_f32(node->min_y));
    const float32x4_t y1 = vsubq_f32(vld1q_f32(node->max_y), vdupq_n_f32(bmin_y));
    const float32x4_t z0 = vsubq_f32(vdupq_n_f32(bmax_z), vld1q_f32(node->min_z));
    const float32x4_t z1 = vsubq_f32(vld1q_f32(node->max_z), vdupq_n_f32(bmin_z));
    const uint32x4_t x = vorrq_u32(vreinterpretq_u32_f32(x0), vreinterpretq_u32_f32(x1));
    const uint32x4_t y = vorrq_u32(vreinterpretq_u32_f32(y0), vreinterpretq_u32_f32(y1));
    const uint32x4_t z = vorrq_u32(vreinterpretq_u32_f32(z0), vreinterpretq_u32_f32(z1));
    const uint32x4_t miss = vshrq_n_u32(vorrq_u32(vorrq_u32(x, y), z), 31);
    static const uint32_t bits[4] = { 1u, 2u, 4u, 8u };
    return 15u ^ vaddvq_u32(vmulq_u32(miss, vld1q_u32(bits)));
#elif IVP_X86_SSE2
    __m128 mx = _mm_and_ps(_mm_cmple_ps(_mm_loadu_ps(node->min_x), _mm_set1_ps(bmax_x)),
                           _mm_cmpge_ps(_mm_loadu_ps(node->max_x), _mm_set1_ps(bmin_x)));
    __m128 my = _mm_and_ps(_mm_cmple_ps(_mm_loadu_ps(node->min_y), _mm_set1_ps(bmax_y)),
                           _mm_cmpge_ps(_mm_loadu_ps(node->max_y), _mm_set1_ps(bmin_y)));
    __m128 mz = _mm_and_ps(_mm_cmple_ps(_mm_loadu_ps(node->min_z), _mm_set1_ps(bmax_z)),
                           _mm_cmpge_ps(_mm_loadu_ps(node->max_z), _mm_set1_ps(bmin_z)));
    return (uint32_t)_mm_movemask_ps(_mm_and_ps(_mm_and_ps(mx, my), mz));
#else
    uint32_t mask = 0u;
    for (int k = 0; k < 4; ++k) {
        if (node->min_x[k] <= bmax_x && node->max_x[k] >= bmin_x &&
            node->min_y[k] <= bmax_y && node->max_y[k] >= bmin_y &&
            node->min_z[k] <= bmax_z && node->max_z[k] >= bmin_z) {
            mask |= (1u << (unsigned)k);
        }
    }
    return mask;
#endif
}

typedef struct dqbvh_visit {
    ivp_softbody_inst_t  *sb;
    const ivp_dqbvh_t    *qa, *qb;  /* the same one within a body */
    ivp_soft_tri_pairs_fn fn;
    void                 *user;
    uint32_t              count;
    ivp_soft_tri_pair_t   pairs[IVP_SOFT_PAIR_BATCH];
} dqbvh_visit_t;

static inline uint32_t dqbvh_overlap_lane(const ivp_dqbvh_node_t *node,
                                          const ivp_dqbvh_node_t *of, int k)
{
    return dqbvh_overlap_mask_4(node, of->min_x[k], of->max_x[k], of->min_y[k], of->max_y[k],
                                of->min_z[k], of->max_z[k]);
}

static void dqbvh_flush_pairs(dqbvh_visit_t *v)
{
    if (v->count > 0u) v->fn(v->sb, v->pairs, v->count, v->user);
    v->count = 0u;
}

/* Lanes ka of the node na of the first tree and kb of nb of the second one are leaves. */
static void dqbvh_visit_leaves(dqbvh_visit_t *v,
                               const ivp_dqbvh_node_t *na, int ka,
                               const ivp_dqbvh_node_t *nb, int kb)
{
    const ivp_dqbvh_t *qa = v->qa, *qb = v->qb;
    const bool same_leaf = qa == qb && na == nb && ka == kb;
    const uint32_t a0 = (uint32_t)(-na->child[ka] - 1);
    const uint32_t b0 = (uint32_t)(-nb->child[kb] - 1);
    const uint32_t a1 = a0 + (uint32_t)na->leaf_count[ka];
    const uint32_t b1 = b0 + (uint32_t)nb->leaf_count[kb];
    const float leaf_b[IVP_SOFT_BOX_STRIDE] = {
        nb->min_x[kb], nb->min_y[kb], nb->min_z[kb], 0.0f,
        nb->max_x[kb], nb->max_y[kb], nb->max_z[kb], 0.0f
    };
    for (uint32_t i = a0; i < a1; ++i) {
        const float *box_a = qa->prim_boxes + (size_t)i * IVP_SOFT_BOX_STRIDE;
        if (!ivp_soft_boxes_meet(box_a, leaf_b)) continue;
        uint32_t j = same_leaf ? i + 1u : b0;
        while (j < b1) {
            /* Which of them meet is hard to predict: no branch on it. */
            const uint32_t room = IVP_SOFT_PAIR_BATCH - v->count;
            const uint32_t end = b1 - j < room ? b1 : j + room;
            uint32_t n = v->count;
            for (; j < end; ++j) {
                v->pairs[n].a = qa->prim_indices[i];
                v->pairs[n].b = qb->prim_indices[j];
                n += ivp_soft_boxes_meet(box_a, qb->prim_boxes + (size_t)j * IVP_SOFT_BOX_STRIDE);
            }
            v->count = n;
            if (n == IVP_SOFT_PAIR_BATCH) dqbvh_flush_pairs(v);
        }
    }
}

/* Two different subtrees; pa/ka and pb/kb are their lanes in the parent nodes. */
static void dqbvh_visit_cross(dqbvh_visit_t *v,
                              const ivp_dqbvh_node_t *pa, int ka,
                              const ivp_dqbvh_node_t *pb, int kb)
{
    const int32_t a = pa->child[ka];
    const int32_t b = pb->child[kb];
    if (a < 0 && b < 0) {
        dqbvh_visit_leaves(v, pa, ka, pb, kb);
        return;
    }
    if (a < 0) {
        const ivp_dqbvh_node_t *nb = &v->qb->nodes[b];
        const uint32_t mask = dqbvh_overlap_lane(nb, pa, ka);
        for (int j = 0; j < 4; ++j) {
            if (nb->child[j] != IVP_DQBVH_CHILD_EMPTY && (mask & (1u << (unsigned)j))) {
                dqbvh_visit_cross(v, pa, ka, nb, j);
            }
        }
        return;
    }
    const ivp_dqbvh_node_t *na = &v->qa->nodes[a];
    if (b < 0) {
        const uint32_t mask = dqbvh_overlap_lane(na, pb, kb);
        for (int i = 0; i < 4; ++i) {
            if (na->child[i] != IVP_DQBVH_CHILD_EMPTY && (mask & (1u << (unsigned)i))) {
                dqbvh_visit_cross(v, na, i, pb, kb);
            }
        }
        return;
    }
    const ivp_dqbvh_node_t *nb = &v->qb->nodes[b];
    for (int i = 0; i < 4; ++i) {
        if (na->child[i] == IVP_DQBVH_CHILD_EMPTY) continue;
        const uint32_t mask = dqbvh_overlap_lane(nb, na, i);
        for (int j = 0; j < 4; ++j) {
            if (nb->child[j] != IVP_DQBVH_CHILD_EMPTY && (mask & (1u << (unsigned)j))) {
                dqbvh_visit_cross(v, na, i, nb, j);
            }
        }
    }
}

static void dqbvh_visit_within(dqbvh_visit_t *v, int32_t ni)
{
    const ivp_dqbvh_node_t *n = &v->qa->nodes[ni];
    for (int i = 0; i < 4; ++i) {
        const int32_t ch = n->child[i];
        if (ch == IVP_DQBVH_CHILD_EMPTY) continue;
        if (ch < 0) {
            dqbvh_visit_leaves(v, n, i, n, i);
        } else {
            dqbvh_visit_within(v, ch);
        }
        const uint32_t mask = dqbvh_overlap_lane(n, n, i);
        for (int j = i + 1; j < 4; ++j) {
            if (n->child[j] != IVP_DQBVH_CHILD_EMPTY && (mask & (1u << (unsigned)j))) {
                dqbvh_visit_cross(v, n, i, n, j);
            }
        }
    }
}

void ivp_dqbvh_visit_self_pairs(ivp_softbody_inst_t *sb, float margin, bool swept,
                                ivp_soft_tri_pairs_fn fn, void *user)
{
    const ivp_real_t *const from[3] = {
        sb->nodes.interp_x, sb->nodes.interp_y, sb->nodes.interp_z
    };
    dqbvh_visit_t v;
    v.sb = sb;
    v.qa = v.qb = &sb->qbvh;
    v.fn = fn;
    v.user = user;
    v.count = 0u;
    dqbvh_refit_impl(sb, margin, swept ? from : NULL);
    if (sb->qbvh.root_index >= 0 && sb->qbvh.node_count > 0u) {
        dqbvh_visit_within(&v, sb->qbvh.root_index);
        dqbvh_flush_pairs(&v);
    }
}

void ivp_dqbvh_visit_body_pairs(ivp_softbody_inst_t *sb_a, ivp_softbody_inst_t *sb_b,
                                ivp_soft_tri_pairs_fn fn, void *user)
{
    const ivp_dqbvh_t *qa = &sb_a->qbvh, *qb = &sb_b->qbvh;
    if (qa->root_index < 0 || qa->node_count == 0u || qb->root_index < 0 || qb->node_count == 0u) return;
    dqbvh_visit_t v;
    v.sb = sb_a;
    v.qa = qa;
    v.qb = qb;
    v.fn = fn;
    v.user = user;
    v.count = 0u;
    const ivp_dqbvh_node_t *na = &qa->nodes[qa->root_index], *nb = &qb->nodes[qb->root_index];
    for (int i = 0; i < 4; ++i) {
        if (na->child[i] == IVP_DQBVH_CHILD_EMPTY) continue;
        const uint32_t mask = dqbvh_overlap_lane(nb, na, i);
        for (int j = 0; j < 4; ++j) {
            if (nb->child[j] != IVP_DQBVH_CHILD_EMPTY && (mask & (1u << (unsigned)j))) {
                dqbvh_visit_cross(&v, na, i, nb, j);
            }
        }
    }
    dqbvh_flush_pairs(&v);
}

/* Triangles below a node that meet the box of a rod segment */
static void dqbvh_visit_box(dqbvh_visit_t *v, int32_t ni, const float *box, uint32_t segment)
{
    const ivp_dqbvh_node_t *n = &v->qb->nodes[ni];
    const uint32_t mask = dqbvh_overlap_mask_4(n, box[0], box[4], box[1], box[5], box[2], box[6]);
    for (int i = 0; i < 4; ++i) {
        const int32_t ch = n->child[i];
        if (ch == IVP_DQBVH_CHILD_EMPTY || !(mask & (1u << (unsigned)i))) continue;
        if (ch >= 0) {
            dqbvh_visit_box(v, ch, box, segment);
            continue;
        }
        const uint32_t start = (uint32_t)(-ch - 1);
        for (uint32_t j = start; j < start + (uint32_t)n->leaf_count[i]; ++j) {
            if (!ivp_soft_boxes_meet(box, v->qb->prim_boxes + (size_t)j * IVP_SOFT_BOX_STRIDE)) continue;
            v->pairs[v->count].a = segment;
            v->pairs[v->count].b = v->qb->prim_indices[j];
            if (++v->count == IVP_SOFT_PAIR_BATCH) dqbvh_flush_pairs(v);
        }
    }
}

void ivp_dqbvh_visit_rod_pairs(ivp_softbody_inst_t *rod, ivp_softbody_inst_t *sb,
                               ivp_soft_tri_pairs_fn fn, void *user)
{
    if (sb->qbvh.root_index < 0 || sb->qbvh.node_count == 0u) return;
    dqbvh_visit_t v;
    v.sb = rod;
    v.qa = NULL;
    v.qb = &sb->qbvh;
    v.fn = fn;
    v.user = user;
    v.count = 0u;
    for (uint32_t e = 0u; e < rod->mesh->edge_count; ++e) {
        if (!rod->rod_edge_alive[e]) continue;
        const uint32_t *ends = rod->mesh->edge_indices + (size_t)e * 2u;
        const float *p = rod->qbvh.node_boxes + (size_t)ends[0] * IVP_SOFT_BOX_STRIDE;
        const float *q = rod->qbvh.node_boxes + (size_t)ends[1] * IVP_SOFT_BOX_STRIDE;
        float box[IVP_SOFT_BOX_STRIDE] = { 0.0f };
        for (int d = 0; d < 3; ++d) {
            box[d] = p[d] < q[d] ? p[d] : q[d];
            box[d + 4] = p[d + 4] > q[d + 4] ? p[d + 4] : q[d + 4];
        }
        dqbvh_visit_box(&v, sb->qbvh.root_index, box, e);
    }
    dqbvh_flush_pairs(&v);
}

static bool dqbvh_collect_at(const ivp_dqbvh_t *qb, int32_t ni, const float *box,
                             uint32_t *out, uint32_t cap, uint32_t *count)
{
    const ivp_dqbvh_node_t *n = &qb->nodes[ni];
    const uint32_t mask = dqbvh_overlap_mask_4(n, box[0], box[4], box[1], box[5], box[2], box[6]);
    for (int i = 0; i < 4; ++i) {
        const int32_t ch = n->child[i];
        if (ch == IVP_DQBVH_CHILD_EMPTY || !(mask & (1u << (unsigned)i))) continue;
        if (ch >= 0) {
            if (!dqbvh_collect_at(qb, ch, box, out, cap, count)) return false;
            continue;
        }
        const uint32_t start = (uint32_t)(-ch - 1);
        for (uint32_t j = start; j < start + (uint32_t)n->leaf_count[i]; ++j) {
            if (!ivp_soft_boxes_meet(box, qb->prim_boxes + (size_t)j * IVP_SOFT_BOX_STRIDE)) continue;
            if (*count == cap) return false;
            out[(*count)++] = qb->prim_indices[j];
        }
    }
    return true;
}

bool ivp_dqbvh_collect_at(const ivp_softbody_inst_t *sb, const float p[3],
                          uint32_t *out, uint32_t cap, uint32_t *count)
{
    const float box[IVP_SOFT_BOX_STRIDE] = { p[0], p[1], p[2], 0.0f, p[0], p[1], p[2], 0.0f };
    *count = 0u;
    if (sb->qbvh.root_index < 0 || !dqbvh_collect_at(&sb->qbvh, sb->qbvh.root_index, box, out, cap, count)) return false;
    /* Ascending, as in a walk over all triangles */
    for (uint32_t i = 1u; i < *count; ++i) {
        const uint32_t key = out[i];
        uint32_t j = i;
        for (; j > 0u && out[j - 1u] > key; --j) out[j] = out[j - 1u];
        out[j] = key;
    }
    return true;
}

void ivp_dqbvh_refit_substep(ivp_softbody_inst_t *sb, float margin)
{
    const ivp_real_t *const from[3] = {
        sb->nodes.interp_x, sb->nodes.interp_y, sb->nodes.interp_z
    };
    dqbvh_refit_impl(sb, margin, from);
}

void ivp_dqbvh_refit_node_boxes(ivp_softbody_inst_t *sb, float margin, bool swept)
{
    const ivp_real_t *const from[3] = {
        sb->nodes.interp_x, sb->nodes.interp_y, sb->nodes.interp_z
    };
    dqbvh_refit_nodes(sb, margin, swept ? from : NULL);
}

/* ── AT-interpolated raycast against active triangles or rod capsules ───── */

static bool dqbvh_ray_aabb_hit(const double orig[3], const double inv_dir[3],
                               double t_max,
                               float bmin_x, float bmax_x,
                               float bmin_y, float bmax_y,
                               float bmin_z, float bmax_z)
{
    const double tx1 = ((double)bmin_x - orig[0]) * inv_dir[0];
    const double tx2 = ((double)bmax_x - orig[0]) * inv_dir[0];
    double tmin = tx1 < tx2 ? tx1 : tx2;
    double tmax = tx1 > tx2 ? tx1 : tx2;

    const double ty1 = ((double)bmin_y - orig[1]) * inv_dir[1];
    const double ty2 = ((double)bmax_y - orig[1]) * inv_dir[1];
    const double ty_lo = ty1 < ty2 ? ty1 : ty2;
    const double ty_hi = ty1 > ty2 ? ty1 : ty2;
    if (ty_lo > tmin) tmin = ty_lo;
    if (ty_hi < tmax) tmax = ty_hi;

    const double tz1 = ((double)bmin_z - orig[2]) * inv_dir[2];
    const double tz2 = ((double)bmax_z - orig[2]) * inv_dir[2];
    const double tz_lo = tz1 < tz2 ? tz1 : tz2;
    const double tz_hi = tz1 > tz2 ? tz1 : tz2;
    if (tz_lo > tmin) tmin = tz_lo;
    if (tz_hi < tmax) tmax = tz_hi;

    return tmax >= (tmin > 0.0 ? tmin : 0.0) && tmin <= t_max;
}

bool ivp_dqbvh_raycast_interp(const ivp_softbody_inst_t *sb,
                              const ivp_vec3r_t *start_ws,
                              const ivp_vec3r_t *dir_unit_ws,
                              ivp_real_t max_length,
                              ivp_soft_ray_hit_t *out_hit)
{
    const ivp_dqbvh_t *q = &sb->qbvh;
    if (q->root_index < 0 || q->node_count == 0u) return false;

    const double orig[3] = {
        (double)start_ws->k[0], (double)start_ws->k[1], (double)start_ws->k[2]
    };
    const double dir[3] = {
        (double)dir_unit_ws->k[0], (double)dir_unit_ws->k[1], (double)dir_unit_ws->k[2]
    };
    const double inv_dir[3] = {
        fabs(dir[0]) > 1.0e-12 ? (1.0 / dir[0]) : (dir[0] >= 0.0 ? 1.0e12 : -1.0e12),
        fabs(dir[1]) > 1.0e-12 ? (1.0 / dir[1]) : (dir[1] >= 0.0 ? 1.0e12 : -1.0e12),
        fabs(dir[2]) > 1.0e-12 ? (1.0 / dir[2]) : (dir[2] >= 0.0 ? 1.0e12 : -1.0e12)
    };

    /* Early reject against swept raycast AABB covering [last_psi, next_psi]. */
    if (!dqbvh_ray_aabb_hit(orig, inv_dir, (double)max_length,
                            (float)sb->raycast_aabb_min.k[0], (float)sb->raycast_aabb_max.k[0],
                            (float)sb->raycast_aabb_min.k[1], (float)sb->raycast_aabb_max.k[1],
                            (float)sb->raycast_aabb_min.k[2], (float)sb->raycast_aabb_max.k[2])) {
        return false;
    }

    /* Nodes are already swept-refitted across [last_psi, pos] at PSI end. */
    const float pad = (float)sb->material.thickness + 0.02f;

    double best_t = (double)max_length;
    bool hit = false;
    ivp_soft_ray_hit_t local_hit;
    memset(&local_hit, 0, sizeof(local_hit));

    int32_t stack[DQBVH_STACK_CAP];
    uint32_t sp = 0u;
    stack[sp++] = q->root_index;

    const ivp_real_t *px = sb->nodes.interp_x;
    const ivp_real_t *py = sb->nodes.interp_y;
    const ivp_real_t *pz = sb->nodes.interp_z;

    while (sp > 0u) {
        const ivp_dqbvh_node_t *node = &q->nodes[stack[--sp]];
        for (int k = 0; k < 4; ++k) {
            const int32_t ch = node->child[k];
            if (ch == IVP_DQBVH_CHILD_EMPTY) continue;
            if (!dqbvh_ray_aabb_hit(orig, inv_dir, best_t,
                                    node->min_x[k] - pad, node->max_x[k] + pad,
                                    node->min_y[k] - pad, node->max_y[k] + pad,
                                    node->min_z[k] - pad, node->max_z[k] + pad)) {
                continue;
            }
            if (ch >= 0) {
                if (sp < DQBVH_STACK_CAP) stack[sp++] = ch;
                continue;
            }

            const uint32_t start = (uint32_t)(-ch - 1);
            const uint32_t count = (uint32_t)node->leaf_count[k];
            for (uint32_t i = 0u; i < count; ++i) {
                const uint32_t pid = q->prim_indices[start + i];
                if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
                    /* Ray vs rod capsule segment (sphere sweep approximation) */
                    const uint32_t a = sb->mesh->edge_indices[(size_t)pid * 2u + 0u];
                    const uint32_t b = sb->mesh->edge_indices[(size_t)pid * 2u + 1u];
                    const double ax = (double)px[a], ay = (double)py[a], az = (double)pz[a];
                    const double bx = (double)px[b], by = (double)py[b], bz = (double)pz[b];
                    const double ux = bx - ax, uy = by - ay, uz = bz - az;
                    const double wx = orig[0] - ax, wy = orig[1] - ay, wz = orig[2] - az;
                    const double a_dot = dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2];
                    const double b_dot = dir[0] * ux + dir[1] * uy + dir[2] * uz;
                    const double c_dot = ux * ux + uy * uy + uz * uz;
                    const double d_dot = dir[0] * wx + dir[1] * wy + dir[2] * wz;
                    const double e_dot = ux * wx + uy * wy + uz * wz;
                    const double denom = a_dot * c_dot - b_dot * b_dot;
                    double s_seg = 0.0;
                    double t_ray = 0.0;
                    if (denom > 1.0e-12) {
                        s_seg = (a_dot * e_dot - b_dot * d_dot) / denom;
                        if (s_seg < 0.0) s_seg = 0.0;
                        if (s_seg > 1.0) s_seg = 1.0;
                    }
                    t_ray = (b_dot * s_seg - d_dot) / (a_dot > 1.0e-12 ? a_dot : 1.0);
                    if (t_ray < 0.0 || t_ray >= best_t) continue;
                    const double qx = orig[0] + dir[0] * t_ray - (ax + ux * s_seg);
                    const double qy = orig[1] + dir[1] * t_ray - (ay + uy * s_seg);
                    const double qz = orig[2] + dir[2] * t_ray - (az + uz * s_seg);
                    const double dist2 = qx * qx + qy * qy + qz * qz;
                    const double r = (double)sb->material.thickness;
                    if (dist2 <= r * r) {
                        best_t = t_ray;
                        hit = true;
                        local_hit.hit_distance = (ivp_real_t)t_ray;
                        local_hit.hit_point_ws = ivp_vec3r(
                            (ivp_real_t)(orig[0] + dir[0] * t_ray),
                            (ivp_real_t)(orig[1] + dir[1] * t_ray),
                            (ivp_real_t)(orig[2] + dir[2] * t_ray));
                        double dlen = sqrt(dist2);
                        if (dlen > 1.0e-9) {
                            local_hit.hit_normal_ws = ivp_vec3r(
                                (ivp_real_t)(qx / dlen),
                                (ivp_real_t)(qy / dlen),
                                (ivp_real_t)(qz / dlen));
                        } else {
                            local_hit.hit_normal_ws = ivp_vec3r(
                                (ivp_real_t)(-dir[0]), (ivp_real_t)(-dir[1]), (ivp_real_t)(-dir[2]));
                        }
                        local_hit.tri_index = pid;
                        local_hit.nearest_node = s_seg < 0.5 ? a : b;
                        local_hit.barycentric[0] = (float)(1.0 - s_seg);
                        local_hit.barycentric[1] = (float)s_seg;
                        local_hit.barycentric[2] = 0.0f;
                    }
                    continue;
                }

                /* Double-sided Moller-Trumbore triangle intersection */
                const uint32_t v0 = sb->tri_nodes[(size_t)pid * 3u + 0u];
                const uint32_t v1 = sb->tri_nodes[(size_t)pid * 3u + 1u];
                const uint32_t v2 = sb->tri_nodes[(size_t)pid * 3u + 2u];
                const double p0[3] = { (double)px[v0], (double)py[v0], (double)pz[v0] };
                const double e1[3] = { (double)px[v1] - p0[0], (double)py[v1] - p0[1], (double)pz[v1] - p0[2] };
                const double e2[3] = { (double)px[v2] - p0[0], (double)py[v2] - p0[1], (double)pz[v2] - p0[2] };

                const double hx = dir[1] * e2[2] - dir[2] * e2[1];
                const double hy = dir[2] * e2[0] - dir[0] * e2[2];
                const double hz = dir[0] * e2[1] - dir[1] * e2[0];
                const double det = e1[0] * hx + e1[1] * hy + e1[2] * hz;
                if (fabs(det) < 1.0e-12) continue;
                const double inv_det = 1.0 / det;
                const double sx = orig[0] - p0[0];
                const double sy = orig[1] - p0[1];
                const double sz = orig[2] - p0[2];
                const double u = (sx * hx + sy * hy + sz * hz) * inv_det;
                if (u < -1.0e-6 || u > 1.0 + 1.0e-6) continue;
                const double qx = sy * e1[2] - sz * e1[1];
                const double qy = sz * e1[0] - sx * e1[2];
                const double qz = sx * e1[1] - sy * e1[0];
                const double v = (dir[0] * qx + dir[1] * qy + dir[2] * qz) * inv_det;
                if (v < -1.0e-6 || u + v > 1.0 + 1.0e-6) continue;
                const double t = (e2[0] * qx + e2[1] * qy + e2[2] * qz) * inv_det;
                if (t < 0.0 || t >= best_t) continue;

                best_t = t;
                hit = true;
                double nx = e1[1] * e2[2] - e1[2] * e2[1];
                double ny = e1[2] * e2[0] - e1[0] * e2[2];
                double nz = e1[0] * e2[1] - e1[1] * e2[0];
                double nlen = sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen > 1.0e-12) {
                    nx /= nlen; ny /= nlen; nz /= nlen;
                    if (nx * dir[0] + ny * dir[1] + nz * dir[2] > 0.0) {
                        nx = -nx; ny = -ny; nz = -nz;
                    }
                } else {
                    nx = -dir[0]; ny = -dir[1]; nz = -dir[2];
                }
                const double w0 = 1.0 - u - v;
                local_hit.hit_distance = (ivp_real_t)t;
                local_hit.hit_point_ws = ivp_vec3r(
                    (ivp_real_t)(orig[0] + dir[0] * t),
                    (ivp_real_t)(orig[1] + dir[1] * t),
                    (ivp_real_t)(orig[2] + dir[2] * t));
                local_hit.hit_normal_ws = ivp_vec3r((ivp_real_t)nx, (ivp_real_t)ny, (ivp_real_t)nz);
                local_hit.tri_index = pid;
                local_hit.barycentric[0] = (float)w0;
                local_hit.barycentric[1] = (float)u;
                local_hit.barycentric[2] = (float)v;
                if (w0 >= u && w0 >= v) local_hit.nearest_node = v0;
                else if (u >= v) local_hit.nearest_node = v1;
                else local_hit.nearest_node = v2;
            }
        }
    }

    if (hit && out_hit) {
        local_hit.handle.slot = sb->slot;
        local_hit.handle.generation = sb->generation;
        *out_hit = local_hit;
    }
    return hit;
}
