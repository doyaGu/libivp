/* ivp_deform_qbvh.c -- Dynamic 4-way SoA SIMD QBVH with O(N) bottom-up refit,
 * Provot-Volino surface normal-cone self-collision pruning, and AT raycast.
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

/* ── Primitive AABB & normal helpers ────────────────────────────────────── */

static inline void dqbvh_prim_bounds_and_normal(
    const ivp_softbody_inst_t *sb,
    uint32_t prim_id,
    bool swept_psi,
    float margin,
    float out_min[3],
    float out_max[3],
    float out_n[3])
{
    const ivp_real_t *px = sb->nodes.pos_x;
    const ivp_real_t *py = sb->nodes.pos_y;
    const ivp_real_t *pz = sb->nodes.pos_z;

    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        const uint32_t a = sb->mesh->edge_indices[(size_t)prim_id * 2u + 0u];
        const uint32_t b = sb->mesh->edge_indices[(size_t)prim_id * 2u + 1u];
        const float ax = (float)px[a], ay = (float)py[a], az = (float)pz[a];
        const float bx = (float)px[b], by = (float)py[b], bz = (float)pz[b];
        float mn_x = ax < bx ? ax : bx;
        float mx_x = ax > bx ? ax : bx;
        float mn_y = ay < by ? ay : by;
        float mx_y = ay > by ? ay : by;
        float mn_z = az < bz ? az : bz;
        float mx_z = az > bz ? az : bz;
        if (swept_psi) {
            const float la_x = (float)sb->nodes.last_psi_x[a];
            const float la_y = (float)sb->nodes.last_psi_y[a];
            const float la_z = (float)sb->nodes.last_psi_z[a];
            const float lb_x = (float)sb->nodes.last_psi_x[b];
            const float lb_y = (float)sb->nodes.last_psi_y[b];
            const float lb_z = (float)sb->nodes.last_psi_z[b];
            if (la_x < mn_x) mn_x = la_x;
            if (la_x > mx_x) mx_x = la_x;
            if (lb_x < mn_x) mn_x = lb_x;
            if (lb_x > mx_x) mx_x = lb_x;
            if (la_y < mn_y) mn_y = la_y;
            if (la_y > mx_y) mx_y = la_y;
            if (lb_y < mn_y) mn_y = lb_y;
            if (lb_y > mx_y) mx_y = lb_y;
            if (la_z < mn_z) mn_z = la_z;
            if (la_z > mx_z) mx_z = la_z;
            if (lb_z < mn_z) mn_z = lb_z;
            if (lb_z > mx_z) mx_z = lb_z;
        }
        out_min[0] = ivp_soft_canon_f32(mn_x - margin);
        out_min[1] = ivp_soft_canon_f32(mn_y - margin);
        out_min[2] = ivp_soft_canon_f32(mn_z - margin);
        out_max[0] = ivp_soft_canon_f32(mx_x + margin);
        out_max[1] = ivp_soft_canon_f32(mx_y + margin);
        out_max[2] = ivp_soft_canon_f32(mx_z + margin);
        out_n[0] = 0.0f;
        out_n[1] = 0.0f;
        out_n[2] = 0.0f;
        return;
    }

    const uint32_t v0 = sb->tri_nodes[(size_t)prim_id * 3u + 0u];
    const uint32_t v1 = sb->tri_nodes[(size_t)prim_id * 3u + 1u];
    const uint32_t v2 = sb->tri_nodes[(size_t)prim_id * 3u + 2u];
    const float x0 = (float)px[v0], y0 = (float)py[v0], z0 = (float)pz[v0];
    const float x1 = (float)px[v1], y1 = (float)py[v1], z1 = (float)pz[v1];
    const float x2 = (float)px[v2], y2 = (float)py[v2], z2 = (float)pz[v2];

    float mn_x = x0 < x1 ? x0 : x1;
    if (x2 < mn_x) mn_x = x2;
    float mx_x = x0 > x1 ? x0 : x1;
    if (x2 > mx_x) mx_x = x2;

    float mn_y = y0 < y1 ? y0 : y1;
    if (y2 < mn_y) mn_y = y2;
    float mx_y = y0 > y1 ? y0 : y1;
    if (y2 > mx_y) mx_y = y2;

    float mn_z = z0 < z1 ? z0 : z1;
    if (z2 < mn_z) mn_z = z2;
    float mx_z = z0 > z1 ? z0 : z1;
    if (z2 > mx_z) mx_z = z2;

    if (swept_psi) {
        const uint32_t vs[3] = { v0, v1, v2 };
        for (int k = 0; k < 3; ++k) {
            const float lx = (float)sb->nodes.last_psi_x[vs[k]];
            const float ly = (float)sb->nodes.last_psi_y[vs[k]];
            const float lz = (float)sb->nodes.last_psi_z[vs[k]];
            if (lx < mn_x) mn_x = lx;
            if (lx > mx_x) mx_x = lx;
            if (ly < mn_y) mn_y = ly;
            if (ly > mx_y) mx_y = ly;
            if (lz < mn_z) mn_z = lz;
            if (lz > mx_z) mx_z = lz;
        }
    }

    out_min[0] = ivp_soft_canon_f32(mn_x - margin);
    out_min[1] = ivp_soft_canon_f32(mn_y - margin);
    out_min[2] = ivp_soft_canon_f32(mn_z - margin);
    out_max[0] = ivp_soft_canon_f32(mx_x + margin);
    out_max[1] = ivp_soft_canon_f32(mx_y + margin);
    out_max[2] = ivp_soft_canon_f32(mx_z + margin);

    const float e1x = x1 - x0, e1y = y1 - y0, e1z = z1 - z0;
    const float e2x = x2 - x0, e2y = y2 - y0, e2z = z2 - z0;
    float nx = e1y * e2z - e1z * e2y;
    float ny = e1z * e2x - e1x * e2z;
    float nz = e1x * e2y - e1y * e2x;
    const float nlen = sqrtf(nx * nx + ny * ny + nz * nz);
    if (nlen > 1.0e-12f) {
        const float inv = 1.0f / nlen;
        out_n[0] = ivp_soft_canon_f32(nx * inv);
        out_n[1] = ivp_soft_canon_f32(ny * inv);
        out_n[2] = ivp_soft_canon_f32(nz * inv);
    } else {
        out_n[0] = 0.0f;
        out_n[1] = 0.0f;
        out_n[2] = 0.0f;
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
        node->cone_nx[k] = 0.0f;
        node->cone_ny[k] = 0.0f;
        node->cone_nz[k] = 0.0f;
        node->cone_cos[k] = -1.0f;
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

/* ── O(N) bottom-up 4-wide SIMD refit + normal cone merge ───────────────── */

/* Because nodes are allocated in strict top-down parent-before-child order,
 * iterating i = node_count - 1 down to 0 guarantees every child is refitted
 * before its parent with zero recursion and zero stack allocations! */
static void dqbvh_refit_impl(ivp_softbody_inst_t *sb, float fat_margin, bool swept_psi)
{
    ivp_dqbvh_t *q = &sb->qbvh;
    if (sb->qbvh_topology_dirty || q->root_index < 0 || q->node_count == 0u) {
        ivp_dqbvh_build(sb);
        if (q->root_index < 0 || q->node_count == 0u) return;
    }

    const float margin = fat_margin > 0.0f ? fat_margin : 0.0f;
    for (int32_t ni = (int32_t)q->node_count - 1; ni >= 0; --ni) {
        ivp_dqbvh_node_t *node = &q->nodes[ni];
        for (int k = 0; k < 4; ++k) {
            int32_t ch = node->child[k];
            if (ch == IVP_DQBVH_CHILD_EMPTY) continue;

            if (ch < 0) {
                /* Leaf lane: compute union AABB + surface normal cone */
                const uint32_t start = (uint32_t)(-ch - 1);
                const uint32_t count = (uint32_t)node->leaf_count[k];
                float bmin[3] = { FLT_MAX, FLT_MAX, FLT_MAX };
                float bmax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
                float sum_n[3] = { 0.0f, 0.0f, 0.0f };
                float ns[DQBVH_LEAF_MAX][3];
                uint32_t n_valid = 0u;

                for (uint32_t i = 0u; i < count; ++i) {
                    float pmin[3], pmax[3], pn[3];
                    dqbvh_prim_bounds_and_normal(sb, q->prim_indices[start + i], swept_psi,
                                                 margin, pmin, pmax, pn);
                    if (pmin[0] < bmin[0]) bmin[0] = pmin[0];
                    if (pmin[1] < bmin[1]) bmin[1] = pmin[1];
                    if (pmin[2] < bmin[2]) bmin[2] = pmin[2];
                    if (pmax[0] > bmax[0]) bmax[0] = pmax[0];
                    if (pmax[1] > bmax[1]) bmax[1] = pmax[1];
                    if (pmax[2] > bmax[2]) bmax[2] = pmax[2];
                    const float n2 = pn[0] * pn[0] + pn[1] * pn[1] + pn[2] * pn[2];
                    if (n2 > 0.25f) {
                        sum_n[0] += pn[0];
                        sum_n[1] += pn[1];
                        sum_n[2] += pn[2];
                        if (n_valid < DQBVH_LEAF_MAX) {
                            ns[n_valid][0] = pn[0];
                            ns[n_valid][1] = pn[1];
                            ns[n_valid][2] = pn[2];
                            n_valid++;
                        }
                    }
                }
                node->min_x[k] = bmin[0];
                node->min_y[k] = bmin[1];
                node->min_z[k] = bmin[2];
                node->max_x[k] = bmax[0];
                node->max_y[k] = bmax[1];
                node->max_z[k] = bmax[2];

                const float slen = sqrtf(sum_n[0] * sum_n[0] + sum_n[1] * sum_n[1] + sum_n[2] * sum_n[2]);
                if (n_valid > 0u && slen > 1.0e-6f && count <= DQBVH_LEAF_MAX) {
                    const float inv = 1.0f / slen;
                    const float ax = sum_n[0] * inv;
                    const float ay = sum_n[1] * inv;
                    const float az = sum_n[2] * inv;
                    float min_dot = 1.0f;
                    for (uint32_t j = 0u; j < n_valid; ++j) {
                        float d = ax * ns[j][0] + ay * ns[j][1] + az * ns[j][2];
                        if (d < min_dot) min_dot = d;
                    }
                    node->cone_nx[k] = ivp_soft_canon_f32(ax);
                    node->cone_ny[k] = ivp_soft_canon_f32(ay);
                    node->cone_nz[k] = ivp_soft_canon_f32(az);
                    node->cone_cos[k] = ivp_soft_canon_f32(min_dot);
                } else {
                    node->cone_nx[k] = 0.0f;
                    node->cone_ny[k] = 0.0f;
                    node->cone_nz[k] = 0.0f;
                    node->cone_cos[k] = -1.0f;
                }
            } else {
                /* Internal child: 4-wide SIMD horizontal min/max reduction + cone merge */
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
                /* Conservative merge of child normal cones */
                float ax = 0.0f, ay = 0.0f, az = 0.0f;
                bool valid_cone = true;
                for (int c = 0; c < 4; ++c) {
                    if (cn->child[c] == IVP_DQBVH_CHILD_EMPTY) continue;
                    if (cn->cone_cos[c] <= 0.0f) {
                        valid_cone = false;
                        break;
                    }
                    ax += cn->cone_nx[c];
                    ay += cn->cone_ny[c];
                    az += cn->cone_nz[c];
                }
                float alen = sqrtf(ax * ax + ay * ay + az * az);
                if (valid_cone && alen > 1.0e-5f) {
                    ax /= alen; ay /= alen; az /= alen;
                    float max_ang = 0.0f;
                    for (int c = 0; c < 4; ++c) {
                        if (cn->child[c] == IVP_DQBVH_CHILD_EMPTY) continue;
                        float dot_a = ax * cn->cone_nx[c] + ay * cn->cone_ny[c] + az * cn->cone_nz[c];
                        if (dot_a > 1.0f) dot_a = 1.0f;
                        if (dot_a < -1.0f) dot_a = -1.0f;
                        float c_cos = cn->cone_cos[c];
                        if (c_cos > 1.0f) c_cos = 1.0f;
                        if (c_cos < -1.0f) c_cos = -1.0f;
                        float ang = acosf(dot_a) + acosf(c_cos);
                        if (ang > max_ang) max_ang = ang;
                    }
                    if (max_ang < 1.50f) { /* < ~86 deg -> strictly inside hemisphere */
                        node->cone_nx[k] = ivp_soft_canon_f32(ax);
                        node->cone_ny[k] = ivp_soft_canon_f32(ay);
                        node->cone_nz[k] = ivp_soft_canon_f32(az);
                        node->cone_cos[k] = ivp_soft_canon_f32(cosf(max_ang));
                    } else {
                        node->cone_nx[k] = 0.0f;
                        node->cone_ny[k] = 0.0f;
                        node->cone_nz[k] = 0.0f;
                        node->cone_cos[k] = -1.0f;
                    }
                } else {
                    node->cone_nx[k] = 0.0f;
                    node->cone_ny[k] = 0.0f;
                    node->cone_nz[k] = 0.0f;
                    node->cone_cos[k] = -1.0f;
                }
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
    dqbvh_refit_impl(sb, fat_margin, false);
}

void ivp_dqbvh_refit_swept(ivp_softbody_inst_t *sb, float fat_margin)
{
    dqbvh_refit_impl(sb, fat_margin, true);
}

/* ── Self-collision pair collector with Provot-Volino normal-cone culling ─ */

static inline bool dqbvh_tris_share_vertex(const uint32_t *tri_nodes,
                                           uint32_t ta, uint32_t tb)
{
    const uint32_t *va = tri_nodes + (size_t)ta * 3u;
    const uint32_t *vb = tri_nodes + (size_t)tb * 3u;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (va[i] == vb[j]) return true;
        }
    }
    return false;
}

static inline uint32_t dqbvh_overlap_mask_4(const ivp_dqbvh_node_t *node,
                                            float bmin_x, float bmax_x,
                                            float bmin_y, float bmax_y,
                                            float bmin_z, float bmax_z)
{
#if IVP_ARM64_NEON
    uint32x4_t mx = vandq_u32(vcleq_f32(vld1q_f32(node->min_x), vdupq_n_f32(bmax_x)),
                              vcgeq_f32(vld1q_f32(node->max_x), vdupq_n_f32(bmin_x)));
    uint32x4_t my = vandq_u32(vcleq_f32(vld1q_f32(node->min_y), vdupq_n_f32(bmax_y)),
                              vcgeq_f32(vld1q_f32(node->max_y), vdupq_n_f32(bmin_y)));
    uint32x4_t mz = vandq_u32(vcleq_f32(vld1q_f32(node->min_z), vdupq_n_f32(bmax_z)),
                              vcgeq_f32(vld1q_f32(node->max_z), vdupq_n_f32(bmin_z)));
    uint32x4_t hit = vandq_u32(vandq_u32(mx, my), mz);
    static const uint32_t bits[4] = { 1u, 2u, 4u, 8u };
    return vaddvq_u32(vandq_u32(hit, vld1q_u32(bits)));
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

typedef struct dqbvh_pair_task {
    int32_t a; /* >= 0: node index; < 0: -(leaf_start + 1) */
    int32_t b;
    int32_t a_cnt;
    int32_t b_cnt;
} dqbvh_pair_task_t;

uint32_t ivp_dqbvh_collect_self_pairs(const ivp_softbody_inst_t *sb,
                                      float margin,
                                      ivp_soft_self_pair_t *out_pairs,
                                      uint32_t max_pairs)
{
    const ivp_dqbvh_t *q = &sb->qbvh;
    if (!sb->self_collision || sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD ||
        q->root_index < 0 || q->node_count == 0u || max_pairs == 0u) {
        return 0u;
    }

    dqbvh_pair_task_t stack[DQBVH_STACK_CAP * 2u];
    uint32_t sp = 0u;
    uint32_t pair_count = 0u;

    stack[sp].a = q->root_index;
    stack[sp].b = q->root_index;
    stack[sp].a_cnt = 0;
    stack[sp].b_cnt = 0;
    sp++;

    while (sp > 0u && pair_count < max_pairs) {
        dqbvh_pair_task_t cur = stack[--sp];

        if (cur.a < 0 && cur.b < 0) {
            const uint32_t sa = (uint32_t)(-cur.a - 1);
            const uint32_t sb_st = (uint32_t)(-cur.b - 1);
            const uint32_t ca = (uint32_t)cur.a_cnt;
            const uint32_t cb = (uint32_t)cur.b_cnt;
            const bool same_leaf = (cur.a == cur.b);

            for (uint32_t i = 0u; i < ca && pair_count < max_pairs; ++i) {
                const uint32_t ta = q->prim_indices[sa + i];
                float amin[3], amax[3], an[3];
                dqbvh_prim_bounds_and_normal(sb, ta, false, margin, amin, amax, an);
                const uint32_t j_start = same_leaf ? (i + 1u) : 0u;
                for (uint32_t j = j_start; j < cb && pair_count < max_pairs; ++j) {
                    const uint32_t tb = q->prim_indices[sb_st + j];
                    if (ta == tb) continue;
                    if (dqbvh_tris_share_vertex(sb->tri_nodes, ta, tb)) continue;
                    float bmin[3], bmax[3], bn[3];
                    dqbvh_prim_bounds_and_normal(sb, tb, false, 0.0f, bmin, bmax, bn);
                    if (amax[0] < bmin[0] || amin[0] > bmax[0] ||
                        amax[1] < bmin[1] || amin[1] > bmax[1] ||
                        amax[2] < bmin[2] || amin[2] > bmax[2]) {
                        continue;
                    }
                    out_pairs[pair_count].tri_a = ta < tb ? ta : tb;
                    out_pairs[pair_count].tri_b = ta < tb ? tb : ta;
                    pair_count++;
                }
            }
            continue;
        }

        if (cur.a == cur.b) {
            /* Self-traversal of one internal node */
            const ivp_dqbvh_node_t *na = &q->nodes[cur.a];
            for (int i = 0; i < 4; ++i) {
                if (na->child[i] == IVP_DQBVH_CHILD_EMPTY) continue;
                /* Provot-Volino normal cone test applies only to intact smooth 2D cloth
                 * sheets where a tight normal cone (< 45 deg half-angle, cone_cos > 0.707)
                 * guarantees the connected patch cannot self-intersect. Never cull 3D tet
                 * volumes, torn meshes, or sharply folded subtrees. */
                const bool can_cone_cull =
                    (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL) &&
                    (sb->tear_count == 0u) &&
                    (na->cone_cos[i] > 0.707f);
                if (!can_cone_cull) {
                    if (sp < DQBVH_STACK_CAP * 2u) {
                        stack[sp].a = na->child[i];
                        stack[sp].b = na->child[i];
                        stack[sp].a_cnt = na->leaf_count[i];
                        stack[sp].b_cnt = na->leaf_count[i];
                        sp++;
                    }
                }
                /* Cross-lane pairs (i < j) */
                const uint32_t mask = dqbvh_overlap_mask_4(
                    na,
                    na->min_x[i] - margin, na->max_x[i] + margin,
                    na->min_y[i] - margin, na->max_y[i] + margin,
                    na->min_z[i] - margin, na->max_z[i] + margin);
                for (int j = i + 1; j < 4; ++j) {
                    if (na->child[j] == IVP_DQBVH_CHILD_EMPTY) continue;
                    if ((mask & (1u << (unsigned)j)) == 0u) continue;
                    if (sp < DQBVH_STACK_CAP * 2u) {
                        stack[sp].a = na->child[i];
                        stack[sp].b = na->child[j];
                        stack[sp].a_cnt = na->leaf_count[i];
                        stack[sp].b_cnt = na->leaf_count[j];
                        sp++;
                    }
                }
            }
            continue;
        }

        /* Cross-traversal: expand whichever side is an internal node */
        if (cur.a >= 0 && cur.b < 0) {
            const ivp_dqbvh_node_t *na = &q->nodes[cur.a];
            /* Compute leaf b's union AABB once */
            const uint32_t sb_st = (uint32_t)(-cur.b - 1);
            float bmin[3] = { FLT_MAX, FLT_MAX, FLT_MAX };
            float bmax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
            for (int j = 0; j < cur.b_cnt; ++j) {
                float pmin[3], pmax[3], pn[3];
                dqbvh_prim_bounds_and_normal(sb, q->prim_indices[sb_st + (uint32_t)j],
                                             false, margin, pmin, pmax, pn);
                for (int d = 0; d < 3; ++d) {
                    if (pmin[d] < bmin[d]) bmin[d] = pmin[d];
                    if (pmax[d] > bmax[d]) bmax[d] = pmax[d];
                }
            }
            const uint32_t mask = dqbvh_overlap_mask_4(
                na, bmin[0], bmax[0], bmin[1], bmax[1], bmin[2], bmax[2]);
            for (int i = 0; i < 4; ++i) {
                if (na->child[i] == IVP_DQBVH_CHILD_EMPTY) continue;
                if ((mask & (1u << (unsigned)i)) == 0u) continue;
                if (sp < DQBVH_STACK_CAP * 2u) {
                    stack[sp].a = na->child[i];
                    stack[sp].b = cur.b;
                    stack[sp].a_cnt = na->leaf_count[i];
                    stack[sp].b_cnt = cur.b_cnt;
                    sp++;
                }
            }
        } else if (cur.b >= 0 && cur.a < 0) {
            const ivp_dqbvh_node_t *nb = &q->nodes[cur.b];
            const uint32_t sa = (uint32_t)(-cur.a - 1);
            float amin[3] = { FLT_MAX, FLT_MAX, FLT_MAX };
            float amax[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
            for (int i = 0; i < cur.a_cnt; ++i) {
                float pmin[3], pmax[3], pn[3];
                dqbvh_prim_bounds_and_normal(sb, q->prim_indices[sa + (uint32_t)i],
                                             false, margin, pmin, pmax, pn);
                for (int d = 0; d < 3; ++d) {
                    if (pmin[d] < amin[d]) amin[d] = pmin[d];
                    if (pmax[d] > amax[d]) amax[d] = pmax[d];
                }
            }
            const uint32_t mask = dqbvh_overlap_mask_4(
                nb, amin[0], amax[0], amin[1], amax[1], amin[2], amax[2]);
            for (int j = 0; j < 4; ++j) {
                if (nb->child[j] == IVP_DQBVH_CHILD_EMPTY) continue;
                if ((mask & (1u << (unsigned)j)) == 0u) continue;
                if (sp < DQBVH_STACK_CAP * 2u) {
                    stack[sp].a = cur.a;
                    stack[sp].b = nb->child[j];
                    stack[sp].a_cnt = cur.a_cnt;
                    stack[sp].b_cnt = nb->leaf_count[j];
                    sp++;
                }
            }
        } else {
            /* Both internal: test all 4x4 lanes with SIMD 4-lane queries */
            const ivp_dqbvh_node_t *na = &q->nodes[cur.a];
            const ivp_dqbvh_node_t *nb = &q->nodes[cur.b];
            for (int i = 0; i < 4; ++i) {
                if (na->child[i] == IVP_DQBVH_CHILD_EMPTY) continue;
                const uint32_t mask = dqbvh_overlap_mask_4(
                    nb,
                    na->min_x[i] - margin, na->max_x[i] + margin,
                    na->min_y[i] - margin, na->max_y[i] + margin,
                    na->min_z[i] - margin, na->max_z[i] + margin);
                for (int j = 0; j < 4; ++j) {
                    if (nb->child[j] == IVP_DQBVH_CHILD_EMPTY) continue;
                    if ((mask & (1u << (unsigned)j)) == 0u) continue;
                    if (sp < DQBVH_STACK_CAP * 2u) {
                        stack[sp].a = na->child[i];
                        stack[sp].b = nb->child[j];
                        stack[sp].a_cnt = na->leaf_count[i];
                        stack[sp].b_cnt = nb->leaf_count[j];
                        sp++;
                    }
                }
            }
        }
    }

    return pair_count;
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
