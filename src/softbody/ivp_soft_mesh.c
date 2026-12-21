/* ivp_soft_mesh.c -- Immutable 64-byte aligned atomically refcounted
 * topology asset for ivp_softbody (3D tet volumes, 2D cloth shells,
 * 1D Cosserat rods, voxel tetrahedralizer, graph coloring, cohesive embedding).
 */
#include "softbody/ivp_soft_internal.h"
#include "math/ivp_finite.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ── 64-byte aligned host allocation (matching ivp_shape_t) ─────────────── */

static void *soft_aligned64_alloc(size_t size)
{
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = size + align + sizeof(void *);
    unsigned char *raw = (unsigned char *)ivp_alloc(host, total);
    if (!raw) return NULL;
    uintptr_t addr = (uintptr_t)(raw + sizeof(void *));
    uintptr_t aligned = (addr + (align - 1u)) & ~(align - 1u);
    void **back = (void **)(aligned - sizeof(void *));
    *back = raw;
    memset((void *)aligned, 0, size);
    return (void *)aligned;
}

static void soft_aligned64_free(void *ptr, size_t size)
{
    if (!ptr) return;
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = size + align + sizeof(void *);
    void **back = (void **)((uintptr_t)ptr - sizeof(void *));
    ivp_free(host, *back, total);
}

/* ── Public descriptor initializers ─────────────────────────────────────── */

void ivp_soft_material_init(ivp_soft_material_t *mat)
{
    if (!mat) return;
    memset(mat, 0, sizeof(*mat));
    mat->surface = ivp_material_default();
    mat->density = IVP_REAL(1000.0);
    mat->youngs_modulus = IVP_REAL(2.0e5);
    mat->poissons_ratio = IVP_REAL(0.45);
    mat->bending_stiffness = IVP_REAL(0.5);
    mat->strain_rate_damping = IVP_REAL(0.05);
    mat->fracture_stress = IVP_REAL(0.0);
    mat->thickness = IVP_REAL(0.02);
    mat->cloth_warp_scale = IVP_REAL(1.0);
    mat->cloth_weft_scale = IVP_REAL(1.0);
    mat->cloth_shear_scale = IVP_REAL(1.0);
}

void ivp_soft_mesh_desc_init(ivp_soft_mesh_desc_t *desc)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    desc->kind = IVP_SOFTBODY_TET_VOLUME;
    desc->rod_reference_up_os = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
}

void ivp_softbody_desc_init(ivp_softbody_desc_t *desc)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    ivp_transform_identity(&desc->world_from_mesh);
    ivp_soft_material_init(&desc->material);
    desc->collision_group = 0;
    desc->layer_mask = 0xFFFFFFFFu;
    desc->substeps_per_psi = IVP_SOFT_DEFAULT_SUBSTEPS;
    desc->self_collision = true;
    desc->two_way_rigid = true;
}

/* ── Deterministic greedy graph coloring ────────────────────────────────── */

static bool soft_build_color_table(const ivp_allocator_t *alloc,
                                   uint32_t elem_count,
                                   uint32_t verts_per_elem,
                                   const uint32_t *elem_verts,
                                   uint32_t vert_stride,
                                   uint32_t vertex_domain_size,
                                   ivp_soft_color_table_t *out)
{
    memset(out, 0, sizeof(*out));
    if (elem_count == 0u || verts_per_elem == 0u || !elem_verts) return true;

    uint32_t *elem_color = (uint32_t *)ivp_alloc(alloc, (size_t)elem_count * sizeof(uint32_t));
    /* Track last element color using a bitmask per vertex (supports up to 64
     * fast colors; falls back to linear scan for high-valence hubs). */
    uint64_t *vert_used_mask = (uint64_t *)ivp_alloc(
        alloc, (size_t)(vertex_domain_size + 1u) * sizeof(uint64_t));
    if (!elem_color || !vert_used_mask) {
        if (elem_color) ivp_free(alloc, elem_color, (size_t)elem_count * sizeof(uint32_t));
        if (vert_used_mask) {
            ivp_free(alloc, vert_used_mask, (size_t)(vertex_domain_size + 1u) * sizeof(uint64_t));
        }
        return false;
    }
    memset(vert_used_mask, 0, (size_t)(vertex_domain_size + 1u) * sizeof(uint64_t));

    uint32_t max_color = 0u;
    for (uint32_t e = 0u; e < elem_count; ++e) {
        const uint32_t *v = elem_verts + (size_t)e * vert_stride;
        uint64_t forbidden = 0u;
        for (uint32_t k = 0u; k < verts_per_elem; ++k) {
            if (v[k] < vertex_domain_size) {
                forbidden |= vert_used_mask[v[k]];
            }
        }
        uint32_t color = 0u;
        if (~forbidden != 0u) {
            uint64_t free_bits = ~forbidden;
            while ((free_bits & 1u) == 0u) {
                free_bits >>= 1u;
                color++;
            }
        } else {
            /* High valence fallback (> 64 incident elements): scan prior elems */
            color = 64u;
            for (;;) {
                bool conflict = false;
                for (uint32_t prev = 0u; prev < e && !conflict; ++prev) {
                    if (elem_color[prev] != color) continue;
                    const uint32_t *pv = elem_verts + (size_t)prev * vert_stride;
                    for (uint32_t a = 0u; a < verts_per_elem && !conflict; ++a) {
                        for (uint32_t b = 0u; b < verts_per_elem; ++b) {
                            if (v[a] == pv[b]) {
                                conflict = true;
                                break;
                            }
                        }
                    }
                }
                if (!conflict) break;
                color++;
            }
        }
        elem_color[e] = color;
        if (color < 64u) {
            const uint64_t bit = UINT64_C(1) << color;
            for (uint32_t k = 0u; k < verts_per_elem; ++k) {
                if (v[k] < vertex_domain_size) {
                    vert_used_mask[v[k]] |= bit;
                }
            }
        }
        if (color + 1u > max_color) max_color = color + 1u;
    }

    ivp_free(alloc, vert_used_mask, (size_t)(vertex_domain_size + 1u) * sizeof(uint64_t));

    uint32_t *order = (uint32_t *)ivp_alloc(alloc, (size_t)elem_count * sizeof(uint32_t));
    uint32_t *offsets = (uint32_t *)ivp_alloc(alloc, (size_t)(max_color + 1u) * sizeof(uint32_t));
    uint32_t *cursor = (uint32_t *)ivp_alloc(alloc, (size_t)max_color * sizeof(uint32_t));
    if (!order || !offsets || !cursor) {
        if (order) ivp_free(alloc, order, (size_t)elem_count * sizeof(uint32_t));
        if (offsets) ivp_free(alloc, offsets, (size_t)(max_color + 1u) * sizeof(uint32_t));
        if (cursor) ivp_free(alloc, cursor, (size_t)max_color * sizeof(uint32_t));
        ivp_free(alloc, elem_color, (size_t)elem_count * sizeof(uint32_t));
        return false;
    }
    memset(offsets, 0, (size_t)(max_color + 1u) * sizeof(uint32_t));
    for (uint32_t e = 0u; e < elem_count; ++e) {
        offsets[elem_color[e] + 1u]++;
    }
    for (uint32_t c = 0u; c < max_color; ++c) {
        offsets[c + 1u] += offsets[c];
        cursor[c] = offsets[c];
    }
    for (uint32_t e = 0u; e < elem_count; ++e) {
        uint32_t c = elem_color[e];
        order[cursor[c]++] = e;
    }

    ivp_free(alloc, cursor, (size_t)max_color * sizeof(uint32_t));
    ivp_free(alloc, elem_color, (size_t)elem_count * sizeof(uint32_t));

    out->order = order;
    out->offsets = offsets;
    out->count = elem_count;
    out->color_count = max_color;
    return true;
}

static void soft_free_color_table(const ivp_allocator_t *alloc,
                                  ivp_soft_color_table_t *tbl)
{
    if (!tbl) return;
    if (tbl->order) {
        ivp_free(alloc, tbl->order, (size_t)tbl->count * sizeof(uint32_t));
    }
    if (tbl->offsets) {
        ivp_free(alloc, tbl->offsets, (size_t)(tbl->color_count + 1u) * sizeof(uint32_t));
    }
    memset(tbl, 0, sizeof(*tbl));
}

/* ── Small deterministic math helpers (double intermediates) ────────────── */

static void soft_cross3d(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static double soft_dot3d(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static bool soft_invert3x3_col_major(const double m[9], float inv_out[9], double *det_out)
{
    /* Columns c0=(m[0..2]), c1=(m[3..5]), c2=(m[6..8]) */
    const double c00 = m[4] * m[8] - m[5] * m[7];
    const double c10 = m[5] * m[6] - m[3] * m[8];
    const double c20 = m[3] * m[7] - m[4] * m[6];
    const double det = m[0] * c00 + m[1] * c10 + m[2] * c20;
    *det_out = det;
    if (fabs(det) < 1.0e-18) return false;
    const double inv_det = 1.0 / det;

    /* Row 0 of inv = (c00, c10, c20) / det -> col-major entries 0, 3, 6 */
    inv_out[0] = (float)(c00 * inv_det);
    inv_out[3] = (float)(c10 * inv_det);
    inv_out[6] = (float)(c20 * inv_det);

    const double c01 = m[7] * m[2] - m[8] * m[1];
    const double c11 = m[8] * m[0] - m[6] * m[2];
    const double c21 = m[6] * m[1] - m[7] * m[0];
    inv_out[1] = (float)(c01 * inv_det);
    inv_out[4] = (float)(c11 * inv_det);
    inv_out[7] = (float)(c21 * inv_det);

    const double c02 = m[1] * m[5] - m[2] * m[4];
    const double c12 = m[2] * m[3] - m[0] * m[5];
    const double c22 = m[0] * m[4] - m[1] * m[3];
    inv_out[2] = (float)(c02 * inv_det);
    inv_out[5] = (float)(c12 * inv_det);
    inv_out[8] = (float)(c22 * inv_det);
    return true;
}

/* Convert orthonormal columns (d1, d2, d3) to unit quaternion (x,y,z,w). */
static void soft_basis_to_quat(const double d1[3], const double d2[3], const double d3[3],
                               float out_q[4])
{
    const double r00 = d1[0], r01 = d2[0], r02 = d3[0];
    const double r10 = d1[1], r11 = d2[1], r12 = d3[1];
    const double r20 = d1[2], r21 = d2[2], r22 = d3[2];
    const double tr = r00 + r11 + r22;
    double qx, qy, qz, qw;
    if (tr > 0.0) {
        double s = sqrt(tr + 1.0) * 2.0;
        qw = 0.25 * s;
        qx = (r21 - r12) / s;
        qy = (r02 - r20) / s;
        qz = (r10 - r01) / s;
    } else if (r00 > r11 && r00 > r22) {
        double s = sqrt(1.0 + r00 - r11 - r22) * 2.0;
        qw = (r21 - r12) / s;
        qx = 0.25 * s;
        qy = (r01 + r10) / s;
        qz = (r02 + r20) / s;
    } else if (r11 > r22) {
        double s = sqrt(1.0 + r11 - r00 - r22) * 2.0;
        qw = (r02 - r20) / s;
        qx = (r01 + r10) / s;
        qy = 0.25 * s;
        qz = (r12 + r21) / s;
    } else {
        double s = sqrt(1.0 + r22 - r00 - r11) * 2.0;
        qw = (r10 - r01) / s;
        qx = (r02 + r20) / s;
        qy = (r12 + r21) / s;
        qz = 0.25 * s;
    }
    double len = sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (len > 1.0e-12) {
        double inv = 1.0 / len;
        out_q[0] = (float)(qx * inv);
        out_q[1] = (float)(qy * inv);
        out_q[2] = (float)(qz * inv);
        out_q[3] = (float)(qw * inv);
    } else {
        out_q[0] = 0.0f;
        out_q[1] = 0.0f;
        out_q[2] = 0.0f;
        out_q[3] = 1.0f;
    }
}

/* ── Tet face adjacency & exterior boundary face extraction ─────────────── */

typedef struct tet_face_key {
    uint32_t s[3]; /* sorted vertex indices */
    uint32_t tet;
    uint32_t face;
} tet_face_key_t;

static int cmp_tet_face_key(const void *a, const void *b)
{
    const tet_face_key_t *fa = (const tet_face_key_t *)a;
    const tet_face_key_t *fb = (const tet_face_key_t *)b;
    for (int k = 0; k < 3; ++k) {
        if (fa->s[k] != fb->s[k]) return fa->s[k] < fb->s[k] ? -1 : 1;
    }
    if (fa->tet != fb->tet) return fa->tet < fb->tet ? -1 : 1;
    return fa->face < fb->face ? -1 : (fa->face > fb->face ? 1 : 0);
}

static bool soft_build_tet_topology(const ivp_allocator_t *alloc,
                                    ivp_soft_mesh_t *mesh)
{
    const uint32_t tc = mesh->tet_count;
    mesh->tet_neighbors = (int32_t *)ivp_alloc(alloc, (size_t)tc * 4u * sizeof(int32_t));
    if (!mesh->tet_neighbors) return false;
    for (uint32_t i = 0u; i < tc * 4u; ++i) mesh->tet_neighbors[i] = -1;

    tet_face_key_t *keys = (tet_face_key_t *)ivp_alloc(
        alloc, (size_t)tc * 4u * sizeof(tet_face_key_t));
    if (!keys) return false;

    for (uint32_t t = 0u; t < tc; ++t) {
        const uint32_t *tv = mesh->tet_indices + (size_t)t * 4u;
        for (uint32_t f = 0u; f < 4u; ++f) {
            uint32_t a = tv[k_ivp_soft_tet_face_verts[f][0]];
            uint32_t b = tv[k_ivp_soft_tet_face_verts[f][1]];
            uint32_t c = tv[k_ivp_soft_tet_face_verts[f][2]];
            if (a > b) { uint32_t tmp = a; a = b; b = tmp; }
            if (b > c) { uint32_t tmp = b; b = c; c = tmp; }
            if (a > b) { uint32_t tmp = a; a = b; b = tmp; }
            tet_face_key_t *fk = &keys[(size_t)t * 4u + f];
            fk->s[0] = a;
            fk->s[1] = b;
            fk->s[2] = c;
            fk->tet = t;
            fk->face = f;
        }
    }

    qsort(keys, (size_t)tc * 4u, sizeof(tet_face_key_t), cmp_tet_face_key);

    uint32_t boundary_count = 0u;
    const uint32_t total_faces = tc * 4u;
    uint32_t idx = 0u;
    while (idx < total_faces) {
        if (idx + 1u < total_faces &&
            keys[idx].s[0] == keys[idx + 1u].s[0] &&
            keys[idx].s[1] == keys[idx + 1u].s[1] &&
            keys[idx].s[2] == keys[idx + 1u].s[2]) {
            const uint32_t t0 = keys[idx].tet;
            const uint32_t f0 = keys[idx].face;
            const uint32_t t1 = keys[idx + 1u].tet;
            const uint32_t f1 = keys[idx + 1u].face;
            mesh->tet_neighbors[(size_t)t0 * 4u + f0] = (int32_t)t1;
            mesh->tet_neighbors[(size_t)t1 * 4u + f1] = (int32_t)t0;
            idx += 2u;
        } else {
            boundary_count++;
            idx++;
        }
    }
    ivp_free(alloc, keys, (size_t)tc * 4u * sizeof(tet_face_key_t));

    if (boundary_count > 0u) {
        mesh->tri_count = boundary_count;
        mesh->tri_indices = (uint32_t *)ivp_alloc(
            alloc, (size_t)boundary_count * 3u * sizeof(uint32_t));
        mesh->tri_owner_tet = (uint32_t *)ivp_alloc(
            alloc, (size_t)boundary_count * sizeof(uint32_t));
        if (!mesh->tri_indices || !mesh->tri_owner_tet) return false;

        uint32_t out_tri = 0u;
        for (uint32_t t = 0u; t < tc; ++t) {
            const uint32_t *tv = mesh->tet_indices + (size_t)t * 4u;
            for (uint32_t f = 0u; f < 4u; ++f) {
                if (mesh->tet_neighbors[(size_t)t * 4u + f] < 0) {
                    mesh->tri_indices[(size_t)out_tri * 3u + 0u] = tv[k_ivp_soft_tet_face_verts[f][0]];
                    mesh->tri_indices[(size_t)out_tri * 3u + 1u] = tv[k_ivp_soft_tet_face_verts[f][1]];
                    mesh->tri_indices[(size_t)out_tri * 3u + 2u] = tv[k_ivp_soft_tet_face_verts[f][2]];
                    mesh->tri_owner_tet[out_tri] = t;
                    out_tri++;
                }
            }
        }
    }
    return true;
}

/* ── Cloth dihedral bending pair extraction ─────────────────────────────── */

typedef struct cloth_edge_key {
    uint32_t a;
    uint32_t b;
    uint32_t opp;
    uint32_t tri;
} cloth_edge_key_t;

static int cmp_cloth_edge_key(const void *pa, const void *pb)
{
    const cloth_edge_key_t *ea = (const cloth_edge_key_t *)pa;
    const cloth_edge_key_t *eb = (const cloth_edge_key_t *)pb;
    if (ea->a != eb->a) return ea->a < eb->a ? -1 : 1;
    if (ea->b != eb->b) return ea->b < eb->b ? -1 : 1;
    return ea->tri < eb->tri ? -1 : (ea->tri > eb->tri ? 1 : 0);
}

static float soft_dihedral_angle(const ivp_soft_mesh_t *mesh,
                                 uint32_t v0, uint32_t v1,
                                 uint32_t v2, uint32_t v3)
{
    const double p0[3] = { (double)mesh->rest_pos_x[v0], (double)mesh->rest_pos_y[v0], (double)mesh->rest_pos_z[v0] };
    const double p1[3] = { (double)mesh->rest_pos_x[v1], (double)mesh->rest_pos_y[v1], (double)mesh->rest_pos_z[v1] };
    const double p2[3] = { (double)mesh->rest_pos_x[v2], (double)mesh->rest_pos_y[v2], (double)mesh->rest_pos_z[v2] };
    const double p3[3] = { (double)mesh->rest_pos_x[v3], (double)mesh->rest_pos_y[v3], (double)mesh->rest_pos_z[v3] };

    const double e[3] = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
    const double a[3] = { p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2] };
    const double b[3] = { p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2] };

    double n1[3], n2[3];
    soft_cross3d(e, a, n1);
    soft_cross3d(b, e, n2);
    const double l1 = sqrt(soft_dot3d(n1, n1));
    const double l2 = sqrt(soft_dot3d(n2, n2));
    if (l1 < 1.0e-12 || l2 < 1.0e-12) return 0.0f;
    for (int k = 0; k < 3; ++k) {
        n1[k] /= l1;
        n2[k] /= l2;
    }
    double cos_t = soft_dot3d(n1, n2);
    if (cos_t > 1.0) cos_t = 1.0;
    if (cos_t < -1.0) cos_t = -1.0;
    double cr[3];
    soft_cross3d(n1, n2, cr);
    const double elen = sqrt(soft_dot3d(e, e));
    const double sin_t = elen > 1.0e-12 ? soft_dot3d(cr, e) / elen : 0.0;
    return (float)atan2(sin_t, cos_t);
}

static bool soft_build_cloth_bends(const ivp_allocator_t *alloc,
                                   ivp_soft_mesh_t *mesh)
{
    const uint32_t tc = mesh->tri_count;
    if (tc < 2u) return true;
    cloth_edge_key_t *edges = (cloth_edge_key_t *)ivp_alloc(
        alloc, (size_t)tc * 3u * sizeof(cloth_edge_key_t));
    if (!edges) return false;

    for (uint32_t t = 0u; t < tc; ++t) {
        const uint32_t *tv = mesh->tri_indices + (size_t)t * 3u;
        for (uint32_t e = 0u; e < 3u; ++e) {
            uint32_t u = tv[e];
            uint32_t v = tv[(e + 1u) % 3u];
            uint32_t opp = tv[(e + 2u) % 3u];
            if (u > v) { uint32_t tmp = u; u = v; v = tmp; }
            cloth_edge_key_t *ek = &edges[(size_t)t * 3u + e];
            ek->a = u;
            ek->b = v;
            ek->opp = opp;
            ek->tri = t;
        }
    }
    qsort(edges, (size_t)tc * 3u, sizeof(cloth_edge_key_t), cmp_cloth_edge_key);

    uint32_t bend_count = 0u;
    const uint32_t total = tc * 3u;
    for (uint32_t i = 0u; i + 1u < total; ) {
        if (edges[i].a == edges[i + 1u].a && edges[i].b == edges[i + 1u].b) {
            bend_count++;
            i += 2u;
        } else {
            i++;
        }
    }

    if (bend_count > 0u) {
        mesh->bends = (ivp_soft_bend_pair_t *)ivp_alloc(
            alloc, (size_t)bend_count * sizeof(ivp_soft_bend_pair_t));
        if (!mesh->bends) {
            ivp_free(alloc, edges, (size_t)tc * 3u * sizeof(cloth_edge_key_t));
            return false;
        }
        /* Record bend_count immediately so soft_mesh_destroy_now frees mesh->bends
         * with its exact allocation size if a subsequent allocation fails. */
        mesh->bend_count = bend_count;
        uint32_t *bend_verts = (uint32_t *)ivp_alloc(
            alloc, (size_t)bend_count * 4u * sizeof(uint32_t));
        if (!bend_verts) {
            ivp_free(alloc, edges, (size_t)tc * 3u * sizeof(cloth_edge_key_t));
            return false;
        }

        uint32_t out = 0u;
        for (uint32_t i = 0u; i + 1u < total; ) {
            if (edges[i].a == edges[i + 1u].a && edges[i].b == edges[i + 1u].b) {
                ivp_soft_bend_pair_t *bp = &mesh->bends[out];
                bp->v0 = edges[i].a;
                bp->v1 = edges[i].b;
                bp->v2 = edges[i].opp;
                bp->v3 = edges[i + 1u].opp;
                bp->tri_a = edges[i].tri;
                bp->tri_b = edges[i + 1u].tri;
                const double dx = (double)mesh->rest_pos_x[bp->v1] - (double)mesh->rest_pos_x[bp->v0];
                const double dy = (double)mesh->rest_pos_y[bp->v1] - (double)mesh->rest_pos_y[bp->v0];
                const double dz = (double)mesh->rest_pos_z[bp->v1] - (double)mesh->rest_pos_z[bp->v0];
                bp->edge_len = (float)sqrt(dx * dx + dy * dy + dz * dz);
                bp->rest_angle = soft_dihedral_angle(mesh, bp->v0, bp->v1, bp->v2, bp->v3);
                bend_verts[(size_t)out * 4u + 0u] = bp->v0;
                bend_verts[(size_t)out * 4u + 1u] = bp->v1;
                bend_verts[(size_t)out * 4u + 2u] = bp->v2;
                bend_verts[(size_t)out * 4u + 3u] = bp->v3;
                out++;
                i += 2u;
            } else {
                i++;
            }
        }
        mesh->bend_count = bend_count;
        bool ok = soft_build_color_table(alloc, bend_count, 4u, bend_verts, 4u,
                                         mesh->node_count, &mesh->bend_colors);
        ivp_free(alloc, bend_verts, (size_t)bend_count * 4u * sizeof(uint32_t));
        ivp_free(alloc, edges, (size_t)tc * 3u * sizeof(cloth_edge_key_t));
        return ok;
    }

    ivp_free(alloc, edges, (size_t)tc * 3u * sizeof(cloth_edge_key_t));
    return true;
}

/* ── Embedded mesh barycentric + cohesive cell binding ──────────────────── */

static bool soft_bind_embedded_mesh(const ivp_allocator_t *alloc,
                                    ivp_soft_mesh_t *mesh,
                                    const ivp_soft_mesh_desc_t *desc)
{
    if (desc->embedded_vertex_count == 0u || !desc->embedded_positions_os ||
        mesh->tet_count == 0u) {
        return true;
    }

    const uint32_t evc = desc->embedded_vertex_count;
    mesh->embedded_vertex_count = evc;
    mesh->embedded_tet = (uint32_t *)ivp_alloc(alloc, (size_t)evc * sizeof(uint32_t));
    mesh->embedded_bary = (float *)ivp_alloc(alloc, (size_t)evc * 4u * sizeof(float));
    if (!mesh->embedded_tet || !mesh->embedded_bary) return false;

    for (uint32_t v = 0u; v < evc; ++v) {
        const double px = (double)desc->embedded_positions_os[(size_t)v * 3u + 0u];
        const double py = (double)desc->embedded_positions_os[(size_t)v * 3u + 1u];
        const double pz = (double)desc->embedded_positions_os[(size_t)v * 3u + 2u];

        uint32_t best_tet = 0u;
        double best_err = DBL_MAX;
        double best_b[4] = { 0.25, 0.25, 0.25, 0.25 };

        for (uint32_t t = 0u; t < mesh->tet_count; ++t) {
            const uint32_t v0 = mesh->tet_indices[(size_t)t * 4u + 0u];
            const float *dm = mesh->tet_dm_inv + (size_t)t * 9u;
            const double dx = px - (double)mesh->rest_pos_x[v0];
            const double dy = py - (double)mesh->rest_pos_y[v0];
            const double dz = pz - (double)mesh->rest_pos_z[v0];

            /* b1..3 = Dm^-1 * (p - p0) */
            const double b1 = (double)dm[0] * dx + (double)dm[3] * dy + (double)dm[6] * dz;
            const double b2 = (double)dm[1] * dx + (double)dm[4] * dy + (double)dm[7] * dz;
            const double b3 = (double)dm[2] * dx + (double)dm[5] * dy + (double)dm[8] * dz;
            const double b0 = 1.0 - b1 - b2 - b3;

            double min_b = b0;
            if (b1 < min_b) min_b = b1;
            if (b2 < min_b) min_b = b2;
            if (b3 < min_b) min_b = b3;
            double max_b = b0;
            if (b1 > max_b) max_b = b1;
            if (b2 > max_b) max_b = b2;
            if (b3 > max_b) max_b = b3;

            double err = 0.0;
            if (min_b < 0.0) err += -min_b;
            if (max_b > 1.0) err += (max_b - 1.0);
            if (err < best_err) {
                best_err = err;
                best_tet = t;
                best_b[0] = b0;
                best_b[1] = b1;
                best_b[2] = b2;
                best_b[3] = b3;
                if (err <= 1.0e-7) break;
            }
        }
        mesh->embedded_tet[v] = best_tet;
        mesh->embedded_bary[(size_t)v * 4u + 0u] = (float)best_b[0];
        mesh->embedded_bary[(size_t)v * 4u + 1u] = (float)best_b[1];
        mesh->embedded_bary[(size_t)v * 4u + 2u] = (float)best_b[2];
        mesh->embedded_bary[(size_t)v * 4u + 3u] = (float)best_b[3];
    }

    if (desc->embedded_tri_count > 0u && desc->embedded_tri_indices) {
        const uint32_t etc = desc->embedded_tri_count;
        mesh->embedded_tri_count = etc;
        mesh->embedded_tris = (uint32_t *)ivp_alloc(alloc, (size_t)etc * 3u * sizeof(uint32_t));
        mesh->embedded_tri_tets = (uint32_t *)ivp_alloc(alloc, (size_t)etc * 3u * sizeof(uint32_t));
        if (!mesh->embedded_tris || !mesh->embedded_tri_tets) return false;
        for (uint32_t t = 0u; t < etc; ++t) {
            for (uint32_t k = 0u; k < 3u; ++k) {
                uint32_t vid = desc->embedded_tri_indices[(size_t)t * 3u + k];
                if (vid >= evc) return false;
                mesh->embedded_tris[(size_t)t * 3u + k] = vid;
                mesh->embedded_tri_tets[(size_t)t * 3u + k] = mesh->embedded_tet[vid];
            }
        }
    }
    return true;
}

/* ── ivp_soft_mesh_create / retain / release ────────────────────────────── */

static void soft_mesh_destroy_now(ivp_soft_mesh_t *mesh)
{
    if (!mesh) return;
    const ivp_allocator_t *alloc = ivp_default_allocator();
    const size_t nc = (size_t)mesh->node_count;
    if (mesh->rest_pos_x) ivp_free(alloc, mesh->rest_pos_x, nc * sizeof(ivp_real_t));
    if (mesh->rest_pos_y) ivp_free(alloc, mesh->rest_pos_y, nc * sizeof(ivp_real_t));
    if (mesh->rest_pos_z) ivp_free(alloc, mesh->rest_pos_z, nc * sizeof(ivp_real_t));
    if (mesh->rest_pinned) ivp_free(alloc, mesh->rest_pinned, nc * sizeof(uint8_t));
    if (mesh->unit_mass) ivp_free(alloc, mesh->unit_mass, nc * sizeof(float));

    const size_t tc = (size_t)mesh->tet_count;
    if (mesh->tet_indices) ivp_free(alloc, mesh->tet_indices, tc * 4u * sizeof(uint32_t));
    if (mesh->tet_dm_inv) ivp_free(alloc, mesh->tet_dm_inv, tc * 9u * sizeof(float));
    if (mesh->tet_rest_vol) ivp_free(alloc, mesh->tet_rest_vol, tc * sizeof(float));
    if (mesh->tet_neighbors) ivp_free(alloc, mesh->tet_neighbors, tc * 4u * sizeof(int32_t));
    soft_free_color_table(alloc, &mesh->tet_colors);

    const size_t trc = (size_t)mesh->tri_count;
    if (mesh->tri_indices) ivp_free(alloc, mesh->tri_indices, trc * 3u * sizeof(uint32_t));
    if (mesh->tri_owner_tet) ivp_free(alloc, mesh->tri_owner_tet, trc * sizeof(uint32_t));
    if (mesh->tri_rest_area) ivp_free(alloc, mesh->tri_rest_area, trc * sizeof(float));
    if (mesh->tri_rest_inv) ivp_free(alloc, mesh->tri_rest_inv, trc * 4u * sizeof(float));
    if (mesh->tri_rest_edge_len) ivp_free(alloc, mesh->tri_rest_edge_len, trc * 3u * sizeof(float));
    soft_free_color_table(alloc, &mesh->tri_colors);

    if (mesh->bends) {
        ivp_free(alloc, mesh->bends, (size_t)mesh->bend_count * sizeof(ivp_soft_bend_pair_t));
    }
    soft_free_color_table(alloc, &mesh->bend_colors);

    const size_t ec = (size_t)mesh->edge_count;
    if (mesh->edge_indices) ivp_free(alloc, mesh->edge_indices, ec * 2u * sizeof(uint32_t));
    if (mesh->edge_rest_len) ivp_free(alloc, mesh->edge_rest_len, ec * sizeof(float));
    if (mesh->edge_rest_q) ivp_free(alloc, mesh->edge_rest_q, ec * 4u * sizeof(float));
    soft_free_color_table(alloc, &mesh->edge_colors);

    if (mesh->rod_bends) {
        ivp_free(alloc, mesh->rod_bends, (size_t)mesh->rod_bend_count * sizeof(ivp_soft_rod_bend_t));
    }
    soft_free_color_table(alloc, &mesh->rod_bend_colors);

    const size_t evc = (size_t)mesh->embedded_vertex_count;
    if (mesh->embedded_tet) ivp_free(alloc, mesh->embedded_tet, evc * sizeof(uint32_t));
    if (mesh->embedded_bary) ivp_free(alloc, mesh->embedded_bary, evc * 4u * sizeof(float));
    const size_t etc = (size_t)mesh->embedded_tri_count;
    if (mesh->embedded_tris) ivp_free(alloc, mesh->embedded_tris, etc * 3u * sizeof(uint32_t));
    if (mesh->embedded_tri_tets) ivp_free(alloc, mesh->embedded_tri_tets, etc * 3u * sizeof(uint32_t));

    soft_aligned64_free(mesh, sizeof(*mesh));
}

ivp_soft_mesh_t *ivp_soft_mesh_create(const ivp_soft_mesh_desc_t *desc,
                                      ivp_result_t *result)
{
    if (!desc || desc->node_count < 2u || !desc->rest_positions_os) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (desc->kind == IVP_SOFTBODY_TET_VOLUME &&
        (desc->tet_count == 0u || !desc->tet_indices)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (desc->kind == IVP_SOFTBODY_CLOTH_SHELL &&
        (desc->tri_count == 0u || !desc->tri_indices)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    if (desc->kind == IVP_SOFTBODY_COSSERAT_ROD &&
        (desc->edge_count == 0u || !desc->edge_indices)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_soft_mesh_t *mesh = (ivp_soft_mesh_t *)soft_aligned64_alloc(sizeof(*mesh));
    if (!mesh) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    atomic_init(&mesh->refcount, 1u);
    mesh->kind = desc->kind;
    mesh->node_count = desc->node_count;

    uint32_t extra_nodes = desc->max_tear_extra_nodes;
    if (extra_nodes == 0u) {
        extra_nodes = desc->node_count / 2u + 16u;
    }
    mesh->max_node_capacity = (uint32_t)ivp_soft_align_up(
        (size_t)desc->node_count + (size_t)extra_nodes, 8u);

    const size_t nc = (size_t)desc->node_count;
    mesh->rest_pos_x = (ivp_real_t *)ivp_alloc(alloc, nc * sizeof(ivp_real_t));
    mesh->rest_pos_y = (ivp_real_t *)ivp_alloc(alloc, nc * sizeof(ivp_real_t));
    mesh->rest_pos_z = (ivp_real_t *)ivp_alloc(alloc, nc * sizeof(ivp_real_t));
    mesh->rest_pinned = (uint8_t *)ivp_alloc(alloc, nc * sizeof(uint8_t));
    mesh->unit_mass = (float *)ivp_alloc(alloc, nc * sizeof(float));
    if (!mesh->rest_pos_x || !mesh->rest_pos_y || !mesh->rest_pos_z ||
        !mesh->rest_pinned || !mesh->unit_mass) {
        soft_mesh_destroy_now(mesh);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    memset(mesh->unit_mass, 0, nc * sizeof(float));

    for (uint32_t i = 0u; i < desc->node_count; ++i) {
        const double x = (double)desc->rest_positions_os[(size_t)i * 3u + 0u];
        const double y = (double)desc->rest_positions_os[(size_t)i * 3u + 1u];
        const double z = (double)desc->rest_positions_os[(size_t)i * 3u + 2u];
        if (!ivp_is_finite_double(x) || !ivp_is_finite_double(y) || !ivp_is_finite_double(z)) {
            soft_mesh_destroy_now(mesh);
            ivp_result_set(result, IVP_ERR_INVALID_ARG);
            return NULL;
        }
        mesh->rest_pos_x[i] = (ivp_real_t)x;
        mesh->rest_pos_y[i] = (ivp_real_t)y;
        mesh->rest_pos_z[i] = (ivp_real_t)z;
        mesh->rest_pinned[i] = (desc->node_pinned_flags && desc->node_pinned_flags[i]) ? 1u : 0u;
    }

    if (desc->kind == IVP_SOFTBODY_TET_VOLUME) {
        const uint32_t tc = desc->tet_count;
        mesh->tet_count = tc;
        mesh->tet_indices = (uint32_t *)ivp_alloc(alloc, (size_t)tc * 4u * sizeof(uint32_t));
        mesh->tet_dm_inv = (float *)ivp_alloc(alloc, (size_t)tc * 9u * sizeof(float));
        mesh->tet_rest_vol = (float *)ivp_alloc(alloc, (size_t)tc * sizeof(float));
        if (!mesh->tet_indices || !mesh->tet_dm_inv || !mesh->tet_rest_vol) {
            soft_mesh_destroy_now(mesh);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
        for (uint32_t t = 0u; t < tc; ++t) {
            uint32_t v0 = desc->tet_indices[(size_t)t * 4u + 0u];
            uint32_t v1 = desc->tet_indices[(size_t)t * 4u + 1u];
            uint32_t v2 = desc->tet_indices[(size_t)t * 4u + 2u];
            uint32_t v3 = desc->tet_indices[(size_t)t * 4u + 3u];
            if (v0 >= desc->node_count || v1 >= desc->node_count ||
                v2 >= desc->node_count || v3 >= desc->node_count) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_INVALID_ARG);
                return NULL;
            }
            double dm[9];
            dm[0] = (double)mesh->rest_pos_x[v1] - (double)mesh->rest_pos_x[v0];
            dm[1] = (double)mesh->rest_pos_y[v1] - (double)mesh->rest_pos_y[v0];
            dm[2] = (double)mesh->rest_pos_z[v1] - (double)mesh->rest_pos_z[v0];
            dm[3] = (double)mesh->rest_pos_x[v2] - (double)mesh->rest_pos_x[v0];
            dm[4] = (double)mesh->rest_pos_y[v2] - (double)mesh->rest_pos_y[v0];
            dm[5] = (double)mesh->rest_pos_z[v2] - (double)mesh->rest_pos_z[v0];
            dm[6] = (double)mesh->rest_pos_x[v3] - (double)mesh->rest_pos_x[v0];
            dm[7] = (double)mesh->rest_pos_y[v3] - (double)mesh->rest_pos_y[v0];
            dm[8] = (double)mesh->rest_pos_z[v3] - (double)mesh->rest_pos_z[v0];

            double det = 0.0;
            float inv_dm[9];
            if (!soft_invert3x3_col_major(dm, inv_dm, &det)) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_INVALID_ARG);
                return NULL;
            }
            if (det < 0.0) {
                /* Flip winding so every rest tet has positive volume V0 > 0. */
                uint32_t tmp = v2;
                v2 = v3;
                v3 = tmp;
                for (int r = 0; r < 3; ++r) {
                    double sw = dm[3 + r];
                    dm[3 + r] = dm[6 + r];
                    dm[6 + r] = sw;
                }
                if (!soft_invert3x3_col_major(dm, inv_dm, &det)) {
                    soft_mesh_destroy_now(mesh);
                    ivp_result_set(result, IVP_ERR_INVALID_ARG);
                    return NULL;
                }
            }
            mesh->tet_indices[(size_t)t * 4u + 0u] = v0;
            mesh->tet_indices[(size_t)t * 4u + 1u] = v1;
            mesh->tet_indices[(size_t)t * 4u + 2u] = v2;
            mesh->tet_indices[(size_t)t * 4u + 3u] = v3;
            memcpy(mesh->tet_dm_inv + (size_t)t * 9u, inv_dm, sizeof(inv_dm));
            const float vol = (float)(det / 6.0);
            mesh->tet_rest_vol[t] = vol;
            const float qm = vol * 0.25f;
            mesh->unit_mass[v0] += qm;
            mesh->unit_mass[v1] += qm;
            mesh->unit_mass[v2] += qm;
            mesh->unit_mass[v3] += qm;
        }
        if (!soft_build_tet_topology(alloc, mesh) ||
            !soft_build_color_table(alloc, tc, 4u, mesh->tet_indices, 4u,
                                    desc->node_count, &mesh->tet_colors) ||
            !soft_bind_embedded_mesh(alloc, mesh, desc)) {
            soft_mesh_destroy_now(mesh);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
    } else if (desc->kind == IVP_SOFTBODY_CLOTH_SHELL) {
        const uint32_t trc = desc->tri_count;
        mesh->tri_count = trc;
        mesh->tri_indices = (uint32_t *)ivp_alloc(alloc, (size_t)trc * 3u * sizeof(uint32_t));
        mesh->tri_rest_area = (float *)ivp_alloc(alloc, (size_t)trc * sizeof(float));
        mesh->tri_rest_inv = (float *)ivp_alloc(alloc, (size_t)trc * 4u * sizeof(float));
        mesh->tri_rest_edge_len = (float *)ivp_alloc(alloc, (size_t)trc * 3u * sizeof(float));
        if (!mesh->tri_indices || !mesh->tri_rest_area ||
            !mesh->tri_rest_inv || !mesh->tri_rest_edge_len) {
            soft_mesh_destroy_now(mesh);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
        for (uint32_t t = 0u; t < trc; ++t) {
            uint32_t v0 = desc->tri_indices[(size_t)t * 3u + 0u];
            uint32_t v1 = desc->tri_indices[(size_t)t * 3u + 1u];
            uint32_t v2 = desc->tri_indices[(size_t)t * 3u + 2u];
            if (v0 >= desc->node_count || v1 >= desc->node_count || v2 >= desc->node_count) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_INVALID_ARG);
                return NULL;
            }
            mesh->tri_indices[(size_t)t * 3u + 0u] = v0;
            mesh->tri_indices[(size_t)t * 3u + 1u] = v1;
            mesh->tri_indices[(size_t)t * 3u + 2u] = v2;

            const double e1[3] = {
                (double)mesh->rest_pos_x[v1] - (double)mesh->rest_pos_x[v0],
                (double)mesh->rest_pos_y[v1] - (double)mesh->rest_pos_y[v0],
                (double)mesh->rest_pos_z[v1] - (double)mesh->rest_pos_z[v0]
            };
            const double e2[3] = {
                (double)mesh->rest_pos_x[v2] - (double)mesh->rest_pos_x[v0],
                (double)mesh->rest_pos_y[v2] - (double)mesh->rest_pos_y[v0],
                (double)mesh->rest_pos_z[v2] - (double)mesh->rest_pos_z[v0]
            };
            const double e12[3] = {
                (double)mesh->rest_pos_x[v2] - (double)mesh->rest_pos_x[v1],
                (double)mesh->rest_pos_y[v2] - (double)mesh->rest_pos_y[v1],
                (double)mesh->rest_pos_z[v2] - (double)mesh->rest_pos_z[v1]
            };
            double cr[3];
            soft_cross3d(e1, e2, cr);
            const double area2 = sqrt(soft_dot3d(cr, cr));
            const double area = 0.5 * area2;
            const double l01 = sqrt(soft_dot3d(e1, e1));
            const double l12 = sqrt(soft_dot3d(e12, e12));
            const double l20 = sqrt(soft_dot3d(e2, e2));
            if (area < 1.0e-10 || l01 < 1.0e-9) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_INVALID_ARG);
                return NULL;
            }
            /* Local orthonormal 2D triangle rest frame (u along e1, v in plane) */
            const double u1 = l01;
            const double u2 = soft_dot3d(e1, e2) / l01;
            const double v2_local = area2 / l01;
            /* Rest matrix M = [[u1, u2], [0, v2_local]], inverse = [[1/u1, -u2/(u1*v2)], [0, 1/v2]] */
            float *inv2 = mesh->tri_rest_inv + (size_t)t * 4u;
            inv2[0] = (float)(1.0 / u1);
            inv2[1] = 0.0f;
            inv2[2] = (float)(-u2 / (u1 * v2_local));
            inv2[3] = (float)(1.0 / v2_local);

            mesh->tri_rest_area[t] = (float)area;
            mesh->tri_rest_edge_len[(size_t)t * 3u + 0u] = (float)l01;
            mesh->tri_rest_edge_len[(size_t)t * 3u + 1u] = (float)l12;
            mesh->tri_rest_edge_len[(size_t)t * 3u + 2u] = (float)l20;

            const float am = (float)(area / 3.0);
            mesh->unit_mass[v0] += am;
            mesh->unit_mass[v1] += am;
            mesh->unit_mass[v2] += am;
        }
        if (!soft_build_color_table(alloc, trc, 3u, mesh->tri_indices, 3u,
                                    desc->node_count, &mesh->tri_colors) ||
            !soft_build_cloth_bends(alloc, mesh)) {
            soft_mesh_destroy_now(mesh);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
    } else if (desc->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        const uint32_t ec = desc->edge_count;
        mesh->edge_count = ec;
        mesh->edge_indices = (uint32_t *)ivp_alloc(alloc, (size_t)ec * 2u * sizeof(uint32_t));
        mesh->edge_rest_len = (float *)ivp_alloc(alloc, (size_t)ec * sizeof(float));
        mesh->edge_rest_q = (float *)ivp_alloc(alloc, (size_t)ec * 4u * sizeof(float));
        if (!mesh->edge_indices || !mesh->edge_rest_len || !mesh->edge_rest_q) {
            soft_mesh_destroy_now(mesh);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }

        double ref_up[3] = {
            (double)desc->rod_reference_up_os.k[0],
            (double)desc->rod_reference_up_os.k[1],
            (double)desc->rod_reference_up_os.k[2]
        };
        double ref_len = sqrt(soft_dot3d(ref_up, ref_up));
        if (ref_len < 1.0e-8) {
            ref_up[0] = 0.0; ref_up[1] = 1.0; ref_up[2] = 0.0;
        } else {
            ref_up[0] /= ref_len; ref_up[1] /= ref_len; ref_up[2] /= ref_len;
        }

        double prev_d1[3] = { 1.0, 0.0, 0.0 };
        double prev_d3[3] = { 0.0, 0.0, 1.0 };
        bool have_prev = false;

        for (uint32_t e = 0u; e < ec; ++e) {
            uint32_t a = desc->edge_indices[(size_t)e * 2u + 0u];
            uint32_t b = desc->edge_indices[(size_t)e * 2u + 1u];
            if (a >= desc->node_count || b >= desc->node_count || a == b) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_INVALID_ARG);
                return NULL;
            }
            mesh->edge_indices[(size_t)e * 2u + 0u] = a;
            mesh->edge_indices[(size_t)e * 2u + 1u] = b;

            double d3[3] = {
                (double)mesh->rest_pos_x[b] - (double)mesh->rest_pos_x[a],
                (double)mesh->rest_pos_y[b] - (double)mesh->rest_pos_y[a],
                (double)mesh->rest_pos_z[b] - (double)mesh->rest_pos_z[a]
            };
            double len = sqrt(soft_dot3d(d3, d3));
            if (len < 1.0e-9) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_INVALID_ARG);
                return NULL;
            }
            d3[0] /= len; d3[1] /= len; d3[2] /= len;
            mesh->edge_rest_len[e] = (float)len;
            mesh->unit_mass[a] += (float)(0.5 * len);
            mesh->unit_mass[b] += (float)(0.5 * len);

            double d1[3], d2[3];
            if (!have_prev) {
                /* Build initial orthonormal frame from axis-agnostic ref_up */
                double cand[3] = { ref_up[0], ref_up[1], ref_up[2] };
                if (fabs(soft_dot3d(cand, d3)) > 0.95) {
                    cand[0] = 1.0; cand[1] = 0.0; cand[2] = 0.0;
                    if (fabs(soft_dot3d(cand, d3)) > 0.95) {
                        cand[0] = 0.0; cand[1] = 0.0; cand[2] = 1.0;
                    }
                }
                soft_cross3d(cand, d3, d1);
                double l1 = sqrt(soft_dot3d(d1, d1));
                d1[0] /= l1; d1[1] /= l1; d1[2] /= l1;
                soft_cross3d(d3, d1, d2);
                have_prev = true;
            } else {
                /* Parallel transport prev_d1 from prev_d3 to d3 */
                double proj = soft_dot3d(prev_d1, d3);
                d1[0] = prev_d1[0] - proj * d3[0];
                d1[1] = prev_d1[1] - proj * d3[1];
                d1[2] = prev_d1[2] - proj * d3[2];
                double l1 = sqrt(soft_dot3d(d1, d1));
                if (l1 < 1.0e-8) {
                    double cand[3] = { ref_up[0], ref_up[1], ref_up[2] };
                    if (fabs(soft_dot3d(cand, d3)) > 0.95) {
                        cand[0] = 1.0; cand[1] = 0.0; cand[2] = 0.0;
                    }
                    soft_cross3d(cand, d3, d1);
                    l1 = sqrt(soft_dot3d(d1, d1));
                }
                d1[0] /= l1; d1[1] /= l1; d1[2] /= l1;
                soft_cross3d(d3, d1, d2);
            }
            (void)prev_d3;
            prev_d1[0] = d1[0]; prev_d1[1] = d1[1]; prev_d1[2] = d1[2];
            prev_d3[0] = d3[0]; prev_d3[1] = d3[1]; prev_d3[2] = d3[2];
            soft_basis_to_quat(d1, d2, d3, mesh->edge_rest_q + (size_t)e * 4u);
        }

        /* Build adjacent rod bend-twist pairs (segments sharing a vertex) */
        uint32_t rb_count = 0u;
        for (uint32_t i = 0u; i + 1u < ec; ++i) {
            if (mesh->edge_indices[(size_t)i * 2u + 1u] ==
                mesh->edge_indices[(size_t)(i + 1u) * 2u + 0u]) {
                rb_count++;
            }
        }
        if (rb_count > 0u) {
            mesh->rod_bends = (ivp_soft_rod_bend_t *)ivp_alloc(
                alloc, (size_t)rb_count * sizeof(ivp_soft_rod_bend_t));
            if (!mesh->rod_bends) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
                return NULL;
            }
            /* Record rod_bend_count immediately so OOM cleanup frees exact size. */
            mesh->rod_bend_count = rb_count;
            uint32_t *rb_verts = (uint32_t *)ivp_alloc(
                alloc, (size_t)rb_count * 2u * sizeof(uint32_t));
            if (!rb_verts) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
                return NULL;
            }
            uint32_t out_rb = 0u;
            for (uint32_t i = 0u; i + 1u < ec; ++i) {
                if (mesh->edge_indices[(size_t)i * 2u + 1u] !=
                    mesh->edge_indices[(size_t)(i + 1u) * 2u + 0u]) {
                    continue;
                }
                ivp_soft_rod_bend_t *rb = &mesh->rod_bends[out_rb];
                rb->seg0 = i;
                rb->seg1 = i + 1u;
                rb->mean_len = 0.5f * (mesh->edge_rest_len[i] + mesh->edge_rest_len[i + 1u]);
                /* rest_darboux = conj(q0) * q1 */
                const float *q0 = mesh->edge_rest_q + (size_t)i * 4u;
                const float *q1 = mesh->edge_rest_q + (size_t)(i + 1u) * 4u;
                const float c0[4] = { -q0[0], -q0[1], -q0[2], q0[3] };
                rb->rest_darboux[0] = c0[3] * q1[0] + c0[0] * q1[3] + c0[1] * q1[2] - c0[2] * q1[1];
                rb->rest_darboux[1] = c0[3] * q1[1] - c0[0] * q1[2] + c0[1] * q1[3] + c0[2] * q1[0];
                rb->rest_darboux[2] = c0[3] * q1[2] + c0[0] * q1[1] - c0[1] * q1[0] + c0[2] * q1[3];
                rb->rest_darboux[3] = c0[3] * q1[3] - c0[0] * q1[0] - c0[1] * q1[1] - c0[2] * q1[2];
                rb_verts[(size_t)out_rb * 2u + 0u] = i;
                rb_verts[(size_t)out_rb * 2u + 1u] = i + 1u;
                out_rb++;
            }
            mesh->rod_bend_count = rb_count;
            bool ok = soft_build_color_table(alloc, rb_count, 2u, rb_verts, 2u,
                                             ec, &mesh->rod_bend_colors);
            ivp_free(alloc, rb_verts, (size_t)rb_count * 2u * sizeof(uint32_t));
            if (!ok) {
                soft_mesh_destroy_now(mesh);
                ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
                return NULL;
            }
        }
        if (!soft_build_color_table(alloc, ec, 2u, mesh->edge_indices, 2u,
                                    desc->node_count, &mesh->edge_colors)) {
            soft_mesh_destroy_now(mesh);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
    } else {
        soft_mesh_destroy_now(mesh);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    /* Guarantee every free node has non-zero fallback mass */
    float avg_mass = 0.0f;
    uint32_t nonzero = 0u;
    for (uint32_t i = 0u; i < desc->node_count; ++i) {
        if (mesh->unit_mass[i] > 0.0f) {
            avg_mass += mesh->unit_mass[i];
            nonzero++;
        }
    }
    avg_mass = nonzero > 0u ? (avg_mass / (float)nonzero) : 1.0e-3f;
    for (uint32_t i = 0u; i < desc->node_count; ++i) {
        if (mesh->unit_mass[i] <= 0.0f) mesh->unit_mass[i] = avg_mass;
    }

    /* Tally memory usage */
    size_t bytes = sizeof(*mesh);
    bytes += nc * (3u * sizeof(ivp_real_t) + sizeof(uint8_t) + sizeof(float));
    bytes += (size_t)mesh->tet_count * (4u * sizeof(uint32_t) + 9u * sizeof(float) + sizeof(float) + 4u * sizeof(int32_t));
    bytes += (size_t)mesh->tri_count * (3u * sizeof(uint32_t) + 8u * sizeof(float));
    bytes += (size_t)mesh->bend_count * sizeof(ivp_soft_bend_pair_t);
    bytes += (size_t)mesh->edge_count * (2u * sizeof(uint32_t) + 5u * sizeof(float));
    bytes += (size_t)mesh->rod_bend_count * sizeof(ivp_soft_rod_bend_t);
    bytes += (size_t)mesh->embedded_vertex_count * (sizeof(uint32_t) + 4u * sizeof(float));
    bytes += (size_t)mesh->embedded_tri_count * 6u * sizeof(uint32_t);
    mesh->total_bytes = bytes;

    ivp_result_set(result, IVP_OK);
    return mesh;
}

/* ── Conformal alternating-parity 5-tet voxel tetrahedralizer ─────────────── */

ivp_soft_mesh_t *ivp_soft_mesh_create_from_voxel_grid(
    const uint8_t *occupancy_zyx,
    int32_t dim_x, int32_t dim_y, int32_t dim_z,
    ivp_real_t voxel_size,
    bool fracture_enabled,
    ivp_result_t *result)
{
    if (!occupancy_zyx || dim_x <= 0 || dim_y <= 0 || dim_z <= 0 ||
        !(voxel_size > IVP_REAL(0.0))) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    uint32_t occupied = 0u;
    for (int32_t z = 0; z < dim_z; ++z) {
        for (int32_t y = 0; y < dim_y; ++y) {
            for (int32_t x = 0; x < dim_x; ++x) {
                size_t idx = ((size_t)z * (size_t)dim_y + (size_t)y) * (size_t)dim_x + (size_t)x;
                if (occupancy_zyx[idx] != 0u) occupied++;
            }
        }
    }
    if (occupied == 0u) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    const ivp_allocator_t *alloc = ivp_default_allocator();
    const size_t gx = (size_t)(dim_x + 1);
    const size_t gy = (size_t)(dim_y + 1);
    const size_t gz = (size_t)(dim_z + 1);
    const size_t grid_nodes = gx * gy * gz;

    int32_t *node_map = (int32_t *)ivp_alloc(alloc, grid_nodes * sizeof(int32_t));
    if (!node_map) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    for (size_t i = 0u; i < grid_nodes; ++i) node_map[i] = -1;

    /* Assign compact vertex indices to every corner touched by an occupied voxel */
    uint32_t node_count = 0u;
    for (int32_t z = 0; z < dim_z; ++z) {
        for (int32_t y = 0; y < dim_y; ++y) {
            for (int32_t x = 0; x < dim_x; ++x) {
                size_t vidx = ((size_t)z * (size_t)dim_y + (size_t)y) * (size_t)dim_x + (size_t)x;
                if (occupancy_zyx[vidx] == 0u) continue;
                for (int32_t dz = 0; dz <= 1; ++dz) {
                    for (int32_t dy = 0; dy <= 1; ++dy) {
                        for (int32_t dx = 0; dx <= 1; ++dx) {
                            size_t cidx = ((size_t)(z + dz) * gy + (size_t)(y + dy)) * gx + (size_t)(x + dx);
                            if (node_map[cidx] < 0) {
                                node_map[cidx] = (int32_t)(node_count++);
                            }
                        }
                    }
                }
            }
        }
    }

    ivp_real_t *positions = (ivp_real_t *)ivp_alloc(alloc, (size_t)node_count * 3u * sizeof(ivp_real_t));
    const uint32_t tet_count = occupied * 5u;
    uint32_t *tets = (uint32_t *)ivp_alloc(alloc, (size_t)tet_count * 4u * sizeof(uint32_t));
    if (!positions || !tets) {
        if (positions) ivp_free(alloc, positions, (size_t)node_count * 3u * sizeof(ivp_real_t));
        if (tets) ivp_free(alloc, tets, (size_t)tet_count * 4u * sizeof(uint32_t));
        ivp_free(alloc, node_map, grid_nodes * sizeof(int32_t));
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    const double half_x = 0.5 * (double)dim_x * (double)voxel_size;
    const double half_y = 0.5 * (double)dim_y * (double)voxel_size;
    const double half_z = 0.5 * (double)dim_z * (double)voxel_size;
    for (int32_t z = 0; z <= dim_z; ++z) {
        for (int32_t y = 0; y <= dim_y; ++y) {
            for (int32_t x = 0; x <= dim_x; ++x) {
                size_t cidx = ((size_t)z * gy + (size_t)y) * gx + (size_t)x;
                int32_t nid = node_map[cidx];
                if (nid >= 0) {
                    positions[(size_t)nid * 3u + 0u] = (ivp_real_t)((double)x * (double)voxel_size - half_x);
                    positions[(size_t)nid * 3u + 1u] = (ivp_real_t)((double)y * (double)voxel_size - half_y);
                    positions[(size_t)nid * 3u + 2u] = (ivp_real_t)((double)z * (double)voxel_size - half_z);
                }
            }
        }
    }

    /* Alternating 5-tet cube decomposition ensures conformal diagonals across faces.
     * Corners: c[dx + 2*dy + 4*dz] */
    static const uint8_t k_even[5][4] = {
        { 0u, 1u, 3u, 5u },
        { 0u, 3u, 2u, 6u },
        { 0u, 5u, 4u, 6u },
        { 3u, 5u, 7u, 6u },
        { 0u, 3u, 5u, 6u }
    };
    static const uint8_t k_odd[5][4] = {
        { 1u, 0u, 2u, 4u },
        { 1u, 2u, 3u, 7u },
        { 1u, 4u, 5u, 7u },
        { 2u, 4u, 6u, 7u },
        { 1u, 2u, 4u, 7u }
    };

    uint32_t out_t = 0u;
    for (int32_t z = 0; z < dim_z; ++z) {
        for (int32_t y = 0; y < dim_y; ++y) {
            for (int32_t x = 0; x < dim_x; ++x) {
                size_t vidx = ((size_t)z * (size_t)dim_y + (size_t)y) * (size_t)dim_x + (size_t)x;
                if (occupancy_zyx[vidx] == 0u) continue;
                uint32_t c[8];
                for (int32_t dz = 0; dz <= 1; ++dz) {
                    for (int32_t dy = 0; dy <= 1; ++dy) {
                        for (int32_t dx = 0; dx <= 1; ++dx) {
                            size_t cidx = ((size_t)(z + dz) * gy + (size_t)(y + dy)) * gx + (size_t)(x + dx);
                            c[dx + 2 * dy + 4 * dz] = (uint32_t)node_map[cidx];
                        }
                    }
                }
                const uint8_t (*pat)[4] = (((x + y + z) & 1) == 0) ? k_even : k_odd;
                for (int k = 0; k < 5; ++k) {
                    tets[(size_t)out_t * 4u + 0u] = c[pat[k][0]];
                    tets[(size_t)out_t * 4u + 1u] = c[pat[k][1]];
                    tets[(size_t)out_t * 4u + 2u] = c[pat[k][2]];
                    tets[(size_t)out_t * 4u + 3u] = c[pat[k][3]];
                    out_t++;
                }
            }
        }
    }

    ivp_soft_mesh_desc_t desc;
    ivp_soft_mesh_desc_init(&desc);
    desc.kind = IVP_SOFTBODY_TET_VOLUME;
    desc.node_count = node_count;
    desc.rest_positions_os = positions;
    desc.tet_count = tet_count;
    desc.tet_indices = tets;
    desc.max_tear_extra_nodes = fracture_enabled ? (node_count + 32u) : 8u;

    ivp_soft_mesh_t *mesh = ivp_soft_mesh_create(&desc, result);
    ivp_free(alloc, positions, (size_t)node_count * 3u * sizeof(ivp_real_t));
    ivp_free(alloc, tets, (size_t)tet_count * 4u * sizeof(uint32_t));
    ivp_free(alloc, node_map, grid_nodes * sizeof(int32_t));
    return mesh;
}

ivp_soft_mesh_t *ivp_soft_mesh_retain(ivp_soft_mesh_t *mesh)
{
    if (!mesh) return NULL;
    atomic_fetch_add_explicit(&mesh->refcount, 1u, memory_order_relaxed);
    return mesh;
}

void ivp_soft_mesh_release(ivp_soft_mesh_t *mesh)
{
    if (!mesh) return;
    if (atomic_fetch_sub_explicit(&mesh->refcount, 1u, memory_order_acq_rel) == 1u) {
        soft_mesh_destroy_now(mesh);
    }
}

ivp_softbody_kind_t ivp_soft_mesh_kind(const ivp_soft_mesh_t *mesh)
{
    return mesh ? mesh->kind : IVP_SOFTBODY_TET_VOLUME;
}

uint32_t ivp_soft_mesh_node_count(const ivp_soft_mesh_t *mesh)
{
    return mesh ? mesh->node_count : 0u;
}

uint32_t ivp_soft_mesh_tet_count(const ivp_soft_mesh_t *mesh)
{
    return mesh ? mesh->tet_count : 0u;
}

uint32_t ivp_soft_mesh_tri_count(const ivp_soft_mesh_t *mesh)
{
    return mesh ? mesh->tri_count : 0u;
}

uint32_t ivp_soft_mesh_edge_count(const ivp_soft_mesh_t *mesh)
{
    return mesh ? mesh->edge_count : 0u;
}

uint32_t ivp_soft_mesh_embedded_vertex_count(const ivp_soft_mesh_t *mesh)
{
    return mesh ? mesh->embedded_vertex_count : 0u;
}

uint32_t ivp_soft_mesh_embedded_tri_count(const ivp_soft_mesh_t *mesh)
{
    return mesh ? mesh->embedded_tri_count : 0u;
}

size_t ivp_soft_mesh_memory_bytes(const ivp_soft_mesh_t *mesh)
{
    return mesh ? mesh->total_bytes : 0u;
}
