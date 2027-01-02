/* test_m1_geometry.c -- Milestone 1 verification suite:
 *   1. Analytic Capsule & Cylinder inertia, smooth rolling, standing equilibrium,
 *      and Minkowski convex_radius rounding
 *   2. Internal Edge Voronoi Welding on abutting multi-box floors and static
 *      triangle meshes (ghost-collision elimination while preserving convex steps)
 *   3. Exact pairwise GJK/EPA + GJK-RayCast (Shapecast) across all primitives
 *   4. AT-synchronized ivp_world spatial queries (raycast_at, shapecast_at,
 *      collide_shape_at, overlap_aabb_at) across rigid + softbody + CoW parity
 *   5. Canonical .ivpasset offline binary asset serialization (shapes + QBVH +
 *      edge weld + all 3 softbody mesh kinds) with bit-exact simulation parity
 *      and adversarial corruption rejection
 */
#include "ivp_test.h"

#include <ivp/builder/ivp_build_ledge.h>
#include <ivp/builder/ivp_build_ledge_soup.h>
#include <ivp/builder/ivp_build_surface.h>
#include <ivp/collision/ivp_hull_mgr.h>
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/diagnostics/ivp_statistic_manager.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_world.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_compact_ledge_geom.h>
#include <ivp/serialize/ivp_serialize.h>
#include "collision/ivp_mindist_region_internal.h"
#if IVP_ENABLE_SOFTBODY
#include "softbody/ivp_soft_internal.h"
#endif
#if IVP_ENABLE_SOFTBODY
#include <ivp/softbody/ivp_softbody.h>
#endif

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <process.h>
#include <windows.h>
#define M1_TEST_HAS_THREADS 1
#elif !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
#include <pthread.h>
#define M1_TEST_HAS_THREADS 1
#else
#define M1_TEST_HAS_THREADS 0
#endif

static void make_temp_asset_path(char *buf, size_t cap, const char *filename)
{
    const char *dir = getenv("TMPDIR");
    if (!dir || dir[0] == '\0') dir = getenv("TEMP");
    if (!dir || dir[0] == '\0') dir = getenv("TMP");
    if (!dir || dir[0] == '\0') dir = ".";
    const size_t dlen = strlen(dir);
    const char sep = (dlen > 0u && (dir[dlen - 1u] == '/' || dir[dlen - 1u] == '\\')) ? '\0' : '/';
    if (sep != '\0') {
        (void)snprintf(buf, cap, "%s/%s", dir, filename);
    } else {
        (void)snprintf(buf, cap, "%s%s", dir, filename);
    }
}

static void store_le_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t load_le_u32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void forge_asset_crc(uint8_t *blob, size_t sz)
{
    if (sz < IVP_ASSET_HEADER_SIZE) return;
    const uint32_t crc = ivp_crc32c(blob + IVP_ASSET_HEADER_SIZE, sz - IVP_ASSET_HEADER_SIZE);
    store_le_u32(blob + 24u, crc);
}

/* ── Geometry test helpers ──────────────────────────────────────────────── */

static ivp_compact_surface_t *make_shifted_box_soup_ex(const double centers[][3],
                                                       const double halfs[][3],
                                                       int count,
                                                       ivp_ledge_soup_merge_points_t merge_mode)
{
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);
    ivp_compact_ledge_t *ledges[32];
    int built = 0;

    static const int box_faces[6 * 4] = {
        0, 1, 3, 2, /* -X */
        4, 6, 7, 5, /* +X */
        0, 4, 5, 1, /* -Y */
        2, 3, 7, 6, /* +Y */
        0, 2, 6, 4, /* -Z */
        1, 5, 7, 3  /* +Z */
    };
    static const int box_sizes[6] = { 4, 4, 4, 4, 4, 4 };

    for (int i = 0; i < count && i < 32; ++i) {
        double pts[8 * 3];
        int vi = 0;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                for (int sz = -1; sz <= 1; sz += 2) {
                    pts[(size_t)vi * 3u + 0u] = centers[i][0] + (double)sx * halfs[i][0];
                    pts[(size_t)vi * 3u + 1u] = centers[i][1] + (double)sy * halfs[i][1];
                    pts[(size_t)vi * 3u + 2u] = centers[i][2] + (double)sz * halfs[i][2];
                    vi++;
                }
            }
        }
        ivp_compact_ledge_t *l = ivp_build_ledge_from_polygons(
            alloc, pts, 8, box_faces, box_sizes, 6);
        if (!l) break;
        if (ivp_ledge_soup_add(&soup, l) != 0) {
            ivp_compact_ledge_free(alloc, l);
            break;
        }
        ledges[built++] = l;
    }

    ivp_compact_surface_t *surf = NULL;
    if (built == count) {
        ivp_ledge_soup_template_t tmpl;
        ivp_ledge_soup_template_init(&tmpl);
        tmpl.merge_points = merge_mode;
        tmpl.free_input_compact_ledges = false;
        surf = ivp_ledge_soup_compile_ex(&soup, &tmpl);
    }
    ivp_ledge_soup_destroy(&soup);
    for (int i = 0; i < built; ++i) {
        ivp_compact_ledge_free(alloc, ledges[i]);
    }
    return surf;
}

static ivp_compact_surface_t *make_shifted_box_soup(const double centers[][3],
                                                    const double halfs[][3],
                                                    int count)
{
    return make_shifted_box_soup_ex(centers, halfs, count, IVP_SLMP_NO_MERGE);
}

static ivp_shape_t *make_flat_trimesh_with_step(bool weld_edges, ivp_result_t *res)
{
    /* 4x2 grid of quads on y=0 spanning x in [-4, 4], z in [-2, 2],
     * plus a vertical backstop step wall at x = 4 rising from y=0 to y=2. */
    const int nx = 4;
    const int nz = 2;
    const uint32_t grid_verts = (uint32_t)((nx + 1) * (nz + 1));
    const uint32_t wall_verts = (uint32_t)(nz + 1);
    const uint32_t vcount = grid_verts + wall_verts;
    const uint32_t tcount = (uint32_t)(nx * nz * 2 + nz * 2);

    ivp_real_t *verts = (ivp_real_t *)calloc((size_t)vcount * 3u, sizeof(ivp_real_t));
    uint32_t *tris = (uint32_t *)calloc((size_t)tcount * 3u, sizeof(uint32_t));
    if (!verts || !tris) {
        free(verts);
        free(tris);
        return NULL;
    }

    for (int iz = 0; iz <= nz; ++iz) {
        for (int ix = 0; ix <= nx; ++ix) {
            const uint32_t idx = (uint32_t)(iz * (nx + 1) + ix);
            verts[(size_t)idx * 3u + 0u] = (ivp_real_t)(-4.0 + 2.0 * (double)ix);
            verts[(size_t)idx * 3u + 1u] = IVP_REAL(0.0);
            verts[(size_t)idx * 3u + 2u] = (ivp_real_t)(-2.0 + 2.0 * (double)iz);
        }
    }
    for (int iz = 0; iz <= nz; ++iz) {
        const uint32_t idx = grid_verts + (uint32_t)iz;
        verts[(size_t)idx * 3u + 0u] = IVP_REAL(4.0);
        verts[(size_t)idx * 3u + 1u] = IVP_REAL(2.0);
        verts[(size_t)idx * 3u + 2u] = (ivp_real_t)(-2.0 + 2.0 * (double)iz);
    }

    uint32_t ti = 0u;
    for (int iz = 0; iz < nz; ++iz) {
        for (int ix = 0; ix < nx; ++ix) {
            const uint32_t v00 = (uint32_t)(iz * (nx + 1) + ix);
            const uint32_t v10 = v00 + 1u;
            const uint32_t v01 = v00 + (uint32_t)(nx + 1);
            const uint32_t v11 = v01 + 1u;
            /* CCW viewed from +Y: (v00, v01, v11) and (v00, v11, v10) */
            tris[(size_t)ti * 3u + 0u] = v00;
            tris[(size_t)ti * 3u + 1u] = v01;
            tris[(size_t)ti * 3u + 2u] = v11;
            ti++;
            tris[(size_t)ti * 3u + 0u] = v00;
            tris[(size_t)ti * 3u + 1u] = v11;
            tris[(size_t)ti * 3u + 2u] = v10;
            ti++;
        }
    }
    for (int iz = 0; iz < nz; ++iz) {
        const uint32_t b0 = (uint32_t)(iz * (nx + 1) + nx);
        const uint32_t b1 = (uint32_t)((iz + 1) * (nx + 1) + nx);
        const uint32_t t0 = grid_verts + (uint32_t)iz;
        const uint32_t t1 = grid_verts + (uint32_t)(iz + 1);
        /* Facing -X (outward toward incoming sliding body): CCW from -X */
        tris[(size_t)ti * 3u + 0u] = b0;
        tris[(size_t)ti * 3u + 1u] = b1;
        tris[(size_t)ti * 3u + 2u] = t1;
        ti++;
        tris[(size_t)ti * 3u + 0u] = b0;
        tris[(size_t)ti * 3u + 1u] = t1;
        tris[(size_t)ti * 3u + 2u] = t0;
        ti++;
    }

    ivp_shape_t *shape = ivp_shape_create_trimesh(
        verts, vcount, tris, tcount, weld_edges, res);
    free(verts);
    free(tris);
    return shape;
}

#if IVP_ENABLE_SOFTBODY
static ivp_soft_mesh_t *make_test_tet_embedded_mesh(void)
{
    /* 1x1x1 voxel (8 nodes, 5 tets) + 4 embedded surface vertices & 2 tris */
    ivp_result_t res = IVP_OK;
    static const ivp_real_t nodes[8 * 3] = {
        IVP_REAL(-0.3), IVP_REAL(-0.3), IVP_REAL(-0.3),
        IVP_REAL( 0.3), IVP_REAL(-0.3), IVP_REAL(-0.3),
        IVP_REAL(-0.3), IVP_REAL( 0.3), IVP_REAL(-0.3),
        IVP_REAL( 0.3), IVP_REAL( 0.3), IVP_REAL(-0.3),
        IVP_REAL(-0.3), IVP_REAL(-0.3), IVP_REAL( 0.3),
        IVP_REAL( 0.3), IVP_REAL(-0.3), IVP_REAL( 0.3),
        IVP_REAL(-0.3), IVP_REAL( 0.3), IVP_REAL( 0.3),
        IVP_REAL( 0.3), IVP_REAL( 0.3), IVP_REAL( 0.3)
    };
    static const uint32_t tets[5 * 4] = {
        0u, 1u, 3u, 5u,
        0u, 3u, 2u, 6u,
        0u, 5u, 4u, 6u,
        3u, 5u, 7u, 6u,
        0u, 3u, 5u, 6u
    };
    static const float emb_v[4 * 3] = {
        -0.2f, 0.2f, -0.2f,
         0.2f, 0.2f, -0.2f,
         0.2f, 0.2f,  0.2f,
        -0.2f, 0.2f,  0.2f
    };
    static const uint32_t emb_t[2 * 3] = { 0u, 2u, 1u, 0u, 3u, 2u };

    ivp_soft_mesh_desc_t desc;
    ivp_soft_mesh_desc_init(&desc);
    desc.kind = IVP_SOFTBODY_TET_VOLUME;
    desc.node_count = 8u;
    desc.rest_positions_os = nodes;
    desc.tet_count = 5u;
    desc.tet_indices = tets;
    desc.embedded_vertex_count = 4u;
    desc.embedded_positions_os = emb_v;
    desc.embedded_tri_count = 2u;
    desc.embedded_tri_indices = emb_t;
    desc.max_tear_extra_nodes = 16u;
    return ivp_soft_mesh_create(&desc, &res);
}

static ivp_soft_mesh_t *make_test_cloth_mesh(void)
{
    const uint32_t gx = 4u, gz = 4u;
    const uint32_t nc = (gx + 1u) * (gz + 1u);
    const uint32_t tc = gx * gz * 2u;
    ivp_real_t *pos = (ivp_real_t *)calloc((size_t)nc * 3u, sizeof(ivp_real_t));
    uint8_t *pin = (uint8_t *)calloc(nc, sizeof(uint8_t));
    uint32_t *tris = (uint32_t *)calloc((size_t)tc * 3u, sizeof(uint32_t));
    for (uint32_t z = 0u; z <= gz; ++z) {
        for (uint32_t x = 0u; x <= gx; ++x) {
            const uint32_t id = z * (gx + 1u) + x;
            pos[(size_t)id * 3u + 0u] = (ivp_real_t)(-0.8 + 0.4 * (double)x);
            pos[(size_t)id * 3u + 1u] = IVP_REAL(0.0);
            pos[(size_t)id * 3u + 2u] = (ivp_real_t)(-0.8 + 0.4 * (double)z);
            if (z == 0u && (x == 0u || x == gx)) pin[id] = 1u;
        }
    }
    uint32_t ti = 0u;
    for (uint32_t z = 0u; z < gz; ++z) {
        for (uint32_t x = 0u; x < gx; ++x) {
            uint32_t a = z * (gx + 1u) + x;
            uint32_t b = a + 1u;
            uint32_t c = a + (gx + 1u);
            uint32_t d = c + 1u;
            tris[(size_t)ti * 3u + 0u] = a;
            tris[(size_t)ti * 3u + 1u] = c;
            tris[(size_t)ti * 3u + 2u] = d;
            ti++;
            tris[(size_t)ti * 3u + 0u] = a;
            tris[(size_t)ti * 3u + 1u] = d;
            tris[(size_t)ti * 3u + 2u] = b;
            ti++;
        }
    }
    ivp_soft_mesh_desc_t desc;
    ivp_soft_mesh_desc_init(&desc);
    desc.kind = IVP_SOFTBODY_CLOTH_SHELL;
    desc.node_count = nc;
    desc.rest_positions_os = pos;
    desc.node_pinned_flags = pin;
    desc.tri_count = tc;
    desc.tri_indices = tris;
    ivp_result_t res = IVP_OK;
    ivp_soft_mesh_t *m = ivp_soft_mesh_create(&desc, &res);
    free(pos);
    free(pin);
    free(tris);
    return m;
}

static ivp_soft_mesh_t *make_test_rod_mesh(void)
{
    const uint32_t nc = 6u;
    ivp_real_t pos[6 * 3];
    uint8_t pin[6] = { 1u, 0u, 0u, 0u, 0u, 0u };
    uint32_t edges[5 * 2];
    for (uint32_t i = 0u; i < nc; ++i) {
        pos[(size_t)i * 3u + 0u] = (ivp_real_t)(0.35 * (double)i);
        pos[(size_t)i * 3u + 1u] = IVP_REAL(0.0);
        pos[(size_t)i * 3u + 2u] = IVP_REAL(0.0);
    }
    for (uint32_t e = 0u; e < nc - 1u; ++e) {
        edges[(size_t)e * 2u + 0u] = e;
        edges[(size_t)e * 2u + 1u] = e + 1u;
    }
    ivp_soft_mesh_desc_t desc;
    ivp_soft_mesh_desc_init(&desc);
    desc.kind = IVP_SOFTBODY_COSSERAT_ROD;
    desc.node_count = nc;
    desc.rest_positions_os = pos;
    desc.node_pinned_flags = pin;
    desc.edge_count = nc - 1u;
    desc.edge_indices = edges;
    ivp_result_t res = IVP_OK;
    return ivp_soft_mesh_create(&desc, &res);
}
#endif

/* ── Test 1: Analytic Capsule, Cylinder, and Rounded Polygon ────────────── */

IVP_TEST(analytic_capsule_cylinder_and_rounding)
{
    ivp_result_t res = IVP_OK;

    /* Invalid parameter rejection */
    IVP_ASSERT_TRUE(ivp_shape_create_capsule(IVP_REAL(0.0), IVP_REAL(0.5), &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);
    IVP_ASSERT_TRUE(ivp_shape_create_capsule(IVP_REAL(0.3), IVP_REAL(-0.1), &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);
    IVP_ASSERT_TRUE(ivp_shape_create_cylinder(IVP_REAL(0.3), IVP_REAL(0.0), IVP_REAL(0.0), &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* Exact analytic Capsule inertia verification */
    const double cap_r = 0.35;
    const double cap_h = 0.60;
    ivp_shape_t *cap = ivp_shape_create_capsule((ivp_real_t)cap_r, (ivp_real_t)cap_h, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(cap != NULL);
    IVP_ASSERT_EQ(ivp_shape_kind(cap), IVP_SHAPE_CAPSULE);
    IVP_ASSERT_NEAR((double)ivp_shape_capsule_radius(cap), cap_r, 1e-6);
    IVP_ASSERT_NEAR((double)ivp_shape_capsule_half_height(cap), cap_h, 1e-6);
    IVP_ASSERT_NEAR((double)ivp_shape_convex_radius(cap), cap_r, 1e-6);

    float mc[3], ri[3];
    ivp_surman_get_mass_center(ivp_shape_surman(cap), mc);
    ivp_surman_get_rotation_inertia(ivp_shape_surman(cap), ri);
    IVP_ASSERT_NEAR((double)mc[0], 0.0, 1e-6);
    IVP_ASSERT_NEAR((double)mc[1], 0.0, 1e-6);
    IVP_ASSERT_NEAR((double)mc[2], 0.0, 1e-6);

    const double pi = 3.1415926535897932384626433832795;
    const double vc = 2.0 * pi * cap_r * cap_r * cap_h;
    const double vs = (4.0 / 3.0) * pi * cap_r * cap_r * cap_r;
    const double fc = vc / (vc + vs), fs = vs / (vc + vs);
    const double exp_cap_iy = fc * 0.5 * cap_r * cap_r + fs * 0.4 * cap_r * cap_r;
    const double exp_cap_ixz = fc * (0.25 * cap_r * cap_r + cap_h * cap_h / 3.0) +
                               fs * (0.4 * cap_r * cap_r + cap_h * cap_h + 0.75 * cap_h * cap_r);
    IVP_ASSERT_NEAR((double)ri[0], exp_cap_ixz, 1e-5);
    IVP_ASSERT_NEAR((double)ri[1], exp_cap_iy, 1e-5);
    IVP_ASSERT_NEAR((double)ri[2], exp_cap_ixz, 1e-5);

    /* Exact analytic Cylinder inertia verification */
    const double cyl_r = 0.40;
    const double cyl_h = 0.50;
    const double cyl_rc = 0.04;
    ivp_shape_t *cyl = ivp_shape_create_cylinder(
        (ivp_real_t)cyl_r, (ivp_real_t)cyl_h, (ivp_real_t)cyl_rc, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(cyl != NULL);
    IVP_ASSERT_EQ(ivp_shape_kind(cyl), IVP_SHAPE_CYLINDER);
    ivp_surman_get_rotation_inertia(ivp_shape_surman(cyl), ri);
    IVP_ASSERT_NEAR((double)ri[1], 0.5 * cyl_r * cyl_r, 1e-5);
    IVP_ASSERT_NEAR((double)ri[0], 0.25 * cyl_r * cyl_r + cyl_h * cyl_h / 3.0, 1e-5);

    /* Dynamics: standing cylinder + smooth horizontal rolling capsule + rounded box */
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_compact_surface_t *floor_surf = ivp_build_box_surface(NULL, 20.0f, 1.0f, 20.0f);
    ivp_shape_t *floor_shape = ivp_shape_create_polygon(floor_surf, true, &res);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 1u;
    bd.shape = floor_shape;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    bd.unmovable = true;
    (void)ivp_world_create_body(world, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Upright cylinder at x = -3 */
    ivp_body_desc_init(&bd);
    bd.client_id = 2u;
    bd.shape = cyl;
    bd.mass = IVP_REAL(5.0);
    bd.position = ivp_vec3r(IVP_REAL(-3.0), (ivp_real_t)(cyl_h + 0.05), IVP_REAL(0.0));
    bd.material.friction = IVP_REAL(0.6);
    bd.material.elasticity = IVP_REAL(0.1);
    ivp_body_h_t cyl_hnd = ivp_world_create_body(world, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Horizontal rolling capsule at x = 0 (rotated 90 deg around Z -> axis along X) */
    ivp_body_desc_init(&bd);
    bd.client_id = 3u;
    bd.shape = cap;
    bd.mass = IVP_REAL(4.0);
    bd.position = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)(cap_r + 0.01), IVP_REAL(0.0));
    bd.orientation = ivp_quatr_make(IVP_REAL(0.0), IVP_REAL(0.0),
                                    IVP_REAL(0.7071067811865475),
                                    IVP_REAL(0.7071067811865475));
    bd.material.friction = IVP_REAL(0.5);
    bd.material.elasticity = IVP_REAL(0.05);
    ivp_body_h_t cap_hnd = ivp_world_create_body(world, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_vec3r_t roll_v = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(3.0));
    IVP_ASSERT_EQ(ivp_world_body_add_velocity(world, cap_hnd, &roll_v), IVP_OK);

    /* Rounded box at x = +3: core half-extent 0.45 + convex_radius 0.05 = 0.50 */
    ivp_compact_surface_t *rbox_surf = ivp_build_box_surface(NULL, 0.45f, 0.45f, 0.45f);
    ivp_shape_t *rbox_shape = ivp_shape_create_polygon_rounded(
        rbox_surf, IVP_REAL(0.05), true, false, false, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_body_desc_init(&bd);
    bd.client_id = 4u;
    bd.shape = rbox_shape;
    bd.mass = IVP_REAL(3.0);
    bd.position = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(0.60), IVP_REAL(0.0));
    ivp_body_h_t rbox_hnd = ivp_world_create_body(world, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Horizontal rolling analytic Cylinder wheel at x = +6 (smooth barrel, zero 24-gon ripple) */
    ivp_body_desc_init(&bd);
    bd.client_id = 5u;
    bd.shape = cyl;
    bd.mass = IVP_REAL(4.0);
    bd.position = ivp_vec3r(IVP_REAL(6.0), (ivp_real_t)(cyl_r + 0.01), IVP_REAL(0.0));
    bd.orientation = ivp_quatr_make(IVP_REAL(0.0), IVP_REAL(0.0),
                                    IVP_REAL(0.7071067811865475),
                                    IVP_REAL(0.7071067811865475));
    bd.material.friction = IVP_REAL(0.6);
    bd.material.elasticity = IVP_REAL(0.02);
    ivp_body_h_t wheel_hnd = ivp_world_create_body(world, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_vec3r_t wheel_v = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(3.5));
    IVP_ASSERT_EQ(ivp_world_body_add_velocity(world, wheel_hnd, &wheel_v), IVP_OK);

    double max_cap_y_err = 0.0;
    double wheel_y_min = 1e9, wheel_y_max = -1e9;
    for (int step = 0; step < 90; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
        if (step >= 10) {
            ivp_world_body_state_t cs;
            IVP_ASSERT_EQ(ivp_world_body_get_state(world, cap_hnd, &cs), IVP_OK);
            double err = fabs((double)cs.position.k[1] - cap_r);
            if (err > max_cap_y_err) max_cap_y_err = err;
        }
        if (step >= 25) {
            ivp_world_body_state_t ws;
            IVP_ASSERT_EQ(ivp_world_body_get_state(world, wheel_hnd, &ws), IVP_OK);
            if ((double)ws.position.k[1] < wheel_y_min) wheel_y_min = (double)ws.position.k[1];
            if ((double)ws.position.k[1] > wheel_y_max) wheel_y_max = (double)ws.position.k[1];
        }
    }

    /* Verify upright cylinder settled cleanly and remained upright */
    ivp_transform_r_t cyl_xf;
    IVP_ASSERT_EQ(ivp_world_body_get_transform_at(world, cyl_hnd, &cyl_xf), IVP_OK);
    IVP_ASSERT_NEAR((double)cyl_xf.pos.k[1], cyl_h, 0.03);
    IVP_ASSERT_TRUE((double)cyl_xf.rot.rows[1].k[1] > 0.99);

    /* Verify analytic capsule rolled smoothly forward without hopping */
    ivp_world_body_state_t cap_st;
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, cap_hnd, &cap_st), IVP_OK);
    IVP_ASSERT_TRUE((double)cap_st.position.k[2] > 1.5);
    IVP_ASSERT_TRUE(max_cap_y_err < 0.025);

    /* Verify analytic cylinder wheel rolled smoothly with minimal vertical ripple */
    ivp_world_body_state_t wheel_st;
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, wheel_hnd, &wheel_st), IVP_OK);
    IVP_ASSERT_TRUE((double)wheel_st.position.k[2] > 1.5);
    IVP_ASSERT_NEAR((double)wheel_st.position.k[1], cyl_r, 0.025);
    IVP_ASSERT_TRUE((wheel_y_max - wheel_y_min) < 0.004);

    /* Verify rounded box settled at y = 0.45 + 0.05 = 0.50 */
    ivp_world_body_state_t rb_st;
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, rbox_hnd, &rb_st), IVP_OK);
    IVP_ASSERT_NEAR((double)rb_st.position.k[1], 0.50, 0.03);

    /* Verify Cylinder convex_radius outer (R, H) consistency across rigid, query & chamfer */
    const double big_r = 0.50, big_h = 0.60, big_rc = 0.20;
    ivp_shape_t *chamf_cyl = ivp_shape_create_cylinder(
        (ivp_real_t)big_r, (ivp_real_t)big_h, (ivp_real_t)big_rc, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_NEAR((double)ivp_shape_convex_radius(chamf_cyl), big_rc, 1e-6);

    ivp_query_shape_t qcyl;
    IVP_ASSERT_TRUE(ivp_query_shape_from_shape(chamf_cyl, &qcyl));
    IVP_ASSERT_EQ(qcyl.kind, IVP_QUERY_CYLINDER);
    IVP_ASSERT_NEAR((double)qcyl.radius, big_r, 1e-6);
    IVP_ASSERT_NEAR((double)qcyl.half_height, big_h, 1e-6);
    IVP_ASSERT_NEAR((double)qcyl.convex_radius, big_rc, 1e-6);

    ivp_world_t *cw = ivp_world_create(&wcfg, &res);
    ivp_body_desc_init(&bd);
    bd.client_id = 10u; bd.shape = floor_shape; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    (void)ivp_world_create_body(cw, &bd, &res);

    ivp_body_desc_init(&bd);
    bd.client_id = 11u; bd.shape = chamf_cyl; bd.mass = IVP_REAL(5.0);
    bd.position = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)(big_h + 0.05), IVP_REAL(0.0));
    ivp_body_h_t chamf_b = ivp_world_create_body(cw, &bd, &res);

    /* Static chamfered cylinder at (5, 0, 0) for exact outer-radius + chamfer raycast checks */
    ivp_body_desc_init(&bd);
    bd.client_id = 12u; bd.shape = chamf_cyl; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(5.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t chamf_static = ivp_world_create_body(cw, &bd, &res);

    for (int step = 0; step < 60; ++step) IVP_ASSERT_EQ(ivp_world_step_psi(cw), IVP_OK);
    ivp_world_body_state_t cst;
    IVP_ASSERT_EQ(ivp_world_body_get_state(cw, chamf_b, &cst), IVP_OK);
    IVP_ASSERT_NEAR((double)cst.position.k[1], big_h, 0.03);

    const ivp_time_t ct = ivp_world_time(cw);
    ivp_world_shapecast_hit_t rhit;
    /* Horizontal ray at y = 0 hits outer barrel at x = 5.0 - 0.50 = 4.50 */
    ivp_vec3r_t rs = ivp_vec3r(IVP_REAL(2.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_vec3r_t rd = ivp_vec3r(IVP_REAL(1.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(cw, ct, &rs, &rd, IVP_REAL(5.0), NULL, &rhit));
    IVP_ASSERT_TRUE(ivp_body_h_eq(rhit.body, chamf_static));
    IVP_ASSERT_NEAR((double)rhit.distance, 2.50, 2e-3);

    /* Vertical ray at x = 5.0 hits outer top cap at y = +0.60 */
    rs = ivp_vec3r(IVP_REAL(5.0), IVP_REAL(2.0), IVP_REAL(0.0));
    rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(cw, ct, &rs, &rd, IVP_REAL(5.0), NULL, &rhit));
    IVP_ASSERT_TRUE(ivp_body_h_eq(rhit.body, chamf_static));
    IVP_ASSERT_NEAR((double)rhit.distance, 1.40, 2e-3);

    /* Grazing ray passing through the clipped corner (x = 5 + 0.48, y = 0.58) along +Z
     * MUST miss the rounded cylinder (distance to inner rim (0.30, 0.40) is 0.254 > rc=0.20)! */
    rs = ivp_vec3r(IVP_REAL(5.48), IVP_REAL(0.58), IVP_REAL(-2.0));
    rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
    IVP_ASSERT_FALSE(ivp_world_raycast_at(cw, ct, &rs, &rd, IVP_REAL(4.0), NULL, &rhit));

    ivp_world_destroy(cw);
    ivp_shape_release(chamf_cyl);

    ivp_world_destroy(world);
    ivp_shape_release(rbox_shape);
    ivp_shape_release(floor_shape);
    ivp_shape_release(cyl);
    ivp_shape_release(cap);
}

/* ── Test 2: Internal Edge Voronoi Welding (Multi-box + Trimesh) ────────── */

IVP_TEST(internal_edge_voronoi_welding)
{
    ivp_result_t res = IVP_OK;

    /* Part A: 4 abutting coplanar voxel boxes along X (seams at x = -2, 0, +2) */
    const double centers[4][3] = {
        { -3.0, -0.5, 0.0 },
        { -1.0, -0.5, 0.0 },
        {  1.0, -0.5, 0.0 },
        {  3.0, -0.5, 0.0 }
    };
    const double halfs[4][3] = {
        { 1.0, 0.5, 2.0 },
        { 1.0, 0.5, 2.0 },
        { 1.0, 0.5, 2.0 },
        { 1.0, 0.5, 2.0 }
    };
    ivp_compact_surface_t *chunk_surf = make_shifted_box_soup(centers, halfs, 4);
    IVP_ASSERT_TRUE(chunk_surf != NULL);

    ivp_shape_t *welded_chunk = ivp_shape_create_polygon_rounded(
        chunk_surf, IVP_REAL(0.0), true, true, true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_shape_has_edge_welding(welded_chunk));
    const ivp_edge_weld_t *weld = ivp_shape_edge_weld(welded_chunk);
    IVP_ASSERT_TRUE(ivp_edge_weld_edge_count(weld) > 0u);
    IVP_ASSERT_TRUE(ivp_edge_weld_face_count(weld) > 0u);

    /* Direct API check: tilted normal on a coplanar top-seam edge clamps to +Y */
    const ivp_welded_edge_record_t *erec = ivp_edge_weld_edges(weld);
    bool tested_coplanar_clamp = false;
    for (uint32_t i = 0u; i < ivp_edge_weld_edge_count(weld); ++i) {
        if ((erec[i].flags & IVP_WELD_FLAG_COPLANAR) != 0u && erec[i].n_a[1] > 0.99f) {
            const ivp_compact_edge_t *ce = (const ivp_compact_edge_t *)(
                (const char *)ivp_shape_compact_surface(welded_chunk) + erec[i].edge_offset);
            const float tilted[3] = { -0.70710678f, 0.70710678f, 0.0f };
            float clamped[3] = { 0.0f, 0.0f, 0.0f };
            bool changed = ivp_edge_weld_clamp_edge_normal(weld, ce, tilted, clamped);
            IVP_ASSERT_TRUE(changed);
            IVP_ASSERT_NEAR((double)clamped[0], 0.0, 1e-4);
            IVP_ASSERT_NEAR((double)clamped[1], 1.0, 1e-4);
            IVP_ASSERT_NEAR((double)clamped[2], 0.0, 1e-4);
            tested_coplanar_clamp = true;
            break;
        }
    }
    IVP_ASSERT_TRUE(tested_coplanar_clamp);

    /* Dynamic high-speed slide across all 3 abutting seams of the multi-box floor */
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = welded_chunk;
    bd.unmovable = true;
    bd.material.friction = IVP_REAL(0.05);
    bd.material.elasticity = IVP_REAL(0.0);
    (void)ivp_world_create_body(world, &bd, &res);

    ivp_shape_t *puck_shape = ivp_shape_create_ball(IVP_REAL(0.30), &res);
    ivp_body_desc_init(&bd);
    bd.shape = puck_shape;
    bd.mass = IVP_REAL(2.0);
    /* Spawn at IVP's default keep_distance (0.01 m) above y=0 and settle first */
    bd.position = ivp_vec3r(IVP_REAL(-3.5), IVP_REAL(0.312), IVP_REAL(0.15));
    bd.material.friction = IVP_REAL(0.02);
    bd.material.elasticity = IVP_REAL(0.0);
    ivp_body_h_t puck = ivp_world_create_body(world, &bd, &res);
    for (int s = 0; s < 12; ++s) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);

    ivp_vec3r_t v0 = ivp_vec3r(IVP_REAL(7.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_world_body_add_velocity(world, puck, &v0), IVP_OK);

    double max_vy = 0.0;
    double max_y = 0.0;
    for (int step = 0; step < 65; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
        ivp_world_body_state_t st;
        IVP_ASSERT_EQ(ivp_world_body_get_state(world, puck, &st), IVP_OK);
        if ((double)st.linear_velocity.k[1] > max_vy) max_vy = (double)st.linear_velocity.k[1];
        if ((double)st.position.k[1] > max_y) max_y = (double)st.position.k[1];
    }
    ivp_world_body_state_t end_st;
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, puck, &end_st), IVP_OK);
    /* Must have crossed all 3 seams (-2, 0, +2) smoothly with no ghost hop */
    IVP_ASSERT_TRUE((double)end_st.position.k[0] > 2.2);
    IVP_ASSERT_TRUE(max_vy < 0.08);
    IVP_ASSERT_TRUE(max_y < 0.34);

    /* Also test a sharp sliding box across all 3 abutting voxel seams! */
    ivp_shape_t *sled_sh = ivp_shape_create_polygon(
        ivp_build_box_surface(NULL, 0.4f, 0.2f, 0.4f), true, &res);
    ivp_body_desc_init(&bd);
    bd.shape = sled_sh;
    bd.mass = IVP_REAL(2.0);
    bd.position = ivp_vec3r(IVP_REAL(-3.4), IVP_REAL(0.212), IVP_REAL(0.0));
    bd.material.friction = IVP_REAL(0.02);
    bd.material.elasticity = IVP_REAL(0.0);
    ivp_body_h_t sled = ivp_world_create_body(world, &bd, &res);
    for (int s = 0; s < 12; ++s) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    ivp_vec3r_t sv0 = ivp_vec3r(IVP_REAL(8.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_world_body_add_velocity(world, sled, &sv0), IVP_OK);

    double sled_max_vy = 0.0;
    double sled_max_w2 = 0.0;
    for (int step = 0; step < 55; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
        ivp_world_body_state_t st;
        IVP_ASSERT_EQ(ivp_world_body_get_state(world, sled, &st), IVP_OK);
        if ((double)st.linear_velocity.k[1] > sled_max_vy) sled_max_vy = (double)st.linear_velocity.k[1];
        double w2 = (double)st.angular_velocity.k[0] * (double)st.angular_velocity.k[0] +
                    (double)st.angular_velocity.k[1] * (double)st.angular_velocity.k[1] +
                    (double)st.angular_velocity.k[2] * (double)st.angular_velocity.k[2];
        if (w2 > sled_max_w2) sled_max_w2 = w2;
    }
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, sled, &end_st), IVP_OK);
    IVP_ASSERT_TRUE((double)end_st.position.k[0] > 2.5);
    IVP_ASSERT_TRUE(sled_max_vy < 0.15);
    IVP_ASSERT_TRUE(sled_max_w2 < 0.15);

    /* Direct unwelded vs welded comparison on grazing seam impacts at x = -2.0:
     * on a zero-friction flat floor, any tilted ghost normal steals horizontal vx!
     * Only a ball landing within about a millimeter of the seam is sure to meet
     * the edge, and the exact window depends on the arithmetic (binary64 or
     * software x87), so take the worst of several starts. */
    double graze_dvx[2] = { 0.0, 0.0 };
    for (int start = 0; start < 10; ++start) {
        const double start_x = -2.1164 + 0.0002 * (double)start;
        for (int mode = 0; mode < 2; ++mode) {
            ivp_world_t *gw = ivp_world_create(&wcfg, &res);
            ivp_compact_surface_t *gsurf = make_shifted_box_soup(centers, halfs, 4);
            ivp_shape_t *gfloor = ivp_shape_create_polygon_rounded(
                gsurf, IVP_REAL(0.0), true, true, mode == 1, &res);
            ivp_body_desc_init(&bd);
            bd.shape = gfloor;
            bd.unmovable = true;
            bd.material.friction = IVP_REAL(0.0);
            bd.material.elasticity = IVP_REAL(0.8);
            (void)ivp_world_create_body(gw, &bd, &res);

            ivp_shape_t *gball = ivp_shape_create_ball(IVP_REAL(0.10), &res);
            ivp_body_desc_init(&bd);
            bd.shape = gball;
            bd.mass = IVP_REAL(2.0);
            bd.speed_damp_factor = IVP_REAL(0.0);
            bd.position = ivp_vec3r((ivp_real_t)start_x, IVP_REAL(0.16), IVP_REAL(0.0));
            bd.material.friction = IVP_REAL(0.0);
            bd.material.elasticity = IVP_REAL(0.8);
            ivp_body_h_t gb = ivp_world_create_body(gw, &bd, &res);
            ivp_vec3r_t gv = ivp_vec3r(IVP_REAL(12.0), IVP_REAL(-5.0), IVP_REAL(0.0));
            IVP_ASSERT_EQ(ivp_world_body_add_velocity(gw, gb, &gv), IVP_OK);

            for (int s = 0; s < 8; ++s) IVP_ASSERT_EQ(ivp_world_step_psi(gw), IVP_OK);
            ivp_world_body_state_t gst;
            IVP_ASSERT_EQ(ivp_world_body_get_state(gw, gb, &gst), IVP_OK);
            const double dvx = fabs((double)gst.linear_velocity.k[0] - 12.0);
            if (dvx > graze_dvx[mode]) graze_dvx[mode] = dvx;

            ivp_world_destroy(gw);
            ivp_shape_release(gball);
            ivp_shape_release(gfloor);
        }
    }
    /* Unwelded suffers a measurable ghost horizontal kick; welded eliminates it! */
    IVP_ASSERT_TRUE(graze_dvx[0] > 0.05);
    IVP_ASSERT_TRUE(graze_dvx[1] < 1.0e-3);

    ivp_world_destroy(world);
    ivp_shape_release(sled_sh);
    ivp_shape_release(welded_chunk);

    /* Part B: Static Triangle Mesh (IVP_SHAPE_TRIMESH) with internal welding
     * AND a convex 90-degree end wall that MUST still block the sliding ball. */
    ivp_shape_t *trimesh = make_flat_trimesh_with_step(true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(trimesh != NULL);
    IVP_ASSERT_EQ(ivp_shape_kind(trimesh), IVP_SHAPE_TRIMESH);
    IVP_ASSERT_TRUE(ivp_shape_has_edge_welding(trimesh));
    IVP_ASSERT_TRUE(ivp_edge_weld_edge_count(ivp_shape_edge_weld(trimesh)) > 0u);

    world = ivp_world_create(&wcfg, &res);
    ivp_body_desc_init(&bd);
    bd.shape = trimesh;
    bd.unmovable = true;
    bd.material.friction = IVP_REAL(0.05);
    bd.material.elasticity = IVP_REAL(0.3);
    (void)ivp_world_create_body(world, &bd, &res);

    ivp_body_desc_init(&bd);
    bd.shape = puck_shape;
    bd.mass = IVP_REAL(2.0);
    bd.position = ivp_vec3r(IVP_REAL(-3.5), IVP_REAL(0.312), IVP_REAL(0.15));
    bd.material.friction = IVP_REAL(0.02);
    bd.material.elasticity = IVP_REAL(0.3);
    puck = ivp_world_create_body(world, &bd, &res);
    for (int s = 0; s < 12; ++s) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_add_velocity(world, puck, &v0), IVP_OK);

    double tm_max_vy_floor = 0.0;
    double tm_max_y_floor = 0.0;
    double tm_max_x = -10.0;
    bool bounced = false;
    for (int step = 0; step < 90; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
        ivp_world_body_state_t st;
        IVP_ASSERT_EQ(ivp_world_body_get_state(world, puck, &st), IVP_OK);
        if (!bounced && (double)st.position.k[0] < 3.0) {
            if ((double)st.linear_velocity.k[1] > tm_max_vy_floor) {
                tm_max_vy_floor = (double)st.linear_velocity.k[1];
            }
            if ((double)st.position.k[1] > tm_max_y_floor) {
                tm_max_y_floor = (double)st.position.k[1];
            }
        }
        if ((double)st.position.k[0] > tm_max_x) tm_max_x = (double)st.position.k[0];
        if ((double)st.linear_velocity.k[0] < -0.5) bounced = true;
    }
    /* Smooth across internal mesh edges, then cleanly blocked/rebounded by wall at x=4 */
    IVP_ASSERT_TRUE(tm_max_vy_floor < 0.12);
    IVP_ASSERT_TRUE(tm_max_y_floor < 0.32);
    IVP_ASSERT_TRUE(tm_max_x > 3.2 && tm_max_x < 4.05);
    IVP_ASSERT_TRUE(bounced);

    ivp_world_destroy(world);
    ivp_shape_release(trimesh);
    ivp_shape_release(puck_shape);
}

/* ── Test 2B: Voxel Step/Cliff Partial Occlusion & Concave/Convex Sign ──── */

IVP_TEST(edge_weld_cliff_step_and_concave_classification)
{
    ivp_result_t res = IVP_OK;

    /* Voxel step / cliff:
     *   Box A (tall cliff): x in [0, 1], y in [0, 2], z in [0, 2]
     *   Box B (low step):   x in [1, 3], y in [0, 1], z in [0, 2]
     * Box A's +X face at x = 1 spans y in [0, 2], partially occluded on y in [0, 1]
     * by Box B's -X face, and EXPOSED on y in (1, 2]! */
    const double centers[2][3] = {
        { 0.5, 1.0, 1.0 },
        { 2.0, 0.5, 1.0 }
    };
    const double halfs[2][3] = {
        { 0.5, 1.0, 1.0 },
        { 1.0, 0.5, 1.0 }
    };
    ivp_compact_surface_t *surf = make_shifted_box_soup(centers, halfs, 2);
    IVP_ASSERT_TRUE(surf != NULL);

    ivp_shape_t *step_shape = ivp_shape_create_polygon_rounded(
        surf, IVP_REAL(0.0), true, true, true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    const ivp_edge_weld_t *weld = ivp_shape_edge_weld(step_shape);
    IVP_ASSERT_TRUE(weld != NULL);

    /* 1. Verify exposed cliff face at (1.0, 1.6, 1.0) is NEVER clamped away from +X! */
    const ivp_welded_face_record_t *frec = ivp_edge_weld_faces(weld);
    bool checked_partial_cliff = false;
    for (uint32_t i = 0u; i < ivp_edge_weld_face_count(weld); ++i) {
        if ((frec[i].flags & IVP_WELD_FLAG_PARTIAL_INTERNAL) != 0u) {
            const ivp_compact_triangle_t *tri = (const ivp_compact_triangle_t *)(
                (const char *)ivp_shape_compact_surface(step_shape) + frec[i].tri_offset);
            const float n_in[3] = { 1.0f, 0.0f, 0.0f };
            float n_out[3] = { 0.0f, 0.0f, 0.0f };
            /* Point on EXPOSED cliff y = 1.6 must NOT be clamped */
            const float exposed_pt[3] = { 1.0f, 1.6f, 1.0f };
            IVP_ASSERT_FALSE(ivp_edge_weld_clamp_face_normal(
                weld, &tri->edges[0], exposed_pt, n_in, n_out));
            checked_partial_cliff = true;
        }
    }
    IVP_ASSERT_TRUE(checked_partial_cliff);

    /* 2. Verify concave inner corner edge classification & snapping on trimesh step */
    ivp_shape_t *tm_step = make_flat_trimesh_with_step(true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    const ivp_edge_weld_t *tm_weld = ivp_shape_edge_weld(tm_step);
    const ivp_welded_edge_record_t *erec = ivp_edge_weld_edges(tm_weld);
    bool found_concave = false;
    for (uint32_t i = 0u; i < ivp_edge_weld_edge_count(tm_weld); ++i) {
        if ((erec[i].flags & IVP_WELD_FLAG_CONCAVE) != 0u) {
            /* The floor (+Y) meets vertical backstop wall (-X) at a 90 deg concave trough */
            IVP_ASSERT_TRUE((erec[i].flags & IVP_WELD_FLAG_CONVEX) == 0u);
            const ivp_compact_edge_t *ce = (const ivp_compact_edge_t *)(
                (const char *)ivp_shape_compact_surface(tm_step) + erec[i].edge_offset);
            /* A ghost edge normal tilted away from n_a must snap cleanly to n_a */
            float tilted[3] = {
                erec[i].n_a[0] + 0.6f * erec[i].n_b[0],
                erec[i].n_a[1] + 0.6f * erec[i].n_b[1],
                erec[i].n_a[2] + 0.6f * erec[i].n_b[2]
            };
            float tlen = sqrtf(tilted[0] * tilted[0] + tilted[1] * tilted[1] + tilted[2] * tilted[2]);
            tilted[0] /= tlen; tilted[1] /= tlen; tilted[2] /= tlen;
            float clamped[3] = { 0.0f, 0.0f, 0.0f };
            IVP_ASSERT_TRUE(ivp_edge_weld_clamp_edge_normal(tm_weld, ce, tilted, clamped));
            const float dot_a = clamped[0] * erec[i].n_a[0] +
                                clamped[1] * erec[i].n_a[1] +
                                clamped[2] * erec[i].n_a[2];
            IVP_ASSERT_TRUE(dot_a > 0.999f);
            found_concave = true;
            break;
        }
    }
    IVP_ASSERT_TRUE(found_concave);

    /* 3. Verify exterior convex roof ridge trimesh is classified CONVEX (NOT CONCAVE) */
    static const ivp_real_t roof_v[4 * 3] = {
        IVP_REAL(-1.0), IVP_REAL(0.0), IVP_REAL(-1.0),
        IVP_REAL( 0.0), IVP_REAL(1.0), IVP_REAL(-1.0),
        IVP_REAL( 0.0), IVP_REAL(1.0), IVP_REAL( 1.0),
        IVP_REAL( 1.0), IVP_REAL(0.0), IVP_REAL( 1.0)
    };
    static const uint32_t roof_t[2 * 3] = { 0u, 2u, 1u, 1u, 2u, 3u };
    ivp_shape_t *roof_sh = ivp_shape_create_trimesh(roof_v, 4u, roof_t, 2u, true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    const ivp_edge_weld_t *rw = ivp_shape_edge_weld(roof_sh);
    const ivp_welded_edge_record_t *rerec = ivp_edge_weld_edges(rw);
    bool found_convex = false;
    for (uint32_t i = 0u; i < ivp_edge_weld_edge_count(rw); ++i) {
        if ((rerec[i].flags & IVP_WELD_FLAG_CONVEX) != 0u) {
            IVP_ASSERT_TRUE((rerec[i].flags & IVP_WELD_FLAG_CONCAVE) == 0u);
            found_convex = true;
        }
    }
    IVP_ASSERT_TRUE(found_convex);

    /* 4. Dynamic simulation: ball sliding along lower step top into Box A's exposed cliff
     * MUST rebound cleanly off +X (not tunnel or launch straight up). */
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, &res);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = step_shape;
    bd.unmovable = true;
    bd.material.friction = IVP_REAL(0.02);
    bd.material.elasticity = IVP_REAL(0.6);
    (void)ivp_world_create_body(world, &bd, &res);

    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.25), &res);
    ivp_body_desc_init(&bd);
    bd.shape = ball_sh;
    bd.mass = IVP_REAL(2.0);
    bd.position = ivp_vec3r(IVP_REAL(2.5), IVP_REAL(1.26), IVP_REAL(1.0));
    bd.material.friction = IVP_REAL(0.02);
    bd.material.elasticity = IVP_REAL(0.6);
    ivp_body_h_t ball = ivp_world_create_body(world, &bd, &res);
    for (int s = 0; s < 10; ++s) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);

    ivp_vec3r_t v_in = ivp_vec3r(IVP_REAL(-5.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_world_body_add_velocity(world, ball, &v_in), IVP_OK);

    bool rebounded_pos_x = false;
    double min_x = 10.0;
    double max_vy = 0.0;
    for (int s = 0; s < 45; ++s) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
        ivp_world_body_state_t st;
        IVP_ASSERT_EQ(ivp_world_body_get_state(world, ball, &st), IVP_OK);
        if ((double)st.position.k[0] < min_x) min_x = (double)st.position.k[0];
        if ((double)st.linear_velocity.k[1] > max_vy) max_vy = (double)st.linear_velocity.k[1];
        if ((double)st.linear_velocity.k[0] > 1.0) rebounded_pos_x = true;
    }
    IVP_ASSERT_TRUE(rebounded_pos_x);
    IVP_ASSERT_TRUE(min_x > 1.15);  /* never tunneled past x = 1.0 + R(0.25) */
    IVP_ASSERT_TRUE(max_vy < 0.8);  /* never hijacked into upward vertical launch */

    ivp_world_destroy(world);
    ivp_shape_release(ball_sh);
    ivp_shape_release(roof_sh);
    ivp_shape_release(tm_step);
    ivp_shape_release(step_shape);
}

/* ── Test 3: Pairwise GJK/EPA + GJK-RayCast (Shapecast) ─────────────────── */

/* Counts the (ledge, vertex) pairs at `at` and those whose normal `n` is
 * replaced by the weld table. */
static int count_welded_at(const ivp_shape_t *shape, const double at[3], const float n[3], int *total)
{
    const ivp_compact_ledge_t *ledges[128];
    const int count = ivp_ledgetree_collect_terminal_ledges(
        ivp_surface_get_ledgetree_root(ivp_shape_compact_surface(shape)), ledges, 128);
    int welded = 0;
    *total = 0;
    for (int i = 0; i < count; ++i) {
        const ivp_compact_triangle_t *tris = ivp_ledge_get_first_triangle(ledges[i]);
        bool seen = false;
        for (int t = 0; t < ivp_ledge_get_n_triangles(ledges[i]) && !seen; ++t) {
            for (int e = 0; e < 3 && !seen; ++e) {
                const ivp_compact_edge_t *edge = &tris[t].edges[e];
                const ivp_compact_poly_point_t *p = ivp_edge_get_start_point(edge, ledges[i]);
                double d2 = 0.0;
                for (int k = 0; k < 3; ++k) d2 += ((double)p->k[k] - at[k]) * ((double)p->k[k] - at[k]);
                if (d2 > 1.0e-8) continue;
                float out[3];
                seen = true;
                (*total)++;
                if (ivp_edge_weld_clamp_vertex_normal(ivp_shape_edge_weld(shape), edge, n, out)) welded++;
            }
        }
    }
    return welded;
}

/* Seams also end at real corners and rims. Only vertices inside a flat
 * surface may lose the direction of their contacts. */
IVP_TEST(edge_weld_keeps_convex_corners)
{
    ivp_result_t res = IVP_OK;
    int total = 0;

    /* A closed cube, two triangles a side */
    ivp_real_t verts[24];
    for (int i = 0; i < 8; ++i) {
        verts[i * 3] = (i & 1) ? IVP_REAL(0.5) : IVP_REAL(-0.5);
        verts[i * 3 + 1] = (i & 2) ? IVP_REAL(0.5) : IVP_REAL(-0.5);
        verts[i * 3 + 2] = (i & 4) ? IVP_REAL(0.5) : IVP_REAL(-0.5);
    }
    const uint32_t tris[36] = { 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4,
                                2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5 };
    ivp_shape_t *cube = ivp_shape_create_trimesh(verts, 8u, tris, 12u, true, &res);
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.2), &res);
    IVP_ASSERT_TRUE(cube != NULL && ball != NULL);
    for (int c = 0; c < 8; ++c) {
        const double at[3] = { (c & 1) ? 0.5 : -0.5, (c & 2) ? 0.5 : -0.5, (c & 4) ? 0.5 : -0.5 };
        const float diag[3] = { (float)(at[0] * 1.1547005), (float)(at[1] * 1.1547005), (float)(at[2] * 1.1547005) };
        IVP_ASSERT_EQ(count_welded_at(cube, at, diag, &total), 0);
        IVP_ASSERT_TRUE(total >= 3);

        /* A ball thrown at the corner along the diagonal comes straight back. */
        ivp_world_config_t wc;
        ivp_world_config_init(&wc);
        wc.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_world_t *world = ivp_world_create(&wc, &res);
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = cube;
        bd.unmovable = true;
        (void)ivp_world_create_body(world, &bd, &res);
        ivp_body_desc_init(&bd);
        bd.shape = ball;
        bd.mass = IVP_REAL(1.0);
        bd.material.elasticity = IVP_REAL(0.8);
        bd.position = ivp_vec3r((ivp_real_t)(2.0 * at[0]), (ivp_real_t)(2.0 * at[1]), (ivp_real_t)(2.0 * at[2]));
        const ivp_body_h_t body = ivp_world_create_body(world, &bd, &res);
        ivp_vec3r_t v = ivp_vec3r((ivp_real_t)(-4.0 * at[0]), (ivp_real_t)(-4.0 * at[1]), (ivp_real_t)(-4.0 * at[2]));
        IVP_ASSERT_EQ(ivp_world_body_add_velocity(world, body, &v), IVP_OK);
        for (int i = 0; i < 40; ++i) ivp_world_step_psi(world);
        ivp_vec3f_t spin;
        IVP_ASSERT_EQ(ivp_world_body_get_velocity(world, body, &v, &spin), IVP_OK);
        const double back = (double)v.k[0] * at[0] * 2.0;
        IVP_ASSERT_TRUE(back > 0.5);
        IVP_ASSERT_NEAR((double)v.k[1] * at[1] * 2.0, back, 0.1);
        IVP_ASSERT_NEAR((double)v.k[2] * at[2] * 2.0, back, 0.1);
        ivp_world_destroy(world);
    }
    ivp_shape_release(ball);
    ivp_shape_release(cube);

    /* An open floor which ends at a wall */
    ivp_shape_t *floor_mesh = make_flat_trimesh_with_step(true, &res);
    IVP_ASSERT_TRUE(floor_mesh != NULL);
    const float slanted[3] = { 0.6f, 0.8f, 0.0f };
    const double inside[3] = { 0.0, 0.0, 0.0 };
    IVP_ASSERT_EQ(count_welded_at(floor_mesh, inside, slanted, &total), total);
    IVP_ASSERT_TRUE(total == 6);
    const double rim[4][3] = { { 0.0, 0.0, 2.0 }, { -4.0, 0.0, 0.0 }, { -4.0, 0.0, -2.0 }, { -4.0, 0.0, 2.0 } };
    for (int i = 0; i < 4; ++i) {
        IVP_ASSERT_EQ(count_welded_at(floor_mesh, rim[i], slanted, &total), 0);
        IVP_ASSERT_TRUE(total > 0);
    }
    ivp_shape_release(floor_mesh);

    /* 2x2 boxes with a taller one behind: the middle of the top is flat, and
     * so is the seam's end at the wall; the outer ends are corners. */
    const double centers[5][3] = { { -0.5, -0.5, -0.5 }, { 0.5, -0.5, -0.5 }, { -0.5, -0.5, 0.5 },
                                   { 0.5, -0.5, 0.5 }, { 1.5, 0.0, 0.0 } };
    const double halfs[5][3] = { { 0.5, 0.5, 0.5 }, { 0.5, 0.5, 0.5 }, { 0.5, 0.5, 0.5 },
                                 { 0.5, 0.5, 0.5 }, { 0.5, 1.0, 1.0 } };
    ivp_shape_t *boxes = ivp_shape_create_polygon_rounded(
        make_shifted_box_soup(centers, halfs, 5), IVP_REAL(0.0), true, true, true, &res);
    IVP_ASSERT_TRUE(boxes != NULL);
    IVP_ASSERT_EQ(count_welded_at(boxes, inside, slanted, &total), 4);
    IVP_ASSERT_EQ(total, 4);
    const double at_wall[3] = { 1.0, 0.0, 0.0 };
    const float off_wall[3] = { -0.6f, 0.8f, 0.0f };
    IVP_ASSERT_EQ(count_welded_at(boxes, at_wall, off_wall, &total), 2);
    IVP_ASSERT_EQ(total, 2);
    const double outer[3][3] = { { -1.0, 0.0, 0.0 }, { 0.0, 0.0, 1.0 }, { 0.0, 0.0, -1.0 } };
    for (int i = 0; i < 3; ++i) {
        IVP_ASSERT_EQ(count_welded_at(boxes, outer[i], slanted, &total), 0);
        IVP_ASSERT_EQ(total, 2);
    }
    ivp_shape_release(boxes);
}

IVP_TEST(pairwise_gjk_epa_and_shapecast)
{
    ivp_transform_r_t pa, pb;
    ivp_transform_identity(&pa);
    ivp_transform_identity(&pb);

    /* 1. Sphere vs Sphere: separated and overlapping */
    ivp_query_shape_t sp_a = ivp_query_shape_sphere(IVP_REAL(0.5));
    ivp_query_shape_t sp_b = ivp_query_shape_sphere(IVP_REAL(0.5));
    pa.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    pb.pos = ivp_vec3r(IVP_REAL(1.5), IVP_REAL(0.0), IVP_REAL(0.0));

    ivp_convex_collide_result_t cres;
    IVP_ASSERT_FALSE(ivp_convex_collide(&sp_a, &pa, &sp_b, &pb, &cres));

    pb.pos = ivp_vec3r(IVP_REAL(0.7), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_convex_collide(&sp_a, &pa, &sp_b, &pb, &cres));
    IVP_ASSERT_NEAR((double)cres.depth, 0.30, 1e-4);
    IVP_ASSERT_NEAR((double)cres.normal_ws.k[0], -1.0, 1e-4); /* pushes A out of B along -X */

    /* 2. Capsule vs Box overlapping on +Y */
    ivp_query_shape_t cap = ivp_query_shape_capsule(IVP_REAL(0.3), IVP_REAL(0.5));
    ivp_query_shape_t box = ivp_query_shape_box(
        IVP_REAL(1.0), IVP_REAL(0.5), IVP_REAL(1.0), IVP_REAL(0.0));
    pa.pos = ivp_vec3r(IVP_REAL(0.2), IVP_REAL(1.15), IVP_REAL(0.0)); /* bottom at 1.15 - 0.8 = 0.35 */
    pb.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));  /* top at 0.50 -> depth 0.15 */
    IVP_ASSERT_TRUE(ivp_convex_collide(&cap, &pa, &box, &pb, &cres));
    IVP_ASSERT_NEAR((double)cres.depth, 0.15, 2e-3);
    IVP_ASSERT_NEAR((double)cres.normal_ws.k[1], 1.0, 1e-3);

    /* 3. Cylinder vs Sphere */
    ivp_query_shape_t cyl = ivp_query_shape_cylinder(IVP_REAL(0.5), IVP_REAL(0.6), IVP_REAL(0.0));
    pa.pos = ivp_vec3r(IVP_REAL(0.8), IVP_REAL(0.1), IVP_REAL(0.0));
    pb.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    /* Sphere R=0.5 at x=0.8 vs Cylinder R=0.5 at x=0 -> depth = 0.2 */
    IVP_ASSERT_TRUE(ivp_convex_collide(&sp_a, &pa, &cyl, &pb, &cres));
    IVP_ASSERT_NEAR((double)cres.depth, 0.20, 2e-3);
    IVP_ASSERT_NEAR((double)cres.normal_ws.k[0], 1.0, 1e-3);

    /* 4. Linear Shapecast (Capsule sweeping horizontally toward Cylinder) */
    pa.pos = ivp_vec3r(IVP_REAL(-3.0), IVP_REAL(0.0), IVP_REAL(0.0));
    pb.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_vec3r_t delta = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(0.0), IVP_REAL(0.0));
    /* Gap = 3.0 - (0.3 + 0.5) = 2.2 m -> TOI = 2.2 / 4.0 = 0.55 */
    ivp_convex_shapecast_result_t sres;
    IVP_ASSERT_TRUE(ivp_convex_shapecast(&cap, &pa, &delta, &cyl, &pb, &sres));
    IVP_ASSERT_FALSE(sres.initially_overlapping);
    IVP_ASSERT_NEAR((double)sres.toi, 0.55, 2e-3);
    IVP_ASSERT_NEAR((double)sres.normal_ws.k[0], -1.0, 1e-3);
    IVP_ASSERT_NEAR((double)sres.point_ws.k[0], -0.5, 5e-3);

    /* Miss check */
    pa.pos = ivp_vec3r(IVP_REAL(-3.0), IVP_REAL(3.0), IVP_REAL(0.0));
    IVP_ASSERT_FALSE(ivp_convex_shapecast(&cap, &pa, &delta, &cyl, &pb, &sres));

    /* Initial overlap check */
    pa.pos = ivp_vec3r(IVP_REAL(0.6), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_convex_shapecast(&cap, &pa, &delta, &cyl, &pb, &sres));
    IVP_ASSERT_TRUE(sres.initially_overlapping);
    IVP_ASSERT_NEAR((double)sres.toi, 0.0, 1e-6);
    IVP_ASSERT_NEAR((double)sres.penetration_depth, 0.20, 2e-3);
}

/* ── Test 4: AT-Synchronized World Spatial Queries & CoW Compatibility ──── */

IVP_TEST(world_at_spatial_queries_and_cow)
{
    ivp_result_t res = IVP_OK;
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_shape_t *trimesh = make_flat_trimesh_with_step(true, &res);
    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.4), &res);
    ivp_shape_t *cap_sh  = ivp_shape_create_capsule(IVP_REAL(0.35), IVP_REAL(0.5), &res);
    ivp_shape_t *cyl_sh  = ivp_shape_create_cylinder(IVP_REAL(0.45), IVP_REAL(0.6), IVP_REAL(0.05), &res);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 100u;
    bd.shape = trimesh;
    bd.unmovable = true;
    ivp_body_h_t floor_b = ivp_world_create_body(world, &bd, &res);

    /* Moving ball at y = 2.0 moving along +X at 6.0 m/s */
    ivp_body_desc_init(&bd);
    bd.client_id = 101u;
    bd.shape = ball_sh;
    bd.mass = IVP_REAL(2.0);
    bd.speed_damp_factor = IVP_REAL(0.0);
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(0.0));
    ivp_body_h_t ball_b = ivp_world_create_body(world, &bd, &res);
    ivp_vec3r_t bvel = ivp_vec3r(IVP_REAL(6.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_world_body_add_velocity(world, ball_b, &bvel), IVP_OK);

    /* Static analytic capsule at (-2, 1.5, 0) */
    ivp_body_desc_init(&bd);
    bd.client_id = 102u;
    bd.shape = cap_sh;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(1.5), IVP_REAL(0.0));
    ivp_body_h_t cap_b = ivp_world_create_body(world, &bd, &res);

    /* Static analytic cylinder at (2.5, 1.5, 0) */
    ivp_body_desc_init(&bd);
    bd.client_id = 103u;
    bd.shape = cyl_sh;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(2.5), IVP_REAL(1.5), IVP_REAL(0.0));
    ivp_body_h_t cyl_b = ivp_world_create_body(world, &bd, &res);

#if IVP_ENABLE_SOFTBODY
    ivp_soft_mesh_t *sm = make_test_tet_embedded_mesh();
    IVP_ASSERT_TRUE(sm != NULL);
    ivp_world_soft_desc_t sdesc;
    ivp_world_soft_desc_init(&sdesc);
    sdesc.client_id = 200u;
    sdesc.mesh = sm;
    sdesc.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.5), IVP_REAL(-2.0));
    ivp_soft_h_t soft_h = ivp_world_create_softbody(world, &sdesc, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
#endif

    IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    ivp_time_t t_now = ivp_world_time(world);
    ivp_time_t t_next = ivp_world_next_psi_time(world);
    ivp_time_t t_mid = 0.5 * (t_now + t_next);

    /* 1. Raycast against AT-interpolated moving ball */
    ivp_world_body_state_t bst;
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, ball_b, &bst), IVP_OK);
    const double mid_x = (double)bst.position.k[0] +
                         0.5 * (t_next - t_now) * (double)bst.linear_velocity.k[0];
    ivp_vec3r_t r_start = ivp_vec3r((ivp_real_t)mid_x, IVP_REAL(4.0), IVP_REAL(0.0));
    ivp_vec3r_t r_down  = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    ivp_world_shapecast_hit_t hit;
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_mid, &r_start, &r_down, IVP_REAL(10.0), NULL, &hit));
    IVP_ASSERT_EQ(hit.target, IVP_SPATIAL_HIT_RIGID);
    IVP_ASSERT_TRUE(ivp_body_h_eq(hit.body, ball_b));
    IVP_ASSERT_EQ(hit.client_id, 101u);
    IVP_ASSERT_NEAR((double)hit.distance, 1.6, 0.02); /* 4.0 - (2.0 + 0.4) */

    /* 2. Raycast with ignore_body = ball_b skips ball and hits welded trimesh floor */
    ivp_world_spatial_filter_t filt;
    ivp_world_spatial_filter_init(&filt);
    filt.ignore_body = ball_b;
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_mid, &r_start, &r_down, IVP_REAL(10.0), &filt, &hit));
    IVP_ASSERT_TRUE(ivp_body_h_eq(hit.body, floor_b));
    IVP_ASSERT_EQ(hit.client_id, 100u);
    IVP_ASSERT_NEAR((double)hit.distance, 4.0, 1e-3);
    IVP_ASSERT_NEAR((double)hit.hit_normal_ws.k[1], 1.0, 1e-3);

    /* 3. Raycast against exact analytic Capsule & Cylinder */
    r_start = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(1.5), IVP_REAL(3.0));
    ivp_vec3r_t r_negz = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(-1.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_now, &r_start, &r_negz, IVP_REAL(10.0), NULL, &hit));
    IVP_ASSERT_TRUE(ivp_body_h_eq(hit.body, cap_b));
    IVP_ASSERT_NEAR((double)hit.distance, 3.0 - 0.35, 1e-4);

    r_start = ivp_vec3r(IVP_REAL(2.5), IVP_REAL(1.5), IVP_REAL(3.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_now, &r_start, &r_negz, IVP_REAL(10.0), NULL, &hit));
    IVP_ASSERT_TRUE(ivp_body_h_eq(hit.body, cyl_b));
    IVP_ASSERT_NEAR((double)hit.distance, 3.0 - 0.45, 1e-4);

    /* 4. Shapecast using ivp_query_shape_from_shape(cap_sh) toward static Cylinder */
    ivp_query_shape_t qcap;
    IVP_ASSERT_TRUE(ivp_query_shape_from_shape(cap_sh, &qcap));
    ivp_transform_r_t sweep_start;
    ivp_transform_identity(&sweep_start);
    sweep_start.pos = ivp_vec3r(IVP_REAL(2.5), IVP_REAL(1.5), IVP_REAL(3.0));
    IVP_ASSERT_TRUE(ivp_world_shapecast_at(
        world, t_now, &qcap, &sweep_start, &r_negz, IVP_REAL(5.0), NULL, &hit));
    IVP_ASSERT_TRUE(ivp_body_h_eq(hit.body, cyl_b));
    IVP_ASSERT_NEAR((double)hit.distance, 3.0 - (0.35 + 0.45), 5e-3);
    IVP_ASSERT_NEAR((double)hit.hit_normal_ws.k[2], 1.0, 1e-3);

    /* 5. CollideShape (EPA) multi-hit query overlapping both floor and capsule */
    ivp_query_shape_t qbox = ivp_query_shape_box(
        IVP_REAL(0.5), IVP_REAL(0.5), IVP_REAL(0.5), IVP_REAL(0.0));
    ivp_transform_r_t qpose;
    ivp_transform_identity(&qpose);
    qpose.pos = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(0.4), IVP_REAL(0.0));
    /* Overlaps floor (y<=0 -> depth 0.1) AND capsule bottom (y=1.5-0.85=0.65 -> depth 0.25) */
    ivp_world_collide_shape_hit_t chits[16];
    size_t n_chits = ivp_world_collide_shape_at(world, t_now, &qbox, &qpose, NULL, chits, 16u);
    IVP_ASSERT_TRUE(n_chits >= 2u);
    bool hit_floor = false, hit_cap = false;
    for (size_t i = 0u; i < n_chits && i < 16u; ++i) {
        if (ivp_body_h_eq(chits[i].body, floor_b)) {
            hit_floor = true;
            IVP_ASSERT_NEAR((double)chits[i].penetration_depth, 0.10, 5e-3);
            IVP_ASSERT_NEAR((double)chits[i].normal_ws.k[1], 1.0, 1e-2);
        } else if (ivp_body_h_eq(chits[i].body, cap_b)) {
            hit_cap = true;
            IVP_ASSERT_NEAR((double)chits[i].penetration_depth, 0.25, 5e-3);
            IVP_ASSERT_NEAR((double)chits[i].normal_ws.k[1], -1.0, 1e-2);
        }
    }
    IVP_ASSERT_TRUE(hit_floor && hit_cap);

    /* 6. OverlapAABB covering entire scene */
    ivp_vec3r_t amin = ivp_vec3r(IVP_REAL(-5.0), IVP_REAL(-1.0), IVP_REAL(-4.0));
    ivp_vec3r_t amax = ivp_vec3r(IVP_REAL( 5.0), IVP_REAL( 4.0), IVP_REAL( 4.0));
    ivp_world_overlap_entry_t entries[16];
    size_t n_ov = ivp_world_overlap_aabb_at(world, t_now, &amin, &amax, NULL, entries, 16u);
#if IVP_ENABLE_SOFTBODY
    IVP_ASSERT_EQ(n_ov, 5u);
    /* Verify AT raycast and collide_shape hit the softbody too */
    r_start = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(3.5), IVP_REAL(-2.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_mid, &r_start, &r_down, IVP_REAL(5.0), NULL, &hit));
    IVP_ASSERT_EQ(hit.target, IVP_SPATIAL_HIT_SOFTBODY);
    IVP_ASSERT_TRUE(ivp_soft_h_eq(hit.soft, soft_h));
    IVP_ASSERT_EQ(hit.client_id, 200u);

    ivp_query_shape_t qsph = ivp_query_shape_sphere(IVP_REAL(0.5));
    qpose.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.5), IVP_REAL(-2.0));
    size_t sb_hits = ivp_world_collide_shape_at(world, t_mid, &qsph, &qpose, NULL, chits, 16u);
    IVP_ASSERT_TRUE(sb_hits >= 1u);
    IVP_ASSERT_EQ(chits[0].target, IVP_SPATIAL_HIT_SOFTBODY);
    IVP_ASSERT_TRUE(ivp_soft_h_eq(chits[0].soft, soft_h));
#else
    IVP_ASSERT_EQ(n_ov, 4u);
#endif

    /* 7. CoW snapshot capture/restore determinism with M1 shapes */
    ivp_world_snapshot_t *snap = ivp_world_capture(world, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    const uint64_t h1 = ivp_world_state_hash(world);

    IVP_ASSERT_EQ(ivp_world_restore(world, snap), IVP_OK);
    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    const uint64_t h2 = ivp_world_state_hash(world);
    IVP_ASSERT_EQ(h1, h2);

    ivp_world_snapshot_release(snap);
    ivp_world_destroy(world);
#if IVP_ENABLE_SOFTBODY
    ivp_soft_mesh_release(sm);
#endif
    ivp_shape_release(cyl_sh);
    ivp_shape_release(cap_sh);
    ivp_shape_release(ball_sh);
    ivp_shape_release(trimesh);
}

/* ── Test 4B: Spatial Query Edge Cases, Const-Safety, & Concurrent TSan ─── */

#if M1_TEST_HAS_THREADS
typedef struct sq_thread_ctx {
    const ivp_world_t *world;
    ivp_time_t         t_mid;
    ivp_body_h_t       merged_body;
    int                ok;
} sq_thread_ctx_t;

#if defined(_WIN32)
static unsigned __stdcall sq_readonly_worker(void *arg)
#else
static void *sq_readonly_worker(void *arg)
#endif
{
    sq_thread_ctx_t *ctx = (sq_thread_ctx_t *)arg;
    int good = 1;
    const ivp_query_shape_t qsph = ivp_query_shape_sphere(IVP_REAL(0.4));
    for (int iter = 0; iter < 60; ++iter) {
        ivp_vec3r_t rs = ivp_vec3r(IVP_REAL(11.0), IVP_REAL(15.0), IVP_REAL(11.0));
        ivp_vec3r_t rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
        ivp_world_shapecast_hit_t hit;
        if (!ivp_world_raycast_at(ctx->world, ctx->t_mid, &rs, &rd, IVP_REAL(10.0), NULL, &hit) ||
            !ivp_body_h_eq(hit.body, ctx->merged_body)) {
            good = 0;
        }
        ivp_transform_r_t pose;
        ivp_transform_identity(&pose);
        pose.pos = ivp_vec3r(IVP_REAL(11.0), IVP_REAL(11.0), IVP_REAL(11.0));
        ivp_world_collide_shape_hit_t chits[8];
        if (ivp_world_collide_shape_at(ctx->world, ctx->t_mid, &qsph, &pose, NULL, chits, 8u) < 1u) {
            good = 0;
        }
        ivp_vec3r_t amin = ivp_vec3r(IVP_REAL(-5.0), IVP_REAL(-5.0), IVP_REAL(-5.0));
        ivp_vec3r_t amax = ivp_vec3r(IVP_REAL(16.0), IVP_REAL(16.0), IVP_REAL(16.0));
        ivp_world_overlap_entry_t ents[16];
        if (ivp_world_overlap_aabb_at(ctx->world, ctx->t_mid, &amin, &amax, NULL, ents, 16u) < 1u) {
            good = 0;
        }
    }
    ctx->ok = good;
#if defined(_WIN32)
    return 0u;
#else
    return NULL;
#endif
}
#endif

IVP_TEST(spatial_query_edge_cases_const_and_threads)
{
    ivp_result_t res = IVP_OK;
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* 1. Offset-CoM + IVP_SLMP_MERGE_ALL_POINTS compound body (boxes in [10,14]x[10,12]x[10,12],
     *    placed at world origin (0,0,0) — identical to voxel-ivp static chunks!) */
    const double oc[2][3] = { { 11.0, 11.0, 11.0 }, { 13.0, 11.0, 11.0 } };
    const double oh[2][3] = { {  1.0,  1.0,  1.0 }, {  1.0,  1.0,  1.0 } };
    ivp_compact_surface_t *merged_surf =
        make_shifted_box_soup_ex(oc, oh, 2, IVP_SLMP_MERGE_AND_REALLOCATE);
    IVP_ASSERT_TRUE(merged_surf != NULL);
    ivp_shape_t *merged_sh = ivp_shape_create_polygon(merged_surf, true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 301u;
    bd.shape = merged_sh;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t merged_b = ivp_world_create_body(world, &bd, &res);

    /* 2. Static Cylinder and Capsule for inside-raycast rejection */
    ivp_shape_t *cyl_sh = ivp_shape_create_cylinder(IVP_REAL(1.0), IVP_REAL(1.0), IVP_REAL(0.0), &res);
    ivp_shape_t *cap_sh = ivp_shape_create_capsule(IVP_REAL(0.6), IVP_REAL(0.8), &res);
    ivp_body_desc_init(&bd);
    bd.client_id = 302u; bd.shape = cyl_sh; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(-10.0), IVP_REAL(0.0), IVP_REAL(0.0));
    (void)ivp_world_create_body(world, &bd, &res);

    ivp_body_desc_init(&bd);
    bd.client_id = 303u; bd.shape = cap_sh; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(-15.0), IVP_REAL(0.0), IVP_REAL(0.0));
    (void)ivp_world_create_body(world, &bd, &res);

#if IVP_ENABLE_SOFTBODY
    /* 3. Two aligned softbodies (z=0 and z=-2) + a Cosserat rod at x=0, y=5 */
    ivp_soft_mesh_t *tet_m = make_test_tet_embedded_mesh();
    ivp_soft_mesh_t *rod_m = make_test_rod_mesh();
    IVP_ASSERT_TRUE(tet_m != NULL && rod_m != NULL);

    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 401u;
    sd.mesh = tet_m;
    sd.collision_group = 7;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_soft_h_t sb_front = ivp_world_create_softbody(world, &sd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_world_soft_desc_init(&sd);
    sd.client_id = 402u;
    sd.mesh = tet_m;
    sd.collision_group = 9;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(-2.0));
    ivp_soft_h_t sb_back = ivp_world_create_softbody(world, &sd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_world_soft_desc_init(&sd);
    sd.client_id = 403u;
    sd.mesh = rod_m;
    sd.material.thickness = IVP_REAL(0.08);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(5.0), IVP_REAL(0.0));
    ivp_soft_h_t sb_rod = ivp_world_create_softbody(world, &sd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
#endif

    IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);

    /* Capture immutable snapshot BEFORE any spatial query */
    ivp_world_snapshot_t *snap = ivp_world_capture(world, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(world, snap));

    const ivp_time_t t_mid = 0.5 * (ivp_world_time(world) + ivp_world_next_psi_time(world));

    /* Check offset-CoM + merged-points body across ALL 4 spatial queries */
    ivp_world_shapecast_hit_t hit;
    ivp_vec3r_t rs = ivp_vec3r(IVP_REAL(13.0), IVP_REAL(15.0), IVP_REAL(11.0));
    ivp_vec3r_t rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_mid, &rs, &rd, IVP_REAL(10.0), NULL, &hit));
    IVP_ASSERT_TRUE(ivp_body_h_eq(hit.body, merged_b));
    IVP_ASSERT_NEAR((double)hit.distance, 3.0, 2e-3);

    ivp_query_shape_t qsph = ivp_query_shape_sphere(IVP_REAL(0.3));
    ivp_transform_r_t pose;
    ivp_transform_identity(&pose);
    pose.pos = ivp_vec3r(IVP_REAL(13.0), IVP_REAL(15.0), IVP_REAL(11.0));
    IVP_ASSERT_TRUE(ivp_world_shapecast_at(world, t_mid, &qsph, &pose, &rd, IVP_REAL(10.0), NULL, &hit));
    IVP_ASSERT_TRUE(ivp_body_h_eq(hit.body, merged_b));
    IVP_ASSERT_NEAR((double)hit.distance, 2.7, 5e-3);

    pose.pos = ivp_vec3r(IVP_REAL(13.0), IVP_REAL(12.1), IVP_REAL(11.0));
    ivp_world_collide_shape_hit_t chits[16];
    size_t nc = ivp_world_collide_shape_at(world, t_mid, &qsph, &pose, NULL, chits, 16u);
    IVP_ASSERT_TRUE(nc >= 1u);
    IVP_ASSERT_TRUE(ivp_body_h_eq(chits[0].body, merged_b));
    IVP_ASSERT_NEAR((double)chits[0].penetration_depth, 0.2, 5e-3);

    ivp_vec3r_t amin = ivp_vec3r(IVP_REAL(12.5), IVP_REAL(10.5), IVP_REAL(10.5));
    ivp_vec3r_t amax = ivp_vec3r(IVP_REAL(13.5), IVP_REAL(11.5), IVP_REAL(11.5));
    ivp_world_overlap_entry_t ents[16];
    size_t nov = ivp_world_overlap_aabb_at(world, t_mid, &amin, &amax, NULL, ents, 16u);
    IVP_ASSERT_EQ(nov, 1u);
    IVP_ASSERT_TRUE(ivp_body_h_eq(ents[0].body, merged_b));

    /* Check rays starting STRICTLY INSIDE Cylinder or Capsule return false (no exit cap hit!) */
    rs = ivp_vec3r(IVP_REAL(-10.0), IVP_REAL(0.0), IVP_REAL(0.0));
    rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
    IVP_ASSERT_FALSE(ivp_world_raycast_at(world, t_mid, &rs, &rd, IVP_REAL(5.0), NULL, &hit));
    rd = ivp_vec3r(IVP_REAL(1.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_FALSE(ivp_world_raycast_at(world, t_mid, &rs, &rd, IVP_REAL(5.0), NULL, &hit));

    rs = ivp_vec3r(IVP_REAL(-15.0), IVP_REAL(0.0), IVP_REAL(0.0));
    rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
    IVP_ASSERT_FALSE(ivp_world_raycast_at(world, t_mid, &rs, &rd, IVP_REAL(5.0), NULL, &hit));

#if IVP_ENABLE_SOFTBODY
    /* Check ignore_soft does NOT shadow a rear softbody, and collision_group filters softbodies */
    rs = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(2.0));
    rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(-1.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_mid, &rs, &rd, IVP_REAL(10.0), NULL, &hit));
    IVP_ASSERT_EQ(hit.target, IVP_SPATIAL_HIT_SOFTBODY);
    IVP_ASSERT_TRUE(ivp_soft_h_eq(hit.soft, sb_front));

    ivp_world_spatial_filter_t filt;
    ivp_world_spatial_filter_init(&filt);
    filt.ignore_soft = sb_front;
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_mid, &rs, &rd, IVP_REAL(10.0), &filt, &hit));
    IVP_ASSERT_EQ(hit.target, IVP_SPATIAL_HIT_SOFTBODY);
    IVP_ASSERT_TRUE(ivp_soft_h_eq(hit.soft, sb_back));

    ivp_world_spatial_filter_init(&filt);
    filt.collision_group = 7; /* matches sb_front */
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_mid, &rs, &rd, IVP_REAL(10.0), &filt, &hit));
    IVP_ASSERT_EQ(hit.target, IVP_SPATIAL_HIT_SOFTBODY);
    IVP_ASSERT_TRUE(ivp_soft_h_eq(hit.soft, sb_back));

    /* Check Cosserat rod detection in BOTH raycast_at and collide_shape_at */
    rs = ivp_vec3r(IVP_REAL(0.7), IVP_REAL(6.0), IVP_REAL(0.0));
    rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(world, t_mid, &rs, &rd, IVP_REAL(3.0), NULL, &hit));
    IVP_ASSERT_EQ(hit.target, IVP_SPATIAL_HIT_SOFTBODY);
    IVP_ASSERT_TRUE(ivp_soft_h_eq(hit.soft, sb_rod));

    pose.pos = ivp_vec3r(IVP_REAL(0.7), IVP_REAL(5.0), IVP_REAL(0.0));
    nc = ivp_world_collide_shape_at(world, t_mid, &qsph, &pose, NULL, chits, 16u);
    bool hit_rod = false;
    for (size_t i = 0u; i < nc && i < 16u; ++i) {
        if (chits[i].target == IVP_SPATIAL_HIT_SOFTBODY && ivp_soft_h_eq(chits[i].soft, sb_rod)) {
            hit_rod = true;
        }
    }
    IVP_ASSERT_TRUE(hit_rod);
#endif

    /* CRITICAL INVARIANCE: all 4 spatial queries at mid-PSI MUST leave world bit-identical! */
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(world, snap));

#if M1_TEST_HAS_THREADS
    /* Concurrent read-only spatial queries from 4 worker threads (TSan gate) */
    sq_thread_ctx_t tctx[4];
#if defined(_WIN32)
    HANDLE th[4];
    for (int t = 0; t < 4; ++t) {
        tctx[t].world = world;
        tctx[t].t_mid = t_mid;
        tctx[t].merged_body = merged_b;
        tctx[t].ok = 0;
        th[t] = (HANDLE)_beginthreadex(NULL, 0u, sq_readonly_worker, &tctx[t], 0u, NULL);
        IVP_ASSERT_TRUE(th[t] != NULL);
    }
    for (int t = 0; t < 4; ++t) {
        WaitForSingleObject(th[t], INFINITE);
        CloseHandle(th[t]);
        IVP_ASSERT_EQ(tctx[t].ok, 1);
    }
#else
    pthread_t th[4];
    for (int t = 0; t < 4; ++t) {
        tctx[t].world = world;
        tctx[t].t_mid = t_mid;
        tctx[t].merged_body = merged_b;
        tctx[t].ok = 0;
        IVP_ASSERT_EQ(pthread_create(&th[t], NULL, sq_readonly_worker, &tctx[t]), 0);
    }
    for (int t = 0; t < 4; ++t) {
        IVP_ASSERT_EQ(pthread_join(th[t], NULL), 0);
        IVP_ASSERT_EQ(tctx[t].ok, 1);
    }
#endif
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(world, snap));
#endif

    ivp_world_snapshot_release(snap);
    ivp_world_destroy(world);
#if IVP_ENABLE_SOFTBODY
    ivp_soft_mesh_release(rod_m);
    ivp_soft_mesh_release(tet_m);
#endif
    ivp_shape_release(cap_sh);
    ivp_shape_release(cyl_sh);
    ivp_shape_release(merged_sh);
}

/* ── Test 5: .ivpasset Serialization, Bit-Exact Replay, and Corruption ──── */

static ivp_shape_t *roundtrip_shape_mem(const ivp_shape_t *src, uint8_t **out_blob, size_t *out_sz)
{
    size_t sz = 0u;
    ivp_result_t rc = ivp_asset_serialize_shape(src, NULL, 0u, &sz);
    if (rc != IVP_OK || sz < IVP_ASSET_HEADER_SIZE) return NULL;
    uint8_t *buf = (uint8_t *)malloc(sz);
    if (!buf) return NULL;
    rc = ivp_asset_serialize_shape(src, buf, sz, &sz);
    if (rc != IVP_OK) {
        free(buf);
        return NULL;
    }
    ivp_asset_header_t hdr;
    rc = ivp_asset_inspect(buf, sz, &hdr);
    if (rc != IVP_OK || hdr.kind != (uint32_t)IVP_ASSET_SHAPE ||
        hdr.payload_bytes != (uint32_t)(sz - IVP_ASSET_HEADER_SIZE)) {
        free(buf);
        return NULL;
    }
    ivp_shape_t *dst = ivp_asset_deserialize_shape(buf, sz, &rc);
    if (out_blob && out_sz) {
        *out_blob = buf;
        *out_sz = sz;
    } else {
        free(buf);
    }
    return rc == IVP_OK ? dst : NULL;
}

static uint64_t run_shape_sim_hash(ivp_shape_t *floor_tm,
                                   ivp_shape_t *compound_sh,
                                   ivp_shape_t *cap_sh,
                                   ivp_shape_t *cyl_sh,
                                   ivp_shape_t *ball_sh)
{
    ivp_result_t res = IVP_OK;
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    ivp_world_t *w = ivp_world_create(&wcfg, &res);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 1u; bd.shape = floor_tm; bd.unmovable = true;
    (void)ivp_world_create_body(w, &bd, &res);

    ivp_body_desc_init(&bd);
    bd.client_id = 2u; bd.shape = compound_sh; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.5), IVP_REAL(2.2));
    (void)ivp_world_create_body(w, &bd, &res);

    ivp_body_desc_init(&bd);
    bd.client_id = 3u; bd.shape = cap_sh; bd.mass = IVP_REAL(3.5);
    bd.position = ivp_vec3r(IVP_REAL(-1.5), IVP_REAL(1.8), IVP_REAL(0.0));
    (void)ivp_world_create_body(w, &bd, &res);

    ivp_body_desc_init(&bd);
    bd.client_id = 4u; bd.shape = cyl_sh; bd.mass = IVP_REAL(4.0);
    bd.position = ivp_vec3r(IVP_REAL(0.8), IVP_REAL(1.5), IVP_REAL(0.2));
    (void)ivp_world_create_body(w, &bd, &res);

    ivp_body_desc_init(&bd);
    bd.client_id = 5u; bd.shape = ball_sh; bd.mass = IVP_REAL(1.5);
    bd.position = ivp_vec3r(IVP_REAL(-2.5), IVP_REAL(0.45), IVP_REAL(0.0));
    ivp_body_h_t b = ivp_world_create_body(w, &bd, &res);
    ivp_vec3r_t v = ivp_vec3r(IVP_REAL(5.0), IVP_REAL(0.0), IVP_REAL(0.0));
    (void)ivp_world_body_add_velocity(w, b, &v);

    for (int i = 0; i < 50; ++i) {
        (void)ivp_world_step_psi(w);
    }
    const uint64_t h = ivp_world_state_hash(w);
    ivp_world_destroy(w);
    return h;
}

IVP_TEST(ivpasset_serialization_parity_and_corruption)
{
    ivp_result_t res = IVP_OK;

    /* Build all 5 shape kinds */
    ivp_shape_t *ball_a = ivp_shape_create_ball(IVP_REAL(0.35), &res);
    ivp_shape_t *cap_a  = ivp_shape_create_capsule(IVP_REAL(0.30), IVP_REAL(0.55), &res);
    ivp_shape_t *cyl_a  = ivp_shape_create_cylinder(IVP_REAL(0.40), IVP_REAL(0.45), IVP_REAL(0.04), &res);
    ivp_shape_t *tm_a   = make_flat_trimesh_with_step(true, &res);

    const double c2[2][3] = { { -0.5, 0.0, 0.0 }, { 0.5, 0.0, 0.0 } };
    const double h2[2][3] = { { 0.5, 0.5, 0.5 }, { 0.5, 0.5, 0.5 } };
    ivp_compact_surface_t *comp_surf = make_shifted_box_soup(c2, h2, 2);
    ivp_shape_t *comp_a = ivp_shape_create_polygon_rounded(
        comp_surf, IVP_REAL(0.02), true, true, true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Round-trip in memory + file I/O */
    uint8_t *tm_blob = NULL;
    size_t tm_blob_sz = 0u;
    ivp_shape_t *ball_b = roundtrip_shape_mem(ball_a, NULL, NULL);
    ivp_shape_t *cap_b  = roundtrip_shape_mem(cap_a, NULL, NULL);
    ivp_shape_t *cyl_b  = roundtrip_shape_mem(cyl_a, NULL, NULL);
    ivp_shape_t *tm_b   = roundtrip_shape_mem(tm_a, &tm_blob, &tm_blob_sz);

    char tmp_shape_path[512];
    make_temp_asset_path(tmp_shape_path, sizeof(tmp_shape_path), "ivp_test_m1_comp.ivpasset");
    IVP_ASSERT_EQ(ivp_asset_save_shape_file(comp_a, tmp_shape_path), IVP_OK);
    ivp_shape_t *comp_b = ivp_asset_load_shape_file(tmp_shape_path, &res);
    (void)remove(tmp_shape_path);

    IVP_ASSERT_TRUE(ball_b != NULL && cap_b != NULL && cyl_b != NULL &&
                    tm_b != NULL && comp_b != NULL);
    IVP_ASSERT_EQ(ivp_shape_kind(cap_b), IVP_SHAPE_CAPSULE);
    IVP_ASSERT_EQ(ivp_shape_kind(cyl_b), IVP_SHAPE_CYLINDER);
    IVP_ASSERT_EQ(ivp_shape_kind(tm_b), IVP_SHAPE_TRIMESH);
    IVP_ASSERT_TRUE(ivp_shape_has_edge_welding(tm_b));
    IVP_ASSERT_TRUE(ivp_shape_has_edge_welding(comp_b));
    IVP_ASSERT_EQ(ivp_edge_weld_edge_count(ivp_shape_edge_weld(tm_b)),
                  ivp_edge_weld_edge_count(ivp_shape_edge_weld(tm_a)));
    IVP_ASSERT_NEAR((double)ivp_shape_convex_radius(comp_b), 0.02, 1e-9);

    /* Bit-exact 0-ULP simulation parity: fresh assets vs .ivpasset loaded assets */
    const uint64_t hash_fresh = run_shape_sim_hash(tm_a, comp_a, cap_a, cyl_a, ball_a);
    const uint64_t hash_loaded = run_shape_sim_hash(tm_b, comp_b, cap_b, cyl_b, ball_b);
    IVP_ASSERT_EQ(hash_fresh, hash_loaded);

    /* Adversarial corruption tests */
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(tm_blob, 10u, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    uint8_t *corrupt = (uint8_t *)malloc(tm_blob_sz);
    IVP_ASSERT_TRUE(corrupt != NULL);

    /* 1. Bad magic */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    corrupt[0] = 'X';
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* 2. Bad version */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    corrupt[8] = 99u;
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_STATE);

    /* 3. Flipped payload bit -> CRC32C mismatch */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    corrupt[tm_blob_sz - 1u] ^= 0x01u;
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_STATE);

    /* 4. Truncated payload */
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(tm_blob, tm_blob_sz - 4u, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* 5. Forged CRC with out-of-range shape kind */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    corrupt[IVP_ASSET_HEADER_SIZE] = 0x7Fu;
    forge_asset_crc(corrupt, tm_blob_sz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* 6. Deep hostile payload mutations (valid CRC-32C reaching internal decoders):
     *    Layout: header(32) + shape_meta(40) + surf_bytes(4) + surf + qbvh_bytes(4) + qbvh + weld */
    const size_t surf_off = IVP_ASSET_HEADER_SIZE + 44u;
    const uint32_t surf_sz = load_le_u32(tm_blob + IVP_ASSET_HEADER_SIZE + 40u);
    const size_t qbvh_len_off = surf_off + (size_t)surf_sz;
    const uint32_t qbvh_sz = load_le_u32(tm_blob + qbvh_len_off);
    const size_t qbvh_off = qbvh_len_off + 4u;
    const size_t weld_off = qbvh_off + (size_t)qbvh_sz;
    IVP_ASSERT_TRUE(weld_off + 16u <= tm_blob_sz);

    /* 6a. Compact surface NaN mass_center & invalid ledgetree offset */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    store_le_u32(corrupt + surf_off, 0x7FC00000u); /* NaN mass_center[0] */
    forge_asset_crc(corrupt, tm_blob_sz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    memcpy(corrupt, tm_blob, tm_blob_sz);
    store_le_u32(corrupt + surf_off + 32u, 0x7FFFFFF0u); /* bogus offset_ledgetree_root */
    forge_asset_crc(corrupt, tm_blob_sz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* 6b. QBVH hostile mutations (first node starts at qbvh_off + 20) */
    const size_t qnode0 = qbvh_off + 20u;
    /* Invalid lane_meta mid_id == 2 */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    corrupt[qnode0 + 124u] = 0x02u;
    forge_asset_crc(corrupt, tm_blob_sz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* QBVH ALL_LEAVES flag with non-negative child (root has internal children) */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    corrupt[qnode0 + 124u] |= 0x80u;
    store_le_u32(corrupt + qnode0 + 96u, 0u); /* child[0] = 0 (also cyclic!) */
    forge_asset_crc(corrupt, tm_blob_sz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* QBVH cycle without ALL_LEAVES flag (root child[0] -> root 0) */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    corrupt[qnode0 + 124u] &= 0x7Fu;
    store_le_u32(corrupt + qnode0 + 96u, 0u);
    forge_asset_crc(corrupt, tm_blob_sz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* QBVH NaN AABB bound */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    store_le_u32(corrupt + qnode0 + 0u, 0x7FC00000u);
    forge_asset_crc(corrupt, tm_blob_sz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* 6c. Edge weld 32-bit wraparound offset (UINT32_MAX - 1) and zero normal */
    memcpy(corrupt, tm_blob, tm_blob_sz);
    store_le_u32(corrupt + weld_off + 12u, 0xFFFFFFFEu);
    forge_asset_crc(corrupt, tm_blob_sz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    if (load_le_u32(tm_blob + weld_off + 8u) > 0u) {
        /* First welded edge record starts at weld_off + 16; n_a[0..2] is at +8..+19 */
        memcpy(corrupt, tm_blob, tm_blob_sz);
        store_le_u32(corrupt + weld_off + 16u + 8u, 0u);
        store_le_u32(corrupt + weld_off + 16u + 12u, 0u);
        store_le_u32(corrupt + weld_off + 16u + 16u, 0u);
        forge_asset_crc(corrupt, tm_blob_sz);
        IVP_ASSERT_TRUE(ivp_asset_deserialize_shape(corrupt, tm_blob_sz, &res) == NULL);
        IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);
    }

#if IVP_ENABLE_SOFTBODY
    /* Cross-kind rejection: feed shape blob into soft-mesh deserializer */
    IVP_ASSERT_TRUE(ivp_asset_deserialize_soft_mesh(tm_blob, tm_blob_sz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* Soft mesh round-trip for ALL 3 continuum kinds + bit-exact simulation parity */
    ivp_soft_mesh_t *tet_a   = make_test_tet_embedded_mesh();
    ivp_soft_mesh_t *cloth_a = make_test_cloth_mesh();
    ivp_soft_mesh_t *rod_a   = make_test_rod_mesh();
    IVP_ASSERT_TRUE(tet_a && cloth_a && rod_a);

    char tmp_soft_path[512];
    make_temp_asset_path(tmp_soft_path, sizeof(tmp_soft_path), "ivp_test_m1_tet.ivpasset");
    IVP_ASSERT_EQ(ivp_asset_save_soft_mesh_file(tet_a, tmp_soft_path), IVP_OK);
    ivp_soft_mesh_t *tet_b = ivp_asset_load_soft_mesh_file(tmp_soft_path, &res);
    (void)remove(tmp_soft_path);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(tet_b != NULL);
    IVP_ASSERT_EQ(ivp_soft_mesh_embedded_vertex_count(tet_b),
                  ivp_soft_mesh_embedded_vertex_count(tet_a));
    IVP_ASSERT_EQ(ivp_soft_mesh_embedded_tri_count(tet_b),
                  ivp_soft_mesh_embedded_tri_count(tet_a));

    size_t csz = 0u, rsz = 0u;
    IVP_ASSERT_EQ(ivp_asset_serialize_soft_mesh(cloth_a, NULL, 0u, &csz), IVP_OK);
    uint8_t *cbuf = (uint8_t *)malloc(csz);
    IVP_ASSERT_EQ(ivp_asset_serialize_soft_mesh(cloth_a, cbuf, csz, &csz), IVP_OK);
    ivp_soft_mesh_t *cloth_b = ivp_asset_deserialize_soft_mesh(cbuf, csz, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Hostile soft-mesh mutations (valid CRC-32C):
     *   a. Missing required opt_flags on cloth (strip SOFT_OPT_TRI_REST_AREA)
     *   b. Unknown opt_flags bit
     *   c. Huge bogus tri_count inside small payload (pre-alloc DoS check) */
    uint8_t *sc = (uint8_t *)malloc(csz);
    IVP_ASSERT_TRUE(sc != NULL);

    memcpy(sc, cbuf, csz);
    store_le_u32(sc + IVP_ASSET_HEADER_SIZE + 4u, 0u); /* missing cloth rest_area/inv/edge_len */
    forge_asset_crc(sc, csz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_soft_mesh(sc, csz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    memcpy(sc, cbuf, csz);
    store_le_u32(sc + IVP_ASSET_HEADER_SIZE + 4u,
                 load_le_u32(cbuf + IVP_ASSET_HEADER_SIZE + 4u) | (1u << 15));
    forge_asset_crc(sc, csz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_soft_mesh(sc, csz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    memcpy(sc, cbuf, csz);
    store_le_u32(sc + IVP_ASSET_HEADER_SIZE + 20u, 1000000u); /* huge trc */
    forge_asset_crc(sc, csz);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_soft_mesh(sc, csz, &res) == NULL);
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    /* Huge double rest_pos_x[0] = 1.0e100 (> FLT_MAX; must not UB-cast in float builds) */
    memcpy(sc, cbuf, csz);
    {
        const double huge_coord = 1.0e100;
        uint64_t hbits = 0u;
        memcpy(&hbits, &huge_coord, sizeof(hbits));
        store_le_u32(sc + IVP_ASSET_HEADER_SIZE + 44u, (uint32_t)hbits);
        store_le_u32(sc + IVP_ASSET_HEADER_SIZE + 48u, (uint32_t)(hbits >> 32));
        forge_asset_crc(sc, csz);
        IVP_ASSERT_TRUE(ivp_asset_deserialize_soft_mesh(sc, csz, &res) == NULL);
        IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);
    }

    free(sc);
    free(cbuf);

    IVP_ASSERT_EQ(ivp_asset_serialize_soft_mesh(rod_a, NULL, 0u, &rsz), IVP_OK);
    uint8_t *rbuf = (uint8_t *)malloc(rsz);
    IVP_ASSERT_EQ(ivp_asset_serialize_soft_mesh(rod_a, rbuf, rsz, &rsz), IVP_OK);
    ivp_soft_mesh_t *rod_b = ivp_asset_deserialize_soft_mesh(rbuf, rsz, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    free(rbuf);

    /* Simulate fresh soft meshes + analytic capsule vs .ivpasset loaded copies */
    uint64_t soft_hashes[2] = { 0u, 0u };
    for (int pass = 0; pass < 2; ++pass) {
        ivp_world_config_t wc;
        ivp_world_config_init(&wc);
        wc.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
        ivp_world_t *sw = ivp_world_create(&wc, &res);

        ivp_body_desc_t sbd;
        ivp_body_desc_init(&sbd);
        sbd.client_id = 10u;
        sbd.shape = (pass == 0) ? cap_a : cap_b;
        sbd.unmovable = true;
        sbd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.4), IVP_REAL(0.0));
        (void)ivp_world_create_body(sw, &sbd, &res);

        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.client_id = 11u;
        sd.mesh = (pass == 0) ? tet_a : tet_b;
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.5), IVP_REAL(0.0));
        (void)ivp_world_create_softbody(sw, &sd, &res);

        ivp_world_soft_desc_init(&sd);
        sd.client_id = 12u;
        sd.mesh = (pass == 0) ? cloth_a : cloth_b;
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(2.0), IVP_REAL(1.5), IVP_REAL(0.0));
        (void)ivp_world_create_softbody(sw, &sd, &res);

        ivp_world_soft_desc_init(&sd);
        sd.client_id = 13u;
        sd.mesh = (pass == 0) ? rod_a : rod_b;
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(1.5), IVP_REAL(0.0));
        (void)ivp_world_create_softbody(sw, &sd, &res);

        for (int step = 0; step < 30; ++step) {
            IVP_ASSERT_EQ(ivp_world_step_psi(sw), IVP_OK);
        }
        soft_hashes[pass] = ivp_world_state_hash(sw);
        ivp_world_destroy(sw);
    }
    IVP_ASSERT_EQ(soft_hashes[0], soft_hashes[1]);

    ivp_soft_mesh_release(rod_b);
    ivp_soft_mesh_release(cloth_b);
    ivp_soft_mesh_release(tet_b);
    ivp_soft_mesh_release(rod_a);
    ivp_soft_mesh_release(cloth_a);
    ivp_soft_mesh_release(tet_a);
#endif

    free(corrupt);
    free(tm_blob);
    ivp_shape_release(comp_b);
    ivp_shape_release(tm_b);
    ivp_shape_release(cyl_b);
    ivp_shape_release(cap_b);
    ivp_shape_release(ball_b);
    ivp_shape_release(comp_a);
    ivp_shape_release(tm_a);
    ivp_shape_release(cyl_a);
    ivp_shape_release(cap_a);
    ivp_shape_release(ball_a);
}

static bool asset_is_rejected(uint8_t *blob, size_t size)
{
    ivp_result_t rc = IVP_OK;
    forge_asset_crc(blob, size);
    ivp_shape_t *shape = ivp_asset_deserialize_shape(blob, size, &rc);
    const bool rejected = shape == NULL && rc == IVP_ERR_INVALID_ARG;
    ivp_shape_release(shape);
    return rejected;
}

static uint8_t *asset_blob(const ivp_shape_t *shape, size_t *size)
{
    if (ivp_asset_serialize_shape(shape, NULL, 0u, size) != IVP_OK) return NULL;
    uint8_t *blob = (uint8_t *)malloc(*size);
    if (blob && ivp_asset_serialize_shape(shape, blob, *size, size) != IVP_OK) {
        free(blob);
        return NULL;
    }
    return blob;
}

/* Blobs with a valid checksum whose parts do not fit together.  Each of
 * these used to load, and then corrupted memory, hung or lost collisions. */
IVP_TEST(ivpasset_rejects_inconsistent_structure)
{
    ivp_result_t rc = IVP_OK;
    const double centers[4][3] = {
        { -1.5, 0.0, 0.0 }, { -0.5, 0.0, 0.0 }, { 0.5, 0.0, 0.0 }, { 1.5, 0.0, 0.0 } };
    const double halfs[4][3] = {
        { 0.5, 0.5, 0.5 }, { 0.5, 0.5, 0.5 }, { 0.5, 0.5, 0.5 }, { 0.5, 0.5, 0.5 } };
    ivp_shape_t *shape = ivp_shape_create_polygon(
        make_shifted_box_soup(centers, halfs, 4), true, &rc);
    IVP_ASSERT_TRUE(shape != NULL);
    size_t size = 0u;
    uint8_t *blob = asset_blob(shape, &size);
    uint8_t *bad = (uint8_t *)malloc(size + 24u * 128u);
    IVP_ASSERT_TRUE(blob != NULL && bad != NULL);
    memcpy(bad, blob, size);
    IVP_ASSERT_TRUE(!asset_is_rejected(bad, size));

    const size_t surf = IVP_ASSET_HEADER_SIZE + 44u;
    const uint32_t surf_size = load_le_u32(blob + surf - 4u);
    const uint32_t root = load_le_u32(blob + surf + 32u);
    const size_t qbvh = surf + surf_size + 4u;
    const size_t node = qbvh + 20u;

    /* A leaf offset inside the surface that is no ledge tree node */
    static const uint32_t k_offsets[3] = { 48u, 64u, 100u };
    for (int i = 0; i < 3; ++i) {
        for (uint32_t lane = 0u; lane < 4u; ++lane) {
            memcpy(bad, blob, size);
            store_le_u32(bad + node + 96u + 4u * lane, 0u - k_offsets[i]);
            IVP_ASSERT_TRUE(asset_is_rejected(bad, size));
        }
    }
    /* A real ledge tree node, but not the one this lane stands for */
    memcpy(bad, blob, size);
    store_le_u32(bad + node + 96u, 0u - root);
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));

    /* An unused lane that a query can hit, and a lane narrower than its ledge */
    memcpy(bad, blob, size);
    store_le_u32(bad + node + 96u + 12u, 0x80000000u);
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));
    memcpy(bad, blob, size);
    store_le_u32(bad + node + 16u, 0xC9742400u); /* max_x[0] = -1e6 */
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));

    /* 24 nodes whose lanes all lead to the next: 4^24 paths */
    const uint32_t old_qbvh_size = load_le_u32(blob + qbvh - 4u);
    const uint32_t chain = 24u;
    IVP_ASSERT_EQ(qbvh + old_qbvh_size, size);
    memcpy(bad, blob, qbvh + 20u);
    store_le_u32(bad + qbvh - 4u, 20u + chain * 128u);
    store_le_u32(bad + qbvh, chain);
    store_le_u32(bad + qbvh + 12u, 255u);
    for (uint32_t i = 0u; i < chain; ++i) {
        uint8_t *n = bad + node + i * 128u;
        memset(n, 0, 128u);
        for (uint32_t axis = 0u; axis < 3u; ++axis) {
            for (uint32_t lane = 0u; lane < 4u; ++lane) {
                store_le_u32(n + 32u * axis + 4u * lane, 0xC9742400u);
                store_le_u32(n + 32u * axis + 16u + 4u * lane, 0x49742400u);
            }
        }
        for (uint32_t lane = 0u; lane < 4u; ++lane) {
            store_le_u32(n + 96u + 4u * lane, i + 1u < chain ? i + 1u : 0u - root);
        }
        memset(n + 124u, 3, 4u);
        if (i + 1u == chain) n[124] |= 0x80u;
    }
    const size_t chain_size = node + chain * 128u;
    store_le_u32(bad + 20u, (uint32_t)(chain_size - IVP_ASSET_HEADER_SIZE));
    IVP_ASSERT_TRUE(asset_is_rejected(bad, chain_size));

    /* Triangle headers: opposite triangle and own index out of place */
    /* Also test DAG/aliased ledgetree right son pointing to the left son (+28) */
    memcpy(bad, blob, size);
    store_le_u32(bad + surf + root, 28u);
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));

    uint32_t leaf = root;
    while (load_le_u32(blob + surf + leaf) != 0u) leaf += 28u; /* left sons */
    const uint32_t ledge = leaf + load_le_u32(blob + surf + leaf + 4u); /* signed offset */
    const size_t tri = surf + ledge + 16u;
    memcpy(bad, blob, size);
    store_le_u32(bad + tri, (load_le_u32(bad + tri) & 0xFF000FFFu) | (4095u << 12));
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));
    memcpy(bad, blob, size);
    store_le_u32(bad + tri + 16u * 11u, load_le_u32(bad + tri + 16u * 11u) ^ 1u);
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));
    free(bad);
    free(blob);
    ivp_shape_release(shape);

    /* Analytic radii that the constructors would not produce */
    static const double k_bad_values[4][2] = {
        /* offset of the field, value */
        { 32.0, 3.0 },    /* cylinder: rounding larger than the radius */
        { 32.0, 0.0 },    /* capsule: rounding is its radius */
        { 24.0, 50.0 },   /* capsule: half height of another surface */
        { 24.0, 50.0 },   /* cylinder: likewise */
    };
    for (int i = 0; i < 4; ++i) {
        const bool capsule = i == 1 || i == 2;
        ivp_shape_t *round = capsule
            ? ivp_shape_create_capsule(IVP_REAL(0.3), IVP_REAL(0.4), &rc)
            : ivp_shape_create_cylinder(IVP_REAL(0.4), IVP_REAL(0.4), IVP_REAL(0.05), &rc);
        IVP_ASSERT_TRUE(round != NULL);
        uint8_t *b = asset_blob(round, &size);
        IVP_ASSERT_TRUE(b != NULL);
        IVP_ASSERT_TRUE(!asset_is_rejected(b, size));
        uint64_t bits = 0u;
        memcpy(&bits, &k_bad_values[i][1], sizeof(bits));
        const size_t at = IVP_ASSET_HEADER_SIZE + (size_t)k_bad_values[i][0];
        store_le_u32(b + at, (uint32_t)bits);
        store_le_u32(b + at + 4u, (uint32_t)(bits >> 32));
        IVP_ASSERT_TRUE(asset_is_rejected(b, size));
        free(b);
        ivp_shape_release(round);
    }
    /* The smallest capsules have a core larger than themselves. */
    ivp_shape_t *tiny = ivp_shape_create_capsule(IVP_REAL(0.0005), IVP_REAL(0.0), &rc);
    uint8_t *tiny_blob = asset_blob(tiny, &size);
    IVP_ASSERT_TRUE(tiny_blob != NULL && !asset_is_rejected(tiny_blob, size));
    free(tiny_blob);
    ivp_shape_release(tiny);

#if IVP_ENABLE_SOFTBODY
    /* More surface triangles than a body of these tetrahedra has room for */
    const uint8_t occupied = 1u;
    ivp_soft_mesh_t *mesh = ivp_soft_mesh_create_from_voxel_grid(
        &occupied, 1, 1, 1, IVP_REAL(0.5), false, &rc);
    IVP_ASSERT_TRUE(mesh != NULL);
    IVP_ASSERT_EQ(ivp_asset_serialize_soft_mesh(mesh, NULL, 0u, &size), IVP_OK);
    uint8_t *soft = (uint8_t *)malloc(size);
    IVP_ASSERT_TRUE(soft != NULL);
    IVP_ASSERT_EQ(ivp_asset_serialize_soft_mesh(mesh, soft, size, &size), IVP_OK);
    const uint8_t *payload = soft + IVP_ASSET_HEADER_SIZE;
    const uint32_t tets = load_le_u32(payload + 16u), tris = load_le_u32(payload + 20u);
    size_t faces = IVP_ASSET_HEADER_SIZE + 44u + (size_t)load_le_u32(payload + 8u) * 29u +
                   (size_t)tets * 72u;
    faces += 8u + 4u * ((size_t)tets + load_le_u32(soft + faces + 4u) + 1u);
    const uint32_t many = tets * 4u + 1u;
    const size_t tail = size - faces - (size_t)tris * 16u;
    const size_t grown = faces + (size_t)many * 16u + tail;
    uint8_t *big = (uint8_t *)calloc(1u, grown);
    IVP_ASSERT_TRUE(big != NULL);
    memcpy(big, soft, faces);
    memcpy(big + faces + (size_t)many * 16u, soft + faces + (size_t)tris * 16u, tail);
    store_le_u32(big + 20u, (uint32_t)(grown - IVP_ASSET_HEADER_SIZE));
    store_le_u32(big + IVP_ASSET_HEADER_SIZE + 20u, many);
    forge_asset_crc(big, grown);
    IVP_ASSERT_TRUE(ivp_asset_deserialize_soft_mesh(big, grown, &rc) == NULL);
    IVP_ASSERT_EQ(rc, IVP_ERR_INVALID_ARG);
    free(big);
    free(soft);
    ivp_soft_mesh_release(mesh);
#endif
}

/* A file with a valid checksum whose numbers the engine cannot use */
IVP_TEST(ivpasset_rejects_unusable_numbers)
{
    ivp_result_t rc = IVP_OK;
    const double center[1][3] = { { 0.0, 0.0, 0.0 } }, half[1][3] = { { 0.5, 0.5, 0.5 } };
    ivp_shape_t *box = ivp_shape_create_polygon(make_shifted_box_soup(center, half, 1), true, &rc);
    IVP_ASSERT_TRUE(box != NULL);
    size_t size = 0u;
    uint8_t *blob = asset_blob(box, &size);
    uint8_t *bad = (uint8_t *)malloc(size);
    IVP_ASSERT_TRUE(blob != NULL && bad != NULL);
    IVP_ASSERT_TRUE(!asset_is_rejected(blob, size));
    const ivp_compact_surface_t *surf = ivp_shape_compact_surface(box);
    const size_t surf_at = IVP_ASSET_HEADER_SIZE + 44u;
    const size_t ledge_at = surf_at + (size_t)((const char *)ivp_surface_get_single_convex(surf) -
                                               (const char *)surf);
    /* ledge sizes (they give the number of points): too big, too small */
    static const uint32_t k_sizes[2] = { 0xffffffu, 1u };
    for (int i = 0; i < 2; ++i) {
        memcpy(bad, blob, size);
        store_le_u32(bad + ledge_at + 8u, (load_le_u32(blob + ledge_at + 8u) & 0xffu) | k_sizes[i] << 8);
        IVP_ASSERT_TRUE(asset_is_rejected(bad, size));
    }
    /* points that are not aligned */
    memcpy(bad, blob, size);
    store_le_u32(bad + ledge_at, load_le_u32(blob + ledge_at) - 2u);
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));
    /* lengths beyond the raster of the OV tree: mass center, rounding */
    const float far_f = 1.0e29f;
    memcpy(bad, blob, size);
    memcpy(bad + surf_at, &far_f, sizeof(far_f));
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));
    const double far_d = 1.0e13;
    memcpy(bad, blob, size);
    memcpy(bad + IVP_ASSET_HEADER_SIZE + 32u, &far_d, sizeof(far_d));
    IVP_ASSERT_TRUE(asset_is_rejected(bad, size));
    free(bad);
    free(blob);
    ivp_shape_release(box);
}

#if IVP_ENABLE_SOFTBODY
/* Damages a mesh, writes it with a valid checksum and reads it back. */
static ivp_soft_mesh_t *reread_soft_mesh(ivp_soft_mesh_t *m, ivp_result_t *rc)
{
    size_t size = 0u;
    if (ivp_asset_serialize_soft_mesh(m, NULL, 0u, &size) != IVP_OK) return NULL;
    uint8_t *blob = (uint8_t *)malloc(size);
    if (!blob) return NULL;
    ivp_soft_mesh_t *back = NULL;
    if (ivp_asset_serialize_soft_mesh(m, blob, size, &size) == IVP_OK) {
        back = ivp_asset_deserialize_soft_mesh(blob, size, rc);
    }
    free(blob);
    return back;
}

static void put_all_in_one_color(ivp_soft_color_table_t *t)
{
    /* only the last color keeps its elements; the offsets stay monotonic */
    for (uint32_t c = 1u; c < t->color_count; ++c) t->offsets[c] = 0u;
}

IVP_TEST(ivpasset_rejects_unusable_soft_meshes)
{
    for (int damage = 0; damage <= 17; ++damage) {
        ivp_soft_mesh_t *m = damage < 7 ? make_test_tet_embedded_mesh()
                           : damage < 13 ? make_test_cloth_mesh() : make_test_rod_mesh();
        IVP_ASSERT_TRUE(m != NULL);
        switch (damage) {
        case 0: m->tet_rest_vol[0] = 0.0f; break;
        case 1: m->tet_rest_vol[0] *= 2.0f; break;
        case 2: m->tet_dm_inv[0] = 1.0e30f; break;
        case 3: m->tri_indices[1] = m->tri_indices[0]; break;
        case 4: m->tet_indices[1] = m->tet_indices[0]; break;
        case 5: put_all_in_one_color(&m->tet_colors); break;
        case 6: m->unit_mass[0] = 0.0f; break;
        case 7: m->tri_rest_area[0] = 0.0f; break;
        case 8: m->tri_rest_edge_len[1] = 1.0e-20f; break;
        case 9: m->tri_rest_inv[0] = 0.0f; break;
        case 10: put_all_in_one_color(&m->tri_colors); break;
        case 11: put_all_in_one_color(&m->bend_colors); break;
        case 12: m->bends[0].v2 = m->bends[0].v0; break;
        case 13: m->edge_rest_len[0] = 0.0f; break;
        case 14: m->edge_rest_q[0] = m->edge_rest_q[1] = m->edge_rest_q[2] = m->edge_rest_q[3] = 0.0f; break;
        case 15: put_all_in_one_color(&m->edge_colors); break;
        case 16: m->rod_bends[0].mean_len = 0.0f; break;
        default: m->rest_pos_x[2] = IVP_REAL(1.0e20); break;
        }
        ivp_result_t rc = IVP_OK;
        ivp_soft_mesh_t *back = reread_soft_mesh(m, &rc);
        if (back) printf("  damage %d was accepted\n", damage);
        IVP_ASSERT_TRUE(back == NULL);
        IVP_ASSERT_EQ(rc, IVP_ERR_INVALID_ARG);
        ivp_soft_mesh_release(m);
    }
}

/* Room for more nodes than tearing can make is not reserved: neither the
 * 32-bit sum may wrap nor a small file ask for gigabytes. */
IVP_TEST(soft_mesh_node_room_is_limited_by_its_elements)
{
    static const ivp_real_t pos[4 * 3] = {
        IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0), IVP_REAL(0.0),
        IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0)
    };
    static const uint32_t edges[3 * 2] = { 0u, 1u, 1u, 2u, 2u, 3u };
    ivp_soft_mesh_desc_t desc;
    ivp_soft_mesh_desc_init(&desc);
    desc.kind = IVP_SOFTBODY_COSSERAT_ROD;
    desc.node_count = 4u;
    desc.rest_positions_os = pos;
    desc.edge_count = 3u;
    desc.edge_indices = edges;
    desc.max_tear_extra_nodes = 0xFFFFFFF8u;
    ivp_result_t rc = IVP_OK;
    ivp_soft_mesh_t *m = ivp_soft_mesh_create(&desc, &rc);
    IVP_ASSERT_TRUE(m != NULL);
    IVP_ASSERT_TRUE(m->max_node_capacity >= 4u + 3u * 2u && m->max_node_capacity <= 64u);
    const uint32_t capacity = m->max_node_capacity;
    m->max_node_capacity = 1u << 23;
    ivp_soft_mesh_t *back = reread_soft_mesh(m, &rc);
    IVP_ASSERT_TRUE(back != NULL);
    IVP_ASSERT_EQ(back->max_node_capacity, capacity);
    ivp_soft_mesh_release(back);
    ivp_soft_mesh_release(m);
}
#endif

#if IVP_ENABLE_TERRAIN
/* Out of memory can keep the watcher of a body out of the list of its hull
 * manager.  A terrain edit then knows nothing about the body's next scan: it
 * refreshes the watcher, which puts it back into the list. */
IVP_TEST(region_refreshes_a_watcher_that_is_in_no_list)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_vec3r_set_zero(&cfg.gravity);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    IVP_ASSERT_NOT_NULL(env);
    const double centers[2][3] = { { -1.0, 0.0, 0.0 }, { 1.0, 0.0, 0.0 } };
    const double halfs[2][3] = { { 1.0, 0.5, 2.0 }, { 1.0, 0.5, 2.0 } };
    ivp_shape_t *ground = ivp_shape_create_polygon(
        make_shifted_box_soup(centers, halfs, 2), true, NULL);
    IVP_ASSERT_NOT_NULL(ground);
    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_POLYGON;
    t.physical_unmoveable = true;
    ivp_object_t *terrain = ivp_environment_create_object(env, &t, ivp_shape_surman(ground));
    IVP_ASSERT_NOT_NULL(terrain);
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.ball_radius = IVP_REAL(0.2);
    t.mass = IVP_REAL(1.0);
    t.position = ivp_vec3r(IVP_REAL(-1.5), IVP_REAL(-0.9), IVP_REAL(0.0));
    ivp_object_t *ball = ivp_environment_create_object(env, &t, NULL);
    IVP_ASSERT_NOT_NULL(ball);
    ivp_environment_simulate_dtime(env, IVP_REAL(2.0 / 66.0));

    ivp_minlist_t *list = &ball->hull_manager->sorted_synapses;
    ivp_listener_hull_t *watcher = NULL;
    for (unsigned i = list->first_element; i != IVP_MINLIST_UNUSED; i = list->elems[i].next) {
        ivp_listener_hull_t *lh = (ivp_listener_hull_t *)list->elems[i].element;
        if (lh->vt->type == IVP_HULL_ELEM_OO_WATCHER) watcher = lh;
    }
    IVP_ASSERT_NOT_NULL(watcher);
    ivp_hull_mgr_remove_synapse(ball->hull_manager, watcher);
    IVP_ASSERT_EQ(watcher->minlist_index, IVP_MINLIST_UNUSED);

    ivp_transform_r_t pose;
    ivp_transform_identity(&pose);
    const ivp_dirty_tile_box_t box = { { 50.0, 50.0, 50.0 }, { 51.0, 51.0, 51.0 } };
    const ivp_dirty_region_t region = { &pose, &box, 1u };
    ivp_region_invalidation_t inv;
    ivp_mindist_region_begin_invalidation(&inv, terrain, &region, NULL, NULL);
    IVP_ASSERT_EQ(inv.refresh.count, 1u);
    ivp_mindist_region_end_invalidation(&inv);
    IVP_ASSERT_EQ(inv.woken_bodies, 0u);
    IVP_ASSERT_TRUE(watcher->minlist_index != IVP_MINLIST_UNUSED);

    ivp_environment_simulate_dtime(env, IVP_REAL(2.0 / 66.0));
    ivp_environment_destroy(env);
    ivp_shape_release(ground);
}
#endif

IVP_TEST(analytic_core_intrusion_follows_signed_distance)
{
    /* Probe both sides of the unrounded cylinder, including a penetration
     * smaller than 0.1 mm. The rounded surface overlaps in every case. */
    for (int scale = 1; scale <= 4; scale *= 4) {
        ivp_shape_t *cylinder = ivp_shape_create_cylinder(IVP_REAL(0.25) * scale,
            IVP_REAL(0.25) * scale, IVP_REAL(0.0625) * scale, NULL);
        ivp_compact_surface_t *wall = ivp_build_box_surface(NULL, 2, 2, 0.5f);
        IVP_ASSERT_NOT_NULL(cylinder);
        IVP_ASSERT_NOT_NULL(wall);
        for (int side = -1; side <= 1; side += 2) {
            ivp_environment_config_t cfg;
            ivp_environment_config_init(&cfg);
            ivp_environment_t *env = ivp_environment_create(&cfg);
            ivp_surman_polygon_t sm;
            ivp_surman_polygon_init(&sm, wall);
            ivp_object_template_t t;
            ivp_object_template_init(&t);
            t.type = IVP_OBJECT_POLYGON;
            t.physical_unmoveable = true;
            t.start_in_simulation = false;
            t.position.k[2] = IVP_REAL(0.5) + scale * (IVP_REAL(0.1875) + side * IVP_REAL(0.00005));
            IVP_ASSERT_NOT_NULL(ivp_environment_create_object(env, &t, &sm.base));
            ivp_object_template_init(&t);
            t.type = IVP_OBJECT_POLYGON;
            t.extra_radius = ivp_shape_convex_radius(cylinder);
            ivp_object_t *obj = ivp_environment_create_object(env, &t, ivp_shape_surman(cylinder));
            IVP_ASSERT_NOT_NULL(obj);
            IVP_ASSERT_EQ(obj->invalid_synapses != NULL, side < 0);
            ivp_environment_destroy(env);
        }
        ivp_compact_surface_free(NULL, wall);
        ivp_shape_release(cylinder);
    }
}

IVP_TEST(analytic_wedged_slot_no_zeno_storm)
{
    /* Wedge a 0.52m-diameter analytic Cylinder and Capsule into a 0.35m slot
     * between two static walls:
     *  - Cylinder's inner core penetrates -> mms_recalc_analytic reports
     *    intrusion (moves to invalid_mindists + PSI rescue push, 0 Zeno storm).
     *  - Capsule's outer radius pinches both walls while spine stays outside ->
     *    anomaly max_collisions_per_psi cleanly bounds impacts per PSI. */
    ivp_result_t res = IVP_OK;
    ivp_shape_t *cyl = ivp_shape_create_cylinder(IVP_REAL(0.26), IVP_REAL(0.30), IVP_REAL(0.045), &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_shape_t *cap = ivp_shape_create_capsule(IVP_REAL(0.26), IVP_REAL(0.30), &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_compact_surface_t *wall_surf = ivp_build_box_surface(NULL, 1.0f, 1.0f, 0.5f);
    IVP_ASSERT_TRUE(wall_surf != NULL);

    for (int kind = 0; kind < 2; ++kind) {
        ivp_environment_config_t ecfg;
        ivp_environment_config_init(&ecfg);
        ecfg.delta_psi_time = IVP_REAL(1.0) / IVP_REAL(60.0);
        ivp_vec3r_set(&ecfg.gravity, IVP_REAL(-9.81), IVP_REAL(0.0), IVP_REAL(0.0));
        ecfg.anomaly_config.max_collisions_per_psi = 256;
        ivp_environment_t *env = ivp_environment_create(&ecfg);
        IVP_ASSERT_TRUE(env != NULL);

        ivp_surman_polygon_t sm0, sm1;
        ivp_surman_polygon_init(&sm0, wall_surf);
        ivp_surman_polygon_init(&sm1, wall_surf);
        ivp_object_template_t wt;
        ivp_object_template_init(&wt);
        wt.type = IVP_OBJECT_POLYGON;
        wt.mass = IVP_REAL(1e6);
        wt.physical_unmoveable = true;
        wt.start_in_simulation = false;
        ivp_vec3r_set(&wt.position, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(-0.675));
        IVP_ASSERT_TRUE(ivp_environment_create_object(env, &wt, &sm0.base) != NULL);
        ivp_vec3r_set(&wt.position, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.675));
        IVP_ASSERT_TRUE(ivp_environment_create_object(env, &wt, &sm1.base) != NULL);

        ivp_shape_t *sh = (kind == 0) ? cyl : cap;
        ivp_object_template_t pt;
        ivp_object_template_init(&pt);
        pt.type = IVP_OBJECT_POLYGON;
        pt.mass = IVP_REAL(2.0);
        pt.extra_radius = ivp_shape_convex_radius(sh);
        pt.material.friction = IVP_REAL(0.5);
        pt.material.elasticity = IVP_REAL(0.3);
        ivp_vec3r_set(&pt.position, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
        pt.orientation = ivp_quatr_make(IVP_REAL(0.0), IVP_REAL(0.0),
                                        IVP_REAL(0.7071067811865475),
                                        IVP_REAL(0.7071067811865475));
        ivp_object_t *obj = ivp_environment_create_object(env, &pt, ivp_shape_surman(sh));
        IVP_ASSERT_TRUE(obj != NULL);
        ivp_vec3r_t v0 = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.5));
        ivp_object_async_add_speed_ws(obj, &v0);

        if (kind == 0) {
            /* Cylinder inner core penetrates both walls -> moved to invalid_mindists */
            IVP_ASSERT_TRUE(obj->invalid_synapses != NULL);
        }

        ivp_statistic_manager_t *sm = ivp_environment_get_statistic_manager(env);
        for (int step = 0; step < 15; ++step) {
            ivp_statistic_manager_clear(sm);
            ivp_environment_simulate_dtime(env, IVP_REAL(1.0) / IVP_REAL(60.0));
            IVP_ASSERT_TRUE(sm->impact_counter <= 600);
        }

        ivp_vec3r_t pos;
        ivp_object_get_position(obj, &pos);
        IVP_ASSERT_TRUE(isfinite((double)pos.k[0]) && isfinite((double)pos.k[1]) && isfinite((double)pos.k[2]));
        ivp_environment_destroy(env);
    }

    ivp_compact_surface_free(NULL, wall_surf);
    ivp_shape_release(cap);
    ivp_shape_release(cyl);
}

int main(void)
{
    IVP_REGISTER(analytic_capsule_cylinder_and_rounding);
    IVP_REGISTER(ivpasset_rejects_inconsistent_structure);
    IVP_REGISTER(ivpasset_rejects_unusable_numbers);
#if IVP_ENABLE_TERRAIN
    IVP_REGISTER(region_refreshes_a_watcher_that_is_in_no_list);
#endif
#if IVP_ENABLE_SOFTBODY
    IVP_REGISTER(ivpasset_rejects_unusable_soft_meshes);
    IVP_REGISTER(soft_mesh_node_room_is_limited_by_its_elements);
#endif
    IVP_REGISTER(analytic_core_intrusion_follows_signed_distance);
    IVP_REGISTER(analytic_wedged_slot_no_zeno_storm);
    IVP_REGISTER(internal_edge_voronoi_welding);
    IVP_REGISTER(edge_weld_cliff_step_and_concave_classification);
    IVP_REGISTER(edge_weld_keeps_convex_corners);
    IVP_REGISTER(pairwise_gjk_epa_and_shapecast);
    IVP_REGISTER(world_at_spatial_queries_and_cow);
    IVP_REGISTER(spatial_query_edge_cases_const_and_threads);
    IVP_REGISTER(ivpasset_serialization_parity_and_corruption);
    IVP_RUN_ALL();
}
