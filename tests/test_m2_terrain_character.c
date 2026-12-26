/* test_m2_terrain_character.c -- Comprehensive Milestone 2 verification suite:
 *   Domain 2: Incremental Chunked Mutable Voxel & Heightfield Terrain,
 *             4-Way SIMD Tile QBVH, Cross-Tile Voronoi Seam Welding, Surgical
 *             Local Invalidation (distant resting towers bit-for-bit untouched),
 *             Out-of-Cell Peak Broadphase Expansion & Calm Wake, CoW Snapshot
 *             Page Sharing & Cross-World Portable Restore, and >512-Ledge
 *             Softbody-Terrain Coupling.
 */
#include "ivp_test.h"

#include <ivp/builder/ivp_build_surface.h>
#if IVP_ENABLE_TERRAIN
#include <ivp/builder/ivp_build_terrain_tile.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_surman_mutable_tiles.h>
#endif
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_world.h>
#if IVP_ENABLE_SOFTBODY
#include <ivp/softbody/ivp_softbody.h>
#endif

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <process.h>
#include <windows.h>
#define M2_TEST_HAS_THREADS 1
#elif !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
#include <pthread.h>
#define M2_TEST_HAS_THREADS 1
#else
#define M2_TEST_HAS_THREADS 0
#endif

#define M2_PI 3.14159265358979323846

static ivp_world_t *make_yup_world(size_t arena_mb)
{
    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    cfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    cfg.delta_psi_time = (ivp_real_t)(1.0 / 60.0);
    cfg.arena_capacity = arena_mb * 1024u * 1024u;
    cfg.record_events = true;
    return ivp_world_create(&cfg, NULL);
}

#if IVP_ENABLE_TERRAIN

static ivp_shape_t *make_box_shape(double hx, double hy, double hz)
{
    ivp_compact_surface_t *surf =
        ivp_build_box_surface(NULL, (float)hx, (float)hy, (float)hz);
    if (!surf) return NULL;
    return ivp_shape_create_polygon(surf, true, NULL);
}

static ivp_body_h_t add_box(ivp_world_t *w, ivp_shape_t *sh, uint64_t cid,
                            double x, double y, double z, double mass,
                            bool unmovable, double friction)
{
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = cid;
    bd.shape = sh;
    bd.mass = (ivp_real_t)mass;
    bd.position = ivp_vec3r((ivp_real_t)x, (ivp_real_t)y, (ivp_real_t)z);
    bd.unmovable = unmovable;
    bd.start_in_simulation = !unmovable;
    bd.material.friction = (ivp_real_t)friction;
    bd.material.elasticity = IVP_REAL(0.05);
    return ivp_world_create_body(w, &bd, NULL);
}

typedef struct peer_thread_arg {
    const ivp_world_snapshot_t *snap;
    int                         steps;
    uint64_t                    out_hash;
    bool                        ok;
} peer_thread_arg_t;

#if defined(_WIN32)
static unsigned __stdcall peer_restore_worker(void *opaque)
#else
static void *peer_restore_worker(void *opaque)
#endif
{
    peer_thread_arg_t *arg = (peer_thread_arg_t *)opaque;
    ivp_world_t *pw = make_yup_world(16u);
    if (pw) {
        if (ivp_world_restore(pw, arg->snap) == IVP_OK) {
            bool match0 = ivp_world_matches_snapshot(pw, arg->snap);
            for (int i = 0; i < arg->steps; ++i) {
                (void)ivp_world_step_psi(pw);
            }
            arg->out_hash = ivp_world_state_hash(pw);
            arg->ok = match0;
        }
        ivp_world_destroy(pw);
    }
#if defined(_WIN32)
    return 0u;
#else
    return NULL;
#endif
}

static bool run_two_peer_restores(const ivp_world_snapshot_t *snap,
                                  int steps,
                                  uint64_t *out_hash_a,
                                  uint64_t *out_hash_b)
{
    peer_thread_arg_t a1 = { snap, steps, 0u, false };
    peer_thread_arg_t a2 = { snap, steps, 0u, false };
#if M2_TEST_HAS_THREADS
#if defined(_WIN32)
    HANDLE t1 = (HANDLE)_beginthreadex(NULL, 0u, peer_restore_worker, &a1, 0u, NULL);
    HANDLE t2 = (HANDLE)_beginthreadex(NULL, 0u, peer_restore_worker, &a2, 0u, NULL);
    if (!t1 || !t2) {
        if (t1) { WaitForSingleObject(t1, INFINITE); CloseHandle(t1); }
        if (t2) { WaitForSingleObject(t2, INFINITE); CloseHandle(t2); }
        return false;
    }
    WaitForSingleObject(t1, INFINITE);
    WaitForSingleObject(t2, INFINITE);
    CloseHandle(t1);
    CloseHandle(t2);
#else
    pthread_t t1, t2;
    if (pthread_create(&t1, NULL, peer_restore_worker, &a1) != 0) return false;
    if (pthread_create(&t2, NULL, peer_restore_worker, &a2) != 0) {
        pthread_join(t1, NULL);
        return false;
    }
    pthread_join(t1, NULL);
    pthread_join(t2, NULL);
#endif
#else
    (void)peer_restore_worker(&a1);
    (void)peer_restore_worker(&a2);
#endif
    *out_hash_a = a1.out_hash;
    *out_hash_b = a2.out_hash;
    return a1.ok && a2.ok;
}

#if IVP_ENABLE_SOFTBODY
/* Build a horizontal XZ cloth mesh centered at (0, 0, 0) in object space */
static ivp_soft_mesh_t *make_cloth_mesh_xz(uint32_t nx, uint32_t nz, double dx, double dz)
{
    uint32_t nv = nx * nz;
    uint32_t nt = (nx - 1u) * (nz - 1u) * 2u;
    ivp_real_t *pos = (ivp_real_t *)calloc((size_t)nv * 3u, sizeof(ivp_real_t));
    uint32_t *tris = (uint32_t *)calloc((size_t)nt * 3u, sizeof(uint32_t));
    if (!pos || !tris) { free(pos); free(tris); return NULL; }

    double ox = -0.5 * (double)(nx - 1u) * dx;
    double oz = -0.5 * (double)(nz - 1u) * dz;
    for (uint32_t iz = 0u; iz < nz; ++iz) {
        for (uint32_t ix = 0u; ix < nx; ++ix) {
            uint32_t idx = iz * nx + ix;
            pos[(size_t)idx * 3u + 0u] = (ivp_real_t)(ox + (double)ix * dx);
            pos[(size_t)idx * 3u + 1u] = IVP_REAL(0.0);
            pos[(size_t)idx * 3u + 2u] = (ivp_real_t)(oz + (double)iz * dz);
        }
    }
    uint32_t ti = 0u;
    for (uint32_t iz = 0u; iz + 1u < nz; ++iz) {
        for (uint32_t ix = 0u; ix + 1u < nx; ++ix) {
            uint32_t i00 = iz * nx + ix;
            uint32_t i10 = iz * nx + (ix + 1u);
            uint32_t i01 = (iz + 1u) * nx + ix;
            uint32_t i11 = (iz + 1u) * nx + (ix + 1u);
            tris[(size_t)ti * 3u + 0u] = i00;
            tris[(size_t)ti * 3u + 1u] = i01;
            tris[(size_t)ti * 3u + 2u] = i10;
            ti++;
            tris[(size_t)ti * 3u + 0u] = i10;
            tris[(size_t)ti * 3u + 1u] = i01;
            tris[(size_t)ti * 3u + 2u] = i11;
            ti++;
        }
    }

    ivp_soft_mesh_desc_t md;
    ivp_soft_mesh_desc_init(&md);
    md.kind = IVP_SOFTBODY_CLOTH_SHELL;
    md.node_count = nv;
    md.rest_positions_os = pos;
    md.tri_count = nt;
    md.tri_indices = tris;
    ivp_soft_mesh_t *mesh = ivp_soft_mesh_create(&md, NULL);
    free(pos);
    free(tris);
    return mesh;
}
#endif /* IVP_ENABLE_SOFTBODY */

#endif /* IVP_ENABLE_TERRAIN */

/* ── Domain 2: Mutable Chunked Terrain Tests ────────────────────────────── */

#if IVP_ENABLE_TERRAIN

static ivp_terrain_tile_asset_t *make_flat_voxel_tile(
    int32_t dx, int32_t dy, int32_t dz, int32_t fill_y,
    double voxel_size, const float origin_os[3], bool weld)
{
    size_t n = (size_t)dx * (size_t)dy * (size_t)dz;
    uint8_t *occ = (uint8_t *)calloc(n, 1u);
    if (!occ) return NULL;
    for (int32_t y = 0; y < fill_y && y < dy; ++y) {
        for (int32_t z = 0; z < dz; ++z) {
            for (int32_t x = 0; x < dx; ++x) {
                occ[(size_t)((y * dz + z) * dx + x)] = 1u;
            }
        }
    }
    ivp_result_t res = IVP_OK;
    ivp_terrain_tile_asset_t *t = ivp_terrain_tile_build_from_voxels(
        occ, dx, dy, dz, (ivp_real_t)voxel_size, origin_os, weld, &res);
    free(occ);
    return t;
}

typedef struct carve_ctx {
    int32_t dim_x, dim_y, dim_z;
    double  voxel_size;
    float   crater_cx, crater_cz, crater_r;
} carve_ctx_t;

static ivp_terrain_tile_asset_t *carve_tile_builder(
    uint32_t tx, uint32_t ty, uint32_t tz,
    const float tile_min_os[3], const float tile_max_os[3], void *user_ctx)
{
    (void)tx; (void)ty; (void)tz; (void)tile_max_os;
    const carve_ctx_t *c = (const carve_ctx_t *)user_ctx;
    size_t n = (size_t)c->dim_x * (size_t)c->dim_y * (size_t)c->dim_z;
    uint8_t *occ = (uint8_t *)calloc(n, 1u);
    if (!occ) return NULL;
    for (int32_t y = 0; y < 4 && y < c->dim_y; ++y) {
        for (int32_t z = 0; z < c->dim_z; ++z) {
            for (int32_t x = 0; x < c->dim_x; ++x) {
                float wx = tile_min_os[0] + ((float)x + 0.5f) * (float)c->voxel_size;
                float wz = tile_min_os[2] + ((float)z + 0.5f) * (float)c->voxel_size;
                float dx = wx - c->crater_cx;
                float dz = wz - c->crater_cz;
                if (dx * dx + dz * dz >= c->crater_r * c->crater_r) {
                    occ[(size_t)((y * c->dim_z + z) * c->dim_x + x)] = 1u;
                }
            }
        }
    }
    ivp_terrain_tile_asset_t *t = ivp_terrain_tile_build_from_voxels(
        occ, c->dim_x, c->dim_y, c->dim_z, (ivp_real_t)c->voxel_size, tile_min_os, true, NULL);
    free(occ);
    return t;
}

static ivp_terrain_tile_asset_t *null_tile_builder(
    uint32_t tx, uint32_t ty, uint32_t tz,
    const float tile_min_os[3], const float tile_max_os[3], void *user_ctx)
{
    (void)tx; (void)ty; (void)tz; (void)tile_min_os; (void)tile_max_os; (void)user_ctx;
    return NULL;
}

static void *seam_alloc(size_t bytes, void *ctx)
{
    int *remaining = ctx;
    if (*remaining == 0) return NULL;
    if (*remaining > 0) --*remaining;
    return ivp_alloc(ivp_default_allocator(), bytes);
}

static void *seam_realloc(void *ptr, size_t old_size, size_t size, void *ctx)
{
    (void)ctx;
    return ivp_realloc(ivp_default_allocator(), ptr, old_size, size);
}

static void seam_free(void *ptr, size_t bytes, void *ctx)
{
    (void)ctx;
    ivp_free(ivp_default_allocator(), ptr, bytes);
}

IVP_TEST(terrain_seam_failure_preserves_both_tiles)
{
    int remaining = -1;
    ivp_allocator_t alloc = { seam_alloc, seam_realloc, seam_free, &remaining };
    ivp_surman_mutable_tiles_desc_t d;
    ivp_surman_mutable_tiles_desc_init(&d);
    d.tiles_x = 2u;
    d.tiles_y = d.tiles_z = 1u;
    d.tile_size[0] = d.tile_size[2] = 4.0f;
    ivp_surman_mutable_tiles_t sm;
    IVP_ASSERT_EQ(ivp_surman_mutable_tiles_init(&sm, &d, &alloc), IVP_OK);
    float org[3] = { 0, 0, 0 };
    ivp_terrain_tile_asset_t *left = make_flat_voxel_tile(4, 2, 4, 1, 1, org, true);
    org[0] = 4;
    ivp_terrain_tile_asset_t *right = make_flat_voxel_tile(4, 2, 4, 1, 1, org, true);
    ivp_terrain_tile_asset_t *next = make_flat_voxel_tile(4, 2, 4, 2, 1, org, true);
    IVP_ASSERT_NOT_NULL(next);
    IVP_ASSERT_EQ(ivp_surman_mutable_tiles_set_tile(&sm, 0, 0, 0, left), IVP_OK);
    IVP_ASSERT_EQ(ivp_surman_mutable_tiles_set_tile(&sm, 1, 0, 0, right), IVP_OK);
    const ivp_edge_weld_t *a = sm.seam_welds[0], *b = sm.seam_welds[1];
    IVP_ASSERT_NOT_NULL(a);
    IVP_ASSERT_NOT_NULL(b);
    /* Fail every allocation in turn, including a failure after the
     * first neighbor has already acquired its replacement weld. */
    int budget = 0;
    for (; budget < 32; ++budget) {
        remaining = budget;
        const ivp_result_t rc = ivp_surman_mutable_tiles_set_tile(&sm, 1, 0, 0, next);
        if (rc == IVP_OK) break;
        IVP_ASSERT_EQ(rc, IVP_ERR_OUT_OF_MEMORY);
        IVP_ASSERT_TRUE(sm.tiles[1] == right && sm.tiles[0] == left);
        IVP_ASSERT_TRUE(sm.seam_welds[0] == a && sm.seam_welds[1] == b);
    }
    IVP_ASSERT_TRUE(budget >= 2 && budget < 32);
    IVP_ASSERT_TRUE(sm.tiles[1] == next);
    IVP_ASSERT_NOT_NULL(sm.seam_welds[0]);
    IVP_ASSERT_NOT_NULL(sm.seam_welds[1]);
    ivp_surman_mutable_tiles_destroy(&sm);
    ivp_terrain_tile_release(left);
    ivp_terrain_tile_release(right);
    ivp_terrain_tile_release(next);
}

IVP_TEST(rotated_region_excludes_bounding_box_corners)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_terrain_desc_t d;
    ivp_terrain_desc_init(&d);
    d.tiles_x = d.tiles_z = 4;
    d.tiles_y = 1;
    d.tile_size[0] = d.tile_size[1] = d.tile_size[2] = 1;
    d.origin_os[0] = d.origin_os[2] = -2;
    d.orientation = ivp_quatr_make(0, (ivp_real_t)sin(M2_PI / 8), 0, (ivp_real_t)cos(M2_PI / 8));
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &d, NULL);
    ivp_body_desc_t b;
    ivp_body_desc_init(&b);
    ivp_shape_t *box = make_box_shape(0.05, 0.05, 0.05);
    IVP_ASSERT_NOT_NULL(box);
    /* Keep a live friction contact in an unselected corner tile. */
    const float org[3] = {1, 0, -2};
    ivp_terrain_tile_asset_t *tile = make_flat_voxel_tile(4, 4, 4, 1, 0.25, org, false);
    IVP_ASSERT_NOT_NULL(tile);
    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 3, 0, 0, tile, NULL), IVP_OK);
    ivp_terrain_tile_release(tile);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(add_box(w, box, 1, 0, 0.35, -2.12132034, 1, false, 0.8)));
    int contacts = 0;
    for (int i = 0; i < 30 && !contacts; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_event_t event;
        while (ivp_world_poll_events(w, &event, 1u)) {
            if (event.kind == IVP_WORLD_EVENT_FRICTION_CREATED) ++contacts;
            if (event.kind == IVP_WORLD_EVENT_FRICTION_DELETED) --contacts;
        }
    }
    IVP_ASSERT_TRUE(contacts > 0);
    b.shape = box;
    b.start_in_simulation = false;
    /* Both centers lie inside the combined world AABB. Only the first
     * lies on a selected tile, the second is in tile (0, 0, 3). */
    b.position = ivp_vec3r(0, IVP_REAL(0.5), 0);
    const ivp_body_h_t inside = ivp_world_create_body(w, &b, NULL);
    b.position.k[2] = IVP_REAL(2.12132034);
    const ivp_body_h_t corner = ivp_world_create_body(w, &b, NULL);
    ivp_shape_release(box);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(inside) && ivp_body_h_is_valid(corner));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, inside));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, corner));
    const ivp_vec3r_t lo = ivp_vec3r(IVP_REAL(-2.7), IVP_REAL(0.1), IVP_REAL(-0.05));
    const ivp_vec3r_t hi = ivp_vec3r(IVP_REAL(2.7), IVP_REAL(0.9), IVP_REAL(0.05));
    ivp_terrain_update_stats_t stats;
    IVP_ASSERT_EQ(ivp_world_terrain_update_region(w, th, &lo, &hi, null_tile_builder,
                                                  NULL, &stats), IVP_OK);
    /* Four diagonal tiles and three neighbors on each side. */
    IVP_ASSERT_EQ(stats.tiles_updated, 10u);
    IVP_ASSERT_EQ(stats.invalidated_contacts, 0u);
    IVP_ASSERT_EQ(stats.invalidated_mindists, 0u);
    IVP_ASSERT_TRUE(ivp_world_body_is_awake(w, inside));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, corner));
    IVP_ASSERT_EQ(stats.woken_bodies, 1u);
    ivp_world_destroy(w);
}

#if IVP_ENABLE_SOFTBODY
IVP_TEST(rotated_tile_only_wakes_overlapping_cloth)
{
    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    ivp_vec3r_set_zero(&cfg.gravity);
    cfg.freeze_params.freeze_check_dtime = IVP_REAL(0.05);
    ivp_world_t *w = ivp_world_create(&cfg, NULL);
    IVP_ASSERT_NOT_NULL(w);
    ivp_terrain_desc_t d;
    ivp_terrain_desc_init(&d);
    d.tiles_x = d.tiles_y = d.tiles_z = 1;
    d.tile_size[0] = d.tile_size[1] = d.tile_size[2] = 1;
    d.origin_os[0] = d.origin_os[2] = -0.5f;
    d.orientation = ivp_quatr_make(0, (ivp_real_t)sin(M2_PI / 8), 0, (ivp_real_t)cos(M2_PI / 8));
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &d, NULL);
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.mesh = make_cloth_mesh_xz(2, 2, 0.1, 0.1);
    sd.material.thickness = IVP_REAL(0.01);
    sd.self_collision = false;
    sd.world_from_mesh.pos = ivp_vec3r(0, IVP_REAL(0.5), 0);
    ivp_soft_h_t inside = ivp_world_create_softbody(w, &sd, NULL);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.68), IVP_REAL(0.5), IVP_REAL(0.68));
    ivp_soft_h_t corner = ivp_world_create_softbody(w, &sd, NULL);
    ivp_soft_mesh_release(sd.mesh);
    for (int i = 0; i < 10; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_softbody_stats_t stats;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, inside, &stats), IVP_OK);
    IVP_ASSERT_TRUE(stats.is_sleeping);
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, corner, &stats), IVP_OK);
    IVP_ASSERT_TRUE(stats.is_sleeping);
    ivp_terrain_tile_asset_t *tile = make_flat_voxel_tile(1, 1, 1, 1, 1, d.origin_os, false);
    IVP_ASSERT_NOT_NULL(tile);
    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0, 0, 0, tile, NULL), IVP_OK);
    ivp_terrain_tile_release(tile);
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, inside, &stats), IVP_OK);
    IVP_ASSERT_FALSE(stats.is_sleeping);
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, corner, &stats), IVP_OK);
    IVP_ASSERT_TRUE(stats.is_sleeping);
    ivp_world_destroy(w);
}
#endif

IVP_TEST(sloped_heightfield_has_uniform_vertical_thickness)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_terrain_desc_t d;
    ivp_terrain_desc_init(&d);
    d.tiles_x = d.tiles_y = d.tiles_z = 1;
    d.tile_size[0] = d.tile_size[2] = 1;
    d.tile_size[1] = 11;
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &d, NULL);
    const float h[4] = { 0, 10, 0, 10 }, origin[3] = { 0 };
    ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_build_from_heightfield(
        h, 2, 2, 1, 1, origin, IVP_REAL(0.1), false, NULL);
    IVP_ASSERT_NOT_NULL(tile);
    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0, 0, 0, tile, NULL), IVP_OK);
    ivp_terrain_tile_release(tile);
    const ivp_vec3r_t ro = ivp_vec3r(IVP_REAL(0.75), -1, IVP_REAL(0.5));
    const ivp_vec3r_t rd = ivp_vec3r(0, 1, 0);
    ivp_world_shapecast_hit_t hit;
    IVP_ASSERT_TRUE(ivp_world_raycast_at(w, ivp_world_time(w), &ro, &rd, 12, NULL, &hit));
    IVP_ASSERT_NEAR(hit.hit_point_ws.k[1], 7.4, 0.002);
    ivp_world_destroy(w);
}

typedef struct grow_builder_ctx {
    ivp_world_t *world;
    ivp_shape_t *box;
    ivp_body_h_t added;
    ivp_terrain_h_t terrain;
    ivp_result_t nested_edit, nested_destroy;
} grow_builder_ctx_t;

static ivp_terrain_tile_asset_t *grow_body_table_builder(
    uint32_t tx, uint32_t ty, uint32_t tz, const float lo[3], const float hi[3], void *opaque)
{
    (void)tx; (void)ty; (void)tz; (void)hi;
    grow_builder_ctx_t *ctx = opaque;
    ctx->nested_edit = ivp_world_terrain_set_tile(ctx->world, ctx->terrain, 0, 0, 0, NULL, NULL);
    ctx->nested_destroy = ivp_world_destroy_terrain(ctx->world, ctx->terrain);
    ctx->added = add_box(ctx->world, ctx->box, 3, 50, 0, 0, 1, true, 0.5);
    return make_flat_voxel_tile(2, 2, 2, 1, 1, lo, false);
}

IVP_TEST(terrain_builder_can_grow_body_table)
{
    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    cfg.initial_body_capacity = 2;
    ivp_world_t *w = ivp_world_create(&cfg, NULL);
    ivp_shape_t *box = make_box_shape(0.25, 0.25, 0.25);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = box;
    bd.start_in_simulation = false;
    bd.position = ivp_vec3r(1, 1, 1);
    ivp_body_h_t sleeper = ivp_world_create_body(w, &bd, NULL);
    ivp_terrain_desc_t d;
    ivp_terrain_desc_init(&d);
    d.tiles_x = d.tiles_y = d.tiles_z = 1;
    d.tile_size[0] = d.tile_size[1] = d.tile_size[2] = 2;
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &d, NULL);
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, sleeper));
    grow_builder_ctx_t ctx = { .world = w, .box = box, .terrain = th };
    const ivp_vec3r_t lo = ivp_vec3r(0, 0, 0), hi = ivp_vec3r(2, 2, 2);
    ivp_terrain_update_stats_t stats;
    IVP_ASSERT_EQ(ivp_world_terrain_update_region(w, th, &lo, &hi, grow_body_table_builder,
                                                  &ctx, &stats), IVP_OK);
    IVP_ASSERT_EQ(ctx.nested_edit, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ctx.nested_destroy, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ctx.added));
    IVP_ASSERT_EQ(stats.woken_bodies, 1u);
    ivp_world_destroy(w);
    ivp_shape_release(box);
}

IVP_TEST(terrain_long_sweep_preserves_nearest_hit)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_terrain_desc_t d;
    ivp_terrain_desc_init(&d);
    d.tiles_x = d.tiles_y = d.tiles_z = 1u;
    d.tile_size[0] = 320; d.tile_size[1] = 2; d.tile_size[2] = 1;
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &d, NULL);
    float h[321 * 2], origin[3] = { 0 };
    for (int i = 0; i < 642; ++i) h[i] = 7;
    ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_build_from_heightfield(
        h, 321, 2, 1, 1, origin, 1, false, NULL);
    IVP_ASSERT_NOT_NULL(tile);
    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0, 0, 0, tile, NULL), IVP_OK);
    ivp_transform_r_t pose;
    ivp_transform_identity(&pose);
    pose.pos = ivp_vec3r(321, IVP_REAL(6.5), IVP_REAL(0.5));
    const ivp_vec3r_t dir = ivp_vec3r(-1, 0, 0);
    ivp_query_shape_t sphere = ivp_query_shape_sphere(IVP_REAL(0.2));
    for (int length = 40; length <= 400; length *= 10) {
        ivp_world_shapecast_hit_t hit;
        IVP_ASSERT_TRUE(ivp_world_shapecast_at(w, ivp_world_time(w), &sphere, &pose,
                                                &dir, (ivp_real_t)length, NULL, &hit));
        IVP_ASSERT_NEAR(hit.distance, 0.8, 0.002);
    }
    sphere = ivp_query_shape_sphere(400);
    IVP_ASSERT_EQ(ivp_world_collide_shape_at(w, ivp_world_time(w), &sphere, &pose,
                                             NULL, NULL, 0), 640u);
    const ivp_vec3r_t lo = ivp_vec3r(1, IVP_REAL(6.5), 0);
    const ivp_vec3r_t hi = ivp_vec3r(2, IVP_REAL(7.2), 1);
    ivp_terrain_update_stats_t stats;
    IVP_ASSERT_EQ(ivp_world_terrain_update_region(w, th, &lo, &hi, null_tile_builder,
                                                  NULL, &stats), IVP_OK);
    IVP_ASSERT_EQ(stats.tiles_updated, 1u);
    IVP_ASSERT_NULL(ivp_world_terrain_get_tile(w, th, 0, 0, 0));
    ivp_terrain_tile_release(tile);
    ivp_world_destroy(w);
}

IVP_TEST(voxel_heightfield_queries_and_cross_tile_seam_welding)
{
    /* 0. Heightfield overflow/ledge-limit pre-check MUST reject BEFORE scanning heights_zx! */
    {
        float single_dummy = 0.0f;
        float org[3] = { 0.0f, 0.0f, 0.0f };
        ivp_result_t hrc = IVP_OK;
        IVP_ASSERT_NULL(ivp_terrain_tile_build_from_heightfield(
            &single_dummy, 100000, 100000, IVP_REAL(1.0), IVP_REAL(1.0), org, IVP_REAL(1.0), true, &hrc));
        IVP_ASSERT_EQ(hrc, IVP_ERR_CAPACITY_EXCEEDED);
    }

    /* 1. Direct cross-tile seam weld verification on two abutting flat voxel tiles */
    {
        ivp_surman_mutable_tiles_desc_t md;
        ivp_surman_mutable_tiles_desc_init(&md);
        md.tiles_x = 2u; md.tiles_y = 1u; md.tiles_z = 1u;
        md.tile_size[0] = 4.0f; md.tile_size[1] = 2.0f; md.tile_size[2] = 4.0f;
        ivp_surman_mutable_tiles_t sm;
        IVP_ASSERT_EQ(ivp_surman_mutable_tiles_init(&sm, &md, NULL), IVP_OK);

        float org0[3] = { 0.0f, 0.0f, 0.0f };
        float org1[3] = { 4.0f, 0.0f, 0.0f };
        ivp_terrain_tile_asset_t *t0 = make_flat_voxel_tile(8, 4, 8, 2, 0.5, org0, true);
        ivp_terrain_tile_asset_t *t1 = make_flat_voxel_tile(8, 4, 8, 2, 0.5, org1, true);
        IVP_ASSERT_NOT_NULL(t0);
        IVP_ASSERT_NOT_NULL(t1);
        IVP_ASSERT_EQ(ivp_surman_mutable_tiles_set_tile(&sm, 0u, 0u, 0u, t0), IVP_OK);
        IVP_ASSERT_EQ(ivp_surman_mutable_tiles_set_tile(&sm, 1u, 0u, 0u, t1), IVP_OK);

        /* Inspect seam edges on tile 0 along x = 4.0, y = 1.0: MUST clamp tilted normal to +Y! */
        const ivp_compact_surface_t *s0 = ivp_terrain_tile_surface(t0);
        const ivp_compact_ledge_t *l0 = ivp_surface_get_single_convex(s0);
        IVP_ASSERT_NOT_NULL(l0);
        const ivp_compact_poly_point_t *pts = ivp_ledge_get_point_array(l0);
        const ivp_compact_triangle_t *tris = ivp_ledge_get_first_triangle(l0);
        int ntri = ivp_ledge_get_n_triangles(l0);
        int clamped_seam_edges = 0;
        for (int ti = 0; ti < ntri; ++ti) {
            const ivp_compact_triangle_t *tri = &tris[ti];
            for (int e = 0; e < 3; ++e) {
                const ivp_compact_edge_t *ed = ivp_tri_get_edge(tri, e);
                const ivp_compact_edge_t *en = ivp_edge_get_next(ed);
                const ivp_compact_poly_point_t *p0 = &pts[ivp_edge_get_start_point_index(ed)];
                const ivp_compact_poly_point_t *p1 = &pts[ivp_edge_get_start_point_index(en)];
                if (fabs((double)p0->k[0] - 4.0) < 1e-3 && fabs((double)p1->k[0] - 4.0) < 1e-3 &&
                    fabs((double)p0->k[1] - 1.0) < 1e-3 && fabs((double)p1->k[1] - 1.0) < 1e-3) {
                    const ivp_edge_weld_t *ew = ivp_surman_get_edge_weld_for_edge(&sm.base, ed);
                    IVP_ASSERT_NOT_NULL(ew);
                    const float tilted_n[3] = { 0.70710678f, 0.70710678f, 0.0f };
                    float clamped_n[3] = { 0.0f, 0.0f, 0.0f };
                    if (ivp_edge_weld_clamp_edge_normal(ew, ed, tilted_n, clamped_n)) {
                        IVP_ASSERT_NEAR(clamped_n[0], 0.0, 1e-3);
                        IVP_ASSERT_NEAR(clamped_n[1], 1.0, 1e-3);
                        clamped_seam_edges++;
                    }
                }
            }
        }
        IVP_ASSERT_TRUE(clamped_seam_edges >= 1);

        ivp_terrain_tile_release(t0);
        ivp_terrain_tile_release(t1);
        ivp_surman_mutable_tiles_destroy(&sm);
    }

    /* 2. World terrain creation, queries, extreme AABB safety, and seamless high-speed slide */
    ivp_world_t *w = make_yup_world(16u);
    IVP_ASSERT_NOT_NULL(w);

    ivp_terrain_desc_t td;
    ivp_terrain_desc_init(&td);
    td.client_id = 1001u;
    td.tiles_x = 4u; td.tiles_y = 1u; td.tiles_z = 2u;
    td.tile_size[0] = 8.0f; td.tile_size[1] = 2.0f; td.tile_size[2] = 8.0f;
    td.material.friction = IVP_REAL(0.05);
    td.material.elasticity = IVP_REAL(0.0);

    ivp_result_t res = IVP_OK;
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &td, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_terrain_h_is_valid(th));
    IVP_ASSERT_EQ(ivp_world_terrain_count(w), 1u);

    ivp_body_h_t tbody = ivp_world_terrain_get_body(w, th);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(tbody));
    IVP_ASSERT_EQ(ivp_world_destroy_body(w, tbody), IVP_ERR_INVALID_STATE);

    for (uint32_t tx = 0u; tx < 4u; ++tx) {
        if (tx == 2u) continue;
        float org[3] = { (float)tx * 8.0f, 0.0f, 0.0f };
        ivp_terrain_tile_asset_t *tile = make_flat_voxel_tile(16, 4, 16, 2, 0.5, org, true);
        IVP_ASSERT_NOT_NULL(tile);
        IVP_ASSERT_EQ(ivp_terrain_tile_ledge_count(tile), 1u);
        IVP_ASSERT_NOT_NULL(ivp_terrain_tile_edge_weld(tile));
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, tx, 0u, 0u, tile, NULL), IVP_OK);
        ivp_terrain_tile_release(tile);
    }

    ivp_terrain_stats_t tstats;
    IVP_ASSERT_EQ(ivp_world_terrain_get_stats(w, th, &tstats), IVP_OK);
    IVP_ASSERT_EQ(tstats.populated_tiles, 3u);
    IVP_ASSERT_EQ(tstats.total_ledges, 3u);

    const ivp_time_t t0 = ivp_world_time(w);
    ivp_vec3r_t ro = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(5.0), IVP_REAL(4.0));
    ivp_vec3r_t rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    ivp_world_shapecast_hit_t hit;
    IVP_ASSERT_TRUE(ivp_world_raycast_at(w, t0, &ro, &rd, IVP_REAL(10.0), NULL, &hit));
    IVP_ASSERT_NEAR(hit.hit_point_ws.k[1], 1.0, 0.02);
    IVP_ASSERT_EQ(hit.client_id, 1001u);

    ivp_vec3r_t ro_empty = ivp_vec3r(IVP_REAL(20.0), IVP_REAL(5.0), IVP_REAL(4.0));
    IVP_ASSERT_FALSE(ivp_world_raycast_at(w, t0, &ro_empty, &rd, IVP_REAL(10.0), NULL, &hit));

    ivp_vec3r_t omin = ivp_vec3r(IVP_REAL(18.0), IVP_REAL(0.2), IVP_REAL(2.0));
    ivp_vec3r_t omax = ivp_vec3r(IVP_REAL(22.0), IVP_REAL(0.8), IVP_REAL(6.0));
    ivp_world_overlap_entry_t ov[4];
    IVP_ASSERT_EQ(ivp_world_overlap_aabb_at(w, t0, &omin, &omax, NULL, ov, 4u), 0u);

    ivp_vec3r_t pmin = ivp_vec3r(IVP_REAL(10.0), IVP_REAL(0.2), IVP_REAL(2.0));
    ivp_vec3r_t pmax = ivp_vec3r(IVP_REAL(12.0), IVP_REAL(1.2), IVP_REAL(6.0));
    IVP_ASSERT_EQ(ivp_world_overlap_aabb_at(w, t0, &pmin, &pmax, NULL, ov, 4u), 1u);

    ivp_query_shape_t sph = ivp_query_shape_sphere(IVP_REAL(0.4));
    ivp_transform_r_t spose;
    ivp_transform_identity(&spose);
    spose.pos = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(3.0), IVP_REAL(4.0));
    IVP_ASSERT_TRUE(ivp_world_shapecast_at(w, t0, &sph, &spose, &rd, IVP_REAL(5.0), NULL, &hit));
    IVP_ASSERT_NEAR(hit.distance, 1.6, 0.03);

    spose.pos = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(1.1), IVP_REAL(4.0));
    ivp_world_collide_shape_hit_t chits[8];
    IVP_ASSERT_TRUE(ivp_world_collide_shape_at(w, t0, &sph, &spose, NULL, chits, 8u) >= 1u);

    /* Slide a low-friction box across the cross-tile seam x = 8.0m at 8 m/s */
    ivp_shape_t *box_sh = make_box_shape(0.4, 0.4, 0.4);
    ivp_body_h_t slider = add_box(w, box_sh, 2001u, 6.0, 1.41, 4.0, 2.0, false, 0.02);
    ivp_vec3r_t v0 = ivp_vec3r(IVP_REAL(8.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_body_set_velocity(w, slider, &v0, NULL);
    double max_y = 0.0;
    for (int i = 0; i < 45; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_body_state_t st;
        ivp_world_body_get_state(w, slider, &st);
        if ((double)st.position.k[1] > max_y) max_y = (double)st.position.k[1];
    }
    ivp_world_body_state_t end_st;
    ivp_world_body_get_state(w, slider, &end_st);
    IVP_ASSERT_TRUE((double)end_st.position.k[0] > 9.5);
    IVP_ASSERT_TRUE(max_y < 1.50);

    /* Huge out-of-range AABB in update_region must not trigger float-to-int UB */
    {
        ivp_vec3r_t huge_min = ivp_vec3r((ivp_real_t)1.0e18, (ivp_real_t)1.0e18, (ivp_real_t)1.0e18);
        ivp_vec3r_t huge_max = ivp_vec3r((ivp_real_t)2.0e18, (ivp_real_t)2.0e18, (ivp_real_t)2.0e18);
        ivp_terrain_update_stats_t hst;
        IVP_ASSERT_EQ(ivp_world_terrain_update_region(
            w, th, &huge_min, &huge_max, null_tile_builder, NULL, &hst), IVP_OK);
        IVP_ASSERT_EQ(hst.tiles_updated, 0u);
    }

    /* Heightfield multi-tile build & raycast */
    ivp_terrain_desc_t htd;
    ivp_terrain_desc_init(&htd);
    htd.client_id = 1002u;
    htd.tiles_x = 2u; htd.tiles_y = 1u; htd.tiles_z = 1u;
    htd.origin_os[0] = 0.0f; htd.origin_os[1] = -2.0f; htd.origin_os[2] = 20.0f;
    htd.tile_size[0] = 8.0f; htd.tile_size[1] = 6.0f; htd.tile_size[2] = 8.0f;
    ivp_terrain_h_t hth = ivp_world_create_terrain(w, &htd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    float heights[9 * 9];
    for (int z = 0; z < 9; ++z) {
        for (int x = 0; x < 9; ++x) {
            heights[z * 9 + x] = 0.25f * (float)x;
        }
    }
    float horg[3] = { 0.0f, 0.0f, 20.0f };
    ivp_terrain_tile_asset_t *htile = ivp_terrain_tile_build_from_heightfield(
        heights, 9, 9, IVP_REAL(1.0), IVP_REAL(1.0), horg, IVP_REAL(1.0), true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_NOT_NULL(htile);
    IVP_ASSERT_NOT_NULL(ivp_terrain_tile_qbvh(htile));
    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, hth, 0u, 0u, 0u, htile, NULL), IVP_OK);
    ivp_terrain_tile_release(htile);

    ivp_vec3r_t hro = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(5.0), IVP_REAL(24.0));
    IVP_ASSERT_TRUE(ivp_world_raycast_at(w, ivp_world_time(w), &hro, &rd, IVP_REAL(10.0), NULL, &hit));
    IVP_ASSERT_NEAR(hit.hit_point_ws.k[1], 1.0, 0.05);

    IVP_ASSERT_EQ(ivp_world_destroy_terrain(w, th), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_destroy_terrain(w, hth), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_terrain_count(w), 0u);

    ivp_shape_release(box_sh);
    ivp_world_destroy(w);
}

IVP_TEST(surgical_invalidation_tower_isolation_and_tall_peak_wake)
{
    ivp_world_t *w = make_yup_world(16u);

    ivp_terrain_desc_t td;
    ivp_terrain_desc_init(&td);
    td.client_id = 2000u;
    td.tiles_x = 4u; td.tiles_y = 1u; td.tiles_z = 1u;
    td.tile_size[0] = 8.0f; td.tile_size[1] = 4.0f; td.tile_size[2] = 8.0f;
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &td, NULL);
    IVP_ASSERT_TRUE(ivp_terrain_h_is_valid(th));

    for (uint32_t tx = 0u; tx < 4u; ++tx) {
        float org[3] = { (float)tx * 8.0f, 0.0f, 0.0f };
        ivp_terrain_tile_asset_t *tile = make_flat_voxel_tile(16, 8, 16, 4, 0.5, org, true);
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, tx, 0u, 0u, tile, NULL), IVP_OK);
        ivp_terrain_tile_release(tile);
    }

    ivp_shape_t *box_sh = make_box_shape(0.5, 0.5, 0.5);
    ivp_body_h_t near_crate = add_box(w, box_sh, 10u, 4.0, 2.52, 4.0, 5.0, false, 0.7);
    ivp_body_h_t tower[3];
    for (int i = 0; i < 3; ++i) {
        tower[i] = add_box(w, box_sh, (uint64_t)(20 + i),
                           28.0, 2.52 + (double)i * 1.01, 4.0, 5.0, false, 0.7);
    }

    for (int step = 0; step < 300; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        if (!ivp_world_body_is_awake(w, near_crate) &&
            !ivp_world_body_is_awake(w, tower[0]) &&
            !ivp_world_body_is_awake(w, tower[1]) &&
            !ivp_world_body_is_awake(w, tower[2])) {
            break;
        }
    }
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, near_crate));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, tower[0]));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, tower[1]));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, tower[2]));

    ivp_world_body_state_t near_before, tower_before[3];
    ivp_world_body_get_state(w, near_crate, &near_before);
    for (int i = 0; i < 3; ++i) ivp_world_body_get_state(w, tower[i], &tower_before[i]);

    carve_ctx_t cctx = { 16, 8, 16, 0.5, 4.0f, 4.0f, 2.2f };
    ivp_vec3r_t dmin = ivp_vec3r(IVP_REAL(1.5), IVP_REAL(0.0), IVP_REAL(1.5));
    ivp_vec3r_t dmax = ivp_vec3r(IVP_REAL(6.5), IVP_REAL(2.5), IVP_REAL(6.5));
    ivp_terrain_update_stats_t ustats;
    IVP_ASSERT_EQ(ivp_world_terrain_update_region(
        w, th, &dmin, &dmax, carve_tile_builder, &cctx, &ustats), IVP_OK);
    IVP_ASSERT_EQ(ustats.tiles_updated, 1u);
    IVP_ASSERT_TRUE(ustats.woken_bodies >= 1u);
    IVP_ASSERT_TRUE(ivp_world_body_is_awake(w, near_crate));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, tower[0]));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, tower[1]));
    IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, tower[2]));

    for (int step = 0; step < 60; ++step) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);

    ivp_world_body_state_t near_after, tower_after[3];
    ivp_world_body_get_state(w, near_crate, &near_after);
    IVP_ASSERT_TRUE((double)near_after.position.k[1] < (double)near_before.position.k[1] - 1.0);
    for (int i = 0; i < 3; ++i) {
        ivp_world_body_get_state(w, tower[i], &tower_after[i]);
        IVP_ASSERT_FALSE(ivp_world_body_is_awake(w, tower[i]));
        IVP_ASSERT_EQ(memcmp(&tower_before[i], &tower_after[i], sizeof(ivp_world_body_state_t)), 0);
    }

    /* Out-of-cell sculpted heightfield peak (y = 7.0m on nominal tile_size[1] = 2.0m):
     * broadphase radius must expand and flattening the peak must invalidate & wake sleeper! */
    {
        ivp_terrain_desc_t ptd;
        ivp_terrain_desc_init(&ptd);
        ptd.client_id = 2100u;
        ptd.tiles_x = 1u; ptd.tiles_y = 1u; ptd.tiles_z = 1u;
        ptd.origin_os[0] = 0.0f; ptd.origin_os[1] = 0.0f; ptd.origin_os[2] = 20.0f;
        ptd.tile_size[0] = 8.0f; ptd.tile_size[1] = 2.0f; ptd.tile_size[2] = 8.0f;
        ivp_terrain_h_t pth = ivp_world_create_terrain(w, &ptd, NULL);
        IVP_ASSERT_TRUE(ivp_terrain_h_is_valid(pth));

        float hi[5 * 5], lo[5 * 5];
        for (int i = 0; i < 25; ++i) { hi[i] = 7.0f; lo[i] = 0.5f; }
        float porg[3] = { 0.0f, 0.0f, 20.0f };
        ivp_terrain_tile_asset_t *t_hi = ivp_terrain_tile_build_from_heightfield(
            hi, 5, 5, IVP_REAL(2.0), IVP_REAL(2.0), porg, IVP_REAL(1.0), true, NULL);
        ivp_terrain_tile_asset_t *t_lo = ivp_terrain_tile_build_from_heightfield(
            lo, 5, 5, IVP_REAL(2.0), IVP_REAL(2.0), porg, IVP_REAL(1.0), true, NULL);
        IVP_ASSERT_NOT_NULL(t_hi);
        IVP_ASSERT_NOT_NULL(t_lo);
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, pth, 0u, 0u, 0u, t_hi, NULL), IVP_OK);

        ivp_body_h_t peak_box = add_box(w, box_sh, 2101u, 4.0, 7.55, 24.0, 4.0, false, 0.8);
        for (int s = 0; s < 240; ++s) {
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            if (!ivp_world_body_is_awake(w, peak_box)) break;
        }
        ivp_world_body_state_t pb0;
        ivp_world_body_get_state(w, peak_box, &pb0);
        IVP_ASSERT_TRUE((double)pb0.position.k[1] > 7.2);

        ivp_terrain_update_stats_t pst;
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, pth, 0u, 0u, 0u, t_lo, &pst), IVP_OK);
        IVP_ASSERT_TRUE(pst.woken_bodies >= 1u);
        for (int s = 0; s < 90; ++s) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_body_state_t pb1;
        ivp_world_body_get_state(w, peak_box, &pb1);
        IVP_ASSERT_TRUE((double)pb1.position.k[1] < 2.5);

        ivp_terrain_tile_release(t_hi);
        ivp_terrain_tile_release(t_lo);
    }

    ivp_shape_release(box_sh);
    ivp_world_destroy(w);
}

IVP_TEST(terrain_cow_snapshot_mixed_world_and_threaded_restore)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_terrain_desc_t td;
    ivp_terrain_desc_init(&td);
    td.client_id = 3000u;
    td.tiles_x = 4u; td.tiles_y = 1u; td.tiles_z = 4u;
    td.tile_size[0] = 4.0f; td.tile_size[1] = 2.0f; td.tile_size[2] = 4.0f;
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &td, NULL);

    for (uint32_t tz = 0u; tz < 4u; ++tz) {
        for (uint32_t tx = 0u; tx < 4u; ++tx) {
            float org[3] = { (float)tx * 4.0f, 0.0f, (float)tz * 4.0f };
            ivp_terrain_tile_asset_t *tile = make_flat_voxel_tile(8, 4, 8, 2, 0.5, org, true);
            IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, tx, 0u, tz, tile, NULL), IVP_OK);
            ivp_terrain_tile_release(tile);
        }
    }

    ivp_shape_t *box_sh = make_box_shape(0.4, 0.4, 0.4);
    (void)add_box(w, box_sh, 31u, 2.0, 2.5, 2.0, 2.0, false, 0.6);
    (void)add_box(w, box_sh, 32u, 14.0, 2.5, 14.0, 2.0, false, 0.6);

#if IVP_ENABLE_SOFTBODY
    /* Also add a softbody to stress combined no_reloc_scratch across terrain + seam welds + soft + char */
    ivp_soft_mesh_t *cm = make_cloth_mesh_xz(3u, 3u, 0.5, 0.5);
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 33u;
    sd.mesh = cm;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(10.0), IVP_REAL(2.2), IVP_REAL(10.0));
    sd.self_collision = false;
    (void)ivp_world_create_softbody(w, &sd, NULL);
#endif

    for (int i = 0; i < 20; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);

    ivp_world_snapshot_t *snap_pre = ivp_world_capture(w, NULL);
    IVP_ASSERT_NOT_NULL(snap_pre);
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(w, snap_pre));
    const uint64_t hash_pre = ivp_world_state_hash(w);

    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0u, 0u, 0u, NULL, NULL), IVP_OK);
    ivp_world_snapshot_t *snap_post = ivp_world_capture_with_parent(w, snap_pre, NULL);
    IVP_ASSERT_NOT_NULL(snap_post);
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(w, snap_post));
    IVP_ASSERT_NE(ivp_world_state_hash(w), hash_pre);

    ivp_world_snapshot_stats_t sstats;
    ivp_world_snapshot_get_stats(snap_post, &sstats);
    IVP_ASSERT_TRUE(sstats.shared_pages * 2u >= sstats.total_pages);
    /* Verify retained_tile_assets is tracked separately from retained_shapes */
    IVP_ASSERT_EQ(sstats.retained_tile_assets, 15u);
#if IVP_ENABLE_SOFTBODY
    IVP_ASSERT_EQ(sstats.retained_shapes, 2u); /* 1 box shape + 1 cloth soft mesh */
#else
    IVP_ASSERT_EQ(sstats.retained_shapes, 1u);
#endif

    if (ivp_world_snapshot_is_portable(snap_pre)) {
        uint64_t h1 = 0u, h2 = 0u;
        IVP_ASSERT_TRUE(run_two_peer_restores(snap_pre, 30, &h1, &h2));
        IVP_ASSERT_TRUE(h1 != 0u && h1 == h2);

        IVP_ASSERT_EQ(ivp_world_restore(w, snap_pre), IVP_OK);
        for (int i = 0; i < 30; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_state_hash(w), h1);
    }

    ivp_world_snapshot_release(snap_post);
    ivp_world_snapshot_release(snap_pre);
#if IVP_ENABLE_SOFTBODY
    ivp_soft_mesh_release(cm);
#endif
    ivp_shape_release(box_sh);
    ivp_world_destroy(w);
}

#if IVP_ENABLE_SOFTBODY
IVP_TEST(cloth_on_thin_and_dense_heightfields)
{
    for (int thin = 0; thin <= 1; ++thin) {
        ivp_world_t *w = make_yup_world(16u);
        ivp_terrain_desc_t td;
        ivp_terrain_desc_init(&td);
        td.tiles_x = td.tiles_y = td.tiles_z = 1;
        td.tile_size[0] = td.tile_size[2] = 8;
        td.tile_size[1] = 2;
        ivp_terrain_h_t th = ivp_world_create_terrain(w, &td, NULL);
        float h[33 * 33], origin[3] = { 0 };
        const int dim = thin ? 5 : 33;
        for (int i = 0; i < dim * dim; ++i) h[i] = 1;
        const ivp_real_t spacing = IVP_REAL(8.0) / (ivp_real_t)(dim - 1);
        ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_build_from_heightfield(
            h, dim, dim, spacing, spacing, origin, thin ? 0 : 1, false, NULL);
        IVP_ASSERT_NOT_NULL(tile);
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0, 0, 0, tile, NULL), IVP_OK);
        ivp_soft_mesh_t *mesh = make_cloth_mesh_xz(3, 3, 2.5, 2.5);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.mesh = mesh;
        sd.world_from_mesh.pos = ivp_vec3r(4, IVP_REAL(1.6), 4);
        sd.material.thickness = IVP_REAL(0.05);
        sd.self_collision = false;
        ivp_soft_h_t sh = ivp_world_create_softbody(w, &sd, NULL);
        for (int i = 0; i < 60; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_softbody_stats_t stats;
        IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, sh, &stats), IVP_OK);
        IVP_ASSERT_NEAR(stats.center_of_mass_ws.k[1], 1.05, 0.05);
        ivp_soft_mesh_release(mesh);
        ivp_terrain_tile_release(tile);
        ivp_world_destroy(w);
    }
}

IVP_TEST(softbody_on_mutable_terrain_carve_and_over_512_ledges)
{
    /* Part A: Carve wake on mutable voxel terrain */
    {
        ivp_world_t *w = make_yup_world(16u);
        ivp_terrain_desc_t td;
        ivp_terrain_desc_init(&td);
        td.client_id = 4000u;
        td.tiles_x = 2u; td.tiles_y = 1u; td.tiles_z = 1u;
        td.tile_size[0] = 6.0f; td.tile_size[1] = 2.0f; td.tile_size[2] = 6.0f;
        ivp_terrain_h_t th = ivp_world_create_terrain(w, &td, NULL);

        float org0[3] = { 0.0f, 0.0f, 0.0f };
        ivp_terrain_tile_asset_t *tile0 = make_flat_voxel_tile(12, 4, 12, 2, 0.5, org0, true);
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0u, 0u, 0u, tile0, NULL), IVP_OK);
        ivp_terrain_tile_release(tile0);

        ivp_soft_mesh_t *cloth_mesh = make_cloth_mesh_xz(4u, 4u, 0.4, 0.4);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.client_id = 4001u;
        sd.mesh = cloth_mesh;
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(1.5), IVP_REAL(3.0));
        sd.material.thickness = IVP_REAL(0.05);
        sd.self_collision = false;

        ivp_soft_h_t sh = ivp_world_create_softbody(w, &sd, NULL);
        IVP_ASSERT_TRUE(ivp_soft_h_is_valid(sh));

        for (int i = 0; i < 80; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_softbody_stats_t st_rest;
        IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, sh, &st_rest), IVP_OK);
        IVP_ASSERT_TRUE((double)st_rest.center_of_mass_ws.k[1] > 0.90 &&
                        (double)st_rest.center_of_mass_ws.k[1] < 1.35);

        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0u, 0u, 0u, NULL, NULL), IVP_OK);
        for (int i = 0; i < 60; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_softbody_stats_t st_drop;
        IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, sh, &st_drop), IVP_OK);
        IVP_ASSERT_TRUE((double)st_drop.center_of_mass_ws.k[1] < 0.0);

        ivp_soft_mesh_release(cloth_mesh);
        ivp_world_destroy(w);
    }

    /* Part B: Large mutable terrain (> 512 ledges total: 2x1x2 tiles x 512 ledges = 2048 ledges).
     * Softbody dropped onto tile (1, 0, 1) must be supported via QBVH AABB query, never truncated! */
    {
        ivp_world_t *w = make_yup_world(16u);
        ivp_terrain_desc_t td;
        ivp_terrain_desc_init(&td);
        td.client_id = 4100u;
        td.tiles_x = 2u; td.tiles_y = 1u; td.tiles_z = 2u;
        td.origin_os[0] = 0.0f; td.origin_os[1] = -1.0f; td.origin_os[2] = 0.0f;
        td.tile_size[0] = 8.0f; td.tile_size[1] = 3.0f; td.tile_size[2] = 8.0f;
        ivp_terrain_h_t th = ivp_world_create_terrain(w, &td, NULL);

        float flat_h[17 * 17];
        for (int i = 0; i < 17 * 17; ++i) flat_h[i] = 1.0f;
        for (uint32_t tz = 0u; tz < 2u; ++tz) {
            for (uint32_t tx = 0u; tx < 2u; ++tx) {
                float org[3] = { (float)tx * 8.0f, 0.0f, (float)tz * 8.0f };
                ivp_terrain_tile_asset_t *ht = ivp_terrain_tile_build_from_heightfield(
                    flat_h, 17, 17, IVP_REAL(0.5), IVP_REAL(0.5), org, IVP_REAL(1.0), false, NULL);
                IVP_ASSERT_NOT_NULL(ht);
                IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, tx, 0u, tz, ht, NULL), IVP_OK);
                ivp_terrain_tile_release(ht);
            }
        }
        ivp_terrain_stats_t ts;
        IVP_ASSERT_EQ(ivp_world_terrain_get_stats(w, th, &ts), IVP_OK);
        IVP_ASSERT_TRUE(ts.total_ledges >= 2048u);

        ivp_soft_mesh_t *cm = make_cloth_mesh_xz(3u, 3u, 0.5, 0.5);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.client_id = 4101u;
        sd.mesh = cm;
        /* Tile (1, 0, 1) spans X in [8, 16], Z in [8, 16], top surface at Y = 1.0m */
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(12.0), IVP_REAL(1.6), IVP_REAL(12.0));
        sd.material.thickness = IVP_REAL(0.05);
        sd.self_collision = false;
        ivp_soft_h_t sh = ivp_world_create_softbody(w, &sd, NULL);

        for (int i = 0; i < 80; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_softbody_stats_t sstat;
        IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, sh, &sstat), IVP_OK);
        IVP_ASSERT_TRUE((double)sstat.center_of_mass_ws.k[1] > 0.90 &&
                        (double)sstat.center_of_mass_ws.k[1] < 1.35);

        ivp_soft_mesh_release(cm);
        ivp_world_destroy(w);
    }
}
#endif /* IVP_ENABLE_SOFTBODY */

#endif /* IVP_ENABLE_TERRAIN */

IVP_TEST(m2_feature_toggle_sanity)
{
    ivp_world_t *w = make_yup_world(4u);
    IVP_ASSERT_NOT_NULL(w);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_destroy(w);
}

int main(void)
{
    IVP_REGISTER(m2_feature_toggle_sanity);
#if IVP_ENABLE_TERRAIN
    IVP_REGISTER(terrain_seam_failure_preserves_both_tiles);
    IVP_REGISTER(rotated_region_excludes_bounding_box_corners);
    IVP_REGISTER(sloped_heightfield_has_uniform_vertical_thickness);
    IVP_REGISTER(terrain_builder_can_grow_body_table);
    IVP_REGISTER(terrain_long_sweep_preserves_nearest_hit);
    IVP_REGISTER(voxel_heightfield_queries_and_cross_tile_seam_welding);
    IVP_REGISTER(surgical_invalidation_tower_isolation_and_tall_peak_wake);
    IVP_REGISTER(terrain_cow_snapshot_mixed_world_and_threaded_restore);
#if IVP_ENABLE_SOFTBODY
    IVP_REGISTER(rotated_tile_only_wakes_overlapping_cloth);
    IVP_REGISTER(cloth_on_thin_and_dense_heightfields);
    IVP_REGISTER(softbody_on_mutable_terrain_carve_and_over_512_ledges);
#endif
#endif
    IVP_RUN_ALL();
}
