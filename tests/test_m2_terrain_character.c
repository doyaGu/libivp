/* test_m2_terrain_character.c -- Comprehensive Milestone 2 verification suite:
 *   Domain 2: Incremental Chunked Mutable Voxel & Heightfield Terrain,
 *             4-Way SIMD Tile QBVH, Cross-Tile Voronoi Seam Welding, Surgical
 *             Local Invalidation (distant resting towers bit-for-bit untouched),
 *             Out-of-Cell Peak Broadphase Expansion & Calm Wake, CoW Snapshot
 *             Page Sharing & Cross-World Portable Restore, and >512-Ledge
 *             Softbody-Terrain Coupling.
 *   Domain 3: Up-Vector-Agnostic KCC Character Controller inside Priority-460
 *             Interleaved Substep Bus (Auto-Step Up/Down + Settle-Miss Rejection,
 *             3-Plane Corner Clip, Slope Limit & Steep-Slope Slide, Arbitrary
 *             Gravity Up-Vector + Continuous Pole Crossing + Zero-G Safety,
 *             Moving/Rotating Platform Following, Synchronous Rigid Push &
 *             Seesaw Weight, Live Substep Softbody Bridge Coupling, Opposing-Wall
 *             Crush & Stale-Impact Clearing + Atomic Filter-Preserving Ragdoll
 *             Handoff, AT Spatial Queries against KCC + KCC-vs-KCC Collision,
 *             Read-Only AT Interpolation & Portable CoW Determinism).
 */
#include "ivp_test.h"

#include <ivp/builder/ivp_build_surface.h>
#if IVP_ENABLE_TERRAIN
#include <ivp/builder/ivp_build_terrain_tile.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_surman_mutable_tiles.h>
#include "geometry/ivp_surman_mutable_tiles_internal.h"
#endif
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_world.h>
#if IVP_ENABLE_SOFTBODY
#include <ivp/softbody/ivp_softbody.h>
#endif
#if IVP_ENABLE_CHARACTER
#include <ivp/controllers/ivp_character.h>
#include <ivp/math/ivp_fast_math.h>
#include "controllers/ivp_character_internal.h"
#include "dynamics/ivp_env_pipeline.h"
#endif

#include <float.h>
#include "dynamics/ivp_world_arena.h"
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

#if IVP_ENABLE_TERRAIN || IVP_ENABLE_CHARACTER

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

#endif /* IVP_ENABLE_TERRAIN || IVP_ENABLE_CHARACTER */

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

static ivp_terrain_tile_asset_t *record_empty_tile(uint32_t x, uint32_t y, uint32_t z,
                                                    const float lo[3], const float hi[3], void *ctx)
{
    (void)y; (void)z; (void)lo; (void)hi;
    *(unsigned *)ctx |= 1u << x;
    return NULL;
}

/* A body in flight has watched the terrain only as far as its last scan
 * reached. A tile placed inside that range must become known to it. */
IVP_TEST(terrain_tile_placed_under_falling_body_catches_it)
{
    static const double k_speeds[4] = { 2.0, 8.0, 16.0, 32.0 };
    const float origin[3] = { 0.0f, 0.0f, 0.0f };
    ivp_result_t rc = IVP_ERR_INVALID_STATE;
    ivp_terrain_tile_asset_t *tile =
        make_flat_voxel_tile(16, 2, 16, 2, 1.0, origin, true);
    ivp_shape_t *shape = make_box_shape(0.25, 0.25, 0.25);
    IVP_ASSERT_TRUE(tile != NULL && shape != NULL);
    int edits = 0;
    for (int s = 0; s < 4; ++s) {
        for (int g = 0; g < 12; ++g) {
            const double wanted_gap = 0.1 + 0.25 * g;
            ivp_world_t *world = make_yup_world(8u);
            ivp_terrain_desc_t td;
            ivp_terrain_desc_init(&td);
            td.tile_size[1] = 2.0f;
            const ivp_terrain_h_t terrain = ivp_world_create_terrain(world, &td, &rc);
            IVP_ASSERT_EQ(rc, IVP_OK);
            /* the slab fills y in [0, 2]: its top is at y = 2 */
            const ivp_body_h_t body = add_box(world, shape, 1u, 8.3, 8.0, 8.1, 5.0, false, 0.7);
            const ivp_vec3r_t v = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)-k_speeds[s], IVP_REAL(0.0));
            IVP_ASSERT_EQ(ivp_world_body_set_velocity(world, body, &v, NULL), IVP_OK);

            /* Edit once the next step would leave less than the wanted gap; the
             * step already under way must not end inside the tile. */
            ivp_world_body_state_t st;
            double gap = 0.0, travel = 0.0;
            for (int i = 0; i < 400; ++i) {
                IVP_ASSERT_EQ(ivp_world_body_get_state(world, body, &st), IVP_OK);
                gap = (double)st.position.k[1] - 0.25 - 2.0;
                travel = -(double)st.linear_velocity.k[1] / 60.0;
                if (gap - 2.0 * travel < wanted_gap) break;
                ivp_world_step_psi(world);
            }
            IVP_ASSERT_TRUE(gap > travel + 0.02);
            IVP_ASSERT_EQ(ivp_world_terrain_set_tile(world, terrain, 0u, 0u, 0u, tile, NULL), IVP_OK);
            edits++;
            double lowest = 1.0e9;
            for (int i = 0; i < 150; ++i) {
                ivp_world_step_psi(world);
                IVP_ASSERT_EQ(ivp_world_body_get_state(world, body, &st), IVP_OK);
                if ((double)st.position.k[1] < lowest) lowest = (double)st.position.k[1];
            }
            IVP_ASSERT_TRUE(lowest > 2.0);
            ivp_world_destroy(world);
        }
    }
    IVP_ASSERT_EQ(edits, 48);
    ivp_shape_release(shape);
    ivp_terrain_tile_release(tile);
}

/* The step under way when the tile is set was planned without it. */
IVP_TEST(terrain_tile_placed_within_the_step_catches_body)
{
    static const double k_speeds[4] = { 4.0, 8.0, 16.0, 60.0 };
    const float origin[3] = { 0.0f, 0.0f, 0.0f };
    ivp_result_t rc = IVP_ERR_INVALID_STATE;
    ivp_shape_t *shape = make_box_shape(0.125, 0.125, 0.125);
    IVP_ASSERT_TRUE(shape != NULL);
    for (int thin = 0; thin < 2; ++thin) {
        const double voxel = thin ? 0.0625 : 1.0, top = 2.0 * voxel;
        ivp_terrain_tile_asset_t *tile =
            make_flat_voxel_tile(16, 2, 16, 2, voxel, origin, true);
        IVP_ASSERT_TRUE(tile != NULL);
        for (int s = 0; s < 4; ++s) {
            for (int g = 1; g < 10; ++g) {
                ivp_world_t *world = make_yup_world(8u);
                ivp_terrain_desc_t td;
                ivp_terrain_desc_init(&td);
                td.tile_size[1] = 2.0f;
                const ivp_terrain_h_t terrain = ivp_world_create_terrain(world, &td, &rc);
                IVP_ASSERT_EQ(rc, IVP_OK);
                const double travel = k_speeds[s] / 60.0;
                /* After three steps this part of the next one is left. */
                const double gap = travel * 0.1 * g;
                const ivp_body_h_t body = add_box(world, shape, 1u, 0.53, top + 0.125 + gap + 3.0 * travel,
                                                  0.47, 5.0, false, 0.7);
                const ivp_vec3r_t v = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)-k_speeds[s], IVP_REAL(0.0));
                IVP_ASSERT_EQ(ivp_world_body_set_velocity(world, body, &v, NULL), IVP_OK);
                ivp_world_body_state_t st;
                double left = 0.0;
                for (int i = 0; i < 8; ++i) {
                    IVP_ASSERT_EQ(ivp_world_body_get_state(world, body, &st), IVP_OK);
                    left = (double)st.position.k[1] - 0.125 - top;
                    if (left < -(double)st.linear_velocity.k[1] / 60.0) break;
                    ivp_world_step_psi(world);
                }
                IVP_ASSERT_TRUE(left < -(double)st.linear_velocity.k[1] / 60.0);
                if (left > 0.002) {
                    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(world, terrain, 0u, 0u, 0u, tile, NULL), IVP_OK);
                    ivp_world_body_state_t after;
                    IVP_ASSERT_EQ(ivp_world_body_get_state(world, body, &after), IVP_OK);
                    IVP_ASSERT_EQ(after.position.k[1], st.position.k[1]);
                    IVP_ASSERT_EQ(after.linear_velocity.k[1], st.linear_velocity.k[1]);
                    /* Not longer: a fast box bounces off the narrow tile. */
                    double lowest = 1.0e9;
                    for (int i = 0; i < 12; ++i) {
                        ivp_world_step_psi(world);
                        IVP_ASSERT_EQ(ivp_world_body_get_state(world, body, &st), IVP_OK);
                        if ((double)st.position.k[1] < lowest) lowest = (double)st.position.k[1];
                    }
                    IVP_ASSERT_TRUE(lowest > top);
                }
                ivp_world_destroy(world);
            }
        }
        ivp_terrain_tile_release(tile);
    }
    ivp_shape_release(shape);
}

/* Surface sizes from 8 MB on do not fit the 24-bit header field. */
IVP_TEST(terrain_tile_larger_than_size_field_is_replaced_cleanly)
{
    static const int32_t k_samples[2] = { 140, 181 }; /* about 11 MB and 19 MB */
    for (int pass = 0; pass < 2; ++pass) {
        const int32_t n = k_samples[pass];
        const double cell = 90.0 / (double)(n - 1);
        ivp_result_t rc = IVP_ERR_INVALID_STATE;
        ivp_world_t *world = make_yup_world(64u);
        ivp_terrain_desc_t td;
        ivp_terrain_desc_init(&td);
        td.tile_size[0] = td.tile_size[2] = 90.0f;
        td.tile_size[1] = 4.0f;
        td.origin_os[1] = -2.0f;
        const ivp_terrain_h_t terrain = ivp_world_create_terrain(world, &td, &rc);
        IVP_ASSERT_EQ(rc, IVP_OK);

        float *heights = (float *)calloc((size_t)n * (size_t)n, sizeof(float));
        IVP_ASSERT_TRUE(heights != NULL);
        const float origin[3] = { 0.0f, 0.0f, 0.0f };
        ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_build_from_heightfield(
            heights, n, n, (ivp_real_t)cell, (ivp_real_t)cell, origin, IVP_REAL(-1.0), false, &rc);
        free(heights);
        IVP_ASSERT_EQ(rc, IVP_OK);
        IVP_ASSERT_TRUE(tile != NULL);

        /* Every ledge belongs to the tile, also those past the wrapped size. */
        const ivp_compact_ledgetree_node_t *node =
            ivp_surface_get_ledgetree_root(ivp_terrain_tile_surface(tile));
        while (!ivp_ledgetree_is_terminal(node)) node = ivp_ledgetree_right_son(node);
        const ivp_compact_ledge_t *last = ivp_ledgetree_get_compact_ledge(node);
        IVP_ASSERT_TRUE(ivp_terrain_tile_owns_edge(
            tile, &ivp_ledge_get_first_triangle(last)->edges[0]));
        IVP_ASSERT_TRUE(ivp_terrain_tile_memory_bytes(tile) > (pass ? 1u << 24 : 1u << 23));

        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(world, terrain, 0u, 0u, 0u, tile, NULL), IVP_OK);
        ivp_terrain_tile_release(tile);

        ivp_shape_t *shape = make_box_shape(0.25, 0.25, 0.25);
        ivp_body_h_t boxes[9];
        for (int i = 0; i < 9; ++i) {
            boxes[i] = add_box(world, shape, (uint64_t)(1 + i), 10.2 + 30.0 * (i % 3), 0.27,
                               10.1 + 30.0 * (i / 3), 5.0, false, 0.7);
        }
        for (int i = 0; i < 30; ++i) ivp_world_step_psi(world);

        /* The world held the last reference: nothing may point into the tile now. */
        ivp_terrain_update_stats_t stats;
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(world, terrain, 0u, 0u, 0u, NULL, &stats), IVP_OK);
        for (int i = 0; i < 60; ++i) ivp_world_step_psi(world);
        for (int i = 0; i < 9; ++i) {
            ivp_world_body_state_t st;
            IVP_ASSERT_EQ(ivp_world_body_get_state(world, boxes[i], &st), IVP_OK);
            IVP_ASSERT_TRUE((double)st.position.k[1] < -2.0);
        }
        ivp_world_destroy(world);
        ivp_shape_release(shape);
    }
}

IVP_TEST(terrain_region_distinguishes_boundary_from_one_ulp_overlap)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_terrain_desc_t d;
    ivp_terrain_desc_init(&d);
    d.tiles_x = 2;
    d.tiles_y = d.tiles_z = 1;
    d.tile_size[0] = d.tile_size[1] = d.tile_size[2] = 1;
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &d, NULL);
    const ivp_vec3r_t lo = ivp_vec3r(IVP_REAL(0.99), IVP_REAL(0.1), IVP_REAL(0.1));
    ivp_vec3r_t hi = ivp_vec3r(1, IVP_REAL(0.9), IVP_REAL(0.9));
    unsigned visited = 0;
    IVP_ASSERT_EQ(ivp_world_terrain_update_region(w, th, &lo, &hi, record_empty_tile,
                                                  &visited, NULL), IVP_OK);
    IVP_ASSERT_EQ(visited, 1u);
    visited = 0;
    hi.k[0] = (ivp_real_t)(sizeof(ivp_real_t) == sizeof(float)
                          ? nextafterf(1.0f, 2.0f) : nextafter(1.0, 2.0));
    IVP_ASSERT_EQ(ivp_world_terrain_update_region(w, th, &lo, &hi, record_empty_tile,
                                                  &visited, NULL), IVP_OK);
    IVP_ASSERT_EQ(visited, 3u);
    ivp_world_destroy(w);
}

IVP_TEST(terrain_weld_finds_geometry_far_outside_owning_cell)
{
    ivp_surman_mutable_tiles_desc_t md;
    ivp_surman_mutable_tiles_desc_init(&md);
    md.tiles_x = 8;
    md.tiles_y = md.tiles_z = 1;
    md.tile_size[0] = md.tile_size[1] = md.tile_size[2] = 1;
    ivp_surman_mutable_tiles_t sm;
    IVP_ASSERT_EQ(ivp_surman_mutable_tiles_init(&sm, &md, NULL), IVP_OK);
    const float origin[3] = {6, 0, 0};
    ivp_terrain_tile_asset_t *tile = make_flat_voxel_tile(2, 2, 2, 1, 0.5, origin, true);
    IVP_ASSERT_NOT_NULL(tile);
    IVP_ASSERT_EQ(ivp_surman_mutable_tiles_set_tile(&sm, 0, 0, 0, tile), IVP_OK);
    const ivp_compact_ledge_t *ledge = ivp_surface_get_single_convex(ivp_terrain_tile_surface(tile));
    IVP_ASSERT_NOT_NULL(ledge);
    const ivp_compact_edge_t *edge = ivp_tri_get_edge(ivp_ledge_get_first_triangle(ledge), 0);
    IVP_ASSERT_NOT_NULL(ivp_terrain_tile_edge_weld(tile));
    IVP_ASSERT_TRUE(ivp_surman_get_edge_weld_for_edge(&sm.base, edge) == ivp_terrain_tile_edge_weld(tile));
    ivp_terrain_tile_release(tile);
    ivp_surman_mutable_tiles_destroy(&sm);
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
        h, 2, 2, 1, 1, origin, IVP_REAL(-0.1), false, NULL);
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

/* The heights are where bodies rest, whichever way gravity points. */
IVP_TEST(heightfield_thickness_goes_into_the_ground)
{
    ivp_shape_t *box = make_box_shape(0.25, 0.25, 0.25);
    for (int up = 0; up < 2; ++up) {
        for (int thick = 0; thick < 2; ++thick) {
            const double down = up ? -1.0 : 1.0;
            ivp_world_config_t cfg;
            ivp_world_config_init(&cfg);
            IVP_ASSERT_TRUE(cfg.gravity.k[1] > 0);
            cfg.gravity.k[1] *= (ivp_real_t)down;
            ivp_world_t *w = ivp_world_create(&cfg, NULL);
            ivp_terrain_desc_t d;
            ivp_terrain_desc_init(&d);
            d.tile_size[0] = d.tile_size[2] = 4;
            d.tile_size[1] = 4;
            d.origin_os[1] = -2;
            const ivp_terrain_h_t th = ivp_world_create_terrain(w, &d, NULL);
            const float h[25] = { 0 }, origin[3] = { 0 };
            ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_build_from_heightfield(
                h, 5, 5, 1, 1, origin, (ivp_real_t)(thick * down), true, NULL);
            IVP_ASSERT_NOT_NULL(tile);
            IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0, 0, 0, tile, NULL), IVP_OK);
            ivp_terrain_tile_release(tile);
            const ivp_body_h_t b = add_box(w, box, 1u, 2.1, -1.5 * down, 1.9, 5.0, false, 0.6);
            for (int i = 0; i < 120; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            ivp_world_body_state_t st;
            IVP_ASSERT_EQ(ivp_world_body_get_state(w, b, &st), IVP_OK);
            IVP_ASSERT_NEAR(st.position.k[1], -0.265 * down, 0.02);
            ivp_world_destroy(w);
        }
    }
    ivp_shape_release(box);
}

#ifndef IVP_DEBUG_BUILD
static void fill_arena(ivp_world_t *w)
{
    /* The arena is the first member of the world. */
    ivp_world_arena_t *arena;
    memcpy(&arena, w, sizeof(arena));
    const ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(arena, w);
    for (size_t size = 65536u; size >= 16u; size /= 2u) {
        while (ivp_world_arena_try_alloc(size)) {}
    }
    ivp_world_arena_tls_leave(scope);
}

static ivp_terrain_tile_asset_t *retained_tile_builder(
    uint32_t tx, uint32_t ty, uint32_t tz, const float lo[3], const float hi[3], void *tile)
{
    (void)tx; (void)ty; (void)tz; (void)lo; (void)hi;
    return ivp_terrain_tile_retain((ivp_terrain_tile_asset_t *)tile);
}

/* An edit that lost contacts to a full arena says so. With IVP_EDIT_LOCALITY
 * the edit leaves the new contacts to the next steps, and those say so. */
IVP_TEST(terrain_edit_reports_a_full_arena)
{
    ivp_shape_t *box = make_box_shape(0.25, 0.25, 0.25);
    const float origin[3] = { 0 };
    ivp_terrain_tile_asset_t *tile = make_flat_voxel_tile(16, 1, 16, 1, 1, origin, true);
    for (int region = 0; region < 2; ++region) {
        ivp_world_t *w = make_yup_world(1u);
        ivp_terrain_desc_t d;
        ivp_terrain_desc_init(&d);
        d.tile_size[0] = d.tile_size[2] = 16;
        d.tile_size[1] = 2;
        const ivp_terrain_h_t th = ivp_world_create_terrain(w, &d, NULL);
        for (int i = 0; i < 30; ++i) {
            add_box(w, box, 1u + (uint64_t)i, 1.0 + 2.0 * (i % 6), 1.27, 1.0 + 2.0 * (i / 6),
                    1.0, false, 0.6);
        }
        /* Nothing is under the boxes yet: the edit frees no old contacts
         * whose memory would do for the new ones. */
        for (int i = 0; i < 2; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        const size_t before = ivp_world_allocation_failures(w);
        const ivp_vec3r_t lo = ivp_vec3r(1, 0, 1), hi = ivp_vec3r(15, 1, 15);
        fill_arena(w);
        ivp_result_t rc = region
            ? ivp_world_terrain_update_region(w, th, &lo, &hi, retained_tile_builder, tile, NULL)
            : ivp_world_terrain_set_tile(w, th, 0, 0, 0, tile, NULL);
#if IVP_EDIT_LOCALITY
        for (int i = 0; i < 30 && ivp_world_allocation_failures(w) == before; ++i) {
            IVP_ASSERT_EQ(rc, IVP_OK);
            rc = ivp_world_step_psi(w);
        }
#endif
        IVP_ASSERT_TRUE(ivp_world_allocation_failures(w) > before);
        IVP_ASSERT_EQ(rc, IVP_ERR_OUT_OF_MEMORY);
        IVP_ASSERT_TRUE(ivp_world_terrain_get_tile(w, th, 0, 0, 0) == tile);
        ivp_world_destroy(w);
    }
    ivp_terrain_tile_release(tile);
    ivp_shape_release(box);
}
#endif

typedef struct grow_builder_ctx {
    ivp_world_t *world;
    ivp_shape_t *box;
    ivp_body_h_t added;
    ivp_terrain_h_t terrain;
    ivp_result_t nested_edit, nested_destroy, unfreeze, velocity, beam, collision;
    ivp_result_t phantom, step_psi, step_dtime, edit_added;
} grow_builder_ctx_t;

static ivp_terrain_tile_asset_t *grow_body_table_builder(
    uint32_t tx, uint32_t ty, uint32_t tz, const float lo[3], const float hi[3], void *opaque)
{
    (void)tx; (void)ty; (void)tz; (void)hi;
    grow_builder_ctx_t *ctx = opaque;
    ctx->nested_edit = ivp_world_terrain_set_tile(ctx->world, ctx->terrain, 0, 0, 0, NULL, NULL);
    ctx->nested_destroy = ivp_world_destroy_terrain(ctx->world, ctx->terrain);
    ctx->added = add_box(ctx->world, ctx->box, 3, 50, 0, 0, 1, true, 0.5);
    ctx->edit_added = ivp_world_body_set_listen_collisions(ctx->world, ctx->added, true);
    const ivp_body_h_t body = ivp_world_terrain_get_body(ctx->world, ctx->terrain);
    const ivp_vec3r_t v = ivp_vec3r(5, 0, 0);
    const ivp_quatr_t q = ivp_quatr_make(0, 0, 0, 1);
    ctx->unfreeze = ivp_world_body_set_unmovable(ctx->world, body, false);
    ctx->velocity = ivp_world_body_set_velocity(ctx->world, body, &v, NULL);
    ctx->beam = ivp_world_body_beam(ctx->world, body, &v, &q, false);
    ctx->collision = ivp_world_body_set_collision_enabled(ctx->world, body, false);
    ivp_liquid_desc_t liquid;
    ivp_liquid_desc_init(&liquid, 0, 1);
    liquid.phantom_body = body;
    (void)ivp_world_create_liquid(ctx->world, &liquid, &ctx->phantom);
    ctx->step_psi = ivp_world_step_psi(ctx->world);
    ctx->step_dtime = ivp_world_step_dtime(ctx->world, IVP_REAL(0.02));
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
    const ivp_body_h_t body = ivp_world_terrain_get_body(w, th);
    ivp_world_body_state_t before, after;
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, body, &before), IVP_OK);
    grow_builder_ctx_t ctx = { .world = w, .box = box, .terrain = th };
    const ivp_vec3r_t lo = ivp_vec3r(0, 0, 0), hi = ivp_vec3r(2, 2, 2);
    ivp_terrain_update_stats_t stats;
    IVP_ASSERT_EQ(ivp_world_terrain_update_region(w, th, &lo, &hi, grow_body_table_builder,
                                                  &ctx, &stats), IVP_OK);
    IVP_ASSERT_EQ(ctx.nested_edit, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ctx.nested_destroy, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ctx.unfreeze, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ctx.velocity, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ctx.beam, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ctx.collision, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ctx.phantom, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_FALSE(ivp_world_body_is_phantom(w, body));
    IVP_ASSERT_EQ(ctx.step_psi, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ctx.step_dtime, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ivp_world_psi_count(w), 0u);
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, body, &after), IVP_OK);
    IVP_ASSERT_TRUE(after.unmovable);
    for (int k = 0; k < 3; ++k) {
        IVP_ASSERT_EQ(after.position.k[k], before.position.k[k]);
        IVP_ASSERT_EQ(after.linear_velocity.k[k], before.linear_velocity.k[k]);
    }
    IVP_ASSERT_EQ(ctx.edit_added, IVP_OK);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ctx.added));
    IVP_ASSERT_EQ(stats.woken_bodies, 1u);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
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
        h, 321, 2, 1, 1, origin, -1, false, NULL);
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

/* Welded sheets are smooth from both sides: a box that slides without friction neither
 * hops nor slows down, whichever way gravity points. */
IVP_TEST(thin_heightfields_are_welded_on_both_sides)
{
    enum { TX = 6, N = 9 };
    for (int c = 0; c < 8; ++c) {
        const double up = (c & 1) ? 1.0 : -1.0, speed = 3.0 + 2.0 * (c >> 1);
        ivp_world_config_t cfg;
        ivp_world_config_init(&cfg);
        cfg.gravity = ivp_vec3r(0, (ivp_real_t)(-9.81 * up), 0);
        cfg.arena_capacity = (size_t)16u << 20;
        ivp_world_t *w = ivp_world_create(&cfg, NULL);
        ivp_result_t rc = IVP_OK;
        ivp_terrain_desc_t td;
        ivp_terrain_desc_init(&td);
        td.client_id = 1;
        td.tiles_x = TX;
        td.tiles_z = 2;
        td.tile_size[0] = td.tile_size[1] = td.tile_size[2] = 4.0f;
        td.origin_os[2] = -4.0f;
        td.material.friction = td.material.elasticity = 0;
        const ivp_terrain_h_t terrain = ivp_world_create_terrain(w, &td, &rc);
        IVP_ASSERT_EQ(rc, IVP_OK);
        for (int t = 0; t < 2 * TX; ++t) {
            static const float k_flat[N * N];
            const float origin[3] = { 4.0f * (float)(t % TX), 0.0f, 4.0f * (float)(t / TX - 1) };
            ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_build_from_heightfield(
                k_flat, N, N, IVP_REAL(0.5), IVP_REAL(0.5), origin, 0, true, &rc);
            IVP_ASSERT_NOT_NULL(tile);
            IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, terrain, (uint32_t)(t % TX), 0, (uint32_t)(t / TX), tile, NULL), IVP_OK);
            ivp_terrain_tile_release(tile);
        }
        ivp_shape_t *shape = make_box_shape(0.9, 0.4, 0.9);
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.client_id = 2;
        bd.shape = shape;
        bd.mass = 10;
        bd.material.friction = bd.material.elasticity = 0;
        bd.speed_damp_factor = 0;
        bd.position = ivp_vec3r(IVP_REAL(1.5), (ivp_real_t)(0.42 * up), IVP_REAL(0.13));
        const ivp_body_h_t body = ivp_world_create_body(w, &bd, &rc);
        for (int i = 0; i < 20; ++i) ivp_world_step_psi(w);
        ivp_vec3r_t v = ivp_vec3r((ivp_real_t)speed, 0, IVP_REAL(0.1));
        ivp_vec3f_t spin = ivp_vec3f(0, 0, 0);
        IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, body, &v, &spin), IVP_OK);
        for (int i = 0; i < (int)(66.0 * 20.0 / speed); ++i) {
            ivp_world_step_psi(w);
            IVP_ASSERT_EQ(ivp_world_body_get_velocity(w, body, &v, &spin), IVP_OK);
            IVP_ASSERT_TRUE((double)v.k[1] * up < 0.4);
            IVP_ASSERT_NEAR(v.k[0], speed, 0.05);
            IVP_ASSERT_NEAR(v.k[2], 0.1, 0.05);
        }
        ivp_world_destroy(w);
        ivp_shape_release(shape);
    }
}

/* Cells that floats cannot tell apart, or hold, are an error. */
IVP_TEST(terrain_builders_reject_grids_beyond_float)
{
    const uint8_t solid[8] = { 1, 0, 0, 1, 0, 1, 1, 0 };
    const float flat[9] = { 0 };
    const float far_off[3] = { 1.0e7f, 0.0f, 0.0f }, zero[3] = { 0.0f, 0.0f, 0.0f };
    static const double k_size[3] = { 3.0e38, 0.1, 0.5 };
    for (int i = 0; i < 3; ++i) {
        const float *origin = i == 1 ? far_off : zero;
        const double size = k_size[i];
        ivp_result_t rc = IVP_OK;
        ivp_terrain_tile_asset_t *t = ivp_terrain_tile_build_from_voxels(
            solid, 2, 2, 2, (ivp_real_t)size, origin, true, &rc);
        IVP_ASSERT_EQ(t != NULL, i == 2);
        IVP_ASSERT_EQ(rc, i == 2 ? IVP_OK : IVP_ERR_INVALID_ARG);
        if (t) ivp_terrain_tile_release(t);
        t = ivp_terrain_tile_build_from_heightfield(flat, 3, 3, (ivp_real_t)size, (ivp_real_t)size,
                                                    origin, IVP_REAL(1.0), true, &rc);
        IVP_ASSERT_EQ(t != NULL, i == 2);
        IVP_ASSERT_EQ(rc, i == 2 ? IVP_OK : IVP_ERR_INVALID_ARG);
        if (t) ivp_terrain_tile_release(t);
    }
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
        heights, 9, 9, IVP_REAL(1.0), IVP_REAL(1.0), horg, IVP_REAL(-1.0), true, &res);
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
            hi, 5, 5, IVP_REAL(2.0), IVP_REAL(2.0), porg, IVP_REAL(-1.0), true, NULL);
        ivp_terrain_tile_asset_t *t_lo = ivp_terrain_tile_build_from_heightfield(
            lo, 5, 5, IVP_REAL(2.0), IVP_REAL(2.0), porg, IVP_REAL(-1.0), true, NULL);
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
#if IVP_ENABLE_CHARACTER
    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    cd.client_id = 34u;
    cd.position_ws = ivp_vec3r(IVP_REAL(6.0), IVP_REAL(2.1), IVP_REAL(6.0));
    (void)ivp_world_create_character(w, &cd, NULL);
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
            h, dim, dim, spacing, spacing, origin, thin ? 0 : -1, false, NULL);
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
                    flat_h, 17, 17, IVP_REAL(0.5), IVP_REAL(0.5), org, IVP_REAL(-1.0), false, NULL);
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

/* ── Domain 3: Up-Vector-Agnostic KCC Character Controller Tests ────────── */

#if IVP_ENABLE_CHARACTER

static ivp_quatr_t make_axis_angle_quat(double ax, double ay, double az, double rad)
{
    double half = 0.5 * rad;
    double s = sin(half);
    double c = cos(half);
    return ivp_quatr_make((ivp_real_t)(ax * s), (ivp_real_t)(ay * s),
                          (ivp_real_t)(az * s), (ivp_real_t)c);
}

static bool kcc_order_scene(bool recycle, bool ray, double *result)
{
    ivp_world_t *w = make_yup_world(16u);
    if (!w) return false;
    bool ok = false;
    ivp_world_char_desc_t d;
    ivp_world_char_desc_init(&d);
    d.radius = IVP_REAL(0.35);
    d.half_height = IVP_REAL(0.55);
    /* Leave exactly two interacting characters, in creation order A,B.
     * An unrelated temporary character makes B reuse a slot before A. */
    for (int i = 0; !ray && i < 63; ++i) {
        d.client_id = (uint64_t)i + 1u;
        d.position_ws = ivp_vec3r((ivp_real_t)(20 + 3 * i), 0, 0);
        if (!ivp_char_h_is_valid(ivp_world_create_character(w, &d, NULL))) goto done;
    }
    ivp_char_h_t spare = ivp_char_invalid(), pair[2];
    if (recycle) {
        d.client_id = 99;
        d.position_ws = ivp_vec3r(-50, 0, 0);
        spare = ivp_world_create_character(w, &d, NULL);
    }
    for (int i = 0; i < 2; ++i) {
        if (recycle && i && ivp_world_destroy_character(w, spare) != IVP_OK) goto done;
        d.client_id = 101u + (uint64_t)i;
        d.position_ws = ivp_vec3r(ray ? 0 : (i ? 1 : -1), 0, 0);
        pair[i] = ivp_world_create_character(w, &d, NULL);
        if (!ivp_char_h_is_valid(pair[i])) goto done;
        ivp_character_input_t input;
        ivp_character_input_init(&input);
        input.desired_velocity_ws = ivp_vec3r(i ? -4 : 4, 0, 0);
        if (ivp_world_character_set_input(w, pair[i], &input) != IVP_OK) goto done;
    }
    if (ray) {
        ivp_world_spatial_filter_t f;
        ivp_world_spatial_filter_init(&f);
        f.flags = IVP_SPATIAL_INCLUDE_CHARACTERS;
        ivp_world_shapecast_hit_t hit;
        ivp_vec3r_t a = ivp_vec3r(-3, 0, 0), b = ivp_vec3r(1, 0, 0);
        if (!ivp_world_raycast_at(w, ivp_world_time(w), &a, &b, 6, &f, &hit)) goto done;
        result[0] = (double)hit.client_id;
        ivp_world_overlap_entry_t entry;
        a = ivp_vec3r(-2, -2, -2);
        b = ivp_vec3r(2, 2, 2);
        if (!ivp_world_overlap_aabb_at(w, ivp_world_time(w), &a, &b, &f, &entry, 1)) goto done;
        result[1] = (double)entry.client_id;
    } else {
        for (int i = 0; i < 30; ++i) if (ivp_world_step_psi(w) != IVP_OK) goto done;
        for (int i = 0; i < 2; ++i) {
            ivp_world_char_state_t state;
            if (ivp_world_character_get_state(w, pair[i], &state) != IVP_OK) goto done;
            result[i] = (double)state.position_ws.k[0];
        }
    }
    ok = true;
done:
    ivp_world_destroy(w);
    return ok;
}

IVP_TEST(kcc_65_characters_ignore_recycled_slots)
{
    double a[2], b[2];
    IVP_ASSERT_TRUE(kcc_order_scene(false, false, a));
    IVP_ASSERT_TRUE(kcc_order_scene(true, false, b));
    IVP_ASSERT_EQ(memcmp(a, b, sizeof(a)), 0);
}

IVP_TEST(kcc_equal_hits_ignore_recycled_slots)
{
    double a[2], b[2];
    IVP_ASSERT_TRUE(kcc_order_scene(false, true, a));
    IVP_ASSERT_TRUE(kcc_order_scene(true, true, b));
    IVP_ASSERT_EQ(memcmp(a, b, sizeof(a)), 0);
}

IVP_TEST(kcc_invalid_floor_cannot_carry_or_launch)
{
    enum { MASK, GROUP, DISABLED, NEW_UP, CRUSH };
    for (int mode = MASK; mode <= CRUSH; ++mode) {
        ivp_world_t *w = make_yup_world(16u);
        ivp_shape_t *floor = make_box_shape(12, 0.25, 12);
        ivp_body_h_t body = add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
        ivp_world_char_desc_t d;
        ivp_world_char_desc_init(&d);
        d.position_ws = ivp_vec3r(0, IVP_REAL(0.95), 0);
        d.collision_group = 42;
        ivp_char_h_t ch = ivp_world_create_character(w, &d, NULL);
        for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_char_state_t state;
        IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
        IVP_ASSERT_TRUE(state.is_grounded && ivp_body_h_eq(state.support_body, body));
        if (mode == CRUSH) {
            ivp_shape_t *wall = make_box_shape(0.5, 2, 2);
            add_box(w, wall, 2, -0.575, 1.5, 0, 1, true, 0.5);
            add_box(w, wall, 3,  0.575, 1.5, 0, 1, true, 0.5);
            ivp_shape_release(wall);
        } else {
            if (mode == MASK) {
                IVP_ASSERT_EQ(ivp_world_body_set_layer_mask(w, body, 0), IVP_OK);
            } else if (mode == GROUP) {
                IVP_ASSERT_EQ(ivp_world_body_set_collision_group(w, body, 42), IVP_OK);
            } else if (mode == DISABLED) {
                IVP_ASSERT_EQ(ivp_world_body_set_collision_enabled(w, body, false), IVP_OK);
            } else {
                ivp_vec3r_t up = ivp_vec3r(1, 0, 0);
                IVP_ASSERT_EQ(ivp_world_character_set_up_dir(w, ch, &up, true), IVP_OK);
            }
            const ivp_vec3r_t pos = ivp_vec3r(1, IVP_REAL(-0.25), 0);
            const ivp_quatr_t rot = ivp_quatr_identity();
            IVP_ASSERT_EQ(ivp_world_body_beam(w, body, &pos, &rot, true), IVP_OK);
            ivp_character_input_t input;
            ivp_character_input_init(&input);
            input.jump_requested = true;
            input.jump_speed = 5;
            IVP_ASSERT_EQ(ivp_world_character_set_input(w, ch, &input), IVP_OK);
        }
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
        if (mode == CRUSH) {
            IVP_ASSERT_TRUE(state.is_crushed && state.ragdoll_recommended);
            IVP_ASSERT_EQ(state.ground_state, IVP_CHAR_GROUND_CRUSHED);
        } else {
            IVP_ASSERT_TRUE(state.linear_velocity_ws.k[mode == NEW_UP ? 0 : 1] <= 0);
            IVP_ASSERT_NEAR(state.position_ws.k[0], 0, 0.01);
        }
        IVP_ASSERT_FALSE(state.is_grounded);
        IVP_ASSERT_EQ(state.support_target, IVP_SPATIAL_HIT_NONE);
        IVP_ASSERT_FALSE(ivp_body_h_is_valid(state.support_body));
        ivp_world_destroy(w);
        ivp_shape_release(floor);
    }
}

IVP_TEST(kcc_deleted_floor_cannot_launch_jump)
{
    ivp_world_t *w = make_yup_world(8u);
    ivp_shape_t *floor = make_box_shape(5, 0.25, 5);
    ivp_body_h_t body = add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
    ivp_world_char_desc_t d;
    ivp_world_char_desc_init(&d);
    d.position_ws = ivp_vec3r(0, IVP_REAL(0.95), 0);
    ivp_char_h_t ch = ivp_world_create_character(w, &d, NULL);
    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_char_state_t state;
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
    IVP_ASSERT_TRUE(state.is_grounded);
    IVP_ASSERT_EQ(ivp_world_destroy_body(w, body), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
    IVP_ASSERT_FALSE(state.is_grounded);
    IVP_ASSERT_EQ(state.ground_state, IVP_CHAR_GROUND_AIRBORNE);
    ivp_character_input_t input;
    ivp_character_input_init(&input);
    input.jump_requested = true;
    input.jump_speed = 5;
    IVP_ASSERT_EQ(ivp_world_character_set_input(w, ch, &input), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
    IVP_ASSERT_TRUE(state.linear_velocity_ws.k[1] <= 0);
    ivp_world_destroy(w);
    ivp_shape_release(floor);
}

static ivp_world_char_state_t rider_state(const ivp_world_t *w, ivp_char_h_t ch)
{
    ivp_world_char_state_t st;
    memset(&st, 0, sizeof(st));
    (void)ivp_world_character_get_state(w, ch, &st);
    return st;
}

/* A platform beamed at a constant velocity with a character on it. After
 * `ride` steps the character jumps, or the platform is deleted. */
IVP_TEST(kcc_leaving_a_platform_keeps_its_velocity)
{
    ivp_shape_t *plate = make_box_shape(3, 0.25, 3);
    for (int how = 0; how < 4; ++how) { /* 0 jump, 1 jump while walking, 2 deleted, 3 jump from a lift */
        const double vx = how == 3 ? 0.0 : 5.0, vy = how == 3 ? 6.0 : 0.0;
        ivp_world_t *w = make_yup_world(8u);
        const ivp_body_h_t platform = add_box(w, plate, 1, 0, -0.25, 0, 1, true, 0.5);
        ivp_world_char_desc_t cd;
        ivp_world_char_desc_init(&cd);
        cd.position_ws = ivp_vec3r(0, IVP_REAL(0.95), 0);
        const ivp_char_h_t rider = ivp_world_create_character(w, &cd, NULL);
        for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_character_input_t input;
        ivp_character_input_init(&input);
        input.desired_velocity_ws = ivp_vec3r(how == 1 ? IVP_REAL(1.0) : IVP_REAL(0.0), 0, 0);
        IVP_ASSERT_EQ(ivp_world_character_set_input(w, rider, &input), IVP_OK);
        double most = 0.0;
        for (int i = 1; i <= 50; ++i) {
            if (i == 20) {
                IVP_ASSERT_TRUE(rider_state(w, rider).is_grounded);
                if (how == 2) IVP_ASSERT_EQ(ivp_world_destroy_body(w, platform), IVP_OK);
                input.jump_requested = how != 2;
                input.jump_speed = IVP_REAL(5.0);
                IVP_ASSERT_EQ(ivp_world_character_set_input(w, rider, &input), IVP_OK);
            }
            const double t = (double)i / 60.0;
            if (how != 2 || i < 20) {
                const ivp_vec3r_t pos = ivp_vec3r((ivp_real_t)(vx * t), (ivp_real_t)(vy * t - 0.25), 0);
                const ivp_quatr_t rot = ivp_quatr_identity();
                IVP_ASSERT_EQ(ivp_world_body_beam(w, platform, &pos, &rot, true), IVP_OK);
            }
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            const ivp_world_char_state_t st = rider_state(w, rider);
            if (how == 3) {
                const double height = (double)st.position_ws.k[1] - 0.92 - vy * t;
                if (height > most) most = height;
            } else if (i >= 20) {
                IVP_ASSERT_FALSE(st.is_grounded);
                IVP_ASSERT_NEAR(st.linear_velocity_ws.k[0], how == 1 ? 6.0 : 5.0, 0.05);
            }
        }
        /* v^2 / 2g, as high as from a floor at rest */
        if (how == 3) IVP_ASSERT_NEAR(most, 1.27, 0.08);
        ivp_world_destroy(w);
    }
    ivp_shape_release(plate);
}

/* A crate much lighter than the character must not take it along. */
IVP_TEST(kcc_light_ground_does_not_throw_its_rider)
{
    ivp_shape_t *plate = make_box_shape(1, 0.25, 1);
    double kept[2];
    for (int heavy = 0; heavy < 2; ++heavy) {
        const double mass = heavy ? 8000.0 : 8.0;
        ivp_world_t *w = make_yup_world(8u);
        ivp_shape_t *floor = make_box_shape(20, 0.25, 20);
        add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
        const ivp_body_h_t crate = add_box(w, plate, 2, 0, 0.26, 0, mass, false, 0.5);
        ivp_world_char_desc_t cd;
        ivp_world_char_desc_init(&cd);
        cd.position_ws = ivp_vec3r(0, IVP_REAL(1.44), 0);
        const ivp_char_h_t rider = ivp_world_create_character(w, &cd, NULL);
        for (int i = 0; i < 30; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        const ivp_vec3r_t v = ivp_vec3r(6, 0, 0);
        const ivp_vec3f_t spin = ivp_vec3f(0, 0, 0);
        IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, crate, &v, &spin), IVP_OK);
        for (int i = 0; i < 3; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        IVP_ASSERT_TRUE(rider_state(w, rider).is_grounded);
        IVP_ASSERT_TRUE((double)rider_state(w, rider).ground_velocity_ws.k[0] > 2.0);
        IVP_ASSERT_EQ(ivp_world_destroy_body(w, crate), IVP_OK);
        kept[heavy] = (double)rider_state(w, rider).linear_velocity_ws.k[0];
        ivp_world_destroy(w);
        ivp_shape_release(floor);
    }
    IVP_ASSERT_TRUE(kept[0] > 0.0 && kept[0] < 0.7);
    IVP_ASSERT_TRUE(kept[1] > 4.0);
    ivp_shape_release(plate);
}

static ivp_char_h_t add_character(ivp_world_t *w, double x, double y, double z)
{
    ivp_world_char_desc_t d;
    ivp_world_char_desc_init(&d);
    d.position_ws = ivp_vec3r((ivp_real_t)x, (ivp_real_t)y, (ivp_real_t)z);
    return ivp_world_create_character(w, &d, NULL);
}

static ivp_transform_r_t body_pose_at(const ivp_world_t *w, ivp_body_h_t body)
{
    ivp_transform_r_t pose;
    memset(&pose, 0, sizeof(pose));
    (void)ivp_world_body_get_transform_at(w, body, &pose);
    return pose;
}

static void walk(ivp_world_t *w, ivp_char_h_t ch, double x, double z, double jump)
{
    ivp_character_input_t in;
    ivp_character_input_init(&in);
    in.desired_velocity_ws = ivp_vec3r((ivp_real_t)x, 0, (ivp_real_t)z);
    in.jump_requested = jump > 0.0;
    if (jump > 0.0) in.jump_speed = (ivp_real_t)jump;
    (void)ivp_world_character_set_input(w, ch, &in);
}

/* Riders stay in place on a body that slides, turns or rises, one behind the other and
 * with cargo between them, and keep up with it in the step in which they jump off. */
IVP_TEST(kcc_riders_keep_their_place_on_a_moving_body)
{
    static const double k_vel[4][3] = { { 10, 0, 0 }, { 0, 0, 2 }, { 0, 6, 0 }, { 20, 0, 0 } }; /* x, y, spin */
    ivp_shape_t *floor = make_box_shape(60, 0.25, 60);
    ivp_shape_t *deck = make_box_shape(4, 0.25, 4);
    ivp_shape_t *cargo = make_box_shape(0.3, 0.3, 0.3);
    for (int c = 0; c < 4; ++c) {
        ivp_world_t *w = make_yup_world(8u);
        add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
        const ivp_body_h_t sled = add_box(w, deck, 2, 0, 0.26, 0, 1.0e5, false, 0.5);
        const ivp_body_h_t crate = add_box(w, cargo, 3, -0.72, 0.82, 0, 20, false, 0.5);
        const ivp_char_h_t rider[2] = { add_character(w, 0, 1.44, 0), add_character(w, 0.85, 1.44, 0) };
        for (int i = 0; i < 30; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_vec3r_t seat[2];
        const ivp_transform_r_t start = body_pose_at(w, sled);
        for (int r = 0; r < 2; ++r) {
            const ivp_vec3r_t pos = rider_state(w, rider[r]).position_ws;
            ivp_transform_inv_point(&seat[r], &start, &pos);
        }
        const ivp_vec3r_t v = ivp_vec3r((ivp_real_t)k_vel[c][0], (ivp_real_t)k_vel[c][1], 0);
        const ivp_vec3f_t spin = ivp_vec3f(0, (float)k_vel[c][2], 0);
        for (int i = 0; i < 40; ++i) {
            if (c != 2 || i == 0) {
                IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, sled, &v, &spin), IVP_OK);
                if (c != 1) IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, crate, &v, &spin), IVP_OK);
            }
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            const ivp_transform_r_t pose = body_pose_at(w, sled);
            for (int r = 0; r < 2; ++r) {
                const ivp_world_char_state_t st = rider_state(w, rider[r]);
                ivp_vec3r_t at;
                ivp_transform_point(&at, &pose, &seat[r]);
                IVP_ASSERT_TRUE(st.is_grounded);
                for (int k = 0; k < 3; ++k) {
                    IVP_ASSERT_NEAR(st.position_ws.k[k], at.k[k], 0.005);
                }
            }
        }
        /* Off the front, where nobody is in the way */
        const ivp_transform_r_t before = body_pose_at(w, sled);
        const double x0 = (double)rider_state(w, rider[1]).position_ws.k[0] - (double)before.pos.k[0];
        if (c == 0 || c == 3) {
            walk(w, rider[1], 0, 0, 4);
            for (int i = 0; i < 10; ++i) {
                IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, sled, &v, &spin), IVP_OK);
                IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
                const ivp_transform_r_t pose = body_pose_at(w, sled);
                const ivp_world_char_state_t st = rider_state(w, rider[1]);
                IVP_ASSERT_FALSE(st.is_grounded);
                IVP_ASSERT_NEAR((double)st.position_ws.k[0] - (double)pose.pos.k[0], x0, 0.005);
            }
        }
        ivp_world_destroy(w);
    }
    ivp_shape_release(floor);
    ivp_shape_release(deck);
    ivp_shape_release(cargo);
}

/* A character that lands on a floating plate moves on together with it: what it loses
 * the plate gains. Off its center it also starts to turn. */
IVP_TEST(kcc_landing_passes_momentum_to_the_ground)
{
    static const double k_mass[3] = { 20.0, 75.0, 600.0 };
    ivp_shape_t *plate = make_box_shape(1, 0.25, 1);
    for (int c = 0; c < 6; ++c) {
        const double mass = k_mass[c >> 1], side = (c & 1) ? 0.6 : 0.0;
        ivp_world_t *w = make_yup_world(8u);
        const ivp_body_h_t body = add_box(w, plate, 1, 0, 20, 0, mass, false, 0.5);
        const ivp_char_h_t ch = add_character(w, side, 21.5, 0);
        const ivp_vec3r_t up = ivp_vec3r(0, 6, 0);
        const ivp_vec3f_t none = ivp_vec3f(0, 0, 0);
        IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, body, &up, &none), IVP_OK);
        ivp_vec3r_t v = up;
        ivp_vec3f_t spin = none;
        double v_plate = 0.0, v_char = 0.0;
        int i = 0;
        for (; i < 60 && !rider_state(w, ch).is_grounded; ++i) {
            v_plate = (double)v.k[1];
            v_char = (double)rider_state(w, ch).linear_velocity_ws.k[1];
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            IVP_ASSERT_EQ(ivp_world_body_get_velocity(w, body, &v, &spin), IVP_OK);
        }
        IVP_ASSERT_TRUE(i > 1 && i < 60);
        const double after = (double)rider_state(w, ch).linear_velocity_ws.k[1];
        const double g = 9.81 / 60.0;
        if (side == 0.0) {
            const double common = (mass * v_plate + 75.0 * v_char) / (mass + 75.0) - g;
            IVP_ASSERT_NEAR(v.k[1], common, 0.02);
            IVP_ASSERT_NEAR(after, common, 0.02);
        } else {
            /* Counted at the point of contact the plate is lighter, so it slows down less. */
            IVP_ASSERT_TRUE((double)v.k[1] < v_plate - g - 0.2);
            IVP_ASSERT_TRUE(fabs((double)spin.k[2]) > 0.2);
        }
        ivp_world_destroy(w);
    }
    ivp_shape_release(plate);
}

/* Steps lift the character ahead, but must not speed it up, and stairs can also be
 * climbed at an angle. */
IVP_TEST(kcc_stairs_keep_the_walking_pace)
{
    static const double k_step[3][2] = { { 0.2, 0.3 }, { 0.3, 0.3 }, { 0.2, 0.5 } }; /* height, depth */
    enum { STEPS = 14 };
    ivp_shape_t *floor = make_box_shape(60, 0.25, 60);
    for (int c = 0; c < 12; ++c) {
        const double rise = k_step[c % 3][0], depth = k_step[c % 3][1];
        const double pace = (c / 3) % 2 ? 3.0 : 1.0, angle = c / 6 ? 0.6 : 0.0;
        ivp_shape_t *step = make_box_shape(20, rise * 0.5, 20);
        ivp_world_t *w = make_yup_world(8u);
        add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
        for (int i = 0; i < STEPS; ++i) {
            add_box(w, step, 2u + (uint64_t)i, 21.0 + depth * i, rise * (0.5 + i), 0, 1, true, 0.5);
        }
        const ivp_char_h_t ch = add_character(w, 0, 0.92, 0);
        for (int i = 0; i < 10; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        walk(w, ch, pace * cos(angle), pace * sin(angle), 0.0);
        double first = 0.0, last = 0.0;
        int steps = 0;
        for (int i = 0; i < 900; ++i) {
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            const ivp_world_char_state_t st = rider_state(w, ch);
            const double x = (double)st.position_ws.k[0];
            if (x < 1.5) continue;
            IVP_ASSERT_TRUE(st.is_grounded);
            if (steps++ == 0) first = x;
            last = x;
            if (x > 0.7 + depth * STEPS) break;
        }
        IVP_ASSERT_TRUE(last > 0.7 + depth * STEPS);
        const double share = (last - first) / ((steps - 1) / 60.0) / (pace * cos(angle));
        IVP_ASSERT_TRUE(share > 0.85 && share < 1.08);
        ivp_world_destroy(w);
        ivp_shape_release(step);
    }
    ivp_shape_release(floor);
}

/* Low steps, which the round bottom of the capsule rolls over, do not slow the walk
 * down, turn it aside or lift the character off. Ramps still do slow it down. */
IVP_TEST(kcc_low_steps_keep_the_walking_pace)
{
    static const double k_step[4][2] = { { 0.05, 0.15 }, { 0.08, 0.3 }, { 0.1, 0.3 }, { 0.1, 0.5 } };
    enum { STEPS = 14 };
    ivp_shape_t *floor = make_box_shape(60, 0.25, 60);
    for (int c = 0; c < 16; ++c) {
        const double rise = k_step[c % 4][0], depth = k_step[c % 4][1];
        const double pace = (c / 4) % 2 ? 3.0 : 1.0, angle = c / 8 ? 0.6 : 0.0;
        ivp_shape_t *step = make_box_shape(20, rise * 0.5, 20);
        ivp_world_t *w = make_yup_world(8u);
        add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
        for (int i = 0; i < STEPS; ++i) {
            add_box(w, step, 2u + (uint64_t)i, 21.0 + depth * i, rise * (0.5 + i), 0, 1, true, 0.5);
        }
        const ivp_char_h_t ch = add_character(w, 0, 0.92, 0);
        for (int i = 0; i < 10; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        const double x0 = (double)rider_state(w, ch).position_ws.k[0];
        walk(w, ch, pace * cos(angle), pace * sin(angle), 0.0);
        const int psis = (int)((1.0 + depth * STEPS) / (pace * cos(angle)) * 60.0);
        for (int i = 0; i < psis; ++i) {
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            IVP_ASSERT_TRUE(rider_state(w, ch).is_grounded);
        }
        const ivp_world_char_state_t st = rider_state(w, ch);
        const double time = psis / 60.0;
        IVP_ASSERT_NEAR((double)st.position_ws.k[0] - x0, pace * cos(angle) * time, 0.02 * pace * time);
        IVP_ASSERT_NEAR((double)st.position_ws.k[2], pace * sin(angle) * time, 0.02 * pace * time);
        IVP_ASSERT_TRUE((double)st.position_ws.k[1] > rise * STEPS + 0.85);
        ivp_world_destroy(w);
        ivp_shape_release(step);
    }

    const double tilt = 26.0 * 3.14159265358979 / 180.0;
    ivp_world_t *w = make_yup_world(8u);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = floor;
    bd.mass = 1;
    bd.unmovable = true;
    bd.start_in_simulation = false;
    bd.orientation.z = (ivp_real_t)sin(0.5 * tilt);
    bd.orientation.w = (ivp_real_t)cos(0.5 * tilt);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ivp_world_create_body(w, &bd, NULL)));
    const ivp_char_h_t ch = add_character(w, 0, 0.6 / cos(tilt) + 0.58, 0);
    for (int i = 0; i < 10; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    const double x0 = (double)rider_state(w, ch).position_ws.k[0];
    walk(w, ch, 3, 0, 0.0);
    for (int i = 0; i < 60; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    const ivp_world_char_state_t st = rider_state(w, ch);
    IVP_ASSERT_TRUE(st.is_grounded);
    IVP_ASSERT_NEAR((double)st.position_ws.k[0] - x0, 3.0 * cos(tilt) * cos(tilt), 0.06);
    ivp_world_destroy(w);
    ivp_shape_release(floor);
}

/* On treads that are too shallow to stand on, the edges carry the character. It climbs at
 * its pace, straight and at an angle, but still not up a ramp that is as steep. */
IVP_TEST(kcc_shallow_steps_keep_the_walking_pace)
{
    static const double k_step[4][2] = { { 0.12, 0.12 }, { 0.15, 0.12 }, { 0.2, 0.12 }, { 0.15, 0.1 } };
    enum { STEPS = 50 };
    ivp_shape_t *floor = make_box_shape(60, 0.25, 60);
    for (int c = 0; c < 16; ++c) {
        const double rise = k_step[c % 4][0], depth = k_step[c % 4][1];
        const double pace = (c / 4) % 2 ? 3.0 : 1.0, angle = c / 8 ? 0.6 : 0.0;
        ivp_shape_t *step = make_box_shape(20, rise * 0.5, 20);
        ivp_world_t *w = make_yup_world(8u);
        add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
        for (int i = 0; i < STEPS; ++i) {
            add_box(w, step, 2u + (uint64_t)i, 21.0 + depth * i, rise * (0.5 + i), 0, 1, true, 0.5);
        }
        const ivp_char_h_t ch = add_character(w, 0, 0.92, 0);
        for (int i = 0; i < 10; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        const double x0 = (double)rider_state(w, ch).position_ws.k[0];
        walk(w, ch, pace * cos(angle), pace * sin(angle), 0.0);
        const int psis = (int)(4.5 / (pace * cos(angle)) * 60.0);
        for (int i = 0; i < psis; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        const ivp_world_char_state_t st = rider_state(w, ch);
        /* A step takes it up to 0.27 ahead, which it makes up for. */
        IVP_ASSERT_NEAR((double)st.position_ws.k[0] - x0, pace * cos(angle) * psis / 60.0, 0.3);
        IVP_ASSERT_TRUE((double)st.position_ws.k[1] > 3.0 * rise / depth);
        ivp_world_destroy(w);
        ivp_shape_release(step);
    }

    const double tilt = 50.0 * 3.14159265358979 / 180.0;
    ivp_world_t *w = make_yup_world(8u);
    add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
    ivp_shape_t *ramp = make_box_shape(6, 0.25, 6);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = ramp;
    bd.mass = 1;
    bd.unmovable = true;
    bd.start_in_simulation = false;
    bd.position = ivp_vec3r((ivp_real_t)(1.5 + 6.0 * cos(tilt)), (ivp_real_t)(6.0 * sin(tilt) - 0.2), 0);
    bd.orientation.z = (ivp_real_t)sin(0.5 * tilt);
    bd.orientation.w = (ivp_real_t)cos(0.5 * tilt);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ivp_world_create_body(w, &bd, NULL)));
    const ivp_char_h_t ch = add_character(w, 0, 0.92, 0);
    walk(w, ch, 2, 0, 0.0);
    for (int i = 0; i < 200; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_TRUE((double)rider_state(w, ch).position_ws.k[1] < 1.0);
    ivp_world_destroy(w);
    ivp_shape_release(ramp);
    ivp_shape_release(floor);
}

/* A walking character shoves light crates along at its own pace. */
IVP_TEST(pushed_crates_keep_walking_pace)
{
    static const double k_mass[4] = { 0.5, 2.0, 8.0, 50.0 };
    ivp_shape_t *floor_sh = make_box_shape(20.0, 0.25, 20.0);
    ivp_shape_t *crate_sh = make_box_shape(0.4, 0.6, 0.4);
    for (int m = 0; m < 4; ++m) {
        ivp_world_t *w = make_yup_world(8u);
        add_box(w, floor_sh, 1u, 0.0, -0.25, 0.0, 1.0, true, 0.5);
        const ivp_body_h_t crate = add_box(w, crate_sh, 2u, 1.2, 0.61, 0.0, k_mass[m], false, 0.5);
        const ivp_char_h_t c = add_character(w, 0.0, 0.92, 0.0);
        ivp_character_input_t in;
        ivp_character_input_init(&in);
        in.desired_velocity_ws = ivp_vec3r(1, 0, 0);
        IVP_ASSERT_EQ(ivp_world_character_set_input(w, c, &in), IVP_OK);
        double fastest = 0.0;
        ivp_world_body_state_t st;
        for (int i = 0; i < 120; ++i) {
            ivp_world_step_psi(w);
            ivp_world_body_get_state(w, crate, &st);
            fastest = fmax(fastest, (double)st.linear_velocity.k[0]);
        }
        IVP_ASSERT_TRUE(fastest < 1.1);
        IVP_ASSERT_TRUE(st.position.k[0] > 1.9);
        ivp_world_destroy(w);
    }
    ivp_shape_release(crate_sh);
    ivp_shape_release(floor_sh);
}

IVP_TEST(idle_character_does_not_creep_down_a_walkable_slope)
{
    ivp_shape_t *ramp = make_box_shape(20.0, 0.25, 20.0);
    for (int deg = 10; deg <= 40; deg += 10) {
        const double a = deg * M2_PI / 180.0;
        ivp_world_t *w = make_yup_world(8u);
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = ramp;
        bd.unmovable = true;
        bd.orientation = ivp_quatr_make(0, 0, (ivp_real_t)sin(0.5 * a), (ivp_real_t)cos(0.5 * a));
        ivp_world_create_body(w, &bd, NULL);
        const ivp_char_h_t c = add_character(w, 0.0, 0.6 / cos(a) + 0.58, 0.0);
        for (int i = 0; i < 30; ++i) ivp_world_step_psi(w);
        ivp_world_char_state_t s0, s1;
        IVP_ASSERT_EQ(ivp_world_character_get_state(w, c, &s0), IVP_OK);
        for (int i = 0; i < 300; ++i) ivp_world_step_psi(w);
        IVP_ASSERT_EQ(ivp_world_character_get_state(w, c, &s1), IVP_OK);
        IVP_ASSERT_TRUE(s1.is_grounded);
        for (int k = 0; k < 3; ++k) {
            IVP_ASSERT_NEAR(s1.position_ws.k[k], s0.position_ws.k[k], 1.0e-3);
        }
        ivp_world_destroy(w);
    }
    ivp_shape_release(ramp);
}

/* A light box that lands on the head is shoved off; a heavy one does crush. */
IVP_TEST(only_heavy_bodies_crush_a_character)
{
    static const double k_mass[3] = { 0.2, 2.0, 500.0 };
    ivp_shape_t *floor_sh = make_box_shape(20.0, 0.25, 20.0);
    ivp_shape_t *box = make_box_shape(0.3, 0.3, 0.3);
    for (int m = 0; m < 3; ++m) {
        ivp_world_t *w = make_yup_world(8u);
        add_box(w, floor_sh, 1u, 0.0, -0.25, 0.0, 1.0, true, 0.5);
        const ivp_char_h_t c = add_character(w, 0.0, 0.92, 0.0);
        for (int i = 0; i < 10; ++i) ivp_world_step_psi(w);
        const ivp_body_h_t b = add_box(w, box, 2u, 0.02, 2.6, 0.0, k_mass[m], false, 0.5);
        int crushed = 0;
        ivp_world_char_state_t st;
        for (int i = 0; i < 120; ++i) {
            ivp_world_step_psi(w);
            ivp_world_character_get_state(w, c, &st);
            crushed += st.is_crushed;
        }
        if (k_mass[m] < 100.0) {
            ivp_world_body_state_t bs;
            ivp_world_body_get_state(w, b, &bs);
            IVP_ASSERT_EQ(crushed, 0);
            IVP_ASSERT_TRUE(st.is_grounded);
            IVP_ASSERT_NEAR(st.position_ws.k[0], 0.0, 0.3);
            IVP_ASSERT_TRUE(bs.position.k[1] < 0.5);
        } else {
            IVP_ASSERT_TRUE(crushed > 0);
        }
        ivp_world_destroy(w);
    }
    ivp_shape_release(box);
    ivp_shape_release(floor_sh);
}

/* A door closing on a character next to a wall crushes it; it must not
 * press it through the wall, whatever the thickness and the speed. */
IVP_TEST(kcc_door_does_not_squeeze_through_wall)
{
    static const double k_thick[4] = { 0.1, 0.2, 0.6, 1.0 };
    static const double k_speed[3] = { 3.0, 10.0, 30.0 };
    static const double k_gap[3] = { 0.6, 0.3, 0.0 };
    ivp_shape_t *floor = make_box_shape(20, 0.25, 20);
    ivp_shape_t *door_shape = make_box_shape(0.5, 1, 2);
    for (int c = 0; c < 36; ++c) {
        const double thick = k_thick[c % 4], speed = k_speed[c / 4 % 3], gap = k_gap[c / 12];
        ivp_world_t *w = make_yup_world(8u);
        ivp_shape_t *wall = make_box_shape(0.5 * thick, 2, 3);
        add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
        add_box(w, wall, 2, 0.4 + 0.5 * thick, 2, 0, 1, true, 0.5);
        const ivp_body_h_t door = add_box(w, door_shape, 3, -1.5, 1.05, 0, 1, true, 0.5);
        ivp_world_char_desc_t cd;
        ivp_world_char_desc_init(&cd);
        cd.position_ws = ivp_vec3r(0, IVP_REAL(0.92), 0);
        const ivp_char_h_t ch = ivp_world_create_character(w, &cd, NULL);
        for (int i = 0; i < 5; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        for (int i = 1; i <= 60; ++i) {
            double x = -1.5 + speed * (double)i / 60.0;
            if (x > 0.4 - gap - 0.5) x = 0.4 - gap - 0.5;
            const ivp_vec3r_t pos = ivp_vec3r((ivp_real_t)x, IVP_REAL(1.05), 0);
            const ivp_quatr_t rot = ivp_quatr_identity();
            IVP_ASSERT_EQ(ivp_world_body_beam(w, door, &pos, &rot, true), IVP_OK);
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            IVP_ASSERT_TRUE((double)rider_state(w, ch).position_ws.k[0] < 0.4);
        }
        IVP_ASSERT_TRUE(rider_state(w, ch).is_crushed);
        /* It stands free again once the door has opened. */
        const ivp_vec3r_t open = ivp_vec3r(-5, IVP_REAL(1.05), 0);
        const ivp_quatr_t rot = ivp_quatr_identity();
        IVP_ASSERT_EQ(ivp_world_body_beam(w, door, &open, &rot, true), IVP_OK);
        for (int i = 0; i < 20; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        const ivp_world_char_state_t st = rider_state(w, ch);
        IVP_ASSERT_TRUE(st.is_grounded && !st.is_crushed);
        IVP_ASSERT_TRUE((double)st.position_ws.k[0] < 0.4 - 0.35);
        ivp_world_destroy(w);
        ivp_shape_release(wall);
    }
    ivp_shape_release(door_shape);
    ivp_shape_release(floor);
}

/* A platform which moved while the character was inactive must not take it
 * along when it is activated. */
IVP_TEST(kcc_activation_does_not_follow_a_moved_platform)
{
    ivp_world_t *w = make_yup_world(8u);
    ivp_shape_t *plate = make_box_shape(3, 0.25, 3);
    const ivp_body_h_t platform = add_box(w, plate, 1, 0, -0.25, 0, 1, true, 0.5);
    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    cd.position_ws = ivp_vec3r(0, IVP_REAL(0.95), 0);
    const ivp_char_h_t ch = ivp_world_create_character(w, &cd, NULL);
    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_set_active(w, ch, false), IVP_OK);
    const ivp_vec3r_t away = ivp_vec3r(10, IVP_REAL(-0.25), 0);
    const ivp_quatr_t rot = ivp_quatr_identity();
    IVP_ASSERT_EQ(ivp_world_body_beam(w, platform, &away, &rot, false), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_set_active(w, ch, true), IVP_OK);
    for (int i = 0; i < 5; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    const ivp_world_char_state_t st = rider_state(w, ch);
    IVP_ASSERT_NEAR(st.position_ws.k[0], 0.0, 1e-6);
    IVP_ASSERT_NEAR(st.linear_velocity_ws.k[0], 0.0, 1e-6);
    ivp_world_destroy(w);
    ivp_shape_release(plate);
}

#if IVP_ENABLE_TERRAIN
IVP_TEST(kcc_removing_tiles_only_drops_their_riders)
{
    ivp_world_t *w = make_yup_world(8u);
    ivp_terrain_desc_t td;
    ivp_terrain_desc_init(&td);
    td.tiles_x = 2;
    td.tile_size[0] = td.tile_size[2] = 4;
    td.tile_size[1] = 1;
    td.origin_os[1] = -1;
    ivp_terrain_h_t terrain = ivp_world_create_terrain(w, &td, NULL);
    ivp_char_h_t riders[2];
    for (uint32_t i = 0; i < 2; ++i) {
        const float origin[3] = { (float)(4u * i), -1, 0 };
        ivp_terrain_tile_asset_t *tile = make_flat_voxel_tile(4, 1, 4, 1, 1, origin, true);
        IVP_ASSERT_NOT_NULL(tile);
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, terrain, i, 0, 0, tile, NULL), IVP_OK);
        ivp_terrain_tile_release(tile);
        ivp_world_char_desc_t cd;
        ivp_world_char_desc_init(&cd);
        cd.position_ws = ivp_vec3r((ivp_real_t)(4u * i + 2u), IVP_REAL(0.95), 2);
        riders[i] = ivp_world_create_character(w, &cd, NULL);
    }
    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_char_state_t st;
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, riders[0], &st), IVP_OK);
    IVP_ASSERT_TRUE(st.is_grounded);
    const ivp_vec3r_t before = st.position_ws;
    ivp_terrain_tile_asset_t *rebuilt = make_flat_voxel_tile(4, 1, 4, 1, 1, td.origin_os, true);
    IVP_ASSERT_NOT_NULL(rebuilt);
    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, terrain, 0, 0, 0, rebuilt, NULL), IVP_OK);
    ivp_terrain_tile_release(rebuilt);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, riders[0], &st), IVP_OK);
    IVP_ASSERT_TRUE(st.is_grounded);
    IVP_ASSERT_EQ(st.position_ws.k[1], before.k[1]);

    /* Cross-world restore requires a portable snapshot. On wasm32 and
     * other local-only arenas, exercise rejection and same-world restore. */
    ivp_world_snapshot_t *snap = ivp_world_capture(w, NULL);
    IVP_ASSERT_NOT_NULL(snap);
    ivp_world_t *peer = make_yup_world(8u);
    IVP_ASSERT_NOT_NULL(peer);
    if (ivp_world_snapshot_is_portable(snap)) {
        IVP_ASSERT_EQ(ivp_world_restore(peer, snap), IVP_OK);
        ivp_world_destroy(w);
        w = peer;
    } else {
        IVP_ASSERT_EQ(ivp_world_restore(peer, snap), IVP_ERR_INVALID_STATE);
        ivp_world_destroy(peer);
        IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, terrain, 0, 0, 0, NULL, NULL), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_character_get_state(w, riders[0], &st), IVP_OK);
        IVP_ASSERT_FALSE(st.is_grounded);
        IVP_ASSERT_EQ(ivp_world_restore(w, snap), IVP_OK);
    }
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(w, snap));
    ivp_world_snapshot_release(snap);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, riders[0], &st), IVP_OK);
    IVP_ASSERT_TRUE(st.is_grounded);
    IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, terrain, 0, 0, 0, NULL, NULL), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, riders[0], &st), IVP_OK);
    IVP_ASSERT_FALSE(st.is_grounded);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, riders[1], &st), IVP_OK);
    IVP_ASSERT_TRUE(st.is_grounded);
    const ivp_vec3r_t lo = ivp_vec3r(5, -1, 1), hi = ivp_vec3r(7, 0, 3);
    IVP_ASSERT_EQ(ivp_world_terrain_update_region(w, terrain, &lo, &hi, null_tile_builder,
                                                  NULL, NULL), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, riders[1], &st), IVP_OK);
    IVP_ASSERT_FALSE(st.is_grounded);
    ivp_character_input_t input;
    ivp_character_input_init(&input);
    input.jump_requested = true;
    IVP_ASSERT_EQ(ivp_world_character_set_input(w, riders[1], &input), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, riders[1], &st), IVP_OK);
    IVP_ASSERT_TRUE(st.linear_velocity_ws.k[1] < 0);
    ivp_world_destroy(w);
}
#endif

#if IVP_ENABLE_SOFTBODY
IVP_TEST(kcc_tet_support_survives_face_compaction_and_clears_on_delete)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    cfg.gravity = ivp_vec3r(0, IVP_REAL(-9.81), 0);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    /* Three isolated tetrahedra, with the character standing on the middle one. */
    const ivp_real_t pos[] = {
        -10, 0,-2, -6, 0,-2, -8, 0, 2, -8,-2, 0,
         -2, 0,-2,  2, 0,-2,  0, 0, 2,  0,-2, 0,
          6, 0,-2, 10, 0,-2,  8, 0, 2,  8,-2, 0
    };
    const uint32_t tets[] = { 0,1,2,3, 4,5,6,7, 8,9,10,11 };
    const uint8_t pins[] = { 1,1,1,1, 1,1,1,1, 1,1,1,1 };
    ivp_soft_mesh_desc_t md;
    ivp_soft_mesh_desc_init(&md);
    md.kind = IVP_SOFTBODY_TET_VOLUME;
    md.node_count = 12;
    md.node_pinned_flags = pins;
    md.rest_positions_os = pos;
    md.tet_count = 3;
    md.tet_indices = tets;
    ivp_softbody_desc_t sd;
    ivp_softbody_desc_init(&sd);
    sd.mesh = ivp_soft_mesh_create(&md, NULL);
    IVP_ASSERT_NOT_NULL(sd.mesh);
    sd.self_collision = false;
    sd.material.fracture_stress = IVP_REAL(1e3);
    ivp_softbody_handle_t soft;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &soft), IVP_OK);
    ivp_character_desc_t cd;
    ivp_character_desc_init(&cd);
    cd.position_ws = ivp_vec3r(0, IVP_REAL(0.98), 0);
    ivp_character_handle_t rider;
    IVP_ASSERT_EQ(ivp_character_create(env, &cd, &rider), IVP_OK);
    for (int i = 0; i < 15; ++i) ivp_environment_simulate_one_psi(env);
    ivp_character_state_t st;
    IVP_ASSERT_EQ(ivp_character_get_state(env, rider, &st), IVP_OK);
    IVP_ASSERT_TRUE(st.is_grounded && st.support_target == IVP_SPATIAL_HIT_SOFTBODY);
    const uint32_t original_face = st.support_soft_element;
    IVP_ASSERT_TRUE(original_face >= 4 && original_face < 8);
    /* Stretch only the first tet. The third one now occupies the old index. */
    const ivp_vec3r_t displaced = ivp_vec3r(-8, -4, 0);
    IVP_ASSERT_EQ(ivp_softbody_set_node_position(env, soft, 3, &displaced, true), IVP_OK);
    ivp_environment_simulate_one_psi(env);
    ivp_softbody_stats_t stats;
    IVP_ASSERT_EQ(ivp_softbody_get_stats(env, soft, &stats), IVP_OK);
    IVP_ASSERT_EQ(stats.tear_count, 1u);
    IVP_ASSERT_EQ(ivp_character_get_state(env, rider, &st), IVP_OK);
    IVP_ASSERT_EQ(st.support_soft_element, original_face - 4u);
    ivp_environment_simulate_one_psi(env);
    IVP_ASSERT_EQ(ivp_character_get_state(env, rider, &st), IVP_OK);
    IVP_ASSERT_TRUE(st.is_grounded);
    IVP_ASSERT_NEAR(st.position_ws.k[0], 0, 0.01);
    IVP_ASSERT_EQ(ivp_softbody_destroy(env, soft), IVP_OK);
    IVP_ASSERT_EQ(ivp_character_get_state(env, rider, &st), IVP_OK);
    IVP_ASSERT_FALSE(st.is_grounded);
    IVP_ASSERT_EQ(st.support_target, IVP_SPATIAL_HIT_NONE);
    ivp_character_input_t input;
    ivp_character_input_init(&input);
    input.jump_requested = true;
    IVP_ASSERT_EQ(ivp_character_set_input(env, rider, &input), IVP_OK);
    ivp_environment_simulate_one_psi(env);
    IVP_ASSERT_EQ(ivp_character_get_state(env, rider, &st), IVP_OK);
    IVP_ASSERT_TRUE(st.linear_velocity_ws.k[1] < 0);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(sd.mesh);
}
#endif

IVP_TEST(kcc_basis_and_slope_use_selected_math)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    IVP_ASSERT_NOT_NULL(env);
    ivp_character_desc_t cd;
    ivp_character_desc_init(&cd);
    cd.use_explicit_up = true;
    cd.up_dir_ws = ivp_vec3r(0, 1, 0);
    /* With +Y up the initial forward is +Z. Check the actual capsule frame
     * and double slope cutoff without a quaternion round trip. */
    for (int i = 1; i <= 96; ++i) {
        cd.yaw = cd.max_slope_rad = (ivp_real_t)i / 64;
        ivp_character_handle_t ch;
        IVP_ASSERT_EQ(ivp_character_create(env, &cd, &ch), IVP_OK);
        ivp_transform_r_t pose;
        IVP_ASSERT_TRUE(ivp_char_eval_capsule_at(env, ch.slot, 0, true, &pose,
                                                 NULL, NULL, NULL, NULL));
        IVP_ASSERT_EQ(pose.rot.rows[0].k[2], (ivp_real_t)ivp_sind(cd.yaw));
        IVP_ASSERT_EQ(pose.rot.rows[2].k[2], (ivp_real_t)ivp_cosd(cd.yaw));
        IVP_ASSERT_EQ(env->pl->char_system->chars[ch.slot].num.cos_max_slope,
                      ivp_cosd(cd.max_slope_rad));
        IVP_ASSERT_EQ(ivp_character_destroy(env, ch), IVP_OK);
    }
    ivp_environment_destroy(env);
}

IVP_TEST(kcc_handoff_inherits_platform_motion)
{
    ivp_world_t *w = make_yup_world(8u);
    ivp_shape_t *floor = make_box_shape(3, 0.25, 3);
    ivp_body_h_t platform = add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    cd.position_ws = ivp_vec3r(0, IVP_REAL(0.95), 0);
    ivp_char_h_t rider = ivp_world_create_character(w, &cd, NULL);
    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    const ivp_vec3r_t pos = ivp_vec3r((ivp_real_t)(2.0 / 60.0), IVP_REAL(-0.25), 0);
    const ivp_quatr_t rot = make_axis_angle_quat(0, 1, 0, 1.2 / 60.0);
    IVP_ASSERT_EQ(ivp_world_body_beam(w, platform, &pos, &rot, true), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_char_state_t st;
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, rider, &st), IVP_OK);
    IVP_ASSERT_TRUE(st.is_grounded);
    IVP_ASSERT_NEAR(st.ground_velocity_ws.k[0], 2, 0.001);
    IVP_ASSERT_NEAR(st.linear_velocity_ws.k[0], 2, 0.001);
    ivp_body_h_t body = ivp_world_character_handoff_to_body(w, rider, NULL, 2, false, NULL);
    ivp_vec3r_t v;
    ivp_vec3f_t omega;
    IVP_ASSERT_EQ(ivp_world_body_get_velocity(w, body, &v, &omega), IVP_OK);
    IVP_ASSERT_NEAR(v.k[0], 2, 0.001);
    IVP_ASSERT_NEAR(omega.k[1], 1.2, 0.001);
    ivp_shape_release(floor);
    ivp_world_destroy(w);
}

IVP_TEST(kcc_inactive_pose_does_not_replay_last_step)
{
    ivp_world_t *w = make_yup_world(8u);
    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    ivp_char_h_t ch = ivp_world_create_character(w, &cd, NULL);
    ivp_character_input_t input;
    ivp_character_input_init(&input);
    input.desired_velocity_ws = ivp_vec3r(6, 0, 0);
    input.yaw_rate = 2;
    IVP_ASSERT_EQ(ivp_world_character_set_input(w, ch, &input), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_char_state_t before, paused;
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &before), IVP_OK);
    IVP_ASSERT_TRUE(before.position_ws.k[0] > 0);
    IVP_ASSERT_EQ(ivp_world_character_set_active(w, ch, false), IVP_OK);
    for (int i = 0; i < 2; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        const ivp_time_t mid = ivp_world_next_psi_time(w) - 0.5 / 60.0;
        IVP_ASSERT_EQ(ivp_world_character_get_state_at(w, ch, mid, &paused), IVP_OK);
        IVP_ASSERT_FALSE(paused.active);
        IVP_ASSERT_EQ(paused.position_ws.k[0], before.position_ws.k[0]);
        IVP_ASSERT_EQ(paused.yaw, before.yaw);
    }
    ivp_world_destroy(w);
}

IVP_TEST(kcc_wall_impact_applied_once)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_shape_t *wall = make_box_shape(0.5, 0.1, 10);
    add_box(w, wall, 1, 1.5, 0.35, 0, 1, true, 0.5);
    ivp_world_char_desc_t d;
    ivp_world_char_desc_init(&d);
    d.gravity_scale = 0;
    d.position_ws = ivp_vec3r(0, 0, 0);
    ivp_char_h_t ch = ivp_world_create_character(w, &d, NULL);
    ivp_character_input_t input;
    ivp_character_input_init(&input);
    input.desired_velocity_ws = ivp_vec3r(10, 0, 0);
    IVP_ASSERT_EQ(ivp_world_character_set_input(w, ch, &input), IVP_OK);
    ivp_world_char_state_t state;
    for (int i = 0; i < 12; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
        if (state.ragdoll_recommended) break;
    }
    IVP_ASSERT_TRUE(state.ragdoll_recommended);
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.5), NULL);
    IVP_ASSERT_NOT_NULL(ball);
    ivp_body_h_t b = ivp_world_character_handoff_to_body(w, ch, ball, 3, true, NULL);
    ivp_shape_release(ball);
    ivp_vec3r_t v;
    ivp_vec3f_t omega;
    IVP_ASSERT_EQ(ivp_world_body_get_velocity(w, b, &v, &omega), IVP_OK);
    const double j = (double)state.last_impact_impulse_ws.k[0];
    IVP_ASSERT_NEAR(v.k[0], 10.0 + j / (double)d.mass, 1e-4);
    /* An off-center hit must use the override sphere's inertia. The norm
     * is independent of the rotation from world space to core space. */
    const double arm = (double)state.last_impact_point_ws.k[1] - (double)state.position_ws.k[1];
    const double inertia = 0.4 * (double)d.mass * 0.5 * 0.5;
    const double spin = hypot(hypot((double)omega.k[0], (double)omega.k[1]), (double)omega.k[2]);
    IVP_ASSERT_TRUE(fabs(arm) > 0.01);
    IVP_ASSERT_NEAR(spin, fabs(arm * j) / inertia, 0.001);
    ivp_shape_release(wall);
    ivp_world_destroy(w);
}

IVP_TEST(kcc_teleport_clears_support_and_handoff_retains_spin)
{
    ivp_world_t *w = make_yup_world(8u);
    ivp_shape_t *floor = make_box_shape(5, 0.25, 5);
    add_box(w, floor, 1, 0, -0.25, 0, 1, true, 0.5);
    ivp_world_char_desc_t d;
    ivp_world_char_desc_init(&d);
    d.client_id = 2;
    d.position_ws = ivp_vec3r(0, IVP_REAL(0.95), 0);
    ivp_char_h_t ch = ivp_world_create_character(w, &d, NULL);
    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_char_state_t state;
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
    IVP_ASSERT_TRUE(state.is_grounded);
    const ivp_vec3r_t air = ivp_vec3r(0, 50, 0);
    IVP_ASSERT_EQ(ivp_world_character_teleport(w, ch, &air, 0, true), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
    IVP_ASSERT_FALSE(state.is_grounded);
    IVP_ASSERT_EQ(state.ground_state, IVP_CHAR_GROUND_AIRBORNE);
    IVP_ASSERT_EQ(state.support_target, IVP_SPATIAL_HIT_NONE);
    ivp_character_input_t input;
    ivp_character_input_init(&input);
    input.jump_requested = true;
    input.jump_speed = 5;
    input.yaw_rate = 3;
    IVP_ASSERT_EQ(ivp_world_character_set_input(w, ch, &input), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch, &state), IVP_OK);
    IVP_ASSERT_TRUE(state.linear_velocity_ws.k[1] < 0);
    const ivp_body_h_t body = ivp_world_character_handoff_to_body(w, ch, NULL, 3, true, NULL);
    ivp_world_body_state_t bs;
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, body, &bs), IVP_OK);
    IVP_ASSERT_NEAR(bs.angular_velocity.k[1], 3.0, 1e-5);
    ivp_shape_release(floor);
    ivp_world_destroy(w);
}

/* A ball that rolls against the feet moves slowly; the speed of its surface is not the
 * speed of an impact, and must not knock the character over. */
IVP_TEST(kcc_rolling_balls_at_the_feet_are_no_impact)
{
    static const double k_radius[4] = { 0.08, 0.1, 0.12, 0.15 }, k_mass[3] = { 3, 10, 30 };
    static const double k_speed[3] = { 2, 4, 6 };
    ivp_shape_t *floor = make_box_shape(90, 0.5, 90);
    for (int c = 0; c < 36; ++c) {
        const double radius = k_radius[c / 9], speed = k_speed[c % 3];
        ivp_shape_t *ball = ivp_shape_create_ball((ivp_real_t)radius, NULL);
        ivp_world_t *w = make_yup_world(8u);
        add_box(w, floor, 1, 0, 0, 0, 1, true, 0.5);
        const ivp_char_h_t ch = add_character(w, 0, 1.42, 0);
        for (int i = 0; i < 20; ++i) ivp_world_step_psi(w);
        const ivp_body_h_t body = add_box(w, ball, 3, -2, 0.52 + radius, 0.05, k_mass[c / 3 % 3], false, 0.5);
        const ivp_vec3r_t v = ivp_vec3r((ivp_real_t)speed, 0, 0);
        IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, body, &v, NULL), IVP_OK);
        for (int i = 0; i < 200; ++i) {
            ivp_world_step_psi(w);
            const ivp_world_char_state_t st = rider_state(w, ch);
            IVP_ASSERT_FALSE(st.ragdoll_recommended);
            IVP_ASSERT_TRUE((double)st.peak_impact_speed < 2.0 * speed);
        }
        ivp_world_destroy(w);
        ivp_shape_release(ball);
    }
    ivp_shape_release(floor);
}

/* A body that crosses the character within one step is an impact all the same. */
IVP_TEST(kcc_fast_bodies_never_pass_unnoticed)
{
    static const double k_speed[3] = { 40, 80, 320 };
    ivp_shape_t *floor = make_box_shape(40, 0.5, 40);
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.1), NULL);
    for (int c = 0; c < 60; ++c) {
        const double speed = k_speed[c / 20];
        ivp_world_t *w = make_yup_world(8u);
        add_box(w, floor, 1, 0, 0, 0, 1, true, 0.5);
        const ivp_char_h_t ch = add_character(w, 0, 1.42, 0);
        for (int i = 0; i < 20; ++i) ivp_world_step_psi(w);
        const ivp_body_h_t body = add_box(w, ball, 3, -5 - (c % 20) * speed / 60.0 / 20.0, 1.42, 0, 10, false, 0.5);
        const ivp_vec3r_t v = ivp_vec3r((ivp_real_t)speed, IVP_REAL(1.0), 0);
        IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, body, &v, NULL), IVP_OK);
        double peak = 0.0;
        for (int i = 0; i < 14; ++i) {
            ivp_world_step_psi(w);
            peak = fmax(peak, (double)rider_state(w, ch).peak_impact_speed);
        }
        IVP_ASSERT_TRUE(peak > 0.5 * speed);
        ivp_world_destroy(w);
    }
    ivp_shape_release(ball);
    ivp_shape_release(floor);
}

IVP_TEST(kcc_teleport_can_keep_the_speed_of_a_platform)
{
    ivp_world_t *w = make_yup_world(8u);
    ivp_shape_t *shape = make_box_shape(20, 0.5, 20);
    const ivp_body_h_t platform = add_box(w, shape, 1, 0, 0, 0, 1e6, false, 0.5);
    const ivp_char_h_t ch = add_character(w, 0, 1.42, 0);
    const ivp_vec3r_t v = ivp_vec3r(5, (ivp_real_t)(9.81 / 60.0), 0);
    for (int i = 0; i < 90; ++i) {
        IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, platform, &v, NULL), IVP_OK);
        ivp_world_step_psi(w);
    }
    IVP_ASSERT_TRUE(rider_state(w, ch).is_grounded);
    for (int reset = 0; reset < 2; ++reset) {
        const ivp_vec3r_t air = ivp_vec3r(0, 60, 100);
        IVP_ASSERT_EQ(ivp_world_character_teleport(w, ch, &air, 0, reset != 0), IVP_OK);
        ivp_world_step_psi(w);
        IVP_ASSERT_NEAR(rider_state(w, ch).linear_velocity_ws.k[0], reset ? 0.0 : 5.0, 0.05);
    }
    ivp_world_destroy(w);
    ivp_shape_release(shape);
}

IVP_TEST(kcc_needs_an_up_direction)
{
    ivp_world_t *w = make_yup_world(8u);
    ivp_world_char_desc_t d;
    ivp_world_char_desc_init(&d);
    d.use_explicit_up = true;
    d.up_dir_ws = ivp_vec3r(0, 0, 0);
    ivp_result_t rc = IVP_OK;
    (void)ivp_world_create_character(w, &d, &rc);
    IVP_ASSERT_EQ(rc, IVP_ERR_INVALID_ARG);
    ivp_world_destroy(w);
}

#if IVP_ENABLE_TERRAIN
/* Ground raised around a standing character carries it up, next to a seam too. */
IVP_TEST(kcc_raised_ground_lifts_the_character_out)
{
    enum { D = 8 };
    static const double k_voxel[3] = { 0.25, 0.5, 1.0 }, k_off[5] = { 0, 0.01, 0.1, 0.3, 1 };
    for (int c = 0; c < 15; ++c) {
        const double vs = k_voxel[c / 5], seam = D * vs;
        ivp_world_t *w = make_yup_world(16u);
        ivp_result_t rc = IVP_OK;
        ivp_terrain_desc_t td;
        ivp_terrain_desc_init(&td);
        td.client_id = 1;
        td.tiles_x = 2;
        td.tiles_y = td.tiles_z = 1;
        td.tile_size[0] = td.tile_size[1] = td.tile_size[2] = (float)seam;
        const ivp_terrain_h_t terrain = ivp_world_create_terrain(w, &td, &rc);
        IVP_ASSERT_EQ(rc, IVP_OK);
        ivp_char_h_t ch = add_character(w, seam + k_off[c % 5], 2 * vs + 0.95, seam / 2);
        for (int pass = 0; pass < 2; ++pass) {
            for (int t = 0; t < 2; ++t) {
                uint8_t occ[D * D * D];
                for (int i = 0; i < D * D * D; ++i) occ[i] = (uint8_t)(i / (D * D) < 2 + pass);
                const float origin[3] = { (float)(t * seam), 0.0f, 0.0f };
                ivp_terrain_tile_asset_t *tile =
                    ivp_terrain_tile_build_from_voxels(occ, D, D, D, (ivp_real_t)vs, origin, true, &rc);
                IVP_ASSERT_NOT_NULL(tile);
                IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, terrain, (uint32_t)t, 0, 0, tile, NULL), IVP_OK);
                ivp_terrain_tile_release(tile);
            }
            for (int i = 0; i < 60; ++i) ivp_world_step_psi(w);
            const ivp_world_char_state_t st = rider_state(w, ch);
            IVP_ASSERT_FALSE(st.is_crushed);
            IVP_ASSERT_TRUE((double)st.position_ws.k[1] - 0.9 > (2 + pass) * vs - 0.05);
        }
        ivp_world_destroy(w);
    }
}
#endif

IVP_TEST(kcc_step_up_step_down_and_corner_crease)
{
    ivp_world_t *w = make_yup_world(16u);

    ivp_shape_t *floor_sh = make_box_shape(15.0, 0.25, 10.0);
    ivp_shape_t *step_sh  = make_box_shape(1.0, 0.125, 3.0);
    ivp_shape_t *wall_sh  = make_box_shape(0.5, 1.5, 3.0);
    ivp_shape_t *cwall_x  = make_box_shape(0.25, 2.0, 4.0);
    ivp_shape_t *cwall_z  = make_box_shape(4.0, 2.0, 0.25);

    add_box(w, floor_sh, 1u, 0.0, -0.25, 0.0, 1.0, true, 0.8);
    add_box(w, step_sh,  2u, 2.0,  0.125, 0.0, 1.0, true, 0.8);
    add_box(w, step_sh,  3u, 4.0,  0.375, 0.0, 1.0, true, 0.8);
    add_box(w, step_sh,  4u, 6.0,  0.625, 0.0, 1.0, true, 0.8);
    add_box(w, wall_sh,  5u, 7.6,  1.5,   0.0, 1.0, true, 0.8);

    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    cd.client_id = 500u;
    cd.radius = IVP_REAL(0.35);
    cd.half_height = IVP_REAL(0.55);
    cd.step_height = IVP_REAL(0.35);
    cd.step_down_height = IVP_REAL(0.40);
    cd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.95), IVP_REAL(0.0));

    ivp_char_h_t ch = ivp_world_create_character(w, &cd, NULL);
    IVP_ASSERT_TRUE(ivp_char_h_is_valid(ch));

    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_char_state_t st;
    ivp_world_character_get_state(w, ch, &st);
    IVP_ASSERT_TRUE(st.is_grounded && st.ground_state == IVP_CHAR_GROUND_ON_GROUND);

    ivp_character_input_t inp;
    ivp_character_input_init(&inp);
    inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(3.5), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_character_set_input(w, ch, &inp);

    for (int i = 0; i < 140; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_character_get_state(w, ch, &st);
    IVP_ASSERT_TRUE((double)st.position_ws.k[0] > 5.5 && (double)st.position_ws.k[0] < 7.1);
    IVP_ASSERT_TRUE((double)st.position_ws.k[1] > 1.55);
    IVP_ASSERT_TRUE(st.is_grounded);

    inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(-2.5), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_character_set_input(w, ch, &inp);
    int grounded_down_frames = 0;
    for (int i = 0; i < 150; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_character_get_state(w, ch, &st);
        if (st.is_grounded) grounded_down_frames++;
    }
    IVP_ASSERT_TRUE((double)st.position_ws.k[0] < 1.0 && (double)st.position_ws.k[1] < 1.05);
    IVP_ASSERT_TRUE(grounded_down_frames > 120);

    /* 3-plane corner crease test: walk diagonally into 90-deg corner at x = 2.0, z = 8.0 */
    add_box(w, cwall_x, 6u,  2.25, 1.5, 6.0, 1.0, true, 0.5); /* inner face x = 2.0 */
    add_box(w, cwall_z, 7u,  0.0,  1.5, 8.25, 1.0, true, 0.5); /* inner face z = 8.0 */
    cd.client_id = 501u;
    cd.position_ws = ivp_vec3r(IVP_REAL(0.8), IVP_REAL(0.95), IVP_REAL(6.8));
    ivp_char_h_t ch_corner = ivp_world_create_character(w, &cd, NULL);
    inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(0.0), IVP_REAL(4.0));
    ivp_world_character_set_input(w, ch_corner, &inp);
    for (int i = 0; i < 60; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_character_get_state(w, ch_corner, &st);
    IVP_ASSERT_TRUE((double)st.position_ws.k[0] <= 2.0 - 0.30);
    IVP_ASSERT_TRUE((double)st.position_ws.k[2] <= 8.0 - 0.30);
    IVP_ASSERT_TRUE(st.is_grounded);

    /* Low ceiling over a step blocks step-up cleanly without teleporting into ceiling */
    add_box(w, step_sh, 8u, -4.0, 0.125, 6.0, 1.0, true, 0.8); /* top y = 0.25 */
    add_box(w, step_sh, 9u, -4.0, 2.00,  6.0, 1.0, true, 0.8); /* bottom y = 1.875 (< 0.25 + 1.80) */
    cd.client_id = 502u;
    cd.position_ws = ivp_vec3r(IVP_REAL(-6.2), IVP_REAL(0.95), IVP_REAL(6.0));
    ivp_char_h_t ch_low = ivp_world_create_character(w, &cd, NULL);
    inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_character_set_input(w, ch_low, &inp);
    for (int i = 0; i < 50; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_character_get_state(w, ch_low, &st);
    IVP_ASSERT_TRUE((double)st.position_ws.k[1] < 1.05); /* never climbed into low ceiling */

    ivp_shape_release(floor_sh);
    ivp_shape_release(step_sh);
    ivp_shape_release(wall_sh);
    ivp_shape_release(cwall_x);
    ivp_shape_release(cwall_z);
    ivp_world_destroy(w);
}

IVP_TEST(kcc_slope_limit_and_steep_slide)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_shape_t *ramp_sh = make_box_shape(4.0, 0.2, 2.5);
    ivp_shape_t *floor_sh = make_box_shape(12.0, 0.25, 12.0);
    add_box(w, floor_sh, 1u, 0.0, -0.25, 0.0, 1.0, true, 0.8);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 10u;
    bd.shape = ramp_sh;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(3.5), IVP_REAL(1.5), IVP_REAL(0.0));
    bd.orientation = make_axis_angle_quat(0.0, 0.0, 1.0, 30.0 * M2_PI / 180.0);
    ivp_world_create_body(w, &bd, NULL);

    bd.client_id = 11u;
    bd.position = ivp_vec3r(IVP_REAL(3.5), IVP_REAL(2.5), IVP_REAL(8.0));
    bd.orientation = make_axis_angle_quat(0.0, 0.0, 1.0, 60.0 * M2_PI / 180.0);
    ivp_world_create_body(w, &bd, NULL);

    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    cd.client_id = 601u;
    cd.max_slope_rad = (ivp_real_t)(45.0 * M2_PI / 180.0);
    cd.position_ws = ivp_vec3r(IVP_REAL(1.5), IVP_REAL(1.8), IVP_REAL(0.0));
    ivp_char_h_t ch_walk = ivp_world_create_character(w, &cd, NULL);

    cd.client_id = 602u;
    cd.position_ws = ivp_vec3r(IVP_REAL(3.2), IVP_REAL(3.2), IVP_REAL(8.0));
    ivp_char_h_t ch_steep = ivp_world_create_character(w, &cd, NULL);

    ivp_character_input_t inp;
    ivp_character_input_init(&inp);
    inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_character_set_input(w, ch_walk, &inp);
    ivp_world_character_set_input(w, ch_steep, &inp);

    bool saw_steep_state = false;
    double steep_x0 = 0.0, steep_y0 = 0.0;
    for (int i = 0; i < 80; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_char_state_t sb;
        ivp_world_character_get_state(w, ch_steep, &sb);
        if (!saw_steep_state && sb.ground_state == IVP_CHAR_GROUND_ON_STEEP_SLOPE) {
            saw_steep_state = true;
            steep_x0 = (double)sb.position_ws.k[0];
            steep_y0 = (double)sb.position_ws.k[1];
        }
    }

    ivp_world_char_state_t sa, sb;
    ivp_world_character_get_state(w, ch_walk, &sa);
    ivp_world_character_get_state(w, ch_steep, &sb);
    IVP_ASSERT_TRUE(sa.is_grounded && (double)sa.position_ws.k[0] > 3.5 && (double)sa.position_ws.k[1] > 2.4);
    IVP_ASSERT_TRUE(saw_steep_state);
    IVP_ASSERT_TRUE((double)sb.position_ws.k[1] < steep_y0 - 0.5 &&
                    (double)sb.position_ws.k[0] < steep_x0 - 0.25);

    ivp_shape_release(ramp_sh);
    ivp_shape_release(floor_sh);
    ivp_world_destroy(w);
}

IVP_TEST(kcc_up_vector_pole_crossing_zero_g_and_input_validation)
{
    /* Part A: Sideways gravity (-X) -> automatic +X up_dir */
    {
        ivp_world_config_t cfg;
        ivp_world_config_init(&cfg);
        cfg.gravity = ivp_vec3r(IVP_REAL(-9.81), IVP_REAL(0.0), IVP_REAL(0.0));
        cfg.delta_psi_time = (ivp_real_t)(1.0 / 60.0);
        cfg.arena_capacity = 16u * 1024u * 1024u;
        ivp_world_t *w = ivp_world_create(&cfg, NULL);

        ivp_shape_t *wall_floor = make_box_shape(0.25, 6.0, 10.0);
        ivp_shape_t *side_step  = make_box_shape(0.125, 4.0, 2.0);
        add_box(w, wall_floor, 1u, -0.25, 0.0, 0.0, 1.0, true, 0.8);
        add_box(w, side_step,  2u,  0.125, 0.0, 3.0, 1.0, true, 0.8);

        ivp_world_char_desc_t cd;
        ivp_world_char_desc_init(&cd);
        cd.client_id = 700u;
        cd.use_explicit_up = false;
        cd.position_ws = ivp_vec3r(IVP_REAL(1.1), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_char_h_t ch = ivp_world_create_character(w, &cd, NULL);

        for (int i = 0; i < 30; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_char_state_t st;
        ivp_world_character_get_state(w, ch, &st);
        IVP_ASSERT_TRUE(st.is_grounded);
        IVP_ASSERT_NEAR(st.up_dir_ws.k[0], 1.0, 1e-4);

        ivp_character_input_t inp;
        ivp_character_input_init(&inp);
        inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(3.0));
        ivp_world_character_set_input(w, ch, &inp);
        for (int i = 0; i < 60; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_character_get_state(w, ch, &st);
        IVP_ASSERT_TRUE((double)st.position_ws.k[2] > 2.0 && (double)st.position_ws.k[0] > 1.12);

        inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
        inp.jump_speed = IVP_REAL(6.0);
        inp.jump_requested = true;
        ivp_world_character_set_input(w, ch, &inp);
        for (int i = 0; i < 12; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_character_get_state(w, ch, &st);
        IVP_ASSERT_TRUE(!st.is_grounded && (double)st.position_ws.k[0] > 1.6);

        /* Continuous planet pole crossing via parallel-transported basis_fwd_ws:
         * sweep up_dir_ws across +Z -> +Y -> -Z -> -Y -> +Z with zero 90-degree snap! */
        ivp_world_char_state_t prev_st;
        ivp_vec3r_t start_up = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
        IVP_ASSERT_EQ(ivp_world_character_set_up_dir(w, ch, &start_up, true), IVP_OK);
        ivp_world_character_get_state(w, ch, &prev_st);
        const int pole_steps = 72; /* 5 deg per step full 360-deg meridian loop */
        for (int s = 1; s <= pole_steps; ++s) {
            const double ang = (2.0 * M2_PI * (double)s) / (double)pole_steps;
            ivp_vec3r_t u = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)sin(ang), (ivp_real_t)cos(ang));
            IVP_ASSERT_EQ(ivp_world_character_set_up_dir(w, ch, &u, true), IVP_OK);
            ivp_world_char_state_t cur_st;
            ivp_world_character_get_state(w, ch, &cur_st);
            const double qdot = fabs((double)prev_st.orientation_ws.x * (double)cur_st.orientation_ws.x +
                                     (double)prev_st.orientation_ws.y * (double)cur_st.orientation_ws.y +
                                     (double)prev_st.orientation_ws.z * (double)cur_st.orientation_ws.z +
                                     (double)prev_st.orientation_ws.w * (double)cur_st.orientation_ws.w);
            IVP_ASSERT_TRUE(qdot > 0.99);
            prev_st = cur_st;
        }

        /* Non-finite input validation & extreme finite yaw O(1) wrap */
        {
            const ivp_real_t inf_v = (ivp_real_t)INFINITY;
            const ivp_real_t nan_v = (ivp_real_t)NAN;
            ivp_world_char_desc_t bad_cd;
            ivp_world_char_desc_init(&bad_cd);
            bad_cd.yaw = inf_v;
            ivp_result_t brc = IVP_OK;
            IVP_ASSERT_FALSE(ivp_char_h_is_valid(ivp_world_create_character(w, &bad_cd, &brc)));
            IVP_ASSERT_EQ(brc, IVP_ERR_INVALID_ARG);

            ivp_character_input_t bad_inp;
            ivp_character_input_init(&bad_inp);
            bad_inp.desired_velocity_ws.k[0] = nan_v;
            IVP_ASSERT_EQ(ivp_world_character_set_input(w, ch, &bad_inp), IVP_ERR_INVALID_ARG);

            ivp_vec3r_t bad_up = ivp_vec3r(nan_v, IVP_REAL(1.0), IVP_REAL(0.0));
            IVP_ASSERT_EQ(ivp_world_character_set_up_dir(w, ch, &bad_up, true), IVP_ERR_INVALID_ARG);

            ivp_vec3r_t tp = ivp_vec3r(IVP_REAL(2.0), IVP_REAL(0.0), IVP_REAL(0.0));
            IVP_ASSERT_EQ(ivp_world_character_teleport(w, ch, &tp, inf_v, true), IVP_ERR_INVALID_ARG);
            IVP_ASSERT_EQ(ivp_world_character_teleport(w, ch, &tp, (ivp_real_t)1.0e9, true), IVP_OK);
            ivp_world_character_get_state(w, ch, &st);
            IVP_ASSERT_TRUE(fabs((double)st.yaw) <= M2_PI + 1e-3);
        }

        ivp_shape_release(wall_floor);
        ivp_shape_release(side_step);
        ivp_world_destroy(w);
    }

    /* Part B: Zero-gravity KCC must NOT apply phantom 9.81 m/s^2 downward weight! */
    {
        ivp_world_config_t cfg;
        ivp_world_config_init(&cfg);
        cfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
        cfg.delta_psi_time = (ivp_real_t)(1.0 / 60.0);
        cfg.arena_capacity = 8u * 1024u * 1024u;
        ivp_world_t *w = ivp_world_create(&cfg, NULL);
        ivp_shape_t *box_sh = make_box_shape(1.0, 0.25, 1.0);
        ivp_body_h_t raft = add_box(w, box_sh, 750u, 0.0, 0.0, 0.0, 10.0, false, 0.5);

        ivp_world_char_desc_t cd;
        ivp_world_char_desc_init(&cd);
        cd.client_id = 751u;
        cd.mass = IVP_REAL(80.0);
        cd.use_explicit_up = true;
        cd.up_dir_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
        cd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.16), IVP_REAL(0.0));
        (void)ivp_world_create_character(w, &cd, NULL);

        for (int i = 0; i < 30; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_body_state_t rst;
        ivp_world_body_get_state(w, raft, &rst);
        IVP_ASSERT_NEAR(rst.position.k[1], 0.0, 0.02);
        IVP_ASSERT_NEAR(rst.linear_velocity.k[1], 0.0, 0.05);

        ivp_shape_release(box_sh);
        ivp_world_destroy(w);
    }
}

IVP_TEST(kcc_platform_and_synchronous_two_way_rigid_coupling)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_shape_t *plat_sh = make_box_shape(3.0, 0.25, 3.0);
    ivp_shape_t *floor_sh = make_box_shape(12.0, 0.25, 12.0);
    ivp_shape_t *crate_sh = make_box_shape(0.5, 0.5, 0.5);
    ivp_shape_t *plank_sh = make_box_shape(2.5, 0.12, 0.8);

    /* Part A: Beamed moving & yaw-rotating turntable platform */
    ivp_body_h_t plat = add_box(w, plat_sh, 801u, 0.0, 0.0, 0.0, 100.0, true, 0.8);
    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    cd.client_id = 802u;
    cd.position_ws = ivp_vec3r(IVP_REAL(1.5), IVP_REAL(1.22), IVP_REAL(0.0));
    ivp_char_h_t ch_plat = ivp_world_create_character(w, &cd, NULL);

    for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_char_state_t st0;
    ivp_world_character_get_state(w, ch_plat, &st0);
    IVP_ASSERT_TRUE(st0.is_grounded && ivp_body_h_eq(st0.support_body, plat));

    const double dt = 1.0 / 60.0;
    const double vx = 2.0;
    const double omega = 1.2;
    for (int i = 1; i <= 45; ++i) {
        double t = (double)i * dt;
        ivp_vec3r_t ppos = ivp_vec3r((ivp_real_t)(vx * t), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_quatr_t pq = make_axis_angle_quat(0.0, 1.0, 0.0, omega * t);
        IVP_ASSERT_EQ(ivp_world_body_beam(w, plat, &ppos, &pq, true), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        if (i == 1) {
            /* From rest on an unrotated platform the yaw is the heading
             * of its normalized +Z axis, using the selected math backend. */
            ivp_transform_r_t pose;
            IVP_ASSERT_EQ(ivp_world_body_get_transform_at(w, plat, &pose), IVP_OK);
            const double x = pose.rot.rows[0].k[2], z = pose.rot.rows[2].k[2];
            const double inv = 1.0 / sqrt(x * x + z * z);
            ivp_world_char_state_t carried;
            IVP_ASSERT_EQ(ivp_world_character_get_state(w, ch_plat, &carried), IVP_OK);
            IVP_ASSERT_EQ(carried.yaw, (ivp_real_t)ivp_atan2d(x * inv, z * inv));
        }
    }
    ivp_world_char_state_t st1;
    ivp_world_character_get_state(w, ch_plat, &st1);
    const double expected_angle = omega * 45.0 * dt;
    IVP_ASSERT_TRUE(st1.is_grounded);
    IVP_ASSERT_NEAR(st1.yaw, expected_angle, 0.15);
    const double exp_x = vx * 45.0 * dt + 1.5 * cos(expected_angle);
    const double exp_z = -1.5 * sin(expected_angle);
    IVP_ASSERT_NEAR(st1.position_ws.k[0], exp_x, 0.25);
    IVP_ASSERT_NEAR(st1.position_ws.k[2], exp_z, 0.25);

    /* Part B: Hinged seesaw plank (two-way standing weight tips seesaw!) */
    ivp_body_h_t seesaw = add_box(w, plank_sh, 810u, 0.0, 2.0, 12.0, 20.0, false, 0.8);
    ivp_joint_desc_t jd;
    ivp_joint_desc_init(&jd, IVP_JOINT_HINGE);
    jd.body_a = ivp_body_invalid();
    jd.body_b = seesaw;
    jd.use_world_anchor = true;
    jd.anchor_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(12.0));
    jd.axis_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
    ivp_joint_h_t jh = ivp_world_create_joint(w, &jd, NULL);
    IVP_ASSERT_TRUE(ivp_joint_h_is_valid(jh));

    cd.client_id = 811u;
    cd.mass = IVP_REAL(80.0);
    cd.position_ws = ivp_vec3r(IVP_REAL(1.8), IVP_REAL(3.08), IVP_REAL(12.0));
    (void)ivp_world_create_character(w, &cd, NULL);

    /* Part C: Dynamic crate push on floor */
    add_box(w, floor_sh, 820u, 0.0, -0.25, 20.0, 1.0, true, 0.3);
    ivp_body_h_t crate = add_box(w, crate_sh, 821u, 1.4, 0.51, 20.0, 8.0, false, 0.2);
    cd.client_id = 822u;
    cd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.92), IVP_REAL(20.0));
    ivp_char_h_t ch_push = ivp_world_create_character(w, &cd, NULL);
    ivp_character_input_t pinp;
    ivp_character_input_init(&pinp);
    pinp.desired_velocity_ws = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_character_set_input(w, ch_push, &pinp);

    for (int i = 0; i < 60; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);

    ivp_transform_r_t sxf;
    ivp_world_body_get_transform_at(w, seesaw, &sxf);
    ivp_vec3r_t tip_os = ivp_vec3r(IVP_REAL(2.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_vec3r_t tip_ws;
    ivp_transform_point(&tip_ws, &sxf, &tip_os);
    IVP_ASSERT_TRUE((double)tip_ws.k[1] < 1.65);

    ivp_world_body_state_t cst;
    ivp_world_body_get_state(w, crate, &cst);
    IVP_ASSERT_TRUE((double)cst.position.k[0] > 2.2);

    ivp_shape_release(plat_sh);
    ivp_shape_release(floor_sh);
    ivp_shape_release(crate_sh);
    ivp_shape_release(plank_sh);
    ivp_world_destroy(w);

    /* Part D: Direct ivp_environment_t Priority-460 synchronous push invariant:
     * KCC impulses must NEVER pollute core->speed_change / rot_speed_change! */
    {
        ivp_environment_config_t ecfg;
        ivp_environment_config_init(&ecfg);
        ecfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
        ecfg.delta_psi_time = (ivp_real_t)(1.0 / 60.0);
        ivp_environment_t *env = ivp_environment_create(&ecfg);
        IVP_ASSERT_NOT_NULL(env);

        ivp_compact_surface_t *fl_s = ivp_build_box_surface(NULL, 10.0f, 0.25f, 10.0f);
        ivp_compact_surface_t *cr_s = ivp_build_box_surface(NULL, 0.5f, 0.5f, 0.5f);
        ivp_surman_polygon_t fl_sm, cr_sm;
        ivp_surman_polygon_init(&fl_sm, fl_s);
        ivp_surman_polygon_init(&cr_sm, cr_s);

        ivp_object_template_t tmpl;
        ivp_object_template_init(&tmpl);
        tmpl.type = IVP_OBJECT_POLYGON;
        tmpl.physical_unmoveable = true;
        tmpl.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-0.25), IVP_REAL(0.0));
        ivp_object_t *fl_obj = ivp_environment_create_object(env, &tmpl, &fl_sm.base);

        ivp_object_template_init(&tmpl);
        tmpl.type = IVP_OBJECT_POLYGON;
        tmpl.mass = IVP_REAL(8.0);
        tmpl.material.friction = IVP_REAL(0.2);
        tmpl.position = ivp_vec3r(IVP_REAL(1.0), IVP_REAL(0.51), IVP_REAL(0.0));
        ivp_object_t *cr_obj = ivp_environment_create_object(env, &tmpl, &cr_sm.base);
        IVP_ASSERT_NOT_NULL(fl_obj);
        IVP_ASSERT_NOT_NULL(cr_obj);

        ivp_character_desc_t cdesc;
        ivp_character_desc_init(&cdesc);
        cdesc.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.92), IVP_REAL(0.0));
        ivp_character_handle_t ch = ivp_character_handle_invalid();
        IVP_ASSERT_EQ(ivp_character_create(env, &cdesc, &ch), IVP_OK);

        ivp_character_input_t cin;
        ivp_character_input_init(&cin);
        cin.desired_velocity_ws = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(0.0), IVP_REAL(0.0));
        IVP_ASSERT_EQ(ivp_character_set_input(env, ch, &cin), IVP_OK);

        for (int i = 0; i < 30; ++i) {
            ivp_environment_simulate_one_psi(env);
            const ivp_core_t *cc = ivp_object_get_core_const(cr_obj);
            IVP_ASSERT_EQ((double)cc->speed_change.k[0], 0.0);
            IVP_ASSERT_EQ((double)cc->speed_change.k[1], 0.0);
            IVP_ASSERT_EQ((double)cc->speed_change.k[2], 0.0);
            IVP_ASSERT_EQ((double)cc->rot_speed_change.k[0], 0.0);
            IVP_ASSERT_EQ((double)cc->rot_speed_change.k[1], 0.0);
            IVP_ASSERT_EQ((double)cc->rot_speed_change.k[2], 0.0);
        }
        ivp_vec3r_t cr_pos;
        ivp_object_get_position(cr_obj, &cr_pos);
        IVP_ASSERT_TRUE((double)cr_pos.k[0] > 1.3);

        ivp_environment_destroy(env);
        ivp_compact_surface_free(NULL, cr_s);
        ivp_compact_surface_free(NULL, fl_s);
    }
}

#if IVP_ENABLE_SOFTBODY
IVP_TEST(kcc_two_way_softbody_bridge_in_bus)
{
    double unloaded_mid_y = 0.0;
    double loaded_mid_y = 0.0;
    double char_y = 0.0;
    bool char_on_soft = false;

    for (int pass = 0; pass < 2; ++pass) {
        ivp_world_t *w = make_yup_world(16u);
        ivp_soft_mesh_t *bm = make_cloth_mesh_xz(7u, 3u, 0.8, 0.8);
        IVP_ASSERT_NOT_NULL(bm);

        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.client_id = 900u;
        sd.mesh = bm;
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(3.0), IVP_REAL(0.0));
        sd.material.density = IVP_REAL(600.0);
        sd.material.youngs_modulus = IVP_REAL(4.0e5);
        sd.material.bending_stiffness = IVP_REAL(2.0e2);
        sd.material.thickness = IVP_REAL(0.08);
        sd.material.strain_rate_damping = IVP_REAL(0.15);
        sd.self_collision = false;

        ivp_soft_h_t sh = ivp_world_create_softbody(w, &sd, NULL);
        IVP_ASSERT_TRUE(ivp_soft_h_is_valid(sh));

        for (uint32_t iz = 0u; iz < 3u; ++iz) {
            uint32_t left_node = iz * 7u + 0u;
            uint32_t right_node = iz * 7u + 6u;
            ivp_vec3r_t pl = ivp_vec3r(IVP_REAL(-2.4), IVP_REAL(3.0), (ivp_real_t)((double)iz * 0.8 - 0.8));
            ivp_vec3r_t pr = ivp_vec3r(IVP_REAL( 2.4), IVP_REAL(3.0), (ivp_real_t)((double)iz * 0.8 - 0.8));
            (void)ivp_world_attach_soft_node(w, sh, left_node, ivp_body_invalid(), &pl, IVP_REAL(0.0), IVP_REAL(0.0), NULL);
            (void)ivp_world_attach_soft_node(w, sh, right_node, ivp_body_invalid(), &pr, IVP_REAL(0.0), IVP_REAL(0.0), NULL);
        }

        ivp_char_h_t ch = ivp_char_invalid();
        if (pass == 1) {
            ivp_world_char_desc_t cd;
            ivp_world_char_desc_init(&cd);
            cd.client_id = 901u;
            cd.mass = IVP_REAL(75.0);
            cd.radius = IVP_REAL(0.35);
            cd.half_height = IVP_REAL(0.50);
            cd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(4.0), IVP_REAL(0.0));
            ch = ivp_world_create_character(w, &cd, NULL);
        }

        for (int i = 0; i < 90; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);

        ivp_softbody_stats_t sstat;
        ivp_world_softbody_get_stats(w, sh, &sstat);
        if (pass == 0) {
            unloaded_mid_y = (double)sstat.center_of_mass_ws.k[1];
        } else {
            loaded_mid_y = (double)sstat.center_of_mass_ws.k[1];
            ivp_world_char_state_t cst;
            ivp_world_character_get_state(w, ch, &cst);
            char_y = (double)cst.position_ws.k[1];
            char_on_soft = (cst.is_grounded && cst.support_target == IVP_SPATIAL_HIT_SOFTBODY);
        }

        ivp_soft_mesh_release(bm);
        ivp_world_destroy(w);
    }

    IVP_ASSERT_TRUE(loaded_mid_y < unloaded_mid_y - 0.08);
    IVP_ASSERT_TRUE(char_on_soft && char_y > 2.0);
}
#endif /* IVP_ENABLE_SOFTBODY */

IVP_TEST(kcc_crush_impact_stale_clear_and_atomic_ragdoll_handoff)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_shape_t *floor_sh = make_box_shape(12.0, 0.25, 12.0);
    ivp_shape_t *wall_sh  = make_box_shape(0.5, 2.0, 2.0);
    ivp_shape_t *ball_sh  = ivp_shape_create_ball(IVP_REAL(0.45), NULL);
    add_box(w, floor_sh, 1u, 0.0, -0.25, 0.0, 1.0, true, 0.7);

    /* Part A: Opposing crushing walls -> crush detection AND symmetric centering */
    ivp_body_h_t wleft  = add_box(w, wall_sh, 1001u, -1.2, 1.5, 0.0, 1.0, true, 0.5);
    ivp_body_h_t wright = add_box(w, wall_sh, 1002u,  1.2, 1.5, 0.0, 1.0, true, 0.5);

    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    cd.client_id = 1003u;
    cd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.95), IVP_REAL(0.0));
    ivp_char_h_t ch_crush = ivp_world_create_character(w, &cd, NULL);

    ivp_quatr_t qid = ivp_quatr_identity();
    for (int i = 1; i <= 25; ++i) {
        double off = 1.2 - (double)i * 0.025;
        ivp_vec3r_t pl = ivp_vec3r((ivp_real_t)(-off), IVP_REAL(1.5), IVP_REAL(0.0));
        ivp_vec3r_t pr = ivp_vec3r((ivp_real_t)( off), IVP_REAL(1.5), IVP_REAL(0.0));
        ivp_world_body_beam(w, wleft,  &pl, &qid, true);
        ivp_world_body_beam(w, wright, &pr, &qid, true);
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }
    ivp_world_char_state_t cst;
    ivp_world_character_get_state(w, ch_crush, &cst);
    IVP_ASSERT_TRUE(cst.is_crushed && cst.ground_state == IVP_CHAR_GROUND_CRUSHED && cst.ragdoll_recommended);
    IVP_ASSERT_NEAR(cst.position_ws.k[0], 0.0, 0.25);

    /* Part B: High-speed projectile impact & filter-preserving Active Ragdoll handoff */
    cd.client_id = 1010u;
    cd.ragdoll_impact_speed = IVP_REAL(8.0);
    cd.collision_group = 42;
    cd.layer_mask = 0x5u;
    cd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.95), IVP_REAL(6.0));
    ivp_char_h_t ch_hit = ivp_world_create_character(w, &cd, NULL);

    ivp_body_h_t proj = add_box(w, ball_sh, 1011u, -2.0, 1.15, 6.0, 80.0, false, 0.4);
    ivp_vec3r_t pvel = ivp_vec3r(IVP_REAL(18.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_body_set_velocity(w, proj, &pvel, NULL);

    bool recommended = false;
    for (int i = 0; i < 20 && !recommended; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_char_state_t hst;
        ivp_world_character_get_state(w, ch_hit, &hst);
        if (hst.ragdoll_recommended) recommended = true;
    }
    IVP_ASSERT_TRUE(recommended);

    ivp_result_t hres = IVP_OK;
    ivp_body_h_t ragdoll = ivp_world_character_handoff_to_body(
        w, ch_hit, NULL, 1012u, true, &hres);
    IVP_ASSERT_EQ(hres, IVP_OK);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ragdoll));
    IVP_ASSERT_FALSE(ivp_world_character_is_alive(w, ch_hit));

    /* Verify spawned ragdoll inherited collision_group = 42 & layer_mask = 0x5u via spatial filter */
    {
        ivp_world_body_state_t rst0;
        ivp_world_body_get_state(w, ragdoll, &rst0);
        IVP_ASSERT_TRUE((double)rst0.linear_velocity.k[0] > 4.0);

        ivp_vec3r_t rmin = ivp_vec3r(rst0.position.k[0] - IVP_REAL(1.0),
                                     rst0.position.k[1] - IVP_REAL(1.5),
                                     rst0.position.k[2] - IVP_REAL(1.0));
        ivp_vec3r_t rmax = ivp_vec3r(rst0.position.k[0] + IVP_REAL(1.0),
                                     rst0.position.k[1] + IVP_REAL(1.5),
                                     rst0.position.k[2] + IVP_REAL(1.0));
        ivp_world_spatial_filter_t f_same, f_layer_miss, f_layer_hit;
        ivp_world_spatial_filter_init(&f_same);
        f_same.collision_group = 42; /* must skip ragdoll */
        ivp_world_spatial_filter_init(&f_layer_miss);
        f_layer_miss.layer_mask = 0x2u; /* disjoint from 0x5u -> must skip ragdoll */
        ivp_world_spatial_filter_init(&f_layer_hit);
        f_layer_hit.layer_mask = 0x4u; /* overlaps 0x5u -> must find ragdoll */

        ivp_world_overlap_entry_t entries[16];
        const ivp_time_t now = ivp_world_time(w);
        size_t n_same = ivp_world_overlap_aabb_at(w, now, &rmin, &rmax, &f_same, entries, 16u);
        for (size_t i = 0u; i < n_same && i < 16u; ++i) {
            IVP_ASSERT_FALSE(entries[i].target == IVP_SPATIAL_HIT_RIGID && ivp_body_h_eq(entries[i].body, ragdoll));
        }
        size_t n_miss = ivp_world_overlap_aabb_at(w, now, &rmin, &rmax, &f_layer_miss, entries, 16u);
        for (size_t i = 0u; i < n_miss && i < 16u; ++i) {
            IVP_ASSERT_FALSE(entries[i].target == IVP_SPATIAL_HIT_RIGID && ivp_body_h_eq(entries[i].body, ragdoll));
        }
        size_t n_hit = ivp_world_overlap_aabb_at(w, now, &rmin, &rmax, &f_layer_hit, entries, 16u);
        bool found_ragdoll = false;
        for (size_t i = 0u; i < n_hit && i < 16u; ++i) {
            if (entries[i].target == IVP_SPATIAL_HIT_RIGID && ivp_body_h_eq(entries[i].body, ragdoll)) {
                found_ragdoll = true;
            }
        }
        IVP_ASSERT_TRUE(found_ragdoll);

        for (int i = 0; i < 25; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_body_state_t rst1;
        ivp_world_body_get_state(w, ragdoll, &rst1);
        IVP_ASSERT_TRUE((double)rst1.position.k[0] > (double)rst0.position.k[0] + 1.0);
    }

    /* Part C: Stale impact impulse MUST clear on calm subsequent PSIs */
    {
        ivp_world_char_desc_t scd;
        ivp_world_char_desc_init(&scd);
        scd.client_id = 1020u;
        scd.ragdoll_impact_speed = IVP_REAL(6.0);
        scd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.95), IVP_REAL(-6.0));
        ivp_char_h_t ch_stale = ivp_world_create_character(w, &scd, NULL);

        ivp_body_h_t proj2 = add_box(w, ball_sh, 1021u, -2.0, 1.15, -6.0, 60.0, false, 0.4);
        ivp_world_body_set_velocity(w, proj2, &pvel, NULL);

        bool got_hit = false;
        for (int i = 0; i < 20 && !got_hit; ++i) {
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            ivp_world_char_state_t sst;
            ivp_world_character_get_state(w, ch_stale, &sst);
            if (sst.ragdoll_recommended) got_hit = true;
        }
        IVP_ASSERT_TRUE(got_hit);
        /* Destroy projectile and step 3 calm PSIs -> stale impact impulse must be zeroed! */
        IVP_ASSERT_EQ(ivp_world_destroy_body(w, proj2), IVP_OK);
        for (int i = 0; i < 3; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_char_state_t calm_st;
        ivp_world_character_get_state(w, ch_stale, &calm_st);
        IVP_ASSERT_FALSE(calm_st.ragdoll_recommended);
        IVP_ASSERT_NEAR(calm_st.last_impact_impulse_ws.k[0], 0.0, 1e-9);
        IVP_ASSERT_NEAR(calm_st.last_impact_impulse_ws.k[1], 0.0, 1e-9);
        IVP_ASSERT_NEAR(calm_st.last_impact_impulse_ws.k[2], 0.0, 1e-9);
    }

    ivp_shape_release(floor_sh);
    ivp_shape_release(wall_sh);
    ivp_shape_release(ball_sh);
    ivp_world_destroy(w);

    /* Part D: Atomic handoff failure under OOM leaves character alive and active! */
    {
        ivp_world_config_t tiny_cfg;
        ivp_world_config_init(&tiny_cfg);
        tiny_cfg.arena_capacity = 256u * 1024u;
        tiny_cfg.initial_body_capacity = 8u;
        tiny_cfg.initial_joint_capacity = 4u;
        tiny_cfg.event_ring_capacity = 16u;
        ivp_world_t *tw = ivp_world_create(&tiny_cfg, NULL);
        IVP_ASSERT_NOT_NULL(tw);

        ivp_world_char_desc_t tcd;
        ivp_world_char_desc_init(&tcd);
        tcd.client_id = 1099u;
        tcd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
        ivp_char_h_t tch = ivp_world_create_character(tw, &tcd, NULL);
        IVP_ASSERT_TRUE(ivp_char_h_is_valid(tch));

        /* Exhaust tiny arena with rigid balls until body creation fails with OOM */
        ivp_shape_t *bsh = ivp_shape_create_ball(IVP_REAL(0.2), NULL);
        for (uint64_t k = 0u; k < 2000u; ++k) {
            ivp_body_desc_t bd;
            ivp_body_desc_init(&bd);
            bd.client_id = 2000u + k;
            bd.shape = bsh;
            bd.position = ivp_vec3r((ivp_real_t)((double)k * 3.0), IVP_REAL(10.0), IVP_REAL(0.0));
            bd.start_in_simulation = false;
            ivp_result_t brc = IVP_OK;
            if (!ivp_body_h_is_valid(ivp_world_create_body(tw, &bd, &brc))) break;
        }
        ivp_result_t hrc = IVP_OK;
        ivp_body_h_t fail_rb = ivp_world_character_handoff_to_body(
            tw, tch, bsh, 9999u, true, &hrc);
        IVP_ASSERT_FALSE(ivp_body_h_is_valid(fail_rb));
        IVP_ASSERT_EQ(hrc, IVP_ERR_OUT_OF_MEMORY);
        /* Character MUST still be alive AND active! */
        IVP_ASSERT_TRUE(ivp_world_character_is_alive(tw, tch));
        ivp_world_char_state_t tst;
        IVP_ASSERT_EQ(ivp_world_character_get_state(tw, tch, &tst), IVP_OK);
        IVP_ASSERT_TRUE(tst.active);

        ivp_shape_release(bsh);
        ivp_world_destroy(tw);
    }
}

IVP_TEST(kcc_at_spatial_queries_kcc_vs_kcc_and_cow_determinism)
{
    ivp_world_t *w = make_yup_world(16u);
    ivp_shape_t *floor_sh = make_box_shape(15.0, 0.25, 15.0);
    add_box(w, floor_sh, 1u, 0.0, -0.25, 0.0, 1.0, true, 0.8);

    ivp_world_char_desc_t cd;
    ivp_world_char_desc_init(&cd);
    cd.client_id = 1100u;
    cd.radius = IVP_REAL(0.35);
    cd.half_height = IVP_REAL(0.55);
    cd.position_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.95), IVP_REAL(0.0));
    ivp_char_h_t ch = ivp_world_create_character(w, &cd, NULL);

    ivp_character_input_t inp;
    ivp_character_input_init(&inp);
    inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(0.0), IVP_REAL(1.5));
    inp.yaw_rate = IVP_REAL(1.0);
    ivp_world_character_set_input(w, ch, &inp);

    for (int i = 0; i < 20; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);

    ivp_world_snapshot_t *snap = ivp_world_capture(w, NULL);
    IVP_ASSERT_NOT_NULL(snap);

    const double dt = 1.0 / 60.0;
    const ivp_time_t t1 = ivp_world_next_psi_time(w);
    const ivp_time_t t0 = t1 - dt;
    const ivp_time_t tm = t1 - 0.5 * dt;
    ivp_world_char_state_t s0, sm, s1;
    IVP_ASSERT_EQ(ivp_world_character_get_state_at(w, ch, t0, &s0), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state_at(w, ch, tm, &sm), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_character_get_state_at(w, ch, t1, &s1), IVP_OK);

    const double mid_x = 0.5 * ((double)s0.position_ws.k[0] + (double)s1.position_ws.k[0]);
    const double mid_z = 0.5 * ((double)s0.position_ws.k[2] + (double)s1.position_ws.k[2]);
    IVP_ASSERT_NEAR(sm.position_ws.k[0], mid_x, 1e-6);
    IVP_ASSERT_NEAR(sm.position_ws.k[2], mid_z, 1e-6);
    IVP_ASSERT_TRUE((double)s1.position_ws.k[0] > (double)s0.position_ws.k[0] + 0.04);

    /* Verify ALL 4 AT spatial queries hit the AT-interpolated KCC at mid-PSI `tm`! */
    {
        ivp_world_spatial_filter_t f_char;
        ivp_world_spatial_filter_init(&f_char);
        f_char.flags = IVP_SPATIAL_INCLUDE_CHARACTERS;

        /* 1. raycast_at */
        ivp_vec3r_t ro = ivp_vec3r(sm.position_ws.k[0] - IVP_REAL(3.0), sm.position_ws.k[1], sm.position_ws.k[2]);
        ivp_vec3r_t rd = ivp_vec3r(IVP_REAL(1.0), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_world_shapecast_hit_t hit;
        IVP_ASSERT_TRUE(ivp_world_raycast_at(w, tm, &ro, &rd, IVP_REAL(6.0), &f_char, &hit));
        IVP_ASSERT_EQ(hit.target, IVP_SPATIAL_HIT_CHARACTER);
        IVP_ASSERT_TRUE(ivp_char_h_eq(hit.ch, ch));
        IVP_ASSERT_EQ(hit.client_id, 1100u);
        IVP_ASSERT_NEAR(hit.distance, 3.0 - 0.35, 0.05);

        /* ignore_char skips the character */
        f_char.ignore_char = ch;
        IVP_ASSERT_FALSE(ivp_world_raycast_at(w, tm, &ro, &rd, IVP_REAL(6.0), &f_char, &hit));
        f_char.ignore_char = ivp_char_invalid();

        /* 2. shapecast_at */
        ivp_query_shape_t qsph = ivp_query_shape_sphere(IVP_REAL(0.25));
        ivp_transform_r_t qpose;
        ivp_transform_identity(&qpose);
        qpose.pos = ro;
        IVP_ASSERT_TRUE(ivp_world_shapecast_at(w, tm, &qsph, &qpose, &rd, IVP_REAL(6.0), &f_char, &hit));
        IVP_ASSERT_EQ(hit.target, IVP_SPATIAL_HIT_CHARACTER);
        IVP_ASSERT_TRUE(ivp_char_h_eq(hit.ch, ch));
        IVP_ASSERT_NEAR(hit.distance, 3.0 - 0.35 - 0.25, 0.05);

        /* 3. collide_shape_at */
        qpose.pos = ivp_vec3r(sm.position_ws.k[0] + IVP_REAL(0.45), sm.position_ws.k[1], sm.position_ws.k[2]);
        ivp_world_collide_shape_hit_t chits[4];
        size_t nch = ivp_world_collide_shape_at(w, tm, &qsph, &qpose, &f_char, chits, 4u);
        IVP_ASSERT_EQ(nch, 1u);
        IVP_ASSERT_EQ(chits[0].target, IVP_SPATIAL_HIT_CHARACTER);
        IVP_ASSERT_TRUE(ivp_char_h_eq(chits[0].ch, ch));
        IVP_ASSERT_TRUE((double)chits[0].penetration_depth > 0.10);

        /* 4. overlap_aabb_at */
        ivp_vec3r_t bmin = ivp_vec3r(sm.position_ws.k[0] - IVP_REAL(0.5),
                                     sm.position_ws.k[1] - IVP_REAL(0.5),
                                     sm.position_ws.k[2] - IVP_REAL(0.5));
        ivp_vec3r_t bmax = ivp_vec3r(sm.position_ws.k[0] + IVP_REAL(0.5),
                                     sm.position_ws.k[1] + IVP_REAL(0.5),
                                     sm.position_ws.k[2] + IVP_REAL(0.5));
        ivp_world_overlap_entry_t ov[4];
        size_t nov = ivp_world_overlap_aabb_at(w, tm, &bmin, &bmax, &f_char, ov, 4u);
        IVP_ASSERT_EQ(nov, 1u);
        IVP_ASSERT_EQ(ov[0].target, IVP_SPATIAL_HIT_CHARACTER);
        IVP_ASSERT_TRUE(ivp_char_h_eq(ov[0].ch, ch));
        IVP_ASSERT_EQ(ov[0].client_id, 1100u);
    }

    /* All read-only AT queries MUST preserve snapshot byte equality! */
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(w, snap));

    if (ivp_world_snapshot_is_portable(snap)) {
        uint64_t h1 = 0u, h2 = 0u;
        IVP_ASSERT_TRUE(run_two_peer_restores(snap, 30, &h1, &h2));
        IVP_ASSERT_EQ(h1, h2);

        for (int i = 0; i < 30; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_state_hash(w), h1);
    }

    /* KCC-vs-KCC collision: two characters walking head-on must block each other! */
    {
        cd.client_id = 1201u;
        cd.position_ws = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(0.95), IVP_REAL(-6.0));
        ivp_char_h_t ca = ivp_world_create_character(w, &cd, NULL);
        cd.client_id = 1202u;
        cd.position_ws = ivp_vec3r(IVP_REAL( 2.0), IVP_REAL(0.95), IVP_REAL(-6.0));
        ivp_char_h_t cb = ivp_world_create_character(w, &cd, NULL);

        ivp_character_input_t ia, ib;
        ivp_character_input_init(&ia);
        ivp_character_input_init(&ib);
        ia.desired_velocity_ws = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(0.0), IVP_REAL(0.0));
        ib.desired_velocity_ws = ivp_vec3r(IVP_REAL(-3.0), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_world_character_set_input(w, ca, &ia);
        ivp_world_character_set_input(w, cb, &ib);

        for (int i = 0; i < 60; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_char_state_t sa, sb;
        ivp_world_character_get_state(w, ca, &sa);
        ivp_world_character_get_state(w, cb, &sb);
        const double dx = (double)sb.position_ws.k[0] - (double)sa.position_ws.k[0];
        const double dz = (double)sb.position_ws.k[2] - (double)sa.position_ws.k[2];
        const double sep = sqrt(dx * dx + dz * dz);
        /* Two radius-0.35 capsules must not pass through each other */
        IVP_ASSERT_TRUE(dx > 0.55 && sep >= 0.65);
    }

    ivp_world_snapshot_release(snap);
    ivp_shape_release(floor_sh);
    ivp_world_destroy(w);
}

IVP_TEST(kcc_stair_grounding_seam_vertex_and_curved_obstacle_no_launch)
{
    /* Part A: Multi-step staircase (including a narrow 0.35m tread) + analytic
     * curved cylinder obstacle -> KCC must stay solidly grounded while climbing
     * stairs (zero stair-lip catapult / cooldown air frames) and must never
     * launch upward when walking into a curved horizontal cylinder. */
    {
        ivp_world_t *w = make_yup_world(16u);
        ivp_shape_t *floor_sh = make_box_shape(12.0, 0.25, 6.0);
        ivp_shape_t *s1_sh = make_box_shape(2.5, 0.175, 2.0);
        ivp_shape_t *s2_sh = make_box_shape(2.15, 0.175, 2.0);
        ivp_shape_t *s3_sh = make_box_shape(1.975, 0.175, 2.0); /* 0.35m narrow tread before s3! */
        ivp_shape_t *cyl_sh = ivp_shape_create_cylinder(IVP_REAL(0.26), IVP_REAL(0.30), IVP_REAL(0.045), NULL);
        IVP_ASSERT_NOT_NULL(cyl_sh);

        add_box(w, floor_sh, 1u, 3.0, -0.25, 0.0, 1.0, true, 0.8);
        add_box(w, s1_sh,    2u, 3.5,  0.175, 0.0, 1.0, true, 0.8); /* x in [1.0, 6.0], top y = 0.35 */
        add_box(w, s2_sh,    3u, 3.85, 0.525, 0.0, 1.0, true, 0.8); /* x in [1.7, 6.0], top y = 0.70 */
        add_box(w, s3_sh,    4u, 4.025,0.875, 0.0, 1.0, true, 0.8); /* x in [2.05, 6.0], top y = 1.05 */

        /* Static horizontal curved cylinder obstacle sitting at z = 4.0 */
        ivp_body_desc_t cbd;
        ivp_body_desc_init(&cbd);
        cbd.client_id = 5u;
        cbd.shape = cyl_sh;
        cbd.unmovable = true;
        cbd.position = ivp_vec3r(IVP_REAL(2.2), IVP_REAL(0.26), IVP_REAL(4.0));
        cbd.orientation = make_axis_angle_quat(1.0, 0.0, 0.0, 0.5 * M2_PI);
        IVP_ASSERT_TRUE(ivp_body_h_is_valid(ivp_world_create_body(w, &cbd, NULL)));

        ivp_world_char_desc_t cd;
        ivp_world_char_desc_init(&cd);
        cd.client_id = 1301u;
        cd.radius = IVP_REAL(0.26);
        cd.half_height = IVP_REAL(0.38);
        cd.max_slope_rad = (ivp_real_t)(52.0 * M2_PI / 180.0);
        cd.step_height = IVP_REAL(0.52);
        cd.step_down_height = IVP_REAL(0.52);
        cd.position_ws = ivp_vec3r(IVP_REAL(0.5), IVP_REAL(0.68), IVP_REAL(0.0));
        ivp_char_h_t ch_stair = ivp_world_create_character(w, &cd, NULL);

        cd.client_id = 1302u;
        cd.step_height = IVP_REAL(0.15); /* lower than cylinder height so KCC slides instead of stepping over */
        cd.position_ws = ivp_vec3r(IVP_REAL(1.2), IVP_REAL(0.68), IVP_REAL(4.0));
        ivp_char_h_t ch_cyl = ivp_world_create_character(w, &cd, NULL);

        for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);

        ivp_character_input_t inp;
        ivp_character_input_init(&inp);
        inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(4.8), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_world_character_set_input(w, ch_stair, &inp);
        ivp_world_character_set_input(w, ch_cyl, &inp);

        int stair_grounded = 0;
        double max_stair_vy = 0.0;
        double max_cyl_vy = 0.0;
        double max_cyl_y = 0.0;
        for (int i = 0; i < 60; ++i) {
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            ivp_world_char_state_t ss, sc;
            ivp_world_character_get_state(w, ch_stair, &ss);
            ivp_world_character_get_state(w, ch_cyl, &sc);
            if (ss.is_grounded) stair_grounded++;
            if ((double)ss.linear_velocity_ws.k[1] > max_stair_vy) max_stair_vy = (double)ss.linear_velocity_ws.k[1];
            if ((double)sc.linear_velocity_ws.k[1] > max_cyl_vy) max_cyl_vy = (double)sc.linear_velocity_ws.k[1];
            if ((double)sc.position_ws.k[1] > max_cyl_y) max_cyl_y = (double)sc.position_ws.k[1];
        }
        ivp_world_char_state_t end_stair;
        ivp_world_character_get_state(w, ch_stair, &end_stair);
        /* Climbed all 3 steps including narrow 0.35m tread with solid grounding & zero catapult */
        IVP_ASSERT_TRUE((double)end_stair.position_ws.k[0] > 3.5);
        IVP_ASSERT_TRUE((double)end_stair.position_ws.k[1] > 1.65);
        IVP_ASSERT_TRUE(stair_grounded >= 58);
        IVP_ASSERT_TRUE(max_stair_vy < 0.25);
        /* Walking into curved cylinder never launches skyward */
        IVP_ASSERT_TRUE(max_cyl_vy < 0.25);
        IVP_ASSERT_TRUE(max_cyl_y < 0.85);

        ivp_shape_release(floor_sh);
        ivp_shape_release(s1_sh);
        ivp_shape_release(s2_sh);
        ivp_shape_release(s3_sh);
        ivp_shape_release(cyl_sh);
        ivp_world_destroy(w);
    }

#if IVP_ENABLE_TERRAIN
    /* Part B: Sideways -X gravity KCC climbing a stepped mutable voxel wall
     * directly on a sub-tile seam (z = tile boundary) must NOT freeze on a
     * seam-clamped step-lip vertex normal! */
    {
        ivp_world_config_t cfg;
        ivp_world_config_init(&cfg);
        cfg.gravity = ivp_vec3r(IVP_REAL(-9.81), IVP_REAL(0.0), IVP_REAL(0.0));
        cfg.delta_psi_time = (ivp_real_t)(1.0 / 60.0);
        cfg.arena_capacity = 16u * 1024u * 1024u;
        ivp_world_t *w = ivp_world_create(&cfg, NULL);
        IVP_ASSERT_NOT_NULL(w);

        ivp_terrain_desc_t td;
        ivp_terrain_desc_init(&td);
        td.client_id = 1350u;
        td.tiles_x = 1u; td.tiles_y = 2u; td.tiles_z = 2u;
        td.tile_size[0] = 2.8f; td.tile_size[1] = 2.8f; td.tile_size[2] = 2.8f;
        ivp_terrain_h_t th = ivp_world_create_terrain(w, &td, NULL);
        IVP_ASSERT_TRUE(ivp_terrain_h_is_valid(th));

        /* Two adjacent Z tiles meeting right at z = 2.80m, each containing the
         * vertical -X wall (x=0..1) plus a 1-voxel protruding step at y>=5 (1.75m). */
        uint8_t occ[8 * 8 * 8];
        memset(occ, 0, sizeof(occ));
        for (int y = 0; y < 8; ++y) {
            for (int z = 0; z < 8; ++z) {
                occ[(y * 8 + z) * 8 + 0] = 1u;
                occ[(y * 8 + z) * 8 + 1] = 1u;
                if (y >= 5) occ[(y * 8 + z) * 8 + 2] = 1u;
            }
        }
        for (uint32_t tz = 0u; tz < 2u; ++tz) {
            float org[3] = { 0.0f, 0.0f, (float)tz * 2.8f };
            ivp_terrain_tile_asset_t *tile = ivp_terrain_tile_build_from_voxels(
                occ, 8, 8, 8, IVP_REAL(0.35), org, true, NULL);
            IVP_ASSERT_NOT_NULL(tile);
            IVP_ASSERT_EQ(ivp_world_terrain_set_tile(w, th, 0u, 0u, tz, tile, NULL), IVP_OK);
            ivp_terrain_tile_release(tile);
        }

        ivp_world_char_desc_t cd;
        ivp_world_char_desc_init(&cd);
        cd.client_id = 1351u;
        cd.radius = IVP_REAL(0.28);
        cd.half_height = IVP_REAL(0.40);
        cd.max_slope_rad = (ivp_real_t)(52.0 * M2_PI / 180.0);
        cd.step_height = IVP_REAL(0.50);
        cd.step_down_height = IVP_REAL(0.50);
        cd.use_explicit_up = false;
        /* Exact Z = 2.80m sub-tile seam! */
        cd.position_ws = ivp_vec3r(IVP_REAL(1.48), IVP_REAL(1.45), IVP_REAL(2.80));
        ivp_char_h_t ch = ivp_world_create_character(w, &cd, NULL);

        for (int i = 0; i < 15; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_character_input_t inp;
        ivp_character_input_init(&inp);
        inp.desired_velocity_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(3.6), IVP_REAL(0.0));
        ivp_world_character_set_input(w, ch, &inp);

        /* Walk 20 PSIs (~1.20m) so KCC climbs onto the y in [1.75, 2.80] step right on the z=2.80m seam */
        int gnd_frames = 0;
        for (int i = 0; i < 20; ++i) {
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            ivp_world_char_state_t st;
            ivp_world_character_get_state(w, ch, &st);
            if (st.is_grounded) gnd_frames++;
        }
        ivp_world_char_state_t st;
        ivp_world_character_get_state(w, ch, &st);
        /* Stepped cleanly up the wall ledge right on the z=2.80m seam! */
        IVP_ASSERT_TRUE((double)st.position_ws.k[1] > 2.25);
        IVP_ASSERT_TRUE((double)st.position_ws.k[0] > 1.65);
        IVP_ASSERT_TRUE(gnd_frames >= 18);

        ivp_world_destroy(w);
    }
#endif
}

#endif /* IVP_ENABLE_CHARACTER */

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
    IVP_REGISTER(terrain_tile_placed_under_falling_body_catches_it);
    IVP_REGISTER(terrain_tile_placed_within_the_step_catches_body);
    IVP_REGISTER(terrain_tile_larger_than_size_field_is_replaced_cleanly);
    IVP_REGISTER(terrain_region_distinguishes_boundary_from_one_ulp_overlap);
    IVP_REGISTER(terrain_weld_finds_geometry_far_outside_owning_cell);
    IVP_REGISTER(rotated_region_excludes_bounding_box_corners);
    IVP_REGISTER(sloped_heightfield_has_uniform_vertical_thickness);
    IVP_REGISTER(heightfield_thickness_goes_into_the_ground);
#ifndef IVP_DEBUG_BUILD
    IVP_REGISTER(terrain_edit_reports_a_full_arena);
#endif
    IVP_REGISTER(terrain_builder_can_grow_body_table);
    IVP_REGISTER(terrain_long_sweep_preserves_nearest_hit);
    IVP_REGISTER(thin_heightfields_are_welded_on_both_sides);
    IVP_REGISTER(terrain_builders_reject_grids_beyond_float);
    IVP_REGISTER(voxel_heightfield_queries_and_cross_tile_seam_welding);
    IVP_REGISTER(surgical_invalidation_tower_isolation_and_tall_peak_wake);
    IVP_REGISTER(terrain_cow_snapshot_mixed_world_and_threaded_restore);
#if IVP_ENABLE_SOFTBODY
    IVP_REGISTER(rotated_tile_only_wakes_overlapping_cloth);
    IVP_REGISTER(cloth_on_thin_and_dense_heightfields);
    IVP_REGISTER(softbody_on_mutable_terrain_carve_and_over_512_ledges);
#endif
#endif
#if IVP_ENABLE_CHARACTER
    IVP_REGISTER(kcc_65_characters_ignore_recycled_slots);
    IVP_REGISTER(kcc_equal_hits_ignore_recycled_slots);
    IVP_REGISTER(kcc_invalid_floor_cannot_carry_or_launch);
    IVP_REGISTER(kcc_deleted_floor_cannot_launch_jump);
    IVP_REGISTER(kcc_leaving_a_platform_keeps_its_velocity);
    IVP_REGISTER(kcc_light_ground_does_not_throw_its_rider);
    IVP_REGISTER(kcc_riders_keep_their_place_on_a_moving_body);
    IVP_REGISTER(kcc_landing_passes_momentum_to_the_ground);
    IVP_REGISTER(kcc_stairs_keep_the_walking_pace);
    IVP_REGISTER(kcc_low_steps_keep_the_walking_pace);
    IVP_REGISTER(kcc_shallow_steps_keep_the_walking_pace);
    IVP_REGISTER(kcc_door_does_not_squeeze_through_wall);
    IVP_REGISTER(pushed_crates_keep_walking_pace);
    IVP_REGISTER(idle_character_does_not_creep_down_a_walkable_slope);
    IVP_REGISTER(only_heavy_bodies_crush_a_character);
    IVP_REGISTER(kcc_activation_does_not_follow_a_moved_platform);
#if IVP_ENABLE_TERRAIN
    IVP_REGISTER(kcc_removing_tiles_only_drops_their_riders);
#endif
#if IVP_ENABLE_SOFTBODY
    IVP_REGISTER(kcc_tet_support_survives_face_compaction_and_clears_on_delete);
#endif
    IVP_REGISTER(kcc_basis_and_slope_use_selected_math);
    IVP_REGISTER(kcc_handoff_inherits_platform_motion);
    IVP_REGISTER(kcc_inactive_pose_does_not_replay_last_step);
    IVP_REGISTER(kcc_wall_impact_applied_once);
    IVP_REGISTER(kcc_teleport_clears_support_and_handoff_retains_spin);
    IVP_REGISTER(kcc_rolling_balls_at_the_feet_are_no_impact);
    IVP_REGISTER(kcc_fast_bodies_never_pass_unnoticed);
    IVP_REGISTER(kcc_teleport_can_keep_the_speed_of_a_platform);
    IVP_REGISTER(kcc_needs_an_up_direction);
#if IVP_ENABLE_TERRAIN
    IVP_REGISTER(kcc_raised_ground_lifts_the_character_out);
#endif
    IVP_REGISTER(kcc_step_up_step_down_and_corner_crease);
    IVP_REGISTER(kcc_slope_limit_and_steep_slide);
    IVP_REGISTER(kcc_up_vector_pole_crossing_zero_g_and_input_validation);
    IVP_REGISTER(kcc_platform_and_synchronous_two_way_rigid_coupling);
#if IVP_ENABLE_SOFTBODY
    IVP_REGISTER(kcc_two_way_softbody_bridge_in_bus);
#endif
    IVP_REGISTER(kcc_crush_impact_stale_clear_and_atomic_ragdoll_handoff);
    IVP_REGISTER(kcc_at_spatial_queries_kcc_vs_kcc_and_cow_determinism);
    IVP_REGISTER(kcc_stair_grounding_seam_vertex_and_curved_obstacle_no_launch);
#endif
    IVP_RUN_ALL();
}
