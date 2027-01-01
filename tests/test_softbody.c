/* test_softbody.c -- Comprehensive verification gates for native ivp_softbody
 * and the priority-460 single interleaved multiphysics coupling bus.
 */
#include "ivp_test.h"

#include <ivp/builder/ivp_build_ledge.h>
#include <ivp/builder/ivp_build_ledge_soup.h>
#include <ivp/builder/ivp_build_surface.h>
#include <ivp/controllers/ivp_constraint.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/dynamics/ivp_world.h>
#if IVP_ENABLE_CHECKPOINTS
#include <ivp/base/ivp_memory_region.h>
#include <ivp/dynamics/ivp_rewind.h>
#endif
#include <ivp/softbody/ivp_softbody.h>

#include "collision/ivp_spatial_query_internal.h"
#include "dynamics/ivp_env_pipeline.h"
#include "softbody/ivp_soft_internal.h"
#if IVP_ENABLE_CHARACTER
#include "controllers/ivp_character_internal.h"
#endif

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ── Helper builders ────────────────────────────────────────────────────── */

static ivp_soft_mesh_t *make_voxel_cube_mesh(int32_t nx, int32_t ny, int32_t nz,
                                             ivp_real_t voxel_size,
                                             bool fracture_enabled)
{
    size_t n = (size_t)nx * (size_t)ny * (size_t)nz;
    uint8_t *occ = (uint8_t *)malloc(n);
    if (!occ) return NULL;
    memset(occ, 1, n);
    ivp_result_t res = IVP_OK;
    ivp_soft_mesh_t *mesh = ivp_soft_mesh_create_from_voxel_grid(
        occ, nx, ny, nz, voxel_size, fracture_enabled, &res);
    free(occ);
    return res == IVP_OK ? mesh : NULL;
}

static ivp_soft_mesh_t *make_cloth_grid_mesh(int32_t gx, int32_t gy,
                                             ivp_real_t dx, ivp_real_t dy,
                                             bool pin_top_row)
{
    const uint32_t nc = (uint32_t)((gx + 1) * (gy + 1));
    const uint32_t tc = (uint32_t)(gx * gy * 2);
    ivp_real_t *pos = (ivp_real_t *)malloc((size_t)nc * 3u * sizeof(ivp_real_t));
    uint8_t *pin = (uint8_t *)calloc(nc, sizeof(uint8_t));
    uint32_t *tris = (uint32_t *)malloc((size_t)tc * 3u * sizeof(uint32_t));
    if (!pos || !pin || !tris) {
        free(pos); free(pin); free(tris);
        return NULL;
    }

    for (int32_t y = 0; y <= gy; ++y) {
        for (int32_t x = 0; x <= gx; ++x) {
            uint32_t id = (uint32_t)(y * (gx + 1) + x);
            pos[(size_t)id * 3u + 0u] = ((ivp_real_t)x - (ivp_real_t)gx * IVP_REAL(0.5)) * dx;
            pos[(size_t)id * 3u + 1u] = (ivp_real_t)y * dy;
            pos[(size_t)id * 3u + 2u] = IVP_REAL(0.0);
            if (pin_top_row && y == 0) pin[id] = 1u;
        }
    }
    uint32_t out = 0u;
    for (int32_t y = 0; y < gy; ++y) {
        for (int32_t x = 0; x < gx; ++x) {
            uint32_t i00 = (uint32_t)(y * (gx + 1) + x);
            uint32_t i10 = i00 + 1u;
            uint32_t i01 = i00 + (uint32_t)(gx + 1);
            uint32_t i11 = i01 + 1u;
            tris[(size_t)out * 3u + 0u] = i00;
            tris[(size_t)out * 3u + 1u] = i10;
            tris[(size_t)out * 3u + 2u] = i11;
            out++;
            tris[(size_t)out * 3u + 0u] = i00;
            tris[(size_t)out * 3u + 1u] = i11;
            tris[(size_t)out * 3u + 2u] = i01;
            out++;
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
    ivp_soft_mesh_t *mesh = ivp_soft_mesh_create(&desc, &res);
    free(pos); free(pin); free(tris);
    return res == IVP_OK ? mesh : NULL;
}

static ivp_soft_mesh_t *make_rod_mesh(uint32_t segs, ivp_real_t seg_len, bool pin_root)
{
    const uint32_t nc = segs + 1u;
    ivp_real_t *pos = (ivp_real_t *)malloc((size_t)nc * 3u * sizeof(ivp_real_t));
    uint8_t *pin = (uint8_t *)calloc(nc, sizeof(uint8_t));
    uint32_t *edges = (uint32_t *)malloc((size_t)segs * 2u * sizeof(uint32_t));
    if (!pos || !pin || !edges) {
        free(pos); free(pin); free(edges);
        return NULL;
    }
    for (uint32_t i = 0u; i < nc; ++i) {
        pos[(size_t)i * 3u + 0u] = (ivp_real_t)i * seg_len;
        pos[(size_t)i * 3u + 1u] = IVP_REAL(0.0);
        pos[(size_t)i * 3u + 2u] = IVP_REAL(0.0);
    }
    if (pin_root) pin[0] = 1u;
    for (uint32_t e = 0u; e < segs; ++e) {
        edges[(size_t)e * 2u + 0u] = e;
        edges[(size_t)e * 2u + 1u] = e + 1u;
    }

    ivp_soft_mesh_desc_t desc;
    ivp_soft_mesh_desc_init(&desc);
    desc.kind = IVP_SOFTBODY_COSSERAT_ROD;
    desc.node_count = nc;
    desc.rest_positions_os = pos;
    desc.node_pinned_flags = pin;
    desc.edge_count = segs;
    desc.edge_indices = edges;

    ivp_result_t res = IVP_OK;
    ivp_soft_mesh_t *mesh = ivp_soft_mesh_create(&desc, &res);
    free(pos); free(pin); free(edges);
    return res == IVP_OK ? mesh : NULL;
}

static ivp_shape_t *make_box_shape(float hx, float hy, float hz)
{
    ivp_compact_surface_t *surf =
        ivp_build_box_surface(ivp_default_allocator(), hx, hy, hz);
    if (!surf) return NULL;
    ivp_result_t res = IVP_OK;
    return ivp_shape_create_polygon(surf, true, &res);
}

/* ── Gate 1 & 2: Zero-perturbation & Same-World Locality Isolation ──────── */

IVP_TEST(zero_perturbation_and_locality)
{
    ivp_shape_t *floor_sh = make_box_shape(20.0f, 0.5f, 20.0f);
    ivp_shape_t *box_sh = make_box_shape(0.5f, 0.5f, 0.5f);
    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.4), NULL);
    IVP_ASSERT_NOT_NULL(floor_sh);
    IVP_ASSERT_NOT_NULL(box_sh);
    IVP_ASSERT_NOT_NULL(ball_sh);

    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    ivp_world_t *w_pure = ivp_world_create(&wcfg, NULL);
    ivp_world_t *w_mixed = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(w_pure);
    IVP_ASSERT_NOT_NULL(w_mixed);

    ivp_body_h_t pure_bodies[4];
    ivp_body_h_t mixed_bodies[4];

    for (int side = 0; side < 2; ++side) {
        ivp_world_t *w = side == 0 ? w_pure : w_mixed;
        ivp_body_h_t *arr = side == 0 ? pure_bodies : mixed_bodies;

        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.client_id = 1u;
        bd.shape = floor_sh;
        bd.unmovable = true;
        bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(0.0));
        arr[0] = ivp_world_create_body(w, &bd, NULL);

        ivp_body_desc_init(&bd);
        bd.client_id = 2u;
        bd.shape = box_sh;
        bd.mass = IVP_REAL(5.0);
        bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
        arr[1] = ivp_world_create_body(w, &bd, NULL);

        ivp_body_desc_init(&bd);
        bd.client_id = 3u;
        bd.shape = box_sh;
        bd.mass = IVP_REAL(5.0);
        bd.position = ivp_vec3r(IVP_REAL(0.1), IVP_REAL(-1.1), IVP_REAL(0.0));
        arr[2] = ivp_world_create_body(w, &bd, NULL);

        ivp_body_desc_init(&bd);
        bd.client_id = 4u;
        bd.shape = ball_sh;
        bd.mass = IVP_REAL(2.0);
        bd.position = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(-0.5), IVP_REAL(0.2));
        arr[3] = ivp_world_create_body(w, &bd, NULL);
        ivp_vec3r_t v0 = ivp_vec3r(IVP_REAL(3.5), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_vec3f_t w0 = ivp_vec3f(0.0f, 0.0f, 0.0f);
        IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, arr[3], &v0, &w0), IVP_OK);
    }

    /* Add distant free & static-colliding softbodies in w_mixed ONLY */
    ivp_soft_mesh_t *tet_mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.25), false);
    ivp_soft_mesh_t *cloth_mesh = make_cloth_grid_mesh(4, 4, IVP_REAL(0.2), IVP_REAL(0.2), true);
    ivp_soft_mesh_t *rod_mesh = make_rod_mesh(5u, IVP_REAL(0.2), true);
    IVP_ASSERT_NOT_NULL(tet_mesh);
    IVP_ASSERT_NOT_NULL(cloth_mesh);
    IVP_ASSERT_NOT_NULL(rod_mesh);

    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 100u;
    sd.mesh = tet_mesh;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(15.0), IVP_REAL(0.0), IVP_REAL(15.0));
    ivp_soft_h_t s1 = ivp_world_create_softbody(w_mixed, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(s1));

    ivp_world_soft_desc_init(&sd);
    sd.client_id = 101u;
    sd.mesh = cloth_mesh;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(-15.0), IVP_REAL(-2.0), IVP_REAL(-15.0));
    ivp_soft_h_t s2 = ivp_world_create_softbody(w_mixed, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(s2));

    ivp_world_soft_desc_init(&sd);
    sd.client_id = 102u;
    sd.mesh = rod_mesh;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(15.0), IVP_REAL(-3.0), IVP_REAL(-15.0));
    ivp_soft_h_t s3 = ivp_world_create_softbody(w_mixed, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(s3));

    /* Step both worlds 200 PSIs and assert BIT-EXACT memcmp == 0 on all rigid bodies! */
    for (int step = 0; step < 200; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w_pure), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_step_psi(w_mixed), IVP_OK);
    }

    for (int i = 0; i < 4; ++i) {
        ivp_world_body_state_t st_pure, st_mixed;
        IVP_ASSERT_EQ(ivp_world_body_get_state(w_pure, pure_bodies[i], &st_pure), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_body_get_state(w_mixed, mixed_bodies[i], &st_mixed), IVP_OK);
        IVP_ASSERT_EQ(st_pure.client_id, st_mixed.client_id);
        IVP_ASSERT_EQ(memcmp(st_pure.position.k, st_mixed.position.k, sizeof(st_pure.position.k)), 0);
        IVP_ASSERT_EQ(memcmp(&st_pure.orientation, &st_mixed.orientation, sizeof(st_pure.orientation)), 0);
        IVP_ASSERT_EQ(memcmp(st_pure.linear_velocity.k, st_mixed.linear_velocity.k, sizeof(st_pure.linear_velocity.k)), 0);
        IVP_ASSERT_EQ(memcmp(st_pure.angular_velocity.k, st_mixed.angular_velocity.k, sizeof(st_pure.angular_velocity.k)), 0);
        IVP_ASSERT_EQ(st_pure.movement_state, st_mixed.movement_state);
        IVP_ASSERT_EQ(st_pure.unmovable, st_mixed.unmovable);
        IVP_ASSERT_EQ(st_pure.pinned, st_mixed.pinned);
        IVP_ASSERT_EQ(st_pure.phantom, st_mixed.phantom);
    }

    ivp_soft_mesh_release(tet_mesh);
    ivp_soft_mesh_release(cloth_mesh);
    ivp_soft_mesh_release(rod_mesh);
    ivp_world_destroy(w_pure);
    ivp_world_destroy(w_mixed);
    ivp_shape_release(floor_sh);
    ivp_shape_release(box_sh);
    ivp_shape_release(ball_sh);
}

/* ── Phase 3 Gate: Neo-Hookean rest equilibrium, nu=0.5, inversion recovery & momentum ─ */

IVP_TEST(neohookean_constitutive_and_inversion)
{
    ivp_environment_config_t ecfg;
    ivp_environment_config_init(&ecfg);
    ecfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_environment_t *env = ivp_environment_create(&ecfg);
    IVP_ASSERT_NOT_NULL(env);
    IVP_ASSERT_NULL(env->pl->soft_system); /* lazy zero-touch check */

    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.25), false);
    IVP_ASSERT_NOT_NULL(mesh);

    /* 1. Exact rest equilibrium & volume preservation at nu == 0.50 (eta == 0) */
    ivp_softbody_desc_t desc;
    ivp_softbody_desc_init(&desc);
    desc.mesh = mesh;
    desc.material.youngs_modulus = IVP_REAL(1.5e5);
    desc.material.poissons_ratio = IVP_REAL(0.50); /* incompressible singularity test */
    desc.material.strain_rate_damping = IVP_REAL(0.2);
    desc.substeps_per_psi = 6;
    ivp_softbody_handle_t h = ivp_softbody_handle_invalid();
    IVP_ASSERT_EQ(ivp_softbody_create(env, &desc, &h), IVP_OK);

    ivp_softbody_stats_t s0;
    IVP_ASSERT_EQ(ivp_softbody_get_stats(env, h, &s0), IVP_OK);
    const double v_rest = (double)s0.total_volume;
    IVP_ASSERT_TRUE(fabs(v_rest - 0.125) < 1.0e-5); /* (2*0.25)^3 = 0.125 */

    for (int step = 0; step < 60; ++step) {
        ivp_environment_simulate_one_psi(env);
    }
    ivp_softbody_stats_t s1;
    IVP_ASSERT_EQ(ivp_softbody_get_stats(env, h, &s1), IVP_OK);
    IVP_ASSERT_TRUE(fabs((double)s1.total_volume - v_rest) < 1.0e-4);
    IVP_ASSERT_TRUE((double)s1.kinetic_energy < 1.0e-6);

    /* 2. Momentum conservation under Rayleigh strain-rate damping in free-flight */
    ivp_softbody_inst_t *sb = &env->pl->soft_system->bodies[h.slot];
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        sb->nodes.vel_x[i] = 4.0f;
        sb->nodes.vel_y[i] = -1.5f;
        sb->nodes.vel_z[i] = 2.5f;
    }
    sb->is_sleeping = false;
    ivp_softbody_stats_t sm0;
    IVP_ASSERT_EQ(ivp_softbody_get_stats(env, h, &sm0), IVP_OK);
    for (int step = 0; step < 60; ++step) {
        ivp_environment_simulate_one_psi(env);
    }
    ivp_softbody_stats_t sm1;
    IVP_ASSERT_EQ(ivp_softbody_get_stats(env, h, &sm1), IVP_OK);
    /* Velocities come from position differences over a substep, so with float
     * positions each substep rounds the momentum (about 500 kg m/s here) by up
     * to about 0.01; binary64 positions leave only the float velocities. */
    const double mom_tol = sizeof(ivp_real_t) == sizeof(double) ? 1.0e-3 : 0.05;
    IVP_ASSERT_TRUE(fabs((double)sm1.linear_momentum_ws.k[0] - (double)sm0.linear_momentum_ws.k[0]) < mom_tol);
    IVP_ASSERT_TRUE(fabs((double)sm1.linear_momentum_ws.k[1] - (double)sm0.linear_momentum_ws.k[1]) < mom_tol);
    IVP_ASSERT_TRUE(fabs((double)sm1.linear_momentum_ws.k[2] - (double)sm0.linear_momentum_ws.k[2]) < mom_tol);

    /* 3. Mirror inversion recovery (det(F) == -1 -> self-heals to positive V_rest) */
    ivp_softbody_handle_t h_inv = ivp_softbody_handle_invalid();
    desc.material.poissons_ratio = IVP_REAL(0.45);
    desc.world_from_mesh.pos = ivp_vec3r(IVP_REAL(5.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_softbody_create(env, &desc, &h_inv), IVP_OK);

    ivp_softbody_inst_t *sb_inv = &env->pl->soft_system->bodies[h_inv.slot];
    for (uint32_t i = 0u; i < sb_inv->nodes.count; ++i) {
        /* Reflect X across center x = 5.0 -> flips every tet to det(F) = -1 */
        sb_inv->nodes.pos_x[i] = IVP_REAL(10.0) - sb_inv->nodes.pos_x[i];
        sb_inv->nodes.last_psi_x[i] = sb_inv->nodes.pos_x[i];
    }
    ivp_softbody_stats_t si0;
    IVP_ASSERT_EQ(ivp_softbody_get_stats(env, h_inv, &si0), IVP_OK);
    IVP_ASSERT_TRUE((double)si0.total_volume < -0.10); /* inverted! */

    for (int step = 0; step < 90; ++step) {
        ivp_environment_simulate_one_psi(env);
    }
    ivp_softbody_stats_t si1;
    IVP_ASSERT_EQ(ivp_softbody_get_stats(env, h_inv, &si1), IVP_OK);
    IVP_ASSERT_TRUE(isfinite((double)si1.total_volume));
    IVP_ASSERT_TRUE((double)si1.total_volume > 0.85 * v_rest); /* fully recovered! */

    ivp_soft_mesh_release(mesh);
    ivp_environment_destroy(env);
}

/* ── Phase 2 Gate: High-speed ball vs thin cloth CCD & two-way coupling ─── */

IVP_TEST(cloth_fast_ball_ccd_and_wind)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    /* Y-up world test (proves axis-agnostic wind & gravity!) */
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    ivp_soft_mesh_t *cloth_mesh = make_cloth_grid_mesh(6, 6, IVP_REAL(0.25), IVP_REAL(-0.25), true);
    IVP_ASSERT_NOT_NULL(cloth_mesh);

    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 50u;
    sd.mesh = cloth_mesh;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(0.0));
    sd.material.youngs_modulus = IVP_REAL(5.0e5);
    sd.material.density = IVP_REAL(800.0);
    sd.material.thickness = IVP_REAL(0.025);
    sd.substeps_per_psi = 8;
    ivp_soft_h_t cloth = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(cloth));

    /* Shoot a fast 22 m/s ball along +Z straight into the thin cloth center */
    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.18), NULL);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 51u;
    bd.shape = ball_sh;
    bd.mass = IVP_REAL(1.5);
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.25), IVP_REAL(-0.6));
    ivp_body_h_t ball = ivp_world_create_body(world, &bd, NULL);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ball));
    ivp_vec3r_t v_shot = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(22.0));
    ivp_vec3f_t w_zero = ivp_vec3f(0.0f, 0.0f, 0.0f);
    IVP_ASSERT_EQ(ivp_world_body_set_velocity(world, ball, &v_shot, &w_zero), IVP_OK);

    for (int step = 0; step < 15; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    }

    ivp_world_body_state_t bst;
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, ball, &bst), IVP_OK);
    /* Two-way momentum transfer slowed the ball significantly AND cloth deflected +Z */
    IVP_ASSERT_TRUE((double)bst.linear_velocity.k[2] < 18.0);
    ivp_softbody_stats_t cst;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, cloth, &cst), IVP_OK);
    IVP_ASSERT_TRUE((double)cst.center_of_mass_ws.k[2] > 0.05);

    /* Ensure ball did NOT tunnel far ahead of cloth maximum Z */
    ivp_softbody_render_view_t rv;
    IVP_ASSERT_EQ(ivp_world_softbody_get_render_view_at(
        world, cloth, ivp_world_time(world), &rv), IVP_OK);
    IVP_ASSERT_TRUE((double)bst.position.k[2] <= (double)rv.aabb_max.k[2] + 0.35);

    ivp_soft_mesh_release(cloth_mesh);
    ivp_shape_release(ball_sh);
    ivp_world_destroy(world);
}

/* ── Phase 2 Gate: Coulomb static friction lock on inclined plane ───────── */

static void check_slope_friction(int *_fail_count, bool parallel)
{
    for (int high_friction = 0; high_friction <= 1; ++high_friction) {
        ivp_world_config_t wcfg;
        ivp_world_config_init(&wcfg);
        /* Gravity along +Y (standard IVP Y-down), ramp tilted 15 deg around Z */
        wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(9.81), IVP_REAL(0.0));
        ivp_world_t *world = ivp_world_create(&wcfg, NULL);
        IVP_ASSERT_NOT_NULL(world);

        ivp_shape_t *ramp_sh = make_box_shape(6.0f, 0.5f, 4.0f);
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.client_id = 1u;
        bd.shape = ramp_sh;
        bd.unmovable = true;
        bd.material.friction = high_friction ? IVP_REAL(0.95) : IVP_REAL(0.10);
        bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
        const double angle = 15.0 * (3.14159265358979323846 / 180.0);
        bd.orientation = ivp_quatr_make(IVP_REAL(0.0), IVP_REAL(0.0),
                                        (ivp_real_t)sin(0.5 * angle),
                                        (ivp_real_t)cos(0.5 * angle));
        ivp_body_h_t ramp = ivp_world_create_body(world, &bd, NULL);
        IVP_ASSERT_TRUE(ivp_body_h_is_valid(ramp));

        ivp_soft_mesh_t *cube_mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.25), false);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.client_id = 2u;
        sd.mesh = cube_mesh;
        sd.material.surface.friction = high_friction ? IVP_REAL(0.95) : IVP_REAL(0.10);
        sd.material.youngs_modulus = IVP_REAL(3.0e5);
        sd.material.strain_rate_damping = IVP_REAL(0.25);
        /* One edge starts inside the ramp. From deeper than this the rubber cube jumps off
         * and tumbles down, whatever the friction. */
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.18), IVP_REAL(0.0));
        if (parallel) {
            /* Also exercise clean initial clearance, without corner penetration. */
            sd.world_from_mesh.pos.k[1] = IVP_REAL(0.20);
            ivp_quat_to_mat3(&bd.orientation, &sd.world_from_mesh.rot);
        }
        ivp_soft_h_t soft = ivp_world_create_softbody(world, &sd, NULL);
        IVP_ASSERT_TRUE(ivp_soft_h_is_valid(soft));

        /* Let it settle briefly, record X, then step 120 PSIs */
        for (int step = 0; step < 30; ++step) {
            IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
        }
        ivp_softbody_stats_t s_mid;
        IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, soft, &s_mid), IVP_OK);
        for (int step = 0; step < 120; ++step) {
            IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
        }
        ivp_softbody_stats_t s_end;
        IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, soft, &s_end), IVP_OK);

        const double dx = fabs((double)s_end.center_of_mass_ws.k[0] - (double)s_mid.center_of_mass_ws.k[0]);
        if (high_friction) {
            /* mu = 0.9025 >> tan(15 deg) = 0.268 -> locked in place! */
            IVP_ASSERT_TRUE(dx < 0.08);
        } else {
            /* mu = 0.01 << tan(15 deg) -> slides cleanly down the slope! */
            IVP_ASSERT_TRUE(dx > 0.35);
        }

        ivp_soft_mesh_release(cube_mesh);
        ivp_shape_release(ramp_sh);
        ivp_world_destroy(world);
    }
}

IVP_TEST(slope_coulomb_static_friction)
{
    check_slope_friction(_fail_count, false);
}

IVP_TEST(slope_coulomb_initial_clearance)
{
    check_slope_friction(_fail_count, true);
}

/* ── Phase 2 Gate: 1000:1 heavy rigid on soft cushion + flagpole anchor release ─ */

IVP_TEST(heavy_mass_ratio_and_flagpole_deletion)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    ivp_shape_t *floor_sh = make_box_shape(15.0f, 0.5f, 15.0f);
    ivp_shape_t *heavy_sh = make_box_shape(0.45f, 0.45f, 0.45f);
    ivp_shape_t *pole_sh = make_box_shape(0.1f, 2.0f, 0.1f);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 1u;
    bd.shape = floor_sh;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(0.0));
    ivp_world_create_body(world, &bd, NULL);

    /* 1 kg soft cushion on floor (y in [0.9, 1.5]) */
    ivp_soft_mesh_t *pad_mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.30), false);
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 10u;
    sd.mesh = pad_mesh;
    sd.material.density = IVP_REAL(5.0); /* ~1.08 kg total */
    sd.material.youngs_modulus = IVP_REAL(4.0e5);
    sd.material.strain_rate_damping = IVP_REAL(0.25);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.18), IVP_REAL(0.0));
    ivp_soft_h_t pad = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(pad));

    /* 1000 kg rigid block dropped onto 1 kg soft cushion (~1000:1 mass ratio!) */
    ivp_body_desc_init(&bd);
    bd.client_id = 2u;
    bd.shape = heavy_sh;
    bd.mass = IVP_REAL(1000.0);
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.35), IVP_REAL(0.0));
    ivp_body_h_t heavy = ivp_world_create_body(world, &bd, NULL);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(heavy));

    /* Flagpole + cloth flag attached to flagpole */
    ivp_body_desc_init(&bd);
    bd.client_id = 3u;
    bd.shape = pole_sh;
    bd.mass = IVP_REAL(25.0);
    bd.pinned = true;
    bd.position = ivp_vec3r(IVP_REAL(5.0), IVP_REAL(-0.5), IVP_REAL(0.0));
    ivp_body_h_t pole = ivp_world_create_body(world, &bd, NULL);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(pole));

    ivp_soft_mesh_t *flag_mesh = make_cloth_grid_mesh(4, 3, IVP_REAL(0.25), IVP_REAL(0.25), false);
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 11u;
    sd.mesh = flag_mesh;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(5.6), IVP_REAL(-2.0), IVP_REAL(0.0));
    ivp_soft_h_t flag = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(flag));

    /* Anchor left edge (x = 0, y = 0..3) of flag to flagpole */
    ivp_soft_anchor_h_t anchors[4];
    for (int32_t y = 0; y <= 3; ++y) {
        uint32_t nid = (uint32_t)(y * 5);
        anchors[y] = ivp_world_attach_soft_node(world, flag, nid, pole, NULL,
                                                IVP_REAL(0.0), IVP_REAL(0.0), NULL);
        IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(anchors[y]));
    }

    for (int step = 0; step < 60; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    }

    /* Verify 1000 kg block stayed finite and above floor (no blowup!) */
    ivp_world_body_state_t hst;
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, heavy, &hst), IVP_OK);
    IVP_ASSERT_TRUE(isfinite((double)hst.position.k[1]));
    IVP_ASSERT_TRUE((double)hst.position.k[1] < 1.35);

    /* Verify flag stayed held up at pole height while pole exists */
    ivp_softbody_stats_t f_before;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, flag, &f_before), IVP_OK);
    IVP_ASSERT_TRUE((double)f_before.center_of_mass_ws.k[1] < -0.5);

    /* Destroy flagpole: flag MUST immediately release anchors and fall down (+Y)! */
    IVP_ASSERT_EQ(ivp_world_destroy_body(world, pole), IVP_OK);
    for (int step = 0; step < 50; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    }
    ivp_softbody_stats_t f_after;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, flag, &f_after), IVP_OK);
    IVP_ASSERT_EQ(f_after.broken_anchor_count, 4u);
    IVP_ASSERT_TRUE((double)f_after.center_of_mass_ws.k[1] > (double)f_before.center_of_mass_ws.k[1] + 1.0);

    ivp_soft_mesh_release(pad_mesh);
    ivp_soft_mesh_release(flag_mesh);
    ivp_shape_release(floor_sh);
    ivp_shape_release(heavy_sh);
    ivp_shape_release(pole_sh);
    ivp_world_destroy(world);
}

/* ── Phase 2 Gate: Suspension bridge deck coupled to hinged rigid planks ── */

IVP_TEST(bridge_with_rigid_hinge_coupling)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    ivp_shape_t *pier_sh = make_box_shape(0.5f, 1.5f, 1.0f);
    ivp_shape_t *plank_sh = make_box_shape(0.95f, 0.12f, 0.8f);
    IVP_ASSERT_NOT_NULL(pier_sh);
    IVP_ASSERT_NOT_NULL(plank_sh);

    /* Two rigid piers at x = -2.5 and x = +2.5 */
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 1u; bd.shape = pier_sh; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(-2.5), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t pier_l = ivp_world_create_body(world, &bd, NULL);

    ivp_body_desc_init(&bd);
    bd.client_id = 2u; bd.shape = pier_sh; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(2.5), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t pier_r = ivp_world_create_body(world, &bd, NULL);

    /* Two rigid planks hinged to left/right piers and hinged at center */
    ivp_body_desc_init(&bd);
    bd.client_id = 3u; bd.shape = plank_sh; bd.mass = IVP_REAL(8.0);
    bd.position = ivp_vec3r(IVP_REAL(-1.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t plank_l = ivp_world_create_body(world, &bd, NULL);

    ivp_body_desc_init(&bd);
    bd.client_id = 4u; bd.shape = plank_sh; bd.mass = IVP_REAL(8.0);
    bd.position = ivp_vec3r(IVP_REAL(1.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t plank_r = ivp_world_create_body(world, &bd, NULL);

    ivp_joint_desc_t jd;
    ivp_joint_desc_init(&jd, IVP_JOINT_HINGE);
    jd.body_a = pier_l; jd.body_b = plank_l;
    jd.anchor_ws = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(0.0), IVP_REAL(0.0));
    jd.axis_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
    IVP_ASSERT_TRUE(ivp_joint_h_is_valid(ivp_world_create_joint(world, &jd, NULL)));

    ivp_joint_desc_init(&jd, IVP_JOINT_HINGE);
    jd.body_a = plank_l; jd.body_b = plank_r;
    jd.anchor_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    jd.axis_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
    IVP_ASSERT_TRUE(ivp_joint_h_is_valid(ivp_world_create_joint(world, &jd, NULL)));

    ivp_joint_desc_init(&jd, IVP_JOINT_HINGE);
    jd.body_a = plank_r; jd.body_b = pier_r;
    jd.anchor_ws = ivp_vec3r(IVP_REAL(2.0), IVP_REAL(0.0), IVP_REAL(0.0));
    jd.axis_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
    IVP_ASSERT_TRUE(ivp_joint_h_is_valid(ivp_world_create_joint(world, &jd, NULL)));

    /* Soft Cosserat cable spanning above the bridge, anchored to pier tops & supporting planks */
    ivp_soft_mesh_t *cable_mesh = make_rod_mesh(8u, IVP_REAL(0.5), false);
    IVP_ASSERT_NOT_NULL(cable_mesh);

    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 30u;
    sd.mesh = cable_mesh;
    sd.material.youngs_modulus = IVP_REAL(1.0e6);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(-0.5), IVP_REAL(0.0));
    ivp_soft_h_t cable = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(cable));

    /* Attach cable ends to piers, and midpoints to movable hinged planks */
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(
        ivp_world_attach_soft_node(world, cable, 0u, pier_l, NULL, IVP_REAL(0.0), IVP_REAL(0.0), NULL)));
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(
        ivp_world_attach_soft_node(world, cable, 8u, pier_r, NULL, IVP_REAL(0.0), IVP_REAL(0.0), NULL)));
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(
        ivp_world_attach_soft_node(world, cable, 2u, plank_l, NULL, IVP_REAL(1.0e-5), IVP_REAL(0.0), NULL)));
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(
        ivp_world_attach_soft_node(world, cable, 6u, plank_r, NULL, IVP_REAL(1.0e-5), IVP_REAL(0.0), NULL)));

    /* Step 80 PSIs and verify stability with rigid hinges + priority-460 bus */
    for (int step = 0; step < 80; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    }

    ivp_world_body_state_t pl_st, pr_st;
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, plank_l, &pl_st), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_get_state(world, plank_r, &pr_st), IVP_OK);
    IVP_ASSERT_TRUE(isfinite((double)pl_st.position.k[1]));
    IVP_ASSERT_TRUE(isfinite((double)pr_st.position.k[1]));
    IVP_ASSERT_TRUE(fabs((double)pl_st.position.k[1]) < 0.8);
    IVP_ASSERT_TRUE(fabs((double)pr_st.position.k[1]) < 0.8);

    ivp_softbody_stats_t cst;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, cable, &cst), IVP_OK);
    IVP_ASSERT_TRUE(isfinite((double)cst.kinetic_energy));

    ivp_soft_mesh_release(cable_mesh);
    ivp_shape_release(pier_sh);
    ivp_shape_release(plank_sh);
    ivp_world_destroy(world);
}

/* ── Phase 3 Gate: Cosserat Rod, Tearing, Cohesive Embedding & AT Raycast ─ */

IVP_TEST(cosserat_fracture_embedding_and_at_raycast)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    /* 1. Cantilevered Cosserat rod bends elastically under gravity */
    ivp_soft_mesh_t *rod_mesh = make_rod_mesh(8u, IVP_REAL(0.25), true);
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 200u;
    sd.mesh = rod_mesh;
    sd.material.youngs_modulus = IVP_REAL(1.0e6);
    sd.material.bending_stiffness = IVP_REAL(2.0);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(-5.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_soft_h_t rod = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(rod));

    for (int step = 0; step < 30; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    }
    ivp_softbody_render_view_t rview;
    IVP_ASSERT_EQ(ivp_world_softbody_get_render_view_at(
        world, rod, ivp_world_time(world), &rview), IVP_OK);
    /* Tip node (8) deflected downward (+Y) while root node (0) stayed pinned at y=0 */
    IVP_ASSERT_TRUE(fabs((double)rview.interp_pos_y[0]) < 1.0e-5);
    IVP_ASSERT_TRUE((double)rview.interp_pos_y[8] > 0.05);

    /* 2. Tearable tet bar with embedded mesh (cohesive masking on tear) */
    uint8_t occ[3] = { 1u, 1u, 1u }; /* 3x1x1 voxel bar */
    ivp_soft_mesh_t *base_bar = ivp_soft_mesh_create_from_voxel_grid(
        occ, 3, 1, 1, IVP_REAL(0.4), true, NULL);
    IVP_ASSERT_NOT_NULL(base_bar);

    /* Rebuild with embedded surface tris spanning across the 3 voxels */
    static const float emb_verts[4 * 3] = {
        -0.55f, 0.0f, 0.0f,
         0.00f, 0.1f, 0.0f,
         0.55f, 0.0f, 0.0f,
         0.00f,-0.1f, 0.0f
    };
    static const uint32_t emb_tris[2 * 3] = {
        0u, 1u, 2u, /* spans from voxel 0 through voxel 1 to voxel 2! */
        0u, 2u, 3u
    };
    ivp_real_t *rest_xyz = (ivp_real_t *)malloc((size_t)base_bar->node_count * 3u * sizeof(ivp_real_t));
    for (uint32_t i = 0u; i < base_bar->node_count; ++i) {
        rest_xyz[(size_t)i * 3u + 0u] = base_bar->rest_pos_x[i];
        rest_xyz[(size_t)i * 3u + 1u] = base_bar->rest_pos_y[i];
        rest_xyz[(size_t)i * 3u + 2u] = base_bar->rest_pos_z[i];
    }
    ivp_soft_mesh_desc_t edesc;
    ivp_soft_mesh_desc_init(&edesc);
    edesc.kind = IVP_SOFTBODY_TET_VOLUME;
    edesc.node_count = base_bar->node_count;
    edesc.rest_positions_os = rest_xyz;
    edesc.tet_count = base_bar->tet_count;
    edesc.tet_indices = base_bar->tet_indices;
    edesc.embedded_vertex_count = 4u;
    edesc.embedded_positions_os = emb_verts;
    edesc.embedded_tri_count = 2u;
    edesc.embedded_tri_indices = emb_tris;
    ivp_soft_mesh_t *emb_bar = ivp_soft_mesh_create(&edesc, NULL);
    free(rest_xyz);
    ivp_soft_mesh_release(base_bar);
    IVP_ASSERT_NOT_NULL(emb_bar);

    ivp_world_soft_desc_init(&sd);
    sd.client_id = 201u;
    sd.mesh = emb_bar;
    sd.material.youngs_modulus = IVP_REAL(2.0e5);
    sd.material.fracture_stress = IVP_REAL(3.0e4); /* tears under strong tension */
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_soft_h_t bar = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(bar));

    /* Check AT raycast hits bar right at origin before tearing */
    ivp_vec3r_t ray_orig = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(-3.0));
    ivp_vec3r_t ray_dir = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
    ivp_soft_h_t hit_soft = ivp_soft_invalid();
    ivp_soft_ray_hit_t hit_info;
    IVP_ASSERT_TRUE(ivp_world_softbody_raycast_at(world, ivp_world_time(world),
                                                  &ray_orig, &ray_dir, IVP_REAL(10.0),
                                                  0xFFFFFFFFu, &hit_soft, &hit_info));
    IVP_ASSERT_TRUE(ivp_soft_h_eq(hit_soft, bar));
    IVP_ASSERT_TRUE(fabs((double)hit_info.hit_distance - 2.8) < 0.05);

    /* Pull opposite ends with opposing static anchors far apart to induce fracture */
    for (uint32_t i = 0u; i < emb_bar->node_count; ++i) {
        if ((double)emb_bar->rest_pos_x[i] < -0.5) {
            ivp_vec3r_t pull = ivp_vec3r(IVP_REAL(-1.5), IVP_REAL(0.0), IVP_REAL(0.0));
            ivp_world_attach_soft_node(world, bar, i, ivp_body_invalid(), &pull,
                                       IVP_REAL(0.0), IVP_REAL(0.0), NULL);
        } else if ((double)emb_bar->rest_pos_x[i] > 0.5) {
            ivp_vec3r_t pull = ivp_vec3r(IVP_REAL(1.5), IVP_REAL(0.0), IVP_REAL(0.0));
            ivp_world_attach_soft_node(world, bar, i, ivp_body_invalid(), &pull,
                                       IVP_REAL(0.0), IVP_REAL(0.0), NULL);
        }
    }

    ivp_world_clear_events(world);
    for (int step = 0; step < 15; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    }

    ivp_softbody_stats_t bar_st;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, bar, &bar_st), IVP_OK);
    IVP_ASSERT_TRUE(bar_st.tear_count > 0u);

    /* Cross-seam embedded triangles must be masked out */
    ivp_softbody_render_view_t bar_rv;
    IVP_ASSERT_EQ(ivp_world_softbody_get_render_view_at(
        world, bar, ivp_world_time(world), &bar_rv), IVP_OK);
    IVP_ASSERT_TRUE(bar_rv.active_embedded_tri_count < emb_bar->embedded_tri_count);

    /* Verify IVP_WORLD_EVENT_SOFT_TORN was recorded into owned event ring */
    ivp_world_event_t evs[64];
    size_t nev = ivp_world_poll_events(world, evs, 64u);
    bool saw_torn = false;
    for (size_t i = 0u; i < nev; ++i) {
        if (evs[i].kind == IVP_WORLD_EVENT_SOFT_TORN && ivp_soft_h_eq(evs[i].soft, bar)) {
            saw_torn = true;
            break;
        }
    }
    IVP_ASSERT_TRUE(saw_torn);

    /* Sub-PSI AT interpolation test via step_dtime */
    IVP_ASSERT_EQ(ivp_world_step_dtime(world, IVP_REAL(0.007)), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_softbody_get_render_view_at(
        world, rod, ivp_world_time(world), &rview), IVP_OK);
    IVP_ASSERT_TRUE(isfinite((double)rview.interp_pos_y[8]));

    ivp_soft_mesh_release(rod_mesh);
    ivp_soft_mesh_release(emb_bar);
    ivp_world_destroy(world);
}

/* ── Gate 3: Cross-world CoW Snapshot Portability & 1-vs-4 Thread Determinism */

IVP_TEST(cow_snapshot_cross_world_determinism)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    ivp_world_t *wa = ivp_world_create(&wcfg, NULL);
    ivp_world_t *wb = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(wa);
    IVP_ASSERT_NOT_NULL(wb);

    ivp_shape_t *floor_sh = make_box_shape(10.0f, 0.5f, 10.0f);
    ivp_shape_t *box_sh = make_box_shape(0.4f, 0.4f, 0.4f);
    ivp_soft_mesh_t *tet_mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.25), false);
    ivp_soft_mesh_t *cloth_mesh = make_cloth_grid_mesh(4, 4, IVP_REAL(0.2), IVP_REAL(0.2), true);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 1u; bd.shape = floor_sh; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(0.0));
    ivp_world_create_body(wa, &bd, NULL);

    ivp_body_desc_init(&bd);
    bd.client_id = 2u; bd.shape = box_sh; bd.mass = IVP_REAL(4.0);
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t mover = ivp_world_create_body(wa, &bd, NULL);

    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 10u; sd.mesh = tet_mesh;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
    ivp_soft_h_t s_tet = ivp_world_create_softbody(wa, &sd, NULL);

    ivp_world_soft_desc_init(&sd);
    sd.client_id = 11u; sd.mesh = cloth_mesh;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(2.0), IVP_REAL(-0.5), IVP_REAL(0.0));
    ivp_soft_h_t s_cloth = ivp_world_create_softbody(wa, &sd, NULL);
    ivp_world_attach_soft_node(wa, s_cloth, 4u, mover, NULL, IVP_REAL(0.0), IVP_REAL(0.0), NULL);

    for (int step = 0; step < 30; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(wa), IVP_OK);
    }

    ivp_result_t res = IVP_OK;
    ivp_world_snapshot_t *snap = ivp_world_capture(wa, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_NOT_NULL(snap);
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(wa, snap));

    /* Always test same-world restore determinism. */
    const uint64_t snap_hash = ivp_world_state_hash(wa);
    for (int step = 0; step < 10; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(wa), IVP_OK);
    }
    IVP_ASSERT_EQ(ivp_world_restore(wa, snap), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(wa, snap));
    IVP_ASSERT_EQ(ivp_world_state_hash(wa), snap_hash);

    /* Test cross-world restore when the platform granted a relocation-window arena. */
    if (ivp_world_snapshot_is_portable(snap)) {
        IVP_ASSERT_EQ(ivp_world_restore(wb, snap), IVP_OK);
        IVP_ASSERT_TRUE(ivp_world_matches_snapshot(wb, snap));
        IVP_ASSERT_EQ(ivp_world_state_hash(wa), ivp_world_state_hash(wb));

        /* Step both worlds 60 PSIs from the snapshot and verify BIT-EXACT parity! */
        for (int step = 0; step < 60; ++step) {
            IVP_ASSERT_EQ(ivp_world_step_psi(wa), IVP_OK);
            IVP_ASSERT_EQ(ivp_world_step_psi(wb), IVP_OK);
            IVP_ASSERT_EQ(ivp_world_state_hash(wa), ivp_world_state_hash(wb));
        }
    }

    (void)s_tet;
    ivp_world_snapshot_release(snap);
    ivp_soft_mesh_release(tet_mesh);
    ivp_soft_mesh_release(cloth_mesh);
    ivp_shape_release(floor_sh);
    ivp_shape_release(box_sh);
    ivp_world_destroy(wa);
    ivp_world_destroy(wb);
}

#if !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__) /* needs worker threads */
static void run_parallel_scene(int workers, uint64_t *out_hash, int *_fail_count)
{
    ivp_environment_config_t ecfg;
    ivp_environment_config_init(&ecfg);
    ecfg.parallel_worker_count = workers;
    ivp_environment_t *env = ivp_environment_create(&ecfg);
    IVP_ASSERT_NOT_NULL(env);

    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(3, 3, 3, IVP_REAL(0.2), false); /* 135 tets */
    IVP_ASSERT_NOT_NULL(mesh);

    ivp_softbody_handle_t hs[6];
    for (int i = 0; i < 6; ++i) {
        ivp_softbody_desc_t desc;
        ivp_softbody_desc_init(&desc);
        desc.mesh = mesh;
        desc.world_from_mesh.pos = ivp_vec3r((ivp_real_t)(i * 3.0), IVP_REAL(0.0), IVP_REAL(0.0));
        IVP_ASSERT_EQ(ivp_softbody_create(env, &desc, &hs[i]), IVP_OK);
        ivp_vec3r_t imp = ivp_vec3r((ivp_real_t)(i + 1) * IVP_REAL(0.4), IVP_REAL(-0.5), IVP_REAL(0.2));
        IVP_ASSERT_EQ(ivp_softbody_add_node_impulse(env, hs[i], 0u, &imp), IVP_OK);
    }

    for (int step = 0; step < 50; ++step) {
        ivp_environment_simulate_one_psi(env);
    }

    uint64_t h = UINT64_C(0xcbf29ce484222325);
    for (int i = 0; i < 6; ++i) {
        h = ivp_soft_system_hash_body(env, hs[i], h);
    }
    *out_hash = h;

    ivp_soft_mesh_release(mesh);
    ivp_environment_destroy(env);
}

IVP_TEST(multithread_determinism_1_vs_4)
{
    uint64_t h1 = 0u, h4 = 0u;
    run_parallel_scene(1, &h1, _fail_count);
    if (*_fail_count > 0) return;
    run_parallel_scene(4, &h4, _fail_count);
    if (*_fail_count > 0) return;
    IVP_ASSERT_EQ(h1, h4);
}
#endif

IVP_TEST(soft_vs_soft_and_concave_compound)
{
    /* Build a U-shaped concave compound basin (floor + 2 side walls) with a root hull,
     * just like voxel-ivp's static chunk colliders. */
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);
    static const float boxes[3][6] = {
        /* min_x, min_y, min_z, max_x, max_y, max_z */
        { -3.0f, -0.5f, -3.0f,  3.0f,  0.0f,  3.0f }, /* bottom floor (top at y=0) */
        { -3.0f,  0.0f, -3.0f, -2.0f,  2.5f,  3.0f }, /* left wall */
        {  2.0f,  0.0f, -3.0f,  3.0f,  2.5f,  3.0f }  /* right wall */
    };
    ivp_compact_ledge_t *ledges[3] = { NULL, NULL, NULL };
    for (int bi = 0; bi < 3; ++bi) {
        ivp_vec3f_t pts[8];
        int p = 0;
        for (int ix = 0; ix <= 1; ++ix) {
            for (int iy = 0; iy <= 1; ++iy) {
                for (int iz = 0; iz <= 1; ++iz) {
                    pts[p++] = ivp_vec3f(boxes[bi][ix ? 3 : 0],
                                         boxes[bi][iy ? 4 : 1],
                                         boxes[bi][iz ? 5 : 2]);
                }
            }
        }
        ledges[bi] = ivp_build_convex_ledge(alloc, pts, 8);
        IVP_ASSERT_NOT_NULL(ledges[bi]);
        IVP_ASSERT_EQ(ivp_ledge_soup_add(&soup, ledges[bi]), IVP_OK);
    }
    ivp_compact_surface_t *basin_surf = ivp_ledge_soup_compile(&soup);
    ivp_ledge_soup_destroy(&soup);
    for (int bi = 0; bi < 3; ++bi) ivp_compact_ledge_free(alloc, ledges[bi]);
    IVP_ASSERT_NOT_NULL(basin_surf);
    ivp_shape_t *basin_sh = ivp_shape_create_polygon(basin_surf, true, NULL);
    IVP_ASSERT_NOT_NULL(basin_sh);

    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    /* Y-up gravity (matching voxel-ivp!) */
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 1u; bd.shape = basin_sh; bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ivp_world_create_body(world, &bd, NULL)));

    ivp_soft_mesh_t *cube = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.30), false); /* 0.60m cube */
    IVP_ASSERT_NOT_NULL(cube);

    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 10u; sd.mesh = cube;
    sd.material.youngs_modulus = IVP_REAL(1.5e5);
    sd.material.strain_rate_damping = IVP_REAL(0.20);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.60), IVP_REAL(0.0));
    ivp_soft_h_t bot = ivp_world_create_softbody(world, &sd, NULL);

    ivp_world_soft_desc_init(&sd);
    sd.client_id = 11u; sd.mesh = cube;
    sd.material.youngs_modulus = IVP_REAL(1.5e5);
    sd.material.strain_rate_damping = IVP_REAL(0.20);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.35), IVP_REAL(0.0));
    ivp_soft_h_t top = ivp_world_create_softbody(world, &sd, NULL);

    for (int step = 0; step < 90; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    }

    ivp_softbody_stats_t s_bot, s_top;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, bot, &s_bot), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, top, &s_top), IVP_OK);
    /* Lower cube fell INTO the concave basin down to y ~ 0.30 (NOT floating at wall top y=2.5!) */
    IVP_ASSERT_TRUE((double)s_bot.center_of_mass_ws.k[1] > 0.15 &&
                    (double)s_bot.center_of_mass_ws.k[1] < 0.65);
    /* Upper cube stayed cleanly stacked ON TOP of lower cube (never fell through!) */
    IVP_ASSERT_TRUE((double)s_top.center_of_mass_ws.k[1] >
                    (double)s_bot.center_of_mass_ws.k[1] + 0.35);

    ivp_soft_mesh_release(cube);
    ivp_shape_release(basin_sh);
    ivp_world_destroy(world);
}

/* ── Regression: CoW mesh refcount torture & ivp_rewind_t safety ────────── */

#if IVP_ENABLE_CHECKPOINTS
typedef struct soft_rewind_ctx {
    ivp_soft_mesh_t      *mesh_a;
    ivp_soft_mesh_t      *mesh_b;
    ivp_softbody_handle_t h_a;
    ivp_softbody_handle_t h_b;
} soft_rewind_ctx_t;

static void soft_rewind_apply(void *opaque, ivp_environment_t *env,
                              uint64_t psi, const void *input, size_t size)
{
    (void)input; (void)size;
    soft_rewind_ctx_t *ctx = (soft_rewind_ctx_t *)opaque;
    if (psi == 4u) {
        (void)ivp_softbody_destroy(env, ctx->h_a);
        ivp_softbody_desc_t desc;
        ivp_softbody_desc_init(&desc);
        desc.mesh = ctx->mesh_b;
        desc.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
        (void)ivp_softbody_create(env, &desc, &ctx->h_b);
    }
}
#endif

IVP_TEST(cow_mesh_refcount_and_rewind_safety)
{
    /* 1. World CoW mesh ownership: caller releases mesh immediately after create;
     *    capture -> destroy -> restore -> destroy -> release snap -> destroy world
     *    must have exact refcount 0 (no leak, no UAF). */
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.2), false);
    IVP_ASSERT_NOT_NULL(mesh);
    IVP_ASSERT_EQ(atomic_load(&mesh->refcount), 1u);

    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 1u;
    sd.mesh = mesh;
    ivp_soft_h_t s1 = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(s1));
    /* World retains exactly 1 ref (matching ivp_shape_t), NOT 2! */
    IVP_ASSERT_EQ(atomic_load(&mesh->refcount), 2u);
    ivp_soft_mesh_release(mesh);
    IVP_ASSERT_EQ(atomic_load(&mesh->refcount), 1u);

    for (int i = 0; i < 4; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);

    ivp_world_snapshot_t *snap = ivp_world_capture(world, NULL);
    IVP_ASSERT_NOT_NULL(snap);
    IVP_ASSERT_EQ(atomic_load(&mesh->refcount), 2u);

    IVP_ASSERT_EQ(ivp_world_destroy_softbody(world, s1), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_destroy_softbody(world, s1), IVP_NOT_FOUND);
    for (int i = 0; i < 4; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);

    IVP_ASSERT_EQ(ivp_world_restore(world, snap), IVP_OK);
    ivp_softbody_stats_t st;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, s1, &st), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_destroy_softbody(world, s1), IVP_OK);
    ivp_world_snapshot_release(snap);
    ivp_world_destroy(world);

#if IVP_ENABLE_CHECKPOINTS
    /* 2. ivp_rewind_t mesh refcount reconciliation across create/destroy + seek */
    ivp_memory_region_t *region = ivp_memory_region_create(4u * 1024u * 1024u, NULL);
    IVP_ASSERT_NOT_NULL(region);
    ivp_environment_config_t ecfg;
    ivp_environment_config_init(&ecfg);
    ecfg.allocator = (ivp_allocator_t *)(uintptr_t)ivp_memory_region_allocator(region);
    ivp_environment_t *env = ivp_environment_create(&ecfg);
    IVP_ASSERT_NOT_NULL(env);

    ivp_soft_mesh_t *ma = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.2), false);
    ivp_soft_mesh_t *mb = make_cloth_grid_mesh(3, 3, IVP_REAL(0.2), IVP_REAL(0.2), true);
    IVP_ASSERT_NOT_NULL(ma);
    IVP_ASSERT_NOT_NULL(mb);

    soft_rewind_ctx_t rctx;
    memset(&rctx, 0, sizeof(rctx));
    rctx.mesh_a = ma;
    rctx.mesh_b = mb;
    ivp_softbody_desc_t desc;
    ivp_softbody_desc_init(&desc);
    desc.mesh = ma;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &desc, &rctx.h_a), IVP_OK);
    IVP_ASSERT_EQ(atomic_load(&ma->refcount), 2u);
    IVP_ASSERT_EQ(atomic_load(&mb->refcount), 1u);

    ivp_rewind_config_t rcfg;
    memset(&rcfg, 0, sizeof(rcfg));
    rcfg.keyframe_interval = 2;
    rcfg.keyframe_capacity = 8;
    rcfg.apply = soft_rewind_apply;
    rcfg.apply_ctx = &rctx;
    ivp_rewind_t *rw = ivp_rewind_create(env, region, &rcfg, NULL);
    IVP_ASSERT_NOT_NULL(rw);

    for (int i = 0; i < 8; ++i) {
        IVP_ASSERT_EQ(ivp_rewind_step(rw, NULL, 0u), IVP_OK);
    }
    /* After PSI 4, A was destroyed and B was created.  Every keyframe holds
     * its own reference: 0, 2 and 4 to A, 6 to B; the test holds one of each. */
    IVP_ASSERT_EQ(atomic_load(&ma->refcount), 4u);
    IVP_ASSERT_EQ(atomic_load(&mb->refcount), 3u);

    /* Seek back to PSI 2: A is alive again, B is gone! */
    IVP_ASSERT_EQ(ivp_rewind_seek(rw, 2u), IVP_OK);
    IVP_ASSERT_EQ(atomic_load(&ma->refcount), 5u);
    IVP_ASSERT_EQ(atomic_load(&mb->refcount), 2u);

    ivp_rewind_destroy(rw);
    ivp_environment_destroy(env);
    IVP_ASSERT_EQ(atomic_load(&ma->refcount), 1u);
    IVP_ASSERT_EQ(atomic_load(&mb->refcount), 1u);
    ivp_soft_mesh_release(ma);
    ivp_soft_mesh_release(mb);
    ivp_memory_region_destroy(region);
#endif
}

/* ── Regression: World anchor handle gen, !listen_events, IVP_NOT_FOUND ─── */

IVP_TEST(world_anchor_handles_events_and_not_found)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.record_events = true;
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    ivp_soft_mesh_t *cube = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.2), true);
    ivp_shape_t *box_sh = make_box_shape(0.3f, 0.3f, 0.3f);

    /* 1. listen_events == false: broken anchor slot MUST still be recycled & gen bumped! */
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 100u;
    sd.mesh = cube;
    sd.listen_events = false;
    ivp_soft_h_t sb_silent = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(sb_silent));

    ivp_vec3r_t far_pt = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-5.0), IVP_REAL(0.0));
    ivp_soft_anchor_h_t a_break = ivp_world_attach_soft_node(
        world, sb_silent, 0u, ivp_body_invalid(), &far_pt,
        IVP_REAL(0.0), IVP_REAL(0.5), NULL);
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(a_break));

    for (int i = 0; i < 6; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_detach_soft_anchor(world, a_break), IVP_NOT_FOUND);

    /* Reusing the slot must produce a new generation so old handle stays IVP_NOT_FOUND */
    ivp_soft_anchor_h_t a_reuse = ivp_world_attach_soft_node(
        world, sb_silent, 0u, ivp_body_invalid(), &far_pt,
        IVP_REAL(0.0), IVP_REAL(0.0), NULL);
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(a_reuse));
    IVP_ASSERT_EQ(ivp_world_detach_soft_anchor(world, a_break), IVP_NOT_FOUND);
    IVP_ASSERT_EQ(ivp_world_detach_soft_anchor(world, a_reuse), IVP_OK);

    /* 2. Rigid body deletion must release attached world anchor & emit event */
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 200u; bd.shape = box_sh; bd.mass = IVP_REAL(5.0);
    bd.position = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t rb = ivp_world_create_body(world, &bd, NULL);

    ivp_world_soft_desc_init(&sd);
    sd.client_id = 201u; sd.mesh = cube; sd.listen_events = true;
    sd.material.fracture_stress = IVP_REAL(1.0e4);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_soft_h_t sb_ev = ivp_world_create_softbody(world, &sd, NULL);

    ivp_soft_anchor_h_t a_rig = ivp_world_attach_soft_node(
        world, sb_ev, 0u, rb, NULL, IVP_REAL(0.0), IVP_REAL(0.0), NULL);
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(a_rig));

    ivp_world_clear_events(world);
    IVP_ASSERT_EQ(ivp_world_destroy_body(world, rb), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_detach_soft_anchor(world, a_rig), IVP_NOT_FOUND);

    ivp_world_event_t evs[32];
    size_t nev = ivp_world_poll_events(world, evs, 32u);
    bool saw_anc_broken = false;
    for (size_t i = 0u; i < nev; ++i) {
        if (evs[i].kind == IVP_WORLD_EVENT_SOFT_ANCHOR_BROKEN &&
            ivp_soft_h_eq(evs[i].soft, sb_ev)) {
            saw_anc_broken = true;
            IVP_ASSERT_EQ(evs[i].flags, IVP_WORLD_EVENT_FLAG_LISTEN_A);
        }
    }
    IVP_ASSERT_TRUE(saw_anc_broken);

    /* 3. Verify IVP_WORLD_EVENT_SOFT_TORN populates soft_element_index & clean flags */
    ivp_vec3r_t pull = ivp_vec3r(IVP_REAL(8.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_vec3r_t hold = ivp_vec3r(IVP_REAL(2.8), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(
        ivp_world_attach_soft_node(world, sb_ev, 0u, ivp_body_invalid(), &hold,
                                   IVP_REAL(0.0), IVP_REAL(0.0), NULL)));
    IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(
        ivp_world_attach_soft_node(world, sb_ev, cube->node_count - 1u, ivp_body_invalid(), &pull,
                                   IVP_REAL(0.0), IVP_REAL(0.0), NULL)));
    ivp_world_clear_events(world);
    for (int i = 0; i < 6; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    nev = ivp_world_poll_events(world, evs, 32u);
    bool saw_torn = false;
    for (size_t i = 0u; i < nev; ++i) {
        if (evs[i].kind == IVP_WORLD_EVENT_SOFT_TORN && ivp_soft_h_eq(evs[i].soft, sb_ev)) {
            saw_torn = true;
            IVP_ASSERT_EQ(evs[i].flags, IVP_WORLD_EVENT_FLAG_LISTEN_A);
            IVP_ASSERT_TRUE(evs[i].soft_element_index < cube->tet_count);
        }
    }
    IVP_ASSERT_TRUE(saw_torn);

    /* 4. Stale soft handle returns IVP_NOT_FOUND across all world soft APIs */
    IVP_ASSERT_EQ(ivp_world_destroy_softbody(world, sb_ev), IVP_OK);
    IVP_ASSERT_TRUE(!ivp_world_softbody_is_alive(world, sb_ev));
    ivp_softbody_stats_t st;
    ivp_softbody_render_view_t rv;
    ivp_vec3r_t zero = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, sb_ev, &st), IVP_NOT_FOUND);
    IVP_ASSERT_EQ(ivp_world_softbody_get_render_view_at(world, sb_ev, ivp_world_time(world), &rv), IVP_NOT_FOUND);
    IVP_ASSERT_EQ(ivp_world_softbody_set_wind(world, sb_ev, &zero, IVP_REAL(1.0), IVP_REAL(0.0)), IVP_NOT_FOUND);
    IVP_ASSERT_EQ(ivp_world_softbody_add_node_impulse(world, sb_ev, 0u, &zero), IVP_NOT_FOUND);
    ivp_result_t ares = IVP_OK;
    ivp_soft_anchor_h_t bad = ivp_world_attach_soft_node(
        world, sb_ev, 0u, ivp_body_invalid(), &zero, IVP_REAL(0.0), IVP_REAL(0.0), &ares);
    IVP_ASSERT_TRUE(!ivp_soft_anchor_h_is_valid(bad));
    IVP_ASSERT_EQ(ares, IVP_NOT_FOUND);

    ivp_soft_mesh_release(cube);
    ivp_shape_release(box_sh);
    ivp_world_destroy(world);
}

/* ── Regression: >64 softbodies zero-alloc matches_snapshot ─────────────── */

IVP_TEST(zero_alloc_matches_snapshot_many_softbodies)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.arena_capacity = 32u * 1024u * 1024u;
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    ivp_soft_mesh_t *tiny = make_voxel_cube_mesh(1, 1, 1, IVP_REAL(0.2), false);
    IVP_ASSERT_NOT_NULL(tiny);

    for (uint32_t i = 0u; i < 72u; ++i) {
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.client_id = (uint64_t)(i + 1u);
        sd.mesh = tiny;
        sd.world_from_mesh.pos = ivp_vec3r((ivp_real_t)(i * 2.0), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_soft_h_t h = ivp_world_create_softbody(world, &sd, NULL);
        IVP_ASSERT_TRUE(ivp_soft_h_is_valid(h));
    }

    IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    ivp_world_snapshot_t *snap = ivp_world_capture(world, NULL);
    IVP_ASSERT_NOT_NULL(snap);
    IVP_ASSERT_EQ(ivp_world_prepare_restore(world, snap), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(world, snap));

    ivp_world_snapshot_release(snap);
    ivp_soft_mesh_release(tiny);
    ivp_world_destroy(world);
}

/* ── Regression: 2D anisotropic cloth FEM + mass-conserving tear & bends ── */

IVP_TEST(anisotropic_cloth_fem_and_tear_mass_conservation)
{
    /* Local warp u runs along +X, local weft v runs along +Y (downward gravity). */
    ivp_soft_mesh_t *cloth = make_cloth_grid_mesh(4, 4, IVP_REAL(0.25), IVP_REAL(0.25), true);
    IVP_ASSERT_NOT_NULL(cloth);

    ivp_environment_config_t ecfg;
    ivp_environment_config_init(&ecfg);
    ivp_environment_t *env = ivp_environment_create(&ecfg);
    IVP_ASSERT_NOT_NULL(env);

    ivp_softbody_desc_t sd;
    ivp_softbody_desc_init(&sd);
    sd.mesh = cloth;
    sd.material.youngs_modulus = IVP_REAL(6.0e3);
    sd.material.density = IVP_REAL(400.0);
    sd.material.thickness = IVP_REAL(0.01);
    sd.material.cloth_warp_scale = IVP_REAL(6.0);
    sd.material.cloth_weft_scale = IVP_REAL(0.08);
    sd.material.cloth_shear_scale = IVP_REAL(1.0);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(-3.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_softbody_handle_t h_soft_weft;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &h_soft_weft), IVP_OK);

    sd.material.cloth_warp_scale = IVP_REAL(0.08);
    sd.material.cloth_weft_scale = IVP_REAL(6.0);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_softbody_handle_t h_stiff_weft;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &h_stiff_weft), IVP_OK);

    for (int i = 0; i < 40; ++i) ivp_environment_simulate_one_psi(env);

    ivp_softbody_render_view_t rv_soft, rv_stiff;
    const ivp_time_t now = ivp_environment_get_time(env);
    IVP_ASSERT_EQ(ivp_softbody_get_render_view_at(env, h_soft_weft, now, &rv_soft), IVP_OK);
    IVP_ASSERT_EQ(ivp_softbody_get_render_view_at(env, h_stiff_weft, now, &rv_stiff), IVP_OK);

    /* Bottom-center node (y=4, x=2 -> id=22) stretches strictly farther with soft weft */
    const double y_soft = (double)rv_soft.interp_pos_y[22];
    const double y_stiff = (double)rv_stiff.interp_pos_y[22];
    IVP_ASSERT_TRUE(y_soft > y_stiff + 0.03);

    /* Tear test: verify exact mass conservation and bend vertex consistency */
    ivp_soft_mesh_t *tear_cloth = make_cloth_grid_mesh(4, 4, IVP_REAL(0.25), IVP_REAL(0.25), true);
    IVP_ASSERT_NOT_NULL(tear_cloth);
    ivp_softbody_desc_init(&sd);
    sd.mesh = tear_cloth;
    sd.material.youngs_modulus = IVP_REAL(1.0e5);
    sd.material.fracture_stress = IVP_REAL(5.0e3);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(10.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_softbody_handle_t h_tear;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &h_tear), IVP_OK);

    ivp_soft_system_t *sys = env->pl->soft_system;
    ivp_softbody_inst_t *sb = &sys->bodies[h_tear.slot];
    double mass_before = 0.0;
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        mass_before += 1.0 / (double)sb->nodes.rest_inv_mass[i];
    }

    /* Pull bottom row downward to tear cloth and clone vertices */
    for (uint32_t x = 0u; x <= 4u; ++x) {
        uint32_t nid = 4u * 5u + x;
        ivp_vec3r_t p = ivp_vec3r((ivp_real_t)(10.0 + ((double)x - 2.0) * 0.25),
                                  IVP_REAL(3.5), IVP_REAL(0.0));
        IVP_ASSERT_EQ(ivp_softbody_set_node_position(env, h_tear, nid, &p, true), IVP_OK);
    }
    for (int i = 0; i < 6; ++i) ivp_environment_simulate_one_psi(env);

    IVP_ASSERT_TRUE(sb->tear_count > 0u);
    double mass_after = 0.0;
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        mass_after += 1.0 / (double)sb->nodes.rest_inv_mass[i];
    }
    IVP_ASSERT_TRUE(fabs(mass_after - mass_before) < mass_before * 1.0e-4);

    /* Every surviving bend must still reference vertices belonging to tri_a & tri_b */
    for (uint32_t b = 0u; b < tear_cloth->bend_count; ++b) {
        if (!sb->bend_alive[b]) continue;
        const ivp_soft_bend_pair_t *bp = &tear_cloth->bends[b];
        IVP_ASSERT_TRUE(sb->tri_alive[bp->tri_a] && sb->tri_alive[bp->tri_b]);
        const uint32_t *bv = sb->bend_nodes + (size_t)b * 4u;
        const uint32_t *ta = sb->tri_nodes + (size_t)bp->tri_a * 3u;
        const uint32_t *tb = sb->tri_nodes + (size_t)bp->tri_b * 3u;
        for (int k = 0; k < 2; ++k) {
            bool in_a = (bv[k] == ta[0] || bv[k] == ta[1] || bv[k] == ta[2]);
            bool in_b = (bv[k] == tb[0] || bv[k] == tb[1] || bv[k] == tb[2]);
            IVP_ASSERT_TRUE(in_a && in_b);
        }
    }

    ivp_soft_mesh_release(cloth);
    ivp_soft_mesh_release(tear_cloth);
    ivp_environment_destroy(env);
}

/* ── Regression: Fast-mover AT raycast, slot-reuse order, single bus/island */

static void run_slot_order_scene(bool create_and_delete_first, uint64_t *out_hash, int *_fail_count)
{
    ivp_environment_config_t ecfg;
    ivp_environment_config_init(&ecfg);
    ivp_environment_t *env = ivp_environment_create(&ecfg);
    IVP_ASSERT_NOT_NULL(env);

    ivp_soft_mesh_t *cube = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.25), false);
    ivp_softbody_desc_t sd;
    ivp_softbody_desc_init(&sd);
    sd.mesh = cube;

    ivp_softbody_handle_t h_dummy = ivp_softbody_handle_invalid();
    if (create_and_delete_first) {
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(50.0), IVP_REAL(0.0), IVP_REAL(0.0));
        IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &h_dummy), IVP_OK);
    }

    ivp_softbody_handle_t h_b, h_c;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &h_b), IVP_OK);

    if (create_and_delete_first) {
        IVP_ASSERT_EQ(ivp_softbody_destroy(env, h_dummy), IVP_OK);
    }

    /* h_c reuses slot 0 when create_and_delete_first==true, vs slot 1 when false! */
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.40), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &h_c), IVP_OK);

    for (int i = 0; i < 20; ++i) ivp_environment_simulate_one_psi(env);

    uint64_t h = UINT64_C(0xcbf29ce484222325);
    h = ivp_soft_system_hash_body(env, h_b, h);
    h = ivp_soft_system_hash_body(env, h_c, h);
    *out_hash = h;

    ivp_soft_mesh_release(cube);
    ivp_environment_destroy(env);
}

IVP_TEST(fast_at_raycast_slot_order_and_single_bus_per_island)
{
    /* 1. Fast-moving softbody swept QBVH mid-PSI AT raycast */
    ivp_environment_config_t ecfg;
    ivp_environment_config_init(&ecfg);
    ecfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_environment_t *env = ivp_environment_create(&ecfg);
    IVP_ASSERT_NOT_NULL(env);

    ivp_soft_mesh_t *cube = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.2), false); /* 0.4m wide */
    ivp_softbody_desc_t sd;
    ivp_softbody_desc_init(&sd);
    sd.mesh = cube;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_softbody_handle_t fast_h;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &fast_h), IVP_OK);

    /* Launch at 48 m/s (+0.8m in one 1/60s PSI: twice its own diameter!) */
    ivp_softbody_inst_t *fsb = &env->pl->soft_system->bodies[fast_h.slot];
    for (uint32_t i = 0u; i < fsb->nodes.count; ++i) {
        fsb->nodes.vel_x[i] = 48.0f;
    }
    const ivp_time_t t0 = ivp_environment_get_time(env);
    ivp_environment_simulate_one_psi(env);
    const ivp_time_t t1 = ivp_environment_get_time(env);
    const ivp_time_t t_mid = (t0 + t1) * IVP_REAL(0.5);

    /* Cast ray through the mid-PSI position x ~ 0.4m (cube is now at x ~ 0.8m!) */
    ivp_vec3r_t ro = ivp_vec3r(IVP_REAL(0.40), IVP_REAL(0.0), IVP_REAL(-3.0));
    ivp_vec3r_t rd = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
    ivp_soft_ray_hit_t rhit;
    IVP_ASSERT_TRUE(ivp_softbody_raycast_at(env, t_mid, &ro, &rd, IVP_REAL(10.0), 0xFFFFFFFFu, &rhit));
    IVP_ASSERT_EQ(rhit.handle.slot, fast_h.slot);
    IVP_ASSERT_TRUE(fabs((double)rhit.hit_point_ws.k[0] - 0.40) < 0.05);

    ivp_soft_mesh_release(cube);
    ivp_environment_destroy(env);

    /* 2. Slot-reuse creation-order determinism */
    uint64_t ha = 0u, hb = 0u;
    run_slot_order_scene(false, &ha, _fail_count);
    if (*_fail_count > 0) return;
    run_slot_order_scene(true, &hb, _fail_count);
    if (*_fail_count > 0) return;
    IVP_ASSERT_EQ(ha, hb);

    /* 3. Single priority-460 bus per rigid sim_unit (jointed rigid pair + 2 disjoint softbodies) */
    ivp_environment_config_init(&ecfg);
    ivp_environment_t *env2 = ivp_environment_create(&ecfg);
    IVP_ASSERT_NOT_NULL(env2);

    ivp_object_template_t ot;
    ivp_object_template_init(&ot);
    ot.type = IVP_OBJECT_BALL;
    ot.ball_radius = IVP_REAL(0.4);
    ot.mass = IVP_REAL(4.0);
    ot.position = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_object_t *b1 = ivp_environment_create_object(env2, &ot, NULL);
    IVP_ASSERT_NOT_NULL(b1);

    ot.position = ivp_vec3r(IVP_REAL(2.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_object_t *b2 = ivp_environment_create_object(env2, &ot, NULL);
    IVP_ASSERT_NOT_NULL(b2);

    ivp_constraint_template_t ct;
    ivp_constraint_template_init(&ct);
    ivp_vec3r_t janchor = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_constraint_template_set_ballsocket_ws(&ct, b1, &janchor, b2);
    ivp_constraint_state_t cstate;
    ivp_constraint_init_from_template(&cstate, &ct);
    ivp_controller_handle_t jh = ivp_environment_add_controller(
        env2, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &cstate);
    IVP_ASSERT_TRUE(ivp_controller_handle_is_valid(jh));

    ivp_soft_mesh_t *sc = make_voxel_cube_mesh(1, 1, 1, IVP_REAL(0.25), false);
    ivp_softbody_desc_init(&sd);
    sd.mesh = sc;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(-0.7), IVP_REAL(0.0));
    ivp_softbody_handle_t s_left, s_right;
    IVP_ASSERT_EQ(ivp_softbody_create(env2, &sd, &s_left), IVP_OK);

    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(2.0), IVP_REAL(-0.7), IVP_REAL(0.0));
    IVP_ASSERT_EQ(ivp_softbody_create(env2, &sd, &s_right), IVP_OK);

    IVP_ASSERT_EQ(ivp_softbody_attach_node_to_object(
        env2, s_left, 0u, b1, NULL, IVP_REAL(0.0), IVP_REAL(0.0), NULL), IVP_OK);
    IVP_ASSERT_EQ(ivp_softbody_attach_node_to_object(
        env2, s_right, 0u, b2, NULL, IVP_REAL(0.0), IVP_REAL(0.0), NULL), IVP_OK);

    for (int i = 0; i < 5; ++i) ivp_environment_simulate_one_psi(env2);

    ivp_soft_system_t *wsys = env2->pl->soft_system;
    uint32_t active_buses = 0u;
    for (uint32_t i = 0u; i < wsys->bus_ctrl_count; ++i) {
        if (wsys->bus_ctrls[i] && wsys->bus_ctrls[i]->in_use) active_buses++;
    }
    /* Both disjoint softbodies share a jointed rigid sim_unit -> merged onto 1 bus! */
    IVP_ASSERT_EQ(active_buses, 1u);

    ivp_environment_remove_controller(env2, jh);
    ivp_soft_mesh_release(sc);
    ivp_environment_destroy(env2);
}

IVP_TEST(live_substep_uses_solved_hard_anchor_nodes)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    ivp_object_template_t ot;
    ivp_object_template_init(&ot);
    ot.type = IVP_OBJECT_BALL;
    ot.ball_radius = IVP_REAL(0.4);
    ivp_object_t *obj = ivp_environment_create_object(env, &ot, NULL);
    IVP_ASSERT_NOT_NULL(obj);
    ivp_softbody_desc_t sd;
    ivp_softbody_desc_init(&sd);
    sd.mesh = make_voxel_cube_mesh(1, 1, 1, IVP_REAL(0.25), false);
    ivp_softbody_handle_t h;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &h), IVP_OK);
    IVP_ASSERT_EQ(ivp_softbody_attach_node_to_object(env, h, 0, obj, NULL, 0, 0, NULL), IVP_OK);
    /* Model the interval after the bus has solved the anchor, before the
     * rigid AT pose advances. Only the private live query sees this node. */
    ivp_softbody_inst_t *sb = &env->pl->soft_system->bodies[h.slot];
    sb->nodes.pos_x[0] = IVP_REAL(5.0);
    ivp_spatial_filter_t f;
    ivp_spatial_filter_init(&f);
    f.flags = IVP_SPATIAL_INCLUDE_SOFTBODIES;
    const ivp_time_t t = env->pl->time_of_last_psi;
    const ivp_vec3r_t lo = ivp_vec3r(4, -1, -1), hi = ivp_vec3r(6, 1, 1);
    env->pl->in_psi = true;
    const size_t at = ivp_environment_overlap_aabb_at(env, t, &lo, &hi, &f, NULL, 0);
    f.flags |= IVP_SPATIAL_INTERNAL_LIVE_SUBSTEP;
    const size_t live = ivp_environment_overlap_aabb_at(env, t, &lo, &hi, &f, NULL, 0);
    env->pl->in_psi = false;
    IVP_ASSERT_EQ(at, 0u);
    IVP_ASSERT_EQ(live, 1u);
    IVP_ASSERT_EQ(ivp_environment_overlap_aabb_at(env, t, &lo, &hi, &f, NULL, 0), 0u);
    ivp_soft_mesh_release(sd.mesh);
    ivp_environment_destroy(env);
}

IVP_TEST(truncated_soft_overlap_keeps_creation_order)
{
    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    ivp_world_t *w = ivp_world_create(&cfg, NULL);
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.mesh = make_voxel_cube_mesh(1, 1, 1, IVP_REAL(0.25), false);
    ivp_soft_h_t tmp = ivp_world_create_softbody(w, &sd, NULL);
    sd.client_id = 11;
    ivp_world_create_softbody(w, &sd, NULL);
    IVP_ASSERT_EQ(ivp_world_destroy_softbody(w, tmp), IVP_OK);
    sd.client_id = 22;
    ivp_world_create_softbody(w, &sd, NULL);
    ivp_world_spatial_filter_t f;
    ivp_world_spatial_filter_init(&f);
    f.flags = IVP_SPATIAL_INCLUDE_SOFTBODIES;
    const ivp_vec3r_t lo = ivp_vec3r(-2, -2, -2), hi = ivp_vec3r(2, 2, 2);
    ivp_world_overlap_entry_t one = {0};
    IVP_ASSERT_EQ(ivp_world_overlap_aabb_at(w, ivp_world_time(w), &lo, &hi, &f, &one, 1), 2u);
    IVP_ASSERT_EQ(one.client_id, 11u);
    ivp_world_destroy(w);
    ivp_soft_mesh_release(sd.mesh);
}

/* ── Regression Gate: Split-impulse XPBD depenetration prevents overlap launch ─ */

IVP_TEST(split_impulse_embedded_depenetration_no_explosion)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(-9.81), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    /* Static timber beam x in [0.70, 2.45], y in [5.25, 5.60], z in [4.55, 5.25] */
    ivp_shape_t *beam_sh = make_box_shape(0.875f, 0.175f, 0.35f);
    IVP_ASSERT_NOT_NULL(beam_sh);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.client_id = 910u;
    bd.shape = beam_sh;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(1.575), IVP_REAL(5.425), IVP_REAL(4.90));
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ivp_world_create_body(world, &bd, NULL)));

    /* Deliberately embed a Cosserat rope 17cm deep inside the static beam (matching
     * the former Scene 13 overlap explosion that launched nodes 20m at 50+ m/s). */
    ivp_soft_mesh_t *rope_mesh = make_rod_mesh(10u, IVP_REAL(0.135), true);
    IVP_ASSERT_NOT_NULL(rope_mesh);
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.client_id = 911u;
    sd.mesh = rope_mesh;
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(2.40), IVP_REAL(5.42), IVP_REAL(4.90));
    /* Orient rod along -X (inside beam [1.05..2.40]) */
    sd.world_from_mesh.rot.rows[0].k[0] = IVP_REAL(-1.0);
    sd.world_from_mesh.rot.rows[2].k[2] = IVP_REAL(-1.0);
    sd.material.thickness = IVP_REAL(0.055);
    sd.material.youngs_modulus = IVP_REAL(1.8e6);
    sd.material.strain_rate_damping = IVP_REAL(0.18);
    sd.substeps_per_psi = 6;
    ivp_soft_h_t rope = ivp_world_create_softbody(world, &sd, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(rope));

    double max_step_disp = 0.0;
    double prev_x[11], prev_y[11], prev_z[11];
    ivp_softbody_render_view_t rv;
    IVP_ASSERT_EQ(ivp_world_softbody_get_render_view_at(world, rope, ivp_world_time(world), &rv), IVP_OK);
    for (uint32_t i = 0u; i < rv.node_count && i < 11u; ++i) {
        prev_x[i] = (double)rv.interp_pos_x[i];
        prev_y[i] = (double)rv.interp_pos_y[i];
        prev_z[i] = (double)rv.interp_pos_z[i];
    }

    for (int step = 0; step < 45; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_softbody_get_render_view_at(world, rope, ivp_world_time(world), &rv), IVP_OK);
        for (uint32_t i = 0u; i < rv.node_count && i < 11u; ++i) {
            const double x = (double)rv.interp_pos_x[i];
            const double y = (double)rv.interp_pos_y[i];
            const double z = (double)rv.interp_pos_z[i];
            IVP_ASSERT_TRUE(isfinite(x) && isfinite(y) && isfinite(z));
            /* Never launch 15-20m away from the beam */
            IVP_ASSERT_TRUE(fabs(y - 5.42) < 2.5);
            const double dx = x - prev_x[i];
            const double dy = y - prev_y[i];
            const double dz = z - prev_z[i];
            const double d = sqrt(dx * dx + dy * dy + dz * dz);
            if (d > max_step_disp) max_step_disp = d;
            prev_x[i] = x; prev_y[i] = y; prev_z[i] = z;
        }
    }
    /* Per-PSI displacement stays gently bounded (previously > 1.60m / 96 m/s!). */
    IVP_ASSERT_TRUE(max_step_disp < 0.35);

    ivp_soft_mesh_release(rope_mesh);
    ivp_shape_release(beam_sh);
    ivp_world_destroy(world);
}

/* 17. Thin dynamic analytic capsule (e.g. ragdoll limb) resting on a coarse
 *     triangulated softbody cloth must collide against triangles rather than
 *     falling through the interior between vertices. */
IVP_TEST(thin_capsule_rests_on_softbody_triangles)
{
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));
    ivp_world_t *world = ivp_world_create(&wcfg, NULL);
    IVP_ASSERT_NOT_NULL(world);

    /* Coarse horizontal 2x2 quad cloth sheet spanning x in [-1.2, +1.2], z in [0, 2.4] at y = 2.0 */
    ivp_soft_mesh_t *cloth_mesh = make_cloth_grid_mesh(2, 2, IVP_REAL(1.2), IVP_REAL(1.2), false);
    IVP_ASSERT_NOT_NULL(cloth_mesh);
    ivp_world_soft_desc_t sdesc;
    ivp_world_soft_desc_init(&sdesc);
    sdesc.client_id = 920u;
    sdesc.mesh = cloth_mesh;
    sdesc.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(0.0));
    /* Rotate XY cloth +90 deg around X -> horizontal XZ sheet (y_os -> +z_ws) */
    sdesc.world_from_mesh.rot.rows[1].k[1] = IVP_REAL(0.0);
    sdesc.world_from_mesh.rot.rows[1].k[2] = IVP_REAL(-1.0);
    sdesc.world_from_mesh.rot.rows[2].k[1] = IVP_REAL(1.0);
    sdesc.world_from_mesh.rot.rows[2].k[2] = IVP_REAL(0.0);
    sdesc.material.density = IVP_REAL(80.0);
    sdesc.material.youngs_modulus = IVP_REAL(8.0e5);
    sdesc.material.thickness = IVP_REAL(0.03);
    sdesc.substeps_per_psi = 6;
    sdesc.two_way_rigid = true;
    ivp_soft_h_t cloth = ivp_world_create_softbody(world, &sdesc, NULL);
    IVP_ASSERT_TRUE(ivp_soft_h_is_valid(cloth));

    /* Pin all 4 corners (0, 2, 6, 8) to world */
    const uint32_t corners[4] = { 0u, 2u, 6u, 8u };
    const ivp_body_h_t no_body = { 0u, 0u };
    for (int i = 0; i < 4; ++i) {
        ivp_soft_anchor_h_t anc = ivp_world_attach_soft_node(
            world, cloth, corners[i], no_body,
            NULL, IVP_REAL(0.0), IVP_REAL(0.0), NULL);
        IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(anc));
    }

    /* Drop a slender r=0.06m, hh=0.06m capsule right over the center of one 1.2m quad! */
    ivp_result_t sres = IVP_OK;
    ivp_shape_t *cap_sh = ivp_shape_create_capsule(IVP_REAL(0.06), IVP_REAL(0.06), &sres);
    IVP_ASSERT_NOT_NULL(cap_sh);
    ivp_body_desc_t bdesc;
    ivp_body_desc_init(&bdesc);
    bdesc.client_id = 921u;
    bdesc.shape = cap_sh;
    bdesc.mass = IVP_REAL(3.0);
    bdesc.position = ivp_vec3r(IVP_REAL(0.60), IVP_REAL(2.25), IVP_REAL(0.60));
    ivp_body_h_t cap = ivp_world_create_body(world, &bdesc, NULL);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(cap));

    for (int step = 0; step < 60; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    }

    ivp_vec3r_t cap_pos;
    IVP_ASSERT_EQ(ivp_world_body_get_pose(world, cap, &cap_pos, NULL), IVP_OK);
    /* Must be caught cleanly by the cloth triangles (not plummeting to y < 0)! */
    IVP_ASSERT_TRUE(cap_pos.k[1] > IVP_REAL(1.1));

    ivp_shape_release(cap_sh);
    ivp_soft_mesh_release(cloth_mesh);
    ivp_world_destroy(world);
}

IVP_TEST(capsule_pierces_oblique_cloth_face)
{
    /* The axis crosses the interior at y=.5. Its ends, midpoint and all
     * three cloth vertices are farther away than the contact radius. */
    const ivp_real_t xyz[] = {-3.5, -3, -3, -3.5, -3, 3, 5.5, 6, 0};
    const uint32_t tri[] = {0, 1, 2};
    ivp_soft_mesh_desc_t md;
    ivp_soft_mesh_desc_init(&md);
    md.kind = IVP_SOFTBODY_CLOTH_SHELL;
    md.node_count = 3;
    md.rest_positions_os = xyz;
    md.tri_count = 1;
    md.tri_indices = tri;
    ivp_soft_mesh_t *mesh = ivp_soft_mesh_create(&md, NULL);
    IVP_ASSERT_NOT_NULL(mesh);
    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    cfg.gravity = ivp_vec3r(0, 0, 0);
    ivp_world_t *w = ivp_world_create(&cfg, NULL);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    ivp_shape_t *capsule = ivp_shape_create_capsule(IVP_REAL(0.1), 1, NULL);
    bd.shape = capsule;
    bd.unmovable = true;
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(ivp_world_create_body(w, &bd, NULL)));
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.mesh = mesh;
    sd.substeps_per_psi = 1;
    sd.material.thickness = IVP_REAL(0.01);
    ivp_soft_h_t cloth = ivp_world_create_softbody(w, &sd, NULL);
    ivp_softbody_stats_t before, after;
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, cloth, &before), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, cloth, &after), IVP_OK);
    IVP_ASSERT_TRUE(fabs(after.center_of_mass_ws.k[0] - before.center_of_mass_ws.k[0]) > 1e-3);
    ivp_world_destroy(w);
    ivp_shape_release(capsule);
    ivp_soft_mesh_release(mesh);
}

IVP_TEST(soft_shapecast_equal_hits_follow_creation_order)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(1, 1, 2, 2, false);
    ivp_softbody_desc_t sd;
    ivp_softbody_desc_init(&sd);
    sd.mesh = mesh;
    ivp_softbody_handle_t spare, first, second;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &spare), IVP_OK);
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &first), IVP_OK);
    IVP_ASSERT_EQ(ivp_softbody_destroy(env, spare), IVP_OK);
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &second), IVP_OK);
    IVP_ASSERT_TRUE(second.slot < first.slot);
    ivp_transform_r_t pose;
    ivp_transform_identity(&pose);
    pose.pos = ivp_vec3r(0, IVP_REAL(0.5), -1);
    const ivp_query_shape_t shape = ivp_query_shape_sphere(IVP_REAL(0.1));
    const ivp_vec3r_t dir = ivp_vec3r(0, 0, 1);
    ivp_spatial_filter_t filter;
    ivp_spatial_filter_init(&filter);
    filter.flags = IVP_SPATIAL_INCLUDE_SOFTBODIES;
    ivp_shapecast_hit_t hit;
    IVP_ASSERT_TRUE(ivp_environment_shapecast_at(env, 0, &shape, &pose, &dir, 2, &filter, &hit));
    IVP_ASSERT_EQ(hit.soft_handle.slot, first.slot);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);
}

#if IVP_ENABLE_CHARACTER
IVP_TEST(character_depenetration_ignores_recycled_soft_slots)
{
    ivp_vec3r_t positions[2];
    for (int recycle = 0; recycle < 2; ++recycle) {
        ivp_environment_config_t cfg;
        ivp_environment_config_init(&cfg);
        cfg.gravity = ivp_vec3r(0, 0, 0);
        ivp_environment_t *env = ivp_environment_create(&cfg);
        IVP_ASSERT_NOT_NULL(env);
        ivp_softbody_desc_t sd;
        ivp_softbody_desc_init(&sd);
        sd.mesh = make_cloth_grid_mesh(1, 1, 6, 6, false);
        IVP_ASSERT_NOT_NULL(sd.mesh);
        ivp_softbody_handle_t spare, a, b;
        if (recycle) IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &spare), IVP_OK);
        /* Two sheets with normals 60 degrees apart. Only the handle order changes. */
        sd.world_from_mesh.pos = ivp_vec3r(0, -2, IVP_REAL(-0.2));
        IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &a), IVP_OK);
        if (recycle) IVP_ASSERT_EQ(ivp_softbody_destroy(env, spare), IVP_OK);
        const ivp_real_t sin60 = IVP_REAL(0.8660254037844386);
        sd.world_from_mesh.rot.rows[0] = ivp_vec3r(IVP_REAL(0.5), 0, sin60);
        sd.world_from_mesh.rot.rows[2] = ivp_vec3r(-sin60, 0, IVP_REAL(0.5));
        sd.world_from_mesh.pos = ivp_vec3r(-sin60 * IVP_REAL(0.2), -2, IVP_REAL(-0.1));
        IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &b), IVP_OK);
        IVP_ASSERT_EQ(b.slot < a.slot, recycle);
        ivp_character_desc_t cd;
        ivp_character_desc_init(&cd);
        ivp_character_handle_t ch;
        IVP_ASSERT_EQ(ivp_character_create(env, &cd, &ch), IVP_OK);
        ivp_char_system_begin_psi(env);
        ivp_char_step_substep(env, ch.slot, 1.0 / 66.0, true, NULL);
        ivp_character_state_t state;
        IVP_ASSERT_EQ(ivp_character_get_state(env, ch, &state), IVP_OK);
        positions[recycle] = state.position_ws;
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(sd.mesh);
    }
    IVP_ASSERT_TRUE(positions[0].k[0] > 0 && positions[0].k[2] > 0);
    for (int k = 0; k < 3; ++k) IVP_ASSERT_EQ(positions[0].k[k], positions[1].k[k]);
}

IVP_TEST(character_soft_contact_prefix_follows_creation_order)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    IVP_ASSERT_NOT_NULL(env);
    ivp_softbody_desc_t sd;
    ivp_softbody_desc_init(&sd);
    sd.mesh = make_cloth_grid_mesh(1, 1, 6, 6, false);
    IVP_ASSERT_NOT_NULL(sd.mesh);
    sd.world_from_mesh.pos = ivp_vec3r(0, -2, IVP_REAL(-0.2));
    ivp_softbody_handle_t spare, bodies[34];
    IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &spare), IVP_OK);
    for (int i = 0; i < 34; ++i) {
        if (i == 33) IVP_ASSERT_EQ(ivp_softbody_destroy(env, spare), IVP_OK);
        IVP_ASSERT_EQ(ivp_softbody_create(env, &sd, &bodies[i]), IVP_OK);
    }
    IVP_ASSERT_TRUE(bodies[33].slot < bodies[0].slot);
    ivp_character_desc_t cd;
    ivp_character_desc_init(&cd);
    ivp_character_handle_t ch;
    IVP_ASSERT_EQ(ivp_character_create(env, &cd, &ch), IVP_OK);
    ivp_char_system_begin_psi(env);
    const ivp_char_numeric_t *n = &env->pl->char_system->chars[ch.slot].num;
    IVP_ASSERT_EQ(n->overlap_soft_count, IVP_CHAR_MAX_OVERLAP_SOFTS);
    for (uint32_t i = 0; i < n->overlap_soft_count; ++i)
        IVP_ASSERT_EQ(n->overlap_soft_slots[i], bodies[i].slot);

    ivp_spatial_filter_t filter;
    ivp_spatial_filter_init(&filter);
    filter.flags = IVP_SPATIAL_INCLUDE_SOFTBODIES;
    ivp_transform_r_t pose;
    ivp_transform_identity(&pose);
    const ivp_query_shape_t shape = ivp_query_shape_capsule(cd.radius, cd.half_height);
    ivp_collide_shape_hit_t hits[32];
    const size_t count = ivp_environment_collide_shape_at(env, 0, &shape, &pose, &filter, hits, 32);
    IVP_ASSERT_TRUE(count > 32);
    IVP_ASSERT_EQ(hits[0].soft_handle.slot, bodies[0].slot);
    for (size_t i = 0; i < 32; ++i)
        IVP_ASSERT_NE(hits[i].soft_handle.slot, bodies[33].slot);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(sd.mesh);
}
#endif

IVP_TEST(static_overlap_conserves_two_way_momentum)
{
    const ivp_real_t xyz[] = { 0, 0, 0, 1, 0, 0 };
    const uint32_t edges[] = { 0, 1 };
    ivp_soft_mesh_desc_t md;
    ivp_soft_mesh_desc_init(&md);
    md.kind = IVP_SOFTBODY_COSSERAT_ROD;
    md.node_count = 2;
    md.rest_positions_os = xyz;
    md.edge_count = 1;
    md.edge_indices = edges;
    ivp_soft_mesh_t *rod = ivp_soft_mesh_create(&md, NULL);
    ivp_shape_t *box = make_box_shape(0.5f, 0.5f, 0.5f);
    IVP_ASSERT_NOT_NULL(rod);
    IVP_ASSERT_NOT_NULL(box);
    for (int steps = 1; steps <= 6; steps += 5) {
        ivp_world_config_t cfg;
        ivp_world_config_init(&cfg);
        cfg.gravity = ivp_vec3r(0, 0, 0);
        cfg.delta_psi_time = IVP_REAL(1.0) / 60;
        ivp_world_t *w = ivp_world_create(&cfg, NULL);
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = box;
        bd.mass = 1;
        bd.position = ivp_vec3r(0, IVP_REAL(-0.53), 0);
        bd.material.friction = 0;
        bd.start_in_simulation = true;
        ivp_body_h_t body = ivp_world_create_body(w, &bd, NULL);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.mesh = rod;
        sd.substeps_per_psi = steps;
        sd.self_collision = false;
        sd.two_way_rigid = true;
        sd.material.thickness = IVP_REAL(0.05);
        sd.material.surface.friction = sd.material.strain_rate_damping = 0;
        ivp_soft_h_t sh = ivp_world_create_softbody(w, &sd, NULL);
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_body_state_t bs;
        ivp_softbody_stats_t ss;
        IVP_ASSERT_EQ(ivp_world_body_get_state(w, body, &bs), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_softbody_get_stats(w, sh, &ss), IVP_OK);
        IVP_ASSERT_TRUE(ss.center_of_mass_ws.k[1] > 0);
        IVP_ASSERT_NEAR(bs.linear_velocity.k[1] + ss.linear_momentum_ws.k[1], 0, 1e-5);
        /* Subsequent substeps can exchange momentum as the bent rod relaxes. */
        if (steps == 1) IVP_ASSERT_NEAR(bs.linear_velocity.k[1], 0, 1e-6);
        ivp_world_destroy(w);
    }
    ivp_shape_release(box);
    ivp_soft_mesh_release(rod);
}

IVP_TEST(fractured_tet_support_and_impulse)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(4, 4, 4, IVP_REAL(0.25), true);
    IVP_ASSERT_NOT_NULL(mesh);
    ivp_softbody_desc_t d;
    ivp_softbody_desc_init(&d);
    d.mesh = mesh;
    d.material.youngs_modulus = IVP_REAL(1e5);
    d.material.fracture_stress = IVP_REAL(1e4);
    ivp_softbody_handle_t h;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h), IVP_OK);
    ivp_softbody_inst_t *sb = &env->pl->soft_system->bodies[h.slot];
    /* Displace one interior vertex to expose the faces around a cavity. */
    for (uint32_t i = 0; i < sb->nodes.count; ++i) {
        if (sb->nodes.pos_x[i] == 0 && sb->nodes.pos_y[i] == 0 && sb->nodes.pos_z[i] == 0) {
            sb->nodes.pos_x[i] += IVP_REAL(0.2);
            break;
        }
    }
    ivp_soft_evaluate_fracture(env->pl->soft_system, sb);
    IVP_ASSERT_TRUE(sb->active_tri_count > mesh->tri_count);
    const uint32_t face = mesh->tri_count;
    const double center[3] = { 0, 0, 0 }, impulse[3] = { 0, 1, 0 };
    double bary[3], pos[3], vel[3];
    IVP_ASSERT_TRUE(ivp_soft_system_query_element_support(env, h, face, center, bary, pos, vel));
    ivp_soft_system_apply_element_impulse(env, h, face, bary, impulse);
    IVP_ASSERT_TRUE(ivp_soft_system_eval_element_bary(env, h, face, bary, pos, vel));
    IVP_ASSERT_TRUE(vel[1] > 0);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);
}

static ivp_body_h_t add_rigid(ivp_world_t *world, ivp_shape_t *shape, double mass,
                              double x, double y, double z)
{
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = shape;
    bd.unmovable = mass <= 0.0;
    bd.start_in_simulation = mass > 0.0;
    if (mass > 0.0) bd.mass = (ivp_real_t)mass;
    bd.position = ivp_vec3r((ivp_real_t)x, (ivp_real_t)y, (ivp_real_t)z);
    return ivp_world_create_body(world, &bd, NULL);
}

static double rigid_y(const ivp_world_t *world, ivp_body_h_t body)
{
    ivp_world_body_state_t st;
    return ivp_world_body_get_state(world, body, &st) == IVP_OK ? (double)st.position.k[1] : NAN;
}

static ivp_world_t *make_ydown_world(double gravity)
{
    ivp_world_config_t wc;
    ivp_world_config_init(&wc);
    wc.gravity = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)gravity, IVP_REAL(0.0));
    return ivp_world_create(&wc, NULL);
}

/* A free cube of tets with random node velocities must not gain energy,
 * however stiff it is for its cell size and substep, and for any nu. */
IVP_TEST(tet_volume_never_gains_energy)
{
    static const double k_nu[3] = { 0.1, 0.35, 0.49 };
    static const double k_youngs[4] = { 1.0e4, 1.0e6, 1.0e7, 1.0e9 };
    static const int k_substeps[2] = { 1, 6 };
    for (int n = 0; n < 3; ++n) {
        for (int e = 0; e < 4; ++e) {
            for (int s = 0; s < 2; ++s) {
                ivp_environment_config_t cfg;
                ivp_environment_config_init(&cfg);
                cfg.gravity = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
                ivp_environment_t *env = ivp_environment_create(&cfg);
                ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(3, 3, 3, IVP_REAL(0.05), false);
                IVP_ASSERT_TRUE(env != NULL && mesh != NULL);
                ivp_softbody_desc_t desc;
                ivp_softbody_desc_init(&desc);
                desc.mesh = mesh;
                desc.self_collision = false;
                desc.substeps_per_psi = k_substeps[s];
                desc.material.youngs_modulus = (ivp_real_t)k_youngs[e];
                desc.material.poissons_ratio = (ivp_real_t)k_nu[n];
                ivp_softbody_handle_t h;
                IVP_ASSERT_EQ(ivp_softbody_create(env, &desc, &h), IVP_OK);
                ivp_softbody_stats_t st;
                ivp_softbody_get_stats(env, h, &st);
                uint32_t seed = 12345u;
                for (uint32_t i = 0u; i < st.active_nodes; ++i) {
                    ivp_vec3r_t j;
                    for (int k = 0; k < 3; ++k) {
                        seed = seed * 1664525u + 1013904223u;
                        j.k[k] = (ivp_real_t)(1.0e-3 * ((double)(seed >> 16) / 32768.0 - 1.0));
                    }
                    IVP_ASSERT_EQ(ivp_softbody_add_node_impulse(env, h, i, &j), IVP_OK);
                }
                ivp_softbody_get_stats(env, h, &st);
                const double start = (double)st.kinetic_energy;
                const double volume = (double)st.total_volume;
                double most = 0.0;
                for (int i = 0; i < 120; ++i) {
                    ivp_environment_simulate_one_psi(env);
                    ivp_softbody_get_stats(env, h, &st);
                    if ((double)st.kinetic_energy > most) most = (double)st.kinetic_energy;
                }
                IVP_ASSERT_TRUE(start > 0.0);
                IVP_ASSERT_TRUE(most <= start * 1.01);
                IVP_ASSERT_NEAR((double)st.total_volume, volume, volume * 0.01);
                ivp_environment_destroy(env);
                ivp_soft_mesh_release(mesh);
            }
        }
    }
}

/* More than 64 rigid bodies used to be ignored within one island. */
IVP_TEST(cloth_holds_more_than_64_rigid_bodies)
{
    enum { CELLS = 16, BALLS = 100 };
    const uint32_t row = CELLS + 1u;
    ivp_real_t pos[(CELLS + 1) * (CELLS + 1) * 3];
    uint8_t pinned[(CELLS + 1) * (CELLS + 1)];
    uint32_t tris[CELLS * CELLS * 6];
    for (uint32_t z = 0u; z < row; ++z) {
        for (uint32_t x = 0u; x < row; ++x) {
            const uint32_t i = z * row + x;
            pos[i * 3u] = (ivp_real_t)(0.25 * (double)x - 2.0);
            pos[i * 3u + 1u] = IVP_REAL(0.0);
            pos[i * 3u + 2u] = (ivp_real_t)(0.25 * (double)z - 2.0);
            pinned[i] = x == 0u || z == 0u || x == CELLS || z == CELLS;
        }
    }
    uint32_t n = 0u;
    for (uint32_t z = 0u; z < CELLS; ++z) {
        for (uint32_t x = 0u; x < CELLS; ++x) {
            const uint32_t a = z * row + x;
            const uint32_t quad[6] = { a, a + 1u, a + row + 1u, a, a + row + 1u, a + row };
            for (int k = 0; k < 6; ++k) tris[n++] = quad[k];
        }
    }
    ivp_soft_mesh_desc_t md;
    ivp_soft_mesh_desc_init(&md);
    md.kind = IVP_SOFTBODY_CLOTH_SHELL;
    md.node_count = row * row;
    md.rest_positions_os = pos;
    md.node_pinned_flags = pinned;
    md.tri_count = n / 3u;
    md.tri_indices = tris;
    ivp_result_t rc = IVP_OK;
    ivp_soft_mesh_t *mesh = ivp_soft_mesh_create(&md, &rc);
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.12), &rc);
    ivp_world_t *world = make_ydown_world(9.81);
    IVP_ASSERT_TRUE(mesh != NULL && ball != NULL && world != NULL);
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.mesh = mesh;
    sd.material.youngs_modulus = IVP_REAL(2.0e6);
    (void)ivp_world_create_softbody(world, &sd, &rc);
    IVP_ASSERT_EQ(rc, IVP_OK);
    ivp_body_h_t balls[BALLS];
    for (int i = 0; i < BALLS; ++i)
        balls[i] = add_rigid(world, ball, 1.0, -1.5 + 0.33 * (i / 10), -0.2, -1.5 + 0.33 * (i % 10));
    for (int i = 0; i < 150; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
    int fallen = 0;
    for (int i = 0; i < BALLS; ++i) {
        if (!(rigid_y(world, balls[i]) < 1.5)) fallen++;
    }
    IVP_ASSERT_EQ(fallen, 0);
    ivp_world_destroy(world);
    ivp_shape_release(ball);
    ivp_soft_mesh_release(mesh);
}

/* A convex with more than 64 faces lost the rest of them: nodes well outside
 * were taken for inside and thrown to the other end of the body. */
IVP_TEST(soft_nodes_see_all_faces_of_a_large_convex)
{
    enum { POINTS = 100 };
    ivp_vec3f_t hull[POINTS];
    for (int i = 0; i < POINTS; ++i) {
        const double z = 1.0 - (2.0 * i + 1.0) / POINTS, a = i * 2.399963, q = sqrt(1.0 - z * z);
        hull[i] = ivp_vec3f((float)(q * cos(a)), (float)(q * sin(a)), (float)z);
    }
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);
    ivp_compact_ledge_t *ledge = ivp_build_convex_ledge(alloc, hull, POINTS);
    IVP_ASSERT_TRUE(ledge != NULL && ivp_ledge_get_n_triangles(ledge) > 128);
    ivp_ledge_soup_add(&soup, ledge);
    ivp_result_t rc = IVP_OK;
    ivp_shape_t *shape = ivp_shape_create_polygon(ivp_ledge_soup_compile(&soup), true, &rc);
    ivp_ledge_soup_destroy(&soup);
    ivp_compact_ledge_free(alloc, ledge);
    ivp_soft_mesh_t *mesh = make_rod_mesh(1u, IVP_REAL(0.03), false);
    IVP_ASSERT_TRUE(shape != NULL && mesh != NULL);
    for (int i = 0; i < 40; ++i) {
        const double z = 1.0 - (2.0 * i + 1.0) / 40.0, a = i * 2.399963, q = sqrt(1.0 - z * z);
        const ivp_vec3r_t at = ivp_vec3r((ivp_real_t)(1.12 * q * cos(a)), (ivp_real_t)(1.12 * q * sin(a)),
                                         (ivp_real_t)(1.12 * z));
        ivp_world_t *world = make_ydown_world(0.0);
        add_rigid(world, shape, 0.0, 0.0, 0.0, 0.0);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.mesh = mesh;
        sd.material.thickness = IVP_REAL(0.02);
        sd.world_from_mesh.pos = at;
        const ivp_soft_h_t soft = ivp_world_create_softbody(world, &sd, &rc);
        IVP_ASSERT_EQ(rc, IVP_OK);
        for (int k = 0; k < 10; ++k) ivp_world_step_psi(world);
        ivp_softbody_stats_t st;
        IVP_ASSERT_EQ(ivp_world_softbody_get_stats(world, soft, &st), IVP_OK);
        IVP_ASSERT_NEAR(st.center_of_mass_ws.k[0], (double)at.k[0] + 0.015, 1.0e-3);
        IVP_ASSERT_NEAR(st.center_of_mass_ws.k[1], at.k[1], 1.0e-3);
        IVP_ASSERT_NEAR(st.center_of_mass_ws.k[2], at.k[2], 1.0e-3);
        ivp_world_destroy(world);
    }
    ivp_soft_mesh_release(mesh);
    ivp_shape_release(shape);
}

/* Two boxes in free fall in contact: what hits the upper one must also
 * reach the lower one instead of vanishing in the contact between them. */
IVP_TEST(impact_on_a_rigid_stack_conserves_momentum)
{
    ivp_world_t *world = make_ydown_world(9.81);
    ivp_shape_t *floor_shape = make_box_shape(5.0f, 0.5f, 5.0f);
    ivp_shape_t *box = make_box_shape(0.5f, 0.5f, 0.5f);
    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.2), false);
    const ivp_body_h_t ground = add_rigid(world, floor_shape, 0.0, 0.0, 2.0, 0.0);
    const ivp_body_h_t lower = add_rigid(world, box, 10.0, 0.0, 0.99, 0.0);
    const ivp_body_h_t upper = add_rigid(world, box, 10.0, 0.0, -0.02, 0.0);
    for (int i = 0; i < 66; ++i) ivp_world_step_psi(world);
    ivp_world_soft_desc_t sd;
    ivp_world_soft_desc_init(&sd);
    sd.mesh = mesh;
    sd.material.density = IVP_REAL(100.0);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)(rigid_y(world, upper) - 0.76), IVP_REAL(0.0));
    ivp_result_t rc = IVP_OK;
    const ivp_soft_h_t soft = ivp_world_create_softbody(world, &sd, &rc);
    IVP_ASSERT_EQ(rc, IVP_OK);
    IVP_ASSERT_EQ(ivp_world_destroy_body(world, ground), IVP_OK);
    ivp_softbody_stats_t st;
    ivp_world_softbody_get_stats(world, soft, &st);
    const double soft_mass = 0.4 * 0.4 * 0.4 * 100.0;
    const double push = soft_mass * 6.0;
    for (uint32_t i = 0u; i < st.active_nodes; ++i) {
        const ivp_vec3r_t j = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)(push / st.active_nodes), IVP_REAL(0.0));
        IVP_ASSERT_EQ(ivp_world_softbody_add_node_impulse(world, soft, i, &j), IVP_OK);
    }
    const double start = (double)ivp_world_time(world);
    double first = 0.0;
    for (int i = 0; i <= 10; ++i) {
        ivp_world_body_state_t a, b;
        ivp_world_body_get_state(world, upper, &a);
        ivp_world_body_get_state(world, lower, &b);
        ivp_world_softbody_get_stats(world, soft, &st);
        const double p = (double)st.linear_momentum_ws.k[1] +
                         10.0 * ((double)a.linear_velocity.k[1] + (double)b.linear_velocity.k[1]) -
                         (20.0 + soft_mass) * 9.81 * ((double)ivp_world_time(world) - start);
        if (i == 0) first = p;
        IVP_ASSERT_NEAR(p, first, 0.05 * push);
        ivp_world_step_psi(world);
    }
    ivp_world_destroy(world);
    ivp_soft_mesh_release(mesh);
    ivp_shape_release(box);
    ivp_shape_release(floor_shape);
}

/* 0: delete the floor, 1: move it away, 2: leave it */
IVP_TEST(sleeping_softbody_wakes_when_its_support_goes)
{
    ivp_shape_t *floor_shape = make_box_shape(5.0f, 0.5f, 5.0f);
    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.25), false);
    for (int how = 0; how < 3; ++how) {
        ivp_world_t *world = make_ydown_world(9.81);
        const ivp_body_h_t ground = add_rigid(world, floor_shape, 0.0, 0.0, 2.0, 0.0);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.mesh = mesh;
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.2), IVP_REAL(0.0));
        ivp_result_t rc = IVP_OK;
        const ivp_soft_h_t soft = ivp_world_create_softbody(world, &sd, &rc);
        IVP_ASSERT_EQ(rc, IVP_OK);
        ivp_softbody_stats_t st;
        st.is_sleeping = false;
        for (int i = 0; i < 1000 && !st.is_sleeping; ++i) {
            ivp_world_step_psi(world);
            ivp_world_softbody_get_stats(world, soft, &st);
        }
        IVP_ASSERT_TRUE(st.is_sleeping);
        const double y0 = (double)st.center_of_mass_ws.k[1];
        if (how == 0) {
            IVP_ASSERT_EQ(ivp_world_destroy_body(world, ground), IVP_OK);
        } else if (how == 1) {
            ivp_world_step_psi(world);
            const ivp_vec3r_t away = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.05), IVP_REAL(0.0));
            const ivp_quatr_t rot = ivp_quatr_identity();
            IVP_ASSERT_EQ(ivp_world_body_beam(world, ground, &away, &rot, false), IVP_OK);
        }
        for (int i = 0; i < 60; ++i) ivp_world_step_psi(world);
        ivp_world_softbody_get_stats(world, soft, &st);
        const double fell = (double)st.center_of_mass_ws.k[1] - y0;
        if (how == 0) IVP_ASSERT_TRUE(fell > 2.0);
        if (how == 1) IVP_ASSERT_NEAR(fell, 0.05, 0.02);
        if (how == 2) IVP_ASSERT_TRUE(st.is_sleeping && fell == 0.0);
        ivp_world_destroy(world);
    }
    ivp_soft_mesh_release(mesh);
    ivp_shape_release(floor_shape);
}

/* The contacts under a light body carry whatever a heavy soft body presses it
 * down with: it must neither jump nor tip nor slide away, alone or in a stack,
 * and the soft body stays on top. */
IVP_TEST(heavy_softbody_rests_on_light_rigid_boxes)
{
    static const struct {
        int boxes;
        double mass, density, youngs, drop;
    } k_cases[5] = {
        { 1, 10.0, 300.0, 1.0e5, 0.0 },
        { 1, 1.0, 1000.0, 1.0e6, 0.0 },
        { 1, 1.0, 300.0, 1.0e5, 1.0 },
        { 2, 3.0, 300.0, 1.0e5, 0.0 },
        { 3, 1.0, 300.0, 1.0e5, 0.0 }
    };
    ivp_shape_t *floor_shape = make_box_shape(5.0f, 0.5f, 5.0f);
    ivp_shape_t *box = make_box_shape(0.5f, 0.25f, 0.5f);
    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(3, 3, 3, IVP_REAL(0.2), false);
    for (int c = 0; c < 5; ++c) {
        ivp_world_t *world = make_ydown_world(9.81);
        add_rigid(world, floor_shape, 0.0, 0.0, 0.5, 0.0);
        ivp_body_h_t boxes[3];
        ivp_world_body_state_t before[3], now;
        for (int i = 0; i < k_cases[c].boxes; ++i) {
            boxes[i] = add_rigid(world, box, k_cases[c].mass, 0.0, -0.26 - 0.51 * i, 0.0);
        }
        for (int i = 0; i < 66; ++i) ivp_world_step_psi(world);
        for (int i = 0; i < k_cases[c].boxes; ++i) ivp_world_body_get_state(world, boxes[i], &before[i]);
        const double top = rigid_y(world, boxes[k_cases[c].boxes - 1]) - 0.25;

        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.mesh = mesh;
        sd.material.density = (ivp_real_t)k_cases[c].density;
        sd.material.youngs_modulus = (ivp_real_t)k_cases[c].youngs;
        sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)(top - 0.35 - k_cases[c].drop), IVP_REAL(0.0));
        const ivp_soft_h_t soft = ivp_world_create_softbody(world, &sd, NULL);
        ivp_softbody_stats_t st;
        const double fall_energy = 0.216 * k_cases[c].density * 9.81 * (k_cases[c].drop + 0.05);
        for (int step = 0; step < 200; ++step) {
            IVP_ASSERT_EQ(ivp_world_step_psi(world), IVP_OK);
            ivp_world_softbody_get_stats(world, soft, &st);
            IVP_ASSERT_TRUE((double)st.kinetic_energy < fall_energy);
            for (int i = 0; i < k_cases[c].boxes; ++i) {
                ivp_world_body_get_state(world, boxes[i], &now);
                for (int k = 0; k < 3; ++k) {
                    IVP_ASSERT_NEAR(now.position.k[k], before[i].position.k[k], 0.1);
                }
                IVP_ASSERT_NEAR(now.orientation.x, 0.0, 0.05);
                IVP_ASSERT_NEAR(now.orientation.z, 0.0, 0.05);
            }
        }
        IVP_ASSERT_NEAR(st.center_of_mass_ws.k[0], 0.0, 0.3);
        IVP_ASSERT_NEAR(st.center_of_mass_ws.k[2], 0.0, 0.3);
        if (k_cases[c].drop == 0.0) IVP_ASSERT_NEAR(st.center_of_mass_ws.k[1], top - 0.32, 0.05);
        ivp_world_destroy(world);
    }
    ivp_soft_mesh_release(mesh);
    ivp_shape_release(box);
    ivp_shape_release(floor_shape);
}

/* A plank on a narrow base tips when the load is beyond the base, and the
 * ground does not hold a box back that a soft body lifts. */
IVP_TEST(softbody_load_tips_and_lifts_rigid_bodies)
{
    ivp_shape_t *base = make_box_shape(0.5f, 0.5f, 0.5f);
    ivp_shape_t *plank = make_box_shape(1.0f, 0.05f, 0.4f);
    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.2), false);
    ivp_world_soft_desc_t sd;
    ivp_softbody_stats_t st;
    for (int beyond = 0; beyond < 2; ++beyond) {
        ivp_world_t *world = make_ydown_world(9.81);
        add_rigid(world, base, 0.0, 0.0, 0.5, 0.0);
        const ivp_body_h_t body = add_rigid(world, plank, 5.0, 0.2, -0.06, 0.0);
        for (int i = 0; i < 66; ++i) ivp_world_step_psi(world);
        ivp_world_soft_desc_init(&sd);
        sd.mesh = mesh;
        sd.material.density = IVP_REAL(300.0);
        sd.world_from_mesh.pos = ivp_vec3r(beyond ? IVP_REAL(0.9) : IVP_REAL(0.1),
                                           (ivp_real_t)(rigid_y(world, body) - 0.3), IVP_REAL(0.0));
        const ivp_soft_h_t soft = ivp_world_create_softbody(world, &sd, NULL);
        for (int i = 0; i < 66; ++i) ivp_world_step_psi(world);
        ivp_world_body_state_t now;
        ivp_world_body_get_state(world, body, &now);
        ivp_world_softbody_get_stats(world, soft, &st);
        const double tilt = 2.0 * fabs((double)now.orientation.z);
        if (beyond) {
            IVP_ASSERT_TRUE(tilt > 0.5);
            IVP_ASSERT_TRUE((double)st.center_of_mass_ws.k[1] > 0.5);
        } else {
            IVP_ASSERT_TRUE(tilt < 0.05);
            IVP_ASSERT_TRUE((double)st.center_of_mass_ws.k[1] < -0.2);
        }
        ivp_world_destroy(world);
    }

    ivp_world_t *world = make_ydown_world(9.81);
    add_rigid(world, base, 0.0, 0.0, 0.5, 0.0);
    ivp_shape_t *box = make_box_shape(0.3f, 0.1f, 0.3f);
    const ivp_body_h_t body = add_rigid(world, box, 10.0, 0.0, -0.11, 0.0);
    for (int i = 0; i < 66; ++i) ivp_world_step_psi(world);
    ivp_world_soft_desc_init(&sd);
    sd.mesh = mesh;
    sd.material.density = IVP_REAL(300.0);
    sd.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)(rigid_y(world, body) - 0.32), IVP_REAL(0.0));
    const ivp_soft_h_t soft = ivp_world_create_softbody(world, &sd, NULL);
    ivp_world_softbody_get_stats(world, soft, &st);
    const double soft_mass = 0.064 * 300.0;
    for (uint32_t i = 0u; i < st.active_nodes; ++i) {
        const ivp_vec3r_t up = ivp_vec3r(IVP_REAL(0.0), (ivp_real_t)(-soft_mass * 8.0 / st.active_nodes), IVP_REAL(0.0));
        IVP_ASSERT_TRUE(ivp_soft_anchor_h_is_valid(ivp_world_attach_soft_node(
            world, soft, i, body, NULL, IVP_REAL(0.0), IVP_REAL(0.0), NULL)));
        IVP_ASSERT_EQ(ivp_world_softbody_add_node_impulse(world, soft, i, &up), IVP_OK);
    }
    double first = 0.0, start = 0.0;
    for (int i = 0; i < 24; ++i) {
        ivp_world_step_psi(world);
        ivp_world_body_state_t now;
        ivp_world_body_get_state(world, body, &now);
        ivp_world_softbody_get_stats(world, soft, &st);
        const double p = (double)st.linear_momentum_ws.k[1] + 10.0 * (double)now.linear_velocity.k[1];
        const double t = (double)ivp_world_time(world);
        if (i == 4) {
            IVP_ASSERT_TRUE(p < -100.0);
            first = p;
            start = t;
        }
        if (i > 4) IVP_ASSERT_NEAR(p - first, (soft_mass + 10.0) * 9.81 * (t - start), 2.0);
    }
    IVP_ASSERT_TRUE(rigid_y(world, body) < -0.8);
    ivp_world_destroy(world);
    ivp_shape_release(box);
    ivp_soft_mesh_release(mesh);
    ivp_shape_release(plank);
    ivp_shape_release(base);
}

static ivp_softbody_inst_t *make_bare_soft(ivp_environment_t *env, ivp_softbody_desc_t *d,
                                           ivp_softbody_handle_t *h)
{
    return ivp_softbody_create(env, d, h) == IVP_OK
        ? &env->pl->soft_system->bodies[h->slot] : NULL;
}

static ivp_environment_t *make_bare_env(ivp_real_t gravity_y)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    cfg.gravity = ivp_vec3r(0, gravity_y, 0);
    return ivp_environment_create(&cfg);
}

static double fastest_node(const ivp_softbody_inst_t *sb)
{
    double most = 0.0;
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        const double v[3] = { (double)sb->nodes.vel_x[i], (double)sb->nodes.vel_y[i], (double)sb->nodes.vel_z[i] };
        const double v2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
        if (!(v2 <= most)) most = v2; /* NaN, too */
    }
    return sqrt(most);
}

static ivp_object_t *make_bare_ball(ivp_environment_t *env, double radius, double mass,
                                    bool fixed, double x, double y, double z)
{
    ivp_object_template_t ot;
    ivp_object_template_init(&ot);
    ot.type = IVP_OBJECT_BALL;
    ot.ball_radius = (ivp_real_t)radius;
    ot.mass = (ivp_real_t)mass;
    ot.physical_unmoveable = fixed;
    ot.position = ivp_vec3r((ivp_real_t)x, (ivp_real_t)y, (ivp_real_t)z);
    return ivp_environment_create_object(env, &ot, NULL);
}

/* A contact close to a pinned node has only small weights left for the others,
 * which used to be thrown away at thousands of metres per second. */
IVP_TEST(contact_near_a_pin_does_not_throw_the_cloth)
{
    static const double below[] = { 0.02, 0.01, 0.005, 0.0001 };
    ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(8, 8, IVP_REAL(0.1), IVP_REAL(0.1), true);
    for (int c = 0; c < 8; ++c) {
        ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.01);
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        const double overlap = c < 4 ? 0.002 : 0.01;
        IVP_ASSERT_NOT_NULL(make_bare_ball(env, 0.1, 1.0, true, 0.0, below[c % 4], 0.11 - overlap));
        double most = 0.0;
        for (int i = 0; i < 132; ++i) {
            ivp_environment_simulate_one_psi(env);
            most = fmax(most, fastest_node(sb));
        }
        IVP_ASSERT_TRUE(most < 12.0);
        ivp_environment_destroy(env);
    }
    ivp_soft_mesh_release(mesh);
}

/* Something soft is thrown at something thin and has to stay on its side of it. */
IVP_TEST(fast_soft_bodies_do_not_pass_through_thin_ones)
{
    enum { PLATE, CAPSULE, BALL };
    static const struct { int kind; double size; bool tet; double cell, speed; } cases[] = {
        { PLATE, 0.01, true, 0.1, 15.0 },    { PLATE, 0.01, true, 0.1, 30.0 },
        { PLATE, 0.02, true, 0.1, 20.0 },    { PLATE, 0.01, false, 0.1, 30.0 },
        { PLATE, 0.01, false, 0.1, 40.0 },   { CAPSULE, 0.02, false, 0.1, 40.0 },
        { BALL, 0.05, false, 0.3, 20.0 },    { BALL, 0.05, false, 0.3, 40.0 }
    };
    for (size_t c = 0u; c < sizeof(cases) / sizeof(cases[0]); ++c) {
        ivp_world_config_t wcfg;
        ivp_world_config_init(&wcfg);
        wcfg.gravity = ivp_vec3r(0, 0, 0);
        ivp_world_t *world = ivp_world_create(&wcfg, NULL);
        const ivp_real_t size = (ivp_real_t)cases[c].size;
        ivp_shape_t *shape = cases[c].kind == PLATE ? make_box_shape(2.0f, 2.0f, (float)size)
                           : cases[c].kind == CAPSULE ? ivp_shape_create_capsule(size, IVP_REAL(1.0), NULL)
                                                      : ivp_shape_create_ball(size, NULL);
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = shape;
        bd.unmovable = true;
        IVP_ASSERT_TRUE(ivp_body_h_is_valid(ivp_world_create_body(world, &bd, NULL)));

        const int32_t cells = cases[c].cell > 0.2 ? 2 : 8;
        const ivp_real_t cell = (ivp_real_t)cases[c].cell;
        ivp_soft_mesh_t *mesh = cases[c].tet ? make_voxel_cube_mesh(3, 3, 3, IVP_REAL(0.1), false)
                                             : make_cloth_grid_mesh(cells, cells, cell, cell, false);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.mesh = mesh;
        sd.world_from_mesh.pos = ivp_vec3r(0, cases[c].tet ? 0 : -cell * (ivp_real_t)cells * IVP_REAL(0.5),
                                           IVP_REAL(-0.5));
        ivp_soft_h_t soft = ivp_world_create_softbody(world, &sd, NULL);
        IVP_ASSERT_TRUE(ivp_soft_h_is_valid(soft));
        ivp_softbody_stats_t st;
        for (uint32_t i = 0u; i < mesh->node_count; ++i) {
            const double m = (double)mesh->unit_mass[i] * (double)sd.material.density *
                             (cases[c].tet ? 1.0 : (double)sd.material.thickness);
            const ivp_vec3r_t push = ivp_vec3r(0, 0, (ivp_real_t)(m * cases[c].speed));
            ivp_world_softbody_add_node_impulse(world, soft, i, &push);
        }
        ivp_world_softbody_get_stats(world, soft, &st);
        const double before = (double)st.linear_momentum_ws.k[2];
        IVP_ASSERT_TRUE(before > 10.0);
        for (int i = 0; i < 20; ++i) ivp_world_step_psi(world);
        ivp_world_softbody_get_stats(world, soft, &st);
        IVP_ASSERT_TRUE((double)st.center_of_mass_ws.k[2] < 0.1);
        IVP_ASSERT_TRUE((double)st.linear_momentum_ws.k[2] < 0.1 * before);
        ivp_world_destroy(world);
        ivp_soft_mesh_release(mesh);
        ivp_shape_release(shape);
    }
}

/* A rigid body can come in from far away within a long PSI, also right after it
 * was pushed. */
IVP_TEST(cloth_stops_fast_bodies_at_long_psis)
{
    const double dts[] = { 1.0 / 66.0, 1.0 / 30.0, 1.0 / 20.0, 1.0 / 10.0 };
    ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(8, 8, IVP_REAL(0.1), IVP_REAL(0.1), true);
    for (int c = 0; c < 24; ++c) {
        ivp_environment_t *env = make_bare_env(0);
        ivp_environment_set_delta_psi_time(env, (ivp_real_t)dts[c % 4]);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.substeps_per_psi = 16;
        d.world_from_mesh.pos = ivp_vec3r(0, IVP_REAL(-0.4), 0);
        ivp_softbody_handle_t h;
        IVP_ASSERT_NOT_NULL(make_bare_soft(env, &d, &h));
        const double speed = (c & 4) ? 45.0 : 20.0, start = 1.0 + 0.37 * (c / 4);
        ivp_object_t *ball = make_bare_ball(env, 0.15, 1.0, false, 0.0, 0.0, -start);
        IVP_ASSERT_NOT_NULL(ball);
        const ivp_vec3f_t v = ivp_vec3f(0.0f, 0.0f, (float)speed);
        ivp_core_set_speed_f(ball->physical_core, &v);
        const int steps = (int)((start + 2.0) / speed / dts[c % 4]) + 2;
        for (int i = 0; i < steps; ++i) ivp_environment_simulate_one_psi(env);
        IVP_ASSERT_TRUE((double)ivp_core_speed_f(ball->physical_core).k[2] < 0.5 * speed);
        ivp_environment_destroy(env);
    }
    ivp_soft_mesh_release(mesh);
}

/* A body that is created inside a soft body comes out of it, but is not shot
 * away: overlap is not speed. */
IVP_TEST(overlapping_bodies_part_slowly)
{
    for (int c = 0; c < 8; ++c) {
        const bool cloth = c < 4;
        ivp_environment_t *env = make_bare_env(0);
        ivp_soft_mesh_t *mesh = cloth ? make_cloth_grid_mesh(4, 2, IVP_REAL(0.1), IVP_REAL(0.1), true)
                                      : make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.2), false);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        ivp_softbody_handle_t h;
        IVP_ASSERT_NOT_NULL(make_bare_soft(env, &d, &h));
        ivp_object_t *ball = cloth ? make_bare_ball(env, 0.1, 10.0, false, -0.2, 0.0, 0.03 * c)
                                   : make_bare_ball(env, 0.1, 10.0, false, 0.05 * (c - 4), 0.02, 0.15);
        IVP_ASSERT_NOT_NULL(ball);
        double top = 0.0;
        for (int i = 0; i < 66; ++i) {
            ivp_environment_simulate_one_psi(env);
            const ivp_vec3f_t v = ivp_core_speed_f(ball->physical_core);
            top = fmax(top, sqrt((double)(v.k[0] * v.k[0] + v.k[1] * v.k[1] + v.k[2] * v.k[2])));
        }
        IVP_ASSERT_TRUE(top < 4.0);
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
}

/* The same for a soft body that is created partly inside a fixed one: it must not
 * be squeezed like a spring on its way out either. */
IVP_TEST(soft_bodies_leave_fixed_ones_slowly)
{
    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.2), false);
    for (int c = 0; c < 6; ++c) {
        const double depth = 0.19 + 0.07 * (c % 3), turn = c < 3 ? 0.0 : 0.7;
        ivp_environment_t *env = make_bare_env(0);
        IVP_ASSERT_NOT_NULL(make_bare_ball(env, 1.0, 1.0, true, 0.0, 1.0, 0.0));
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.world_from_mesh.pos = ivp_vec3r(0, (ivp_real_t)(depth - 0.2), 0);
        const ivp_quatr_t q = ivp_quatr_make(0, 0, (ivp_real_t)sin(0.5 * turn), (ivp_real_t)cos(0.5 * turn));
        ivp_quat_to_mat3(&q, &d.world_from_mesh.rot);
        ivp_softbody_handle_t h;
        const ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        double top = 0.0;
        for (int i = 0; i < 66; ++i) {
            ivp_environment_simulate_one_psi(env);
            top = fmax(top, fastest_node(sb));
        }
        IVP_ASSERT_TRUE(top < 10.0);
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
            const double p[3] = { (double)sb->nodes.pos_x[i], (double)sb->nodes.pos_y[i] - 1.0, (double)sb->nodes.pos_z[i] };
            IVP_ASSERT_TRUE(p[0] * p[0] + p[1] * p[1] + p[2] * p[2] > 1.0);
        }
        ivp_environment_destroy(env);
    }
    ivp_soft_mesh_release(mesh);
}

/* A clamped rod under its own weight against beam theory: it swings through twice
 * the sag w L^4 / 8 EI, whatever the number of segments and substeps. */
IVP_TEST(rods_bend_like_beams)
{
    static const struct { uint32_t segs; int substeps; double stiffness; } cases[] = {
        { 10u, 6, 100.0 }, { 10u, 16, 100.0 }, { 20u, 6, 100.0 }, { 10u, 6, 1000.0 }, { 40u, 6, 300.0 }
    };
    const double r = 0.02;
    for (size_t c = 0u; c < sizeof(cases) / sizeof(cases[0]); ++c) {
        ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
        const uint32_t n = cases[c].segs;
        ivp_soft_mesh_t *mesh = make_rod_mesh(n, IVP_REAL(1.0) / (ivp_real_t)n, true);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.self_collision = false;
        d.substeps_per_psi = cases[c].substeps;
        d.material.thickness = (ivp_real_t)r;
        d.material.density = IVP_REAL(1000.0);
        d.material.youngs_modulus = IVP_REAL(1.0e8);
        d.material.bending_stiffness = (ivp_real_t)cases[c].stiffness;
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        /* The second pin clamps the first segment. */
        sb->nodes.pinned_mask[1] = 1u;
        sb->nodes.inv_mass[1] = 0.0f;
        const double weight = 1000.0 * 3.14159265 * r * r * 9.81, length = 1.0 - 1.0 / n;
        const double sag = weight * pow(length, 4.0) / (8.0 * cases[c].stiffness);
        double most = 0.0;
        for (int i = 0; i < 66; ++i) {
            ivp_environment_simulate_one_psi(env);
            most = fmax(most, (double)sb->nodes.pos_y[n]);
        }
        IVP_ASSERT_TRUE(most > 1.2 * sag && most < 2.6 * sag + 0.001);
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
}

/* A scrambled rod straightens without gaining energy, a ring as well. */
IVP_TEST(shaken_rods_calm_down)
{
    for (int c = 0; c < 8; ++c) {
        const bool ring = (c & 1) != 0;
        const uint32_t segs = 16u, count = ring ? segs : segs + 1u;
        ivp_real_t pos[17 * 3];
        uint32_t edges[16 * 2];
        for (uint32_t i = 0u; i < count; ++i) {
            const double a = 2.0 * 3.14159265 * i / segs;
            pos[i * 3u] = (ivp_real_t)(ring ? 0.3 * cos(a) : (double)i / segs);
            pos[i * 3u + 1u] = 0;
            pos[i * 3u + 2u] = (ivp_real_t)(ring ? 0.3 * sin(a) : 0.0);
        }
        for (uint32_t e = 0u; e < segs; ++e) {
            edges[e * 2u] = e;
            edges[e * 2u + 1u] = (e + 1u) % count;
        }
        ivp_soft_mesh_desc_t md;
        ivp_soft_mesh_desc_init(&md);
        md.kind = IVP_SOFTBODY_COSSERAT_ROD;
        md.node_count = count;
        md.rest_positions_os = pos;
        md.edge_count = segs;
        md.edge_indices = edges;
        ivp_soft_mesh_t *mesh = ivp_soft_mesh_create(&md, NULL);
        IVP_ASSERT_NOT_NULL(mesh);
        ivp_environment_t *env = make_bare_env(0);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.self_collision = false;
        d.material.bending_stiffness = (c & 2) ? IVP_REAL(1000.0) : IVP_REAL(1.0);
        d.material.youngs_modulus = (c & 4) ? IVP_REAL(1.0e9) : IVP_REAL(1.0e6);
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        uint32_t seed = 12345u + (uint32_t)c;
        for (uint32_t i = 0u; i < count; ++i) {
            float *const v[3] = { &sb->nodes.vel_x[i], &sb->nodes.vel_y[i], &sb->nodes.vel_z[i] };
            for (int k = 0; k < 3; ++k) {
                seed = seed * 1664525u + 1013904223u;
                *v[k] = (float)(seed >> 16) / 65535.0f * 10.0f - 5.0f;
            }
        }
        const double start = fastest_node(sb);
        double most = 0.0;
        for (int i = 0; i < 132; ++i) {
            ivp_environment_simulate_one_psi(env);
            most = fmax(most, fastest_node(sb));
        }
        IVP_ASSERT_TRUE(most < 2.0 * start);
        IVP_ASSERT_TRUE(fastest_node(sb) < start);
        for (uint32_t e = 0u; e < segs; ++e) {
            const uint32_t a = edges[e * 2u], b = edges[e * 2u + 1u];
            const double x[3] = { (double)(sb->nodes.pos_x[b] - sb->nodes.pos_x[a]),
                                  (double)(sb->nodes.pos_y[b] - sb->nodes.pos_y[a]),
                                  (double)(sb->nodes.pos_z[b] - sb->nodes.pos_z[a]) };
            IVP_ASSERT_NEAR(sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) / (double)mesh->edge_rest_len[e], 1.0, 0.05);
        }
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
}

/* A pinned node holds the body that is attached to it: at its centre, as a
 * pendulum, on a soft spring, and until the anchor breaks. */
IVP_TEST(pinned_node_holds_an_attached_body)
{
    static const struct { double arm, compliance, break_force; bool falls; } cases[] = {
        { 0.0, 0.0, 0.0, false }, { 0.3, 0.0, 0.0, false }, { 0.0, 1.0e-3, 0.0, false },
        { 0.0, 0.0, 120.0, false }, { 0.0, 0.0, 80.0, true }
    };
    ivp_soft_mesh_t *mesh = make_rod_mesh(4u, IVP_REAL(0.25), true);
    for (size_t c = 0u; c < sizeof(cases) / sizeof(cases[0]); ++c) {
        ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
        ivp_object_t *ball = make_bare_ball(env, 0.1, 10.0, false, cases[c].arm, 0.0, 0.0);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.layer_mask = 2u;
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_TRUE(ball && sb);
        ball->layer_mask = 1u;
        IVP_ASSERT_EQ(ivp_softbody_attach_node_to_object(env, h, 0u, ball, NULL, (ivp_real_t)cases[c].compliance,
                                                         (ivp_real_t)cases[c].break_force, NULL), IVP_OK);
        double lowest = 0.0;
        for (int i = 0; i < 132; ++i) {
            ivp_environment_simulate_one_psi(env);
            IVP_ASSERT_NEAR((double)sb->nodes.pos_y[0], 0.0, 1.0e-6);
            const ivp_vec3r_t at = ball->physical_core->m_world_f_core_last_psi.pos;
            lowest = fmax(lowest, (double)at.k[1]);
            if (cases[c].falls) continue;
            const double away = sqrt((double)(at.k[0] * at.k[0] + at.k[1] * at.k[1] + at.k[2] * at.k[2]));
            /* The spring yields 10 * 9.81 * 1e-3 m, twice that on the first swing. */
            IVP_ASSERT_NEAR(away, cases[c].arm, cases[c].compliance > 0.0 ? 0.21 : 0.005);
        }
        IVP_ASSERT_TRUE(!cases[c].falls || lowest > 5.0);
        IVP_ASSERT_TRUE(!(cases[c].arm > 0.0) || lowest > 0.29);
        ivp_environment_destroy(env);
    }
    ivp_soft_mesh_release(mesh);
}

/* A soft body and a rigid body next to it, below it or on top of it fall
 * asleep; a push wakes both. */
typedef struct anchor_cutter {
    ivp_environment_t *env;
    ivp_object_t *hook;
    int countdown;
} anchor_cutter_t;

static void cut_anchor(const ivp_event_sim_t *es, ivp_object_t *obj, void *ctx)
{
    (void)es;
    (void)obj;
    anchor_cutter_t *c = (anchor_cutter_t *)ctx;
    if (!c->hook || --c->countdown > 0) return;
    ivp_object_t *hook = c->hook;
    c->hook = NULL;
    ivp_environment_destroy_object(c->env, hook);
}

/* The anchor of a rigid body that a controller deletes is used until the end
 * of the PSI; its point must not be taken for a world position. */
IVP_TEST(controller_deletes_the_body_a_rod_hangs_on)
{
    ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.ball_radius = IVP_REAL(0.1);
    t.mass = IVP_REAL(1.0);
    t.position = ivp_vec3r(IVP_REAL(100.0), IVP_REAL(0.0), IVP_REAL(0.0));
    IVP_ASSERT_TRUE(ivp_environment_create_object(env, &t, NULL) != NULL);   /* runs the controller */
    t.position = ivp_vec3r(IVP_REAL(10.0), IVP_REAL(-5.0), IVP_REAL(0.0));
    t.physical_unmoveable = true;
    ivp_object_t *hook = ivp_environment_create_object(env, &t, NULL);
    ivp_soft_mesh_t *mesh = make_rod_mesh(10u, IVP_REAL(0.1), false);
    ivp_softbody_desc_t d;
    ivp_softbody_desc_init(&d);
    d.mesh = mesh;
    d.world_from_mesh.pos = t.position;
    ivp_softbody_handle_t h;
    IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h), IVP_OK);
    IVP_ASSERT_EQ(ivp_softbody_attach_node_to_object(env, h, 0, hook, NULL, 0, 0, NULL), IVP_OK);
    anchor_cutter_t c = { env, hook, 20 };
    ivp_environment_add_controller(env, IVP_CP_MOTION, cut_anchor, &c);
    for (int i = 0; i < 30; ++i) ivp_environment_simulate_dtime(env, IVP_REAL(1.0 / 66.0));
    IVP_ASSERT_TRUE(c.hook == NULL);
    ivp_softbody_stats_t stats;
    IVP_ASSERT_EQ(ivp_softbody_get_stats(env, h, &stats), IVP_OK);
    IVP_ASSERT_TRUE((double)stats.kinetic_energy < 100.0);   /* was 4e4 */
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);
}

IVP_TEST(soft_and_rigid_bodies_fall_asleep_together)
{
    ivp_shape_t *floor_sh = make_box_shape(5.0f, 0.5f, 5.0f);
    ivp_shape_t *box = make_box_shape(0.6f, 0.2f, 0.6f);
    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.25), false);
    static const double k_box[3][3] = { { 50, 0, 1.29 }, { 10, 0, 0.7 }, { 50, 1.02, 1.29 } };
    static const double k_soft_y[3] = { 0.8, 1.2, 1.2 };
    for (int mode = 0; mode < 3; ++mode) {
        ivp_world_config_t wc;
        ivp_world_config_init(&wc);
        ivp_world_t *w = ivp_world_create(&wc, NULL);
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = floor_sh;
        bd.unmovable = true;
        bd.position = ivp_vec3r(0, 2, 0);
        ivp_world_create_body(w, &bd, NULL);
        ivp_body_desc_init(&bd);
        bd.shape = box;
        bd.mass = (ivp_real_t)k_box[mode][0];
        bd.position = ivp_vec3r((ivp_real_t)k_box[mode][1], (ivp_real_t)k_box[mode][2], 0);
        bd.start_in_simulation = true;
        const ivp_body_h_t b = ivp_world_create_body(w, &bd, NULL);
        ivp_world_soft_desc_t sd;
        ivp_world_soft_desc_init(&sd);
        sd.mesh = mesh;
        sd.material.density = 200;
        sd.world_from_mesh.pos = ivp_vec3r(0, (ivp_real_t)k_soft_y[mode], 0);
        const ivp_soft_h_t s = ivp_world_create_softbody(w, &sd, NULL);
        int both = 0;
        ivp_world_body_state_t bs;
        ivp_softbody_stats_t ss;
        for (int i = 0; i < 600; ++i) {
            ivp_world_step_psi(w);
            ivp_world_body_get_state(w, b, &bs);
            ivp_world_softbody_get_stats(w, s, &ss);
            if (i >= 400) both += ss.is_sleeping && bs.movement_state >= IVP_MT_NOT_SIM;
        }
        IVP_ASSERT_EQ(both, 200);
        const ivp_vec3r_t up = ivp_vec3r(0, -3, 0);
        const ivp_vec3f_t no_turn = ivp_vec3f(0, 0, 0);
        ivp_world_body_set_velocity(w, b, &up, &no_turn);
        for (int i = 0; i < 3; ++i) ivp_world_step_psi(w);
        ivp_world_softbody_get_stats(w, s, &ss);
        ivp_world_body_get_state(w, b, &bs);
        IVP_ASSERT_TRUE(!ss.is_sleeping && bs.movement_state < IVP_MT_NOT_SIM);
        ivp_world_destroy(w);
    }
    ivp_soft_mesh_release(mesh);
    ivp_shape_release(box);
    ivp_shape_release(floor_sh);
}

/* Nodes closer than the thickness in the mesh itself are no collision. */
IVP_TEST(fine_meshes_keep_their_size_with_self_collision)
{
    for (int cloth = 0; cloth < 2; ++cloth) {
        ivp_environment_t *env = make_bare_env(0);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = cloth ? make_cloth_grid_mesh(10, 10, IVP_REAL(0.03), IVP_REAL(0.03), false)
                       : make_voxel_cube_mesh(4, 4, 4, IVP_REAL(0.05), false);
        d.material.thickness = IVP_REAL(0.02);
        d.self_collision = true;
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        for (int i = 0; i < 200; ++i) ivp_environment_simulate_one_psi(env);
        double lo = 1e9, hi = -1e9;
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
            lo = fmin(lo, (double)sb->nodes.pos_x[i]);
            hi = fmax(hi, (double)sb->nodes.pos_x[i]);
        }
        IVP_ASSERT_NEAR(hi - lo, cloth ? 0.3 : 0.2, 1.0e-3);
        IVP_ASSERT_TRUE(sb->is_sleeping);
        ivp_environment_destroy(env);
        ivp_soft_mesh_release((ivp_soft_mesh_t *)d.mesh);
    }
}

/* The halves of a folded cloth close on each other. They have to stay apart
 * and must not shoot off when they are found to overlap. */
IVP_TEST(folded_cloth_gains_no_energy_from_self_collision)
{
    const double r = 0.06, a = 1.5707963267948966 * r;
    for (int fast = 0; fast < 8; ++fast) {
        const float v = 0.3f + 0.1f * (float)fast;
        ivp_environment_t *env = make_bare_env(0);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(12, 3, IVP_REAL(0.05), IVP_REAL(0.05), false);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.02);
        d.self_collision = true;
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
            const double x = (double)mesh->rest_pos_x[i];
            const double over = fabs(x) - a;
            sb->nodes.pos_x[i] = (ivp_real_t)(over > 0.0 ? -over : r * cos(x / r));
            sb->nodes.pos_z[i] = (ivp_real_t)(over > 0.0 ? (x > 0.0 ? r : -r) : r * sin(x / r));
            if (over > 0.0) sb->nodes.vel_z[i] = x > 0.0 ? -v : v;
        }
        ivp_softbody_stats_t st;
        ivp_softbody_get_stats(env, h, &st);
        const double start = (double)st.kinetic_energy;
        for (int i = 0; i < 66; ++i) {
            ivp_environment_simulate_one_psi(env);
            ivp_softbody_get_stats(env, h, &st);
            IVP_ASSERT_TRUE((double)st.kinetic_energy < 1.05 * start);
        }
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
}

static bool segment_cuts_triangle(const double p[3], const double q[3], const double t[3][3])
{
    double e1[3], e2[3], d[3], s[3];
    for (int k = 0; k < 3; ++k) {
        e1[k] = t[1][k] - t[0][k];
        e2[k] = t[2][k] - t[0][k];
        d[k] = q[k] - p[k];
        s[k] = p[k] - t[0][k];
    }
    const double h[3] = { d[1] * e2[2] - d[2] * e2[1], d[2] * e2[0] - d[0] * e2[2],
                          d[0] * e2[1] - d[1] * e2[0] };
    const double det = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
    if (fabs(det) < 1.0e-14) return false;
    const double u = (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]) / det;
    const double r[3] = { s[1] * e1[2] - s[2] * e1[1], s[2] * e1[0] - s[0] * e1[2],
                          s[0] * e1[1] - s[1] * e1[0] };
    const double v = (d[0] * r[0] + d[1] * r[1] + d[2] * r[2]) / det;
    const double w = (e2[0] * r[0] + e2[1] * r[1] + e2[2] * r[2]) / det;
    return u >= 0.0 && v >= 0.0 && u + v <= 1.0 && w >= 0.0 && w <= 1.0;
}

/* Edges of the sheet that run through one of its triangles */
static int count_self_cuts(const ivp_softbody_inst_t *sb)
{
    int cuts = 0;
    for (uint32_t t = 0u; t < sb->active_tri_count; ++t) {
        const uint32_t *a = sb->tri_nodes + (size_t)t * 3u;
        double tri[3][3], lo[3], hi[3];
        for (int i = 0; i < 3; ++i) {
            tri[i][0] = (double)sb->nodes.pos_x[a[i]];
            tri[i][1] = (double)sb->nodes.pos_y[a[i]];
            tri[i][2] = (double)sb->nodes.pos_z[a[i]];
        }
        for (int k = 0; k < 3; ++k) {
            lo[k] = fmin(tri[0][k], fmin(tri[1][k], tri[2][k]));
            hi[k] = fmax(tri[0][k], fmax(tri[1][k], tri[2][k]));
        }
        for (uint32_t u = 0u; u < sb->active_tri_count; ++u) {
            for (uint32_t e = 0u; e < 3u; ++e) {
                const uint32_t p = sb->tri_nodes[(size_t)u * 3u + e];
                const uint32_t q = sb->tri_nodes[(size_t)u * 3u + (e + 1u) % 3u];
                if (p == a[0] || p == a[1] || p == a[2] ||
                    q == a[0] || q == a[1] || q == a[2]) continue;
                const double x[3] = { (double)sb->nodes.pos_x[p], (double)sb->nodes.pos_y[p],
                                      (double)sb->nodes.pos_z[p] };
                const double y[3] = { (double)sb->nodes.pos_x[q], (double)sb->nodes.pos_y[q],
                                      (double)sb->nodes.pos_z[q] };
                bool apart = false;
                for (int k = 0; k < 3; ++k) {
                    apart = apart || fmax(x[k], y[k]) < lo[k] || fmin(x[k], y[k]) > hi[k];
                }
                cuts += !apart && segment_cuts_triangle(x, y, (const double (*)[3])tri);
            }
        }
    }
    return cuts;
}

/* Edges of the body a, or segments of a rod, that run through a triangle of b */
static int count_cuts(const ivp_softbody_inst_t *a, const ivp_softbody_inst_t *b)
{
    const bool rod = a->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD;
    const uint32_t edges = rod ? a->mesh->edge_count : a->active_tri_count * 3u;
    int cuts = 0;
    for (uint32_t t = 0u; t < b->active_tri_count; ++t) {
        double tri[3][3];
        for (int i = 0; i < 3; ++i) {
            const uint32_t v = b->tri_nodes[(size_t)t * 3u + (size_t)i];
            tri[i][0] = (double)b->nodes.pos_x[v];
            tri[i][1] = (double)b->nodes.pos_y[v];
            tri[i][2] = (double)b->nodes.pos_z[v];
        }
        for (uint32_t e = 0u; e < edges; ++e) {
            const uint32_t p = rod ? a->mesh->edge_indices[(size_t)e * 2u] : a->tri_nodes[e];
            const uint32_t q = rod ? a->mesh->edge_indices[(size_t)e * 2u + 1u]
                                   : a->tri_nodes[e / 3u * 3u + (e + 1u) % 3u];
            const double x[3] = { (double)a->nodes.pos_x[p], (double)a->nodes.pos_y[p],
                                  (double)a->nodes.pos_z[p] };
            const double y[3] = { (double)a->nodes.pos_x[q], (double)a->nodes.pos_y[q],
                                  (double)a->nodes.pos_z[q] };
            cuts += segment_cuts_triangle(x, y, (const double (*)[3])tri);
        }
    }
    return cuts;
}

static double mean_z(const ivp_softbody_inst_t *sb)
{
    double sum = 0.0;
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) sum += (double)sb->nodes.pos_z[i];
    return sum / (double)sb->nodes.count;
}

/* Two bodies fly at each other fast enough to pass within one or two PSIs. They have
 * to bounce, whatever they are made of. */
IVP_TEST(soft_bodies_never_pass_through_each_other)
{
    enum { SHEET, CUBE, ROD, HUNG_SHEET, KINDS };
    static const int k_kind[4][2] = { { SHEET, SHEET }, { SHEET, CUBE }, { CUBE, CUBE }, { HUNG_SHEET, ROD } };
    static const float k_speed[2] = { 5.0f, 20.0f };
    ivp_soft_mesh_t *meshes[KINDS] = {
        make_cloth_grid_mesh(10, 10, IVP_REAL(0.05), IVP_REAL(0.05), false),
        make_voxel_cube_mesh(3, 3, 3, IVP_REAL(0.08), false),
        make_rod_mesh(1u, IVP_REAL(0.8), false), /* its ends miss the sheet */
        make_cloth_grid_mesh(10, 10, IVP_REAL(0.05), IVP_REAL(0.05), true)
    };
    for (int c = 0; c < 8; ++c) {
        ivp_environment_t *env = make_bare_env(0);
        ivp_softbody_handle_t h[2];
        ivp_softbody_inst_t *sb[2];
        for (int i = 0; i < 2; ++i) {
            ivp_softbody_desc_t d;
            ivp_softbody_desc_init(&d);
            d.mesh = meshes[k_kind[c >> 1][i]];
            d.material.thickness = IVP_REAL(0.01);
            d.material.youngs_modulus = IVP_REAL(1.0e5);
            IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
        }
        for (int i = 0; i < 2; ++i) {
            /* Center it on the line of flight, turned about that line and tilted a little */
            sb[i] = &env->pl->soft_system->bodies[h[i].slot];
            const double turn = i ? 0.4 : 0.0, tilt = i ? 0.1 : 0.0, side = i ? 1.0 : -1.0;
            const uint32_t n = sb[i]->nodes.count;
            double mid[3] = { 0.0, 0.0, 0.0 };
            for (uint32_t k = 0u; k < n; ++k) {
                mid[0] += (double)sb[i]->nodes.pos_x[k] / n;
                mid[1] += (double)sb[i]->nodes.pos_y[k] / n;
                mid[2] += (double)sb[i]->nodes.pos_z[k] / n;
            }
            for (uint32_t k = 0u; k < n; ++k) {
                const double x = (double)sb[i]->nodes.pos_x[k] - mid[0];
                const double y = (double)sb[i]->nodes.pos_y[k] - mid[1];
                const double z = (double)sb[i]->nodes.pos_z[k] - mid[2];
                const double ty = x * sin(turn) + y * cos(turn);
                sb[i]->nodes.pos_x[k] = (ivp_real_t)(x * cos(turn) - y * sin(turn));
                sb[i]->nodes.pos_y[k] = (ivp_real_t)(ty * cos(tilt) - z * sin(tilt));
                sb[i]->nodes.pos_z[k] = (ivp_real_t)(ty * sin(tilt) + z * cos(tilt) + 0.25 * side);
                if (sb[i]->nodes.inv_mass[k] > 0.0f) sb[i]->nodes.vel_z[k] = -(float)side * k_speed[c & 1];
            }
        }
        int cuts = 0;
        for (int i = 0; i < 30; ++i) {
            ivp_environment_simulate_one_psi(env);
            cuts += count_cuts(sb[0], sb[1]) + count_cuts(sb[1], sb[0]);
            /* Did they pass between two PSIs? A light sheet wraps around the cube. */
            if (i == 6 && c >> 1 != 1) {
                IVP_ASSERT_TRUE(mean_z(sb[0]) < mean_z(sb[1]));
            }
        }
        IVP_ASSERT_EQ(cuts, 0);
        ivp_environment_destroy(env);
    }
    for (int i = 0; i < KINDS; ++i) ivp_soft_mesh_release(meshes[i]);
}

/* Least distance between the center lines of two rods, from points along each segment */
static double rod_gap(const ivp_softbody_inst_t *a, const ivp_softbody_inst_t *b)
{
    double least = 1.0e30;
    for (uint32_t i = 0u; i < a->mesh->edge_count * 10u + 1u; ++i) {
        const uint32_t p = i / 10u < a->mesh->edge_count ? i / 10u : a->mesh->edge_count - 1u;
        const double s = i / 10.0 - p;
        const double x[3] = {
            (double)a->nodes.pos_x[p] * (1.0 - s) + (double)a->nodes.pos_x[p + 1u] * s,
            (double)a->nodes.pos_y[p] * (1.0 - s) + (double)a->nodes.pos_y[p + 1u] * s,
            (double)a->nodes.pos_z[p] * (1.0 - s) + (double)a->nodes.pos_z[p + 1u] * s
        };
        for (uint32_t j = 0u; j < b->mesh->edge_count; ++j) {
            const double q[3] = { (double)b->nodes.pos_x[j], (double)b->nodes.pos_y[j],
                                  (double)b->nodes.pos_z[j] };
            const double e[3] = { (double)b->nodes.pos_x[j + 1u] - q[0], (double)b->nodes.pos_y[j + 1u] - q[1],
                                  (double)b->nodes.pos_z[j + 1u] - q[2] };
            double t = 0.0, d2 = 0.0;
            for (int k = 0; k < 3; ++k) t += (x[k] - q[k]) * e[k];
            t /= e[0] * e[0] + e[1] * e[1] + e[2] * e[2];
            t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
            for (int k = 0; k < 3; ++k) d2 += (x[k] - q[k] - t * e[k]) * (x[k] - q[k] - t * e[k]);
            least = fmin(least, sqrt(d2));
        }
    }
    return least;
}

static double middle_z(const ivp_softbody_inst_t *rod)
{
    const uint32_t last = rod->nodes.count - 1u;
    return 0.5 * ((double)rod->nodes.pos_z[last / 2u] + (double)rod->nodes.pos_z[(last + 1u) / 2u]);
}

/* Two rods fly at each other, side by side or crossed. They have to stop each other,
 * unless they are in the same collision group. */
IVP_TEST(rods_never_pass_through_each_other)
{
    for (int c = 0; c < 16; ++c) {
        const bool crossed = (c & 1) != 0, fast = (c & 2) != 0, stiff = (c & 4) != 0, group = (c & 8) != 0;
        const uint32_t segs = stiff ? 1u : 8u;
        ivp_environment_t *env = make_bare_env(0);
        ivp_soft_mesh_t *mesh = make_rod_mesh(segs, IVP_REAL(0.4) / (ivp_real_t)segs, false);
        ivp_softbody_inst_t *sb[2];
        ivp_softbody_handle_t h[2];
        for (int i = 0; i < 2; ++i) {
            ivp_softbody_desc_t d;
            ivp_softbody_desc_init(&d);
            d.mesh = mesh;
            d.material.thickness = IVP_REAL(0.01);
            d.material.bending_stiffness = IVP_REAL(0.01); /* stiffer ones bounce off */
            d.collision_group = group ? 7 : 0;
            sb[i] = make_bare_soft(env, &d, &h[i]);
            IVP_ASSERT_NOT_NULL(sb[i]);
        }
        for (int i = 0; i < 2; ++i) {
            const double turn = crossed && i ? 1.2 : 0.0, side = i ? 1.0 : -1.0;
            for (uint32_t k = 0u; k < sb[i]->nodes.count; ++k) {
                const double x = (double)sb[i]->nodes.pos_x[k] - 0.2;
                sb[i]->nodes.pos_x[k] = (ivp_real_t)(x * cos(turn));
                sb[i]->nodes.pos_y[k] = (ivp_real_t)(x * sin(turn));
                sb[i]->nodes.pos_z[k] = (ivp_real_t)(0.2 * side);
                sb[i]->nodes.vel_z[k] = (float)(-side * (fast ? 20.0 : 5.0));
            }
        }
        for (int i = 0; i < 30; ++i) {
            ivp_environment_simulate_one_psi(env);
            if (group) continue;
            IVP_ASSERT_TRUE(rod_gap(sb[0], sb[1]) > 0.01);
            /* The middles have met. Later, crossed rods swing around each other. */
            if (i == (fast ? 1 : 4)) IVP_ASSERT_TRUE(middle_z(sb[0]) < middle_z(sb[1]));
        }
        if (group) {
            IVP_ASSERT_TRUE(mean_z(sb[0]) > 1.0);
        } else {
            IVP_ASSERT_TRUE(fabs(mean_z(sb[0])) < 0.6 && fabs(mean_z(sb[1])) < 0.6);
        }
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
}

/* Rods that fall onto each other stay on top of each other and come to rest, and rods
 * that start in the same place come apart without gaining speed. */
IVP_TEST(rods_rest_on_each_other)
{
    ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
    ivp_object_template_t ot;
    ivp_object_template_init(&ot);
    ivp_compact_surface_t *floor_surface =
        ivp_build_box_surface(ivp_default_allocator(), 5.0f, 0.5f, 5.0f);
    ivp_surman_polygon_t sm;
    ivp_surman_polygon_init(&sm, floor_surface);
    ot.type = IVP_OBJECT_POLYGON;
    ot.mass = IVP_REAL(1000.0);
    ot.physical_unmoveable = true;
    ot.position = ivp_vec3r(0, IVP_REAL(0.5), 0);
    IVP_ASSERT_NOT_NULL(ivp_environment_create_object(env, &ot, &sm.base));
    ivp_soft_mesh_t *mesh = make_rod_mesh(8u, IVP_REAL(0.05), false);
    ivp_softbody_inst_t *sb[3];
    ivp_softbody_handle_t h[3];
    for (int i = 0; i < 3; ++i) {
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.01);
        d.world_from_mesh.pos = ivp_vec3r(0, IVP_REAL(-0.05) - IVP_REAL(0.08) * (ivp_real_t)i, 0);
        sb[i] = make_bare_soft(env, &d, &h[i]);
        IVP_ASSERT_NOT_NULL(sb[i]);
    }
    for (int i = 0; i < 400; ++i) ivp_environment_simulate_one_psi(env);
    for (int i = 0; i < 3; ++i) {
        IVP_ASSERT_TRUE(sb[i]->is_sleeping);
        IVP_ASSERT_NEAR((double)sb[i]->nodes.pos_y[4], -0.01 - 0.02 * i, 0.002);
        if (i) IVP_ASSERT_TRUE(rod_gap(sb[i - 1], sb[i]) > 0.019);
    }
    ivp_environment_destroy(env);
    ivp_compact_surface_free(ivp_default_allocator(), floor_surface);

    env = make_bare_env(0);
    for (int i = 0; i < 2; ++i) {
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.01);
        sb[i] = make_bare_soft(env, &d, &h[i]);
        IVP_ASSERT_NOT_NULL(sb[i]);
    }
    for (int i = 0; i < 30; ++i) ivp_environment_simulate_one_psi(env);
    const double gap = rod_gap(sb[0], sb[1]);
    IVP_ASSERT_TRUE(gap > 0.0199 && gap < 0.03);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);
}

/* Crossed flexible rods come to rest at different times, but the pile falls asleep. What
 * is left of it wakes up and sinks when the lowest rod is taken away. */
IVP_TEST(piles_of_rods_fall_asleep)
{
    enum { RODS = 6 };
    ivp_compact_surface_t *floor_surface =
        ivp_build_box_surface(ivp_default_allocator(), 5.0f, 0.5f, 5.0f);
    ivp_soft_mesh_t *mesh = make_rod_mesh(8u, IVP_REAL(0.05), false);
    for (int c = 0; c < 3; ++c) {
        const int count = c == 0 ? 2 : RODS;
        ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
        ivp_object_template_t ot;
        ivp_object_template_init(&ot);
        ivp_surman_polygon_t sm;
        ivp_surman_polygon_init(&sm, floor_surface);
        ot.type = IVP_OBJECT_POLYGON;
        ot.mass = IVP_REAL(1000.0);
        ot.physical_unmoveable = true;
        ot.position = ivp_vec3r(0, IVP_REAL(0.5), 0);
        IVP_ASSERT_NOT_NULL(ivp_environment_create_object(env, &ot, &sm.base));
        ivp_softbody_handle_t h[RODS];
        for (int i = 0; i < count; ++i) {
            ivp_softbody_desc_t d;
            ivp_softbody_desc_init(&d);
            d.mesh = mesh;
            d.material.thickness = IVP_REAL(0.01);
            d.material.youngs_modulus = c == 1 ? IVP_REAL(1.0e5) : IVP_REAL(1.0e6);
            d.material.bending_stiffness = IVP_REAL(0.01);
            d.world_from_mesh.pos = ivp_vec3r(0, IVP_REAL(-0.05) - IVP_REAL(0.08) * (ivp_real_t)i, 0);
            IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
        }
        const ivp_softbody_inst_t *const sb = env->pl->soft_system->bodies;
        for (int i = 1; i < count; i += 2) { /* turned about their middle */
            ivp_soft_nodes_soa_t *const n = &env->pl->soft_system->bodies[h[i].slot].nodes;
            double middle = 0.0;
            for (uint32_t v = 0u; v < n->count; ++v) middle += (double)n->pos_x[v] / n->count;
            for (uint32_t v = 0u; v < n->count; ++v) {
                n->pos_z[v] = (ivp_real_t)((double)n->pos_x[v] - middle);
                n->pos_x[v] = (ivp_real_t)middle;
            }
        }
        int asleep = 0;
        for (int k = 0; k < 1000 && asleep < count; ++k) {
            ivp_environment_simulate_one_psi(env);
            asleep = 0;
            for (int i = 0; i < count; ++i) asleep += sb[h[i].slot].is_sleeping;
        }
        IVP_ASSERT_EQ(asleep, count);
        for (int k = 0; k < 20; ++k) ivp_environment_simulate_one_psi(env);
        for (int i = 0; i < count; ++i) IVP_ASSERT_TRUE(sb[h[i].slot].is_sleeping);

        const double before = (double)sb[h[1].slot].nodes.pos_y[4];
        IVP_ASSERT_EQ(ivp_softbody_destroy(env, h[0]), IVP_OK);
        IVP_ASSERT_TRUE(!sb[h[1].slot].is_sleeping);
        for (int k = 0; k < 60; ++k) ivp_environment_simulate_one_psi(env);
        IVP_ASSERT_TRUE((double)sb[h[1].slot].nodes.pos_y[4] > before + 0.005);
        ivp_environment_destroy(env);
    }
    ivp_compact_surface_free(ivp_default_allocator(), floor_surface);
    ivp_soft_mesh_release(mesh);
}

/* A rod through the given points, which are also its shape at rest */
static ivp_soft_mesh_t *make_curved_rod_mesh(const ivp_real_t *points, uint32_t count)
{
    uint32_t edges[256];
    if (count < 2u || count > 128u) return NULL;
    for (uint32_t e = 0u; e + 1u < count; ++e) {
        edges[e * 2u] = e;
        edges[e * 2u + 1u] = e + 1u;
    }
    ivp_soft_mesh_desc_t desc;
    ivp_soft_mesh_desc_init(&desc);
    desc.kind = IVP_SOFTBODY_COSSERAT_ROD;
    desc.node_count = count;
    desc.rest_positions_os = points;
    desc.edge_count = count - 1u;
    desc.edge_indices = edges;
    ivp_result_t res = IVP_OK;
    return ivp_soft_mesh_create(&desc, &res);
}

/* Least distance between the center lines of segments with at least `skip` others
 * between them */
static double own_rod_gap(const ivp_softbody_inst_t *rod, uint32_t skip)
{
    double least = 1.0e30;
    for (uint32_t i = 0u; i < rod->mesh->edge_count; ++i) {
        for (uint32_t j = i + skip + 1u; j < rod->mesh->edge_count; ++j) {
            const uint32_t id[4] = { i, i + 1u, j, j + 1u };
            double x[4][3];
            for (int k = 0; k < 4; ++k) {
                x[k][0] = (double)rod->nodes.pos_x[id[k]];
                x[k][1] = (double)rod->nodes.pos_y[id[k]];
                x[k][2] = (double)rod->nodes.pos_z[id[k]];
            }
            for (int s = 0; s <= 10; ++s) {
                double p[3], e[3], t = 0.0, ee = 0.0, d2 = 0.0;
                for (int k = 0; k < 3; ++k) {
                    p[k] = x[0][k] + 0.1 * s * (x[1][k] - x[0][k]) - x[2][k];
                    e[k] = x[3][k] - x[2][k];
                    t += p[k] * e[k];
                    ee += e[k] * e[k];
                }
                t = t < 0.0 ? 0.0 : (t > ee ? 1.0 : t / ee);
                for (int k = 0; k < 3; ++k) d2 += (p[k] - t * e[k]) * (p[k] - t * e[k]);
                least = fmin(least, sqrt(d2));
            }
        }
    }
    return least;
}

/* The arms of a U swing together, side by side or crossing. */
IVP_TEST(rod_never_passes_through_itself)
{
    for (int c = 0; c < 8; ++c) {
        const bool fast = (c & 1) != 0, crossed = (c & 2) != 0, self = (c & 4) == 0;
        ivp_real_t points[33 * 3];
        for (int i = 0; i < 33; ++i) {
            double x, y = 0.0, z;
            if (i < 11 || i > 21) {
                const int side = i < 11 ? 1 : -1;
                x = 0.05 * (i < 11 ? 11 - i : i - 21);
                y = crossed ? 0.4 * side * x : 0.0;
                z = 0.15 * side;
            } else {
                const double angle = (i - 11) * 0.3141592653589793;
                x = -0.15 * sin(angle);
                z = 0.15 * cos(angle);
            }
            points[i * 3] = (ivp_real_t)x;
            points[i * 3 + 1] = (ivp_real_t)y;
            points[i * 3 + 2] = (ivp_real_t)z;
        }
        ivp_environment_t *env = make_bare_env(0);
        ivp_soft_mesh_t *mesh = make_curved_rod_mesh(points, 33u);
        IVP_ASSERT_NOT_NULL(mesh);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.01);
        d.self_collision = self;
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        for (uint32_t i = 0u; i < 33u; ++i) {
            if (i < 11u) sb->nodes.vel_z[i] = fast ? -20.0f : -5.0f;
            if (i > 21u) sb->nodes.vel_z[i] = fast ? 20.0f : 5.0f;
        }
        bool swapped = false;
        for (int i = 0; i < 40; ++i) {
            ivp_environment_simulate_one_psi(env);
            if (self) IVP_ASSERT_TRUE(own_rod_gap(sb, 1u) > 0.014);
            /* Side by side, the ends of the arms stay in order. */
            if (i < 8 && !crossed) swapped |= sb->nodes.pos_z[2] < sb->nodes.pos_z[30];
        }
        if (!crossed) IVP_ASSERT_TRUE(swapped == !self);
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
}

/* Ropes that fall on their ends lie on themselves in the end. How long one takes to come
 * to rest depends on the last detail of its fall, so ask that of most of them only. */
IVP_TEST(ropes_pile_up_on_themselves)
{
    int asleep = 0;
    for (int rope = 0; rope < 6; ++rope) {
        ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
        ivp_object_template_t ot;
        ivp_object_template_init(&ot);
        ivp_compact_surface_t *floor_surface =
            ivp_build_box_surface(ivp_default_allocator(), 5.0f, 0.5f, 5.0f);
        ivp_surman_polygon_t sm;
        ivp_surman_polygon_init(&sm, floor_surface);
        ot.type = IVP_OBJECT_POLYGON;
        ot.mass = IVP_REAL(1000.0);
        ot.physical_unmoveable = true;
        ot.position = ivp_vec3r(0, IVP_REAL(0.5), 0);
        IVP_ASSERT_NOT_NULL(ivp_environment_create_object(env, &ot, &sm.base));
        ivp_real_t points[41 * 3];
        for (int i = 0; i < 41; ++i) {
            points[i * 3] = (ivp_real_t)(0.01 * sin(i * (0.3 + 0.02 * rope)));
            points[i * 3 + 1] = (ivp_real_t)(-0.1 - 0.05 * i);
            points[i * 3 + 2] = (ivp_real_t)(0.01 * cos(i * 0.23));
        }
        ivp_soft_mesh_t *mesh = make_curved_rod_mesh(points, 41u);
        IVP_ASSERT_NOT_NULL(mesh);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.01);
        d.material.youngs_modulus = IVP_REAL(1.0e5);
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        for (int i = 0; i < 500 && !sb->is_sleeping; ++i) {
            ivp_environment_simulate_one_psi(env);
            IVP_ASSERT_TRUE(own_rod_gap(sb, 1u) > 0.014);
        }
        asleep += sb->is_sleeping;
        IVP_ASSERT_TRUE(own_rod_gap(sb, 1u) > 0.019);
        ivp_environment_destroy(env);
        ivp_compact_surface_free(ivp_default_allocator(), floor_surface);
        ivp_soft_mesh_release(mesh);
    }
    IVP_ASSERT_TRUE(asleep >= 3);
}

/* Bending is not a contact, even with segments much shorter than the rod is thick, and
 * neither are windings that touch or overlap at rest. */
IVP_TEST(bent_rods_do_not_push_themselves_apart)
{
    double sum[2];
    for (int self = 0; self < 2; ++self) {
        ivp_environment_t *env = make_bare_env(0);
        ivp_soft_mesh_t *mesh = make_rod_mesh(80u, IVP_REAL(0.005), false);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.01);
        d.self_collision = self != 0;
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) sb->nodes.vel_y[i] = (float)sin(i * 0.075);
        for (int i = 0; i < 60; ++i) ivp_environment_simulate_one_psi(env);
        sum[self] = 0.0;
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
            sum[self] += i * ((double)sb->nodes.pos_x[i] + 2.0 * (double)sb->nodes.pos_y[i]);
        }
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
    IVP_ASSERT_TRUE(sum[0] == sum[1]);

    ivp_real_t points[100 * 3];
    for (int i = 0; i < 100; ++i) {
        points[i * 3] = (ivp_real_t)(0.1 * cos(i * 0.3141592653589793));
        points[i * 3 + 1] = (ivp_real_t)(i * (i < 50 ? 0.0005 : 0.001));
        points[i * 3 + 2] = (ivp_real_t)(0.1 * sin(i * 0.3141592653589793));
    }
    ivp_environment_t *env = make_bare_env(0);
    ivp_soft_mesh_t *mesh = make_curved_rod_mesh(points, 100u);
    IVP_ASSERT_NOT_NULL(mesh);
    ivp_softbody_desc_t d;
    ivp_softbody_desc_init(&d);
    d.mesh = mesh;
    d.material.thickness = IVP_REAL(0.01);
    ivp_softbody_handle_t h;
    ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
    IVP_ASSERT_NOT_NULL(sb);
    for (int i = 0; i < 60; ++i) ivp_environment_simulate_one_psi(env);
    for (uint32_t i = 0u; i < 100u; ++i) {
        IVP_ASSERT_NEAR((double)sb->nodes.pos_x[i], (double)points[i * 3u], 1.0e-4);
        IVP_ASSERT_NEAR((double)sb->nodes.pos_y[i], (double)points[i * 3u + 1u], 1.0e-4);
        IVP_ASSERT_NEAR((double)sb->nodes.pos_z[i], (double)points[i * 3u + 2u], 1.0e-4);
    }
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);
}

/* Bodies that start inside each other are not held there by their surfaces. */
IVP_TEST(overlapping_soft_volumes_come_apart)
{
    ivp_soft_mesh_t *mesh = make_voxel_cube_mesh(3, 3, 3, IVP_REAL(0.08), false);
    for (int c = 0; c < 3; ++c) {
        ivp_environment_t *env = make_bare_env(0);
        ivp_softbody_inst_t *sb[2];
        ivp_softbody_handle_t h[2];
        for (int i = 0; i < 2; ++i) {
            ivp_softbody_desc_t d;
            ivp_softbody_desc_init(&d);
            d.mesh = mesh;
            d.material.thickness = IVP_REAL(0.01);
            d.material.youngs_modulus = IVP_REAL(1.0e5);
            if (i) d.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.22) - IVP_REAL(0.03) * (ivp_real_t)c,
                                                     IVP_REAL(0.03), IVP_REAL(0.05));
            IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
        }
        for (int i = 0; i < 2; ++i) sb[i] = &env->pl->soft_system->bodies[h[i].slot];
        IVP_ASSERT_TRUE(count_cuts(sb[0], sb[1]) > 0);
        for (int i = 0; i < 100; ++i) ivp_environment_simulate_one_psi(env);
        IVP_ASSERT_EQ(count_cuts(sb[0], sb[1]) + count_cuts(sb[1], sb[0]), 0);
        ivp_environment_destroy(env);
    }
    ivp_soft_mesh_release(mesh);
}

/* A node beside a cube, a little lower than its top, is as far from the top as from the side.
 * Only the side tells that it is outside, however the distances are rounded. */
IVP_TEST(nodes_beside_a_soft_volume_are_not_pushed_out_of_it)
{
    ivp_environment_t *env = make_bare_env(0);
    ivp_soft_mesh_t *const cube = make_voxel_cube_mesh(2, 2, 2, IVP_REAL(0.08), false);
    ivp_soft_mesh_t *const rod = make_rod_mesh(1u, IVP_REAL(0.01), false);
    ivp_softbody_handle_t h[2];
    for (int i = 0; i < 2; ++i) {
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = i ? rod : cube;
        d.material.thickness = IVP_REAL(0.008);
        IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
    }
    ivp_softbody_inst_t *const body = &env->pl->soft_system->bodies[h[0].slot];
    ivp_softbody_inst_t *const thin = &env->pl->soft_system->bodies[h[1].slot];
    double hi[3] = { -1.0e9, -1.0e9, -1.0e9 }, mid = 0.0;
    for (uint32_t v = 0u; v < body->nodes.count; ++v) {
        hi[0] = fmax(hi[0], (double)body->nodes.pos_x[v]);
        hi[1] = fmax(hi[1], (double)body->nodes.pos_y[v]);
        mid += (double)body->nodes.pos_z[v] / body->nodes.count;
    }
    int pushed = 0;
    for (int i = 0; i < 20000; ++i) {
        const double below = 3.0e-4 + 2.0e-9 * i; /* its square is about the tolerance */
        for (uint32_t v = 0u; v < 2u; ++v) {
            thin->nodes.pos_x[v] = (ivp_real_t)(hi[0] + 0.03 + 1.0e-7 * (i % 97));
            thin->nodes.pos_y[v] = (ivp_real_t)(hi[1] - below);
            thin->nodes.pos_z[v] = (ivp_real_t)(mid + 0.01 * v);
        }
        pushed += ivp_soft_push_nodes_out_of_tets(thin, body, 0.016f, 0.0f, true, NULL);
    }
    IVP_ASSERT_EQ(pushed, 0);

    /* Closer to the side, every one of them is pushed away from it. */
    int kept = 0;
    ivp_real_t *const pos[3] = { body->nodes.pos_x, body->nodes.pos_y, body->nodes.pos_z };
    ivp_real_t start[27][3];
    IVP_ASSERT_EQ(body->nodes.count, 27u);
    for (uint32_t v = 0u; v < 27u; ++v) {
        for (int k = 0; k < 3; ++k) start[v][k] = pos[k][v];
    }
    for (int i = 0; i < 20000; ++i) {
        for (uint32_t v = 0u; v < 2u; ++v) {
            thin->nodes.pos_x[v] = (ivp_real_t)(hi[0] + 0.01 + 1.0e-7 * (i % 97));
            thin->nodes.pos_y[v] = (ivp_real_t)(hi[1] - 3.0e-4 - 2.0e-9 * i);
            thin->nodes.pos_z[v] = (ivp_real_t)(mid + 0.01 * v);
        }
        const double x = (double)thin->nodes.pos_x[0];
        kept += ivp_soft_push_nodes_out_of_tets(thin, body, 0.016f, 0.0f, true, NULL) &&
                (double)thin->nodes.pos_x[0] > x;
        for (uint32_t v = 0u; v < 27u; ++v) {
            for (int k = 0; k < 3; ++k) pos[k][v] = start[v][k];
        }
    }
    IVP_ASSERT_EQ(kept, 20000);

    /* Nor if tetrahedra are turned over, as when the middle of a side is pushed in deeply.
     * Their faces do not count, and the ones next to them can have the node behind them. */
    double lo[3] = { 1.0e9, 1.0e9, 1.0e9 };
    for (uint32_t v = 0u; v < body->nodes.count; ++v) {
        const double p[3] = { (double)body->nodes.pos_x[v], (double)body->nodes.pos_y[v],
                              (double)body->nodes.pos_z[v] };
        for (int k = 0; k < 3; ++k) {
            lo[k] = fmin(lo[k], p[k]);
            hi[k] = fmax(hi[k], p[k]);
        }
    }
    for (uint32_t v = 0u; v < body->nodes.count; ++v) {
        if ((double)body->nodes.pos_x[v] > lo[0] + 0.01 ||
            fabs((double)body->nodes.pos_y[v] - 0.5 * (lo[1] + hi[1])) > 0.01 ||
            fabs((double)body->nodes.pos_z[v] - 0.5 * (lo[2] + hi[2])) > 0.01) continue;
        body->nodes.pos_x[v] += IVP_REAL(0.12);
        body->nodes.pos_y[v] += IVP_REAL(0.12);
    }
    hi[1] += 0.04; /* where the node is now */
    for (int i = 0; i < 6 * 16 * 16; ++i) {
        const int k = i / 512; /* outside the box around it, farther than the distance to keep */
        double p[3];
        p[k] = i / 256 % 2 ? hi[k] + 0.018 : lo[k] - 0.018;
        p[(k + 1) % 3] = lo[(k + 1) % 3] + (hi[(k + 1) % 3] - lo[(k + 1) % 3]) * (i / 16 % 16) / 15.0;
        p[(k + 2) % 3] = lo[(k + 2) % 3] + (hi[(k + 2) % 3] - lo[(k + 2) % 3]) * (i % 16) / 15.0;
        for (uint32_t v = 0u; v < 2u; ++v) {
            thin->nodes.pos_x[v] = (ivp_real_t)p[0];
            thin->nodes.pos_y[v] = (ivp_real_t)p[1];
            thin->nodes.pos_z[v] = (ivp_real_t)p[2];
        }
        pushed += ivp_soft_push_nodes_out_of_tets(thin, body, 0.016f, 0.0f, true, NULL);
    }
    IVP_ASSERT_EQ(pushed, 0);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(cube);
    ivp_soft_mesh_release(rod);
}

/* All of a cloth that starts in the middle of a body leaves it on the same side, and
 * calmly: a sheet through the whole body, one that sticks in its side, and one inside. */
IVP_TEST(cloth_that_starts_inside_a_soft_volume_gets_out)
{
    static const struct {
        int cells;
        double size, x, y, z;
    } sheets[3] = { { 12, 0.05, 0.01, 0.0, 0.02 }, { 8, 0.05, 0.17, 0.01, 0.02 }, { 3, 0.04, 0.01, 0.02, 0.01 } };
    ivp_soft_mesh_t *cube = make_voxel_cube_mesh(3, 3, 3, IVP_REAL(0.08), false);
    for (int c = 0; c < 3; ++c) {
        ivp_environment_t *env = make_bare_env(0);
        ivp_soft_mesh_t *sheet = make_cloth_grid_mesh(sheets[c].cells, sheets[c].cells,
                                                      (ivp_real_t)sheets[c].size, (ivp_real_t)sheets[c].size, false);
        ivp_softbody_inst_t *sb[2];
        ivp_softbody_handle_t h[2];
        for (int i = 0; i < 2; ++i) {
            ivp_softbody_desc_t d;
            ivp_softbody_desc_init(&d);
            d.mesh = i ? sheet : cube;
            d.material.thickness = IVP_REAL(0.01);
            d.material.youngs_modulus = IVP_REAL(1.0e5);
            IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
        }
        for (int i = 0; i < 2; ++i) sb[i] = &env->pl->soft_system->bodies[h[i].slot];
        double mid[2][3] = { { 0.0 } };
        for (int i = 0; i < 2; ++i) {
            for (uint32_t v = 0u; v < sb[i]->nodes.count; ++v) {
                mid[i][0] += (double)sb[i]->nodes.pos_x[v] / sb[i]->nodes.count;
                mid[i][1] += (double)sb[i]->nodes.pos_y[v] / sb[i]->nodes.count;
                mid[i][2] += (double)sb[i]->nodes.pos_z[v] / sb[i]->nodes.count;
            }
        }
        for (uint32_t v = 0u; v < sb[1]->nodes.count; ++v) {
            sb[1]->nodes.pos_x[v] += (ivp_real_t)(mid[0][0] - mid[1][0] + sheets[c].x);
            sb[1]->nodes.pos_y[v] += (ivp_real_t)(mid[0][1] - mid[1][1] + sheets[c].y);
            sb[1]->nodes.pos_z[v] += (ivp_real_t)(mid[0][2] - mid[1][2] + sheets[c].z);
        }
        IVP_ASSERT_TRUE(c == 2 || count_cuts(sb[1], sb[0]) > 0);
        double fastest = 0.0;
        for (int k = 0; k < 60; ++k) {
            ivp_environment_simulate_one_psi(env);
            for (int i = 0; i < 2; ++i) {
                for (uint32_t v = 0u; v < sb[i]->nodes.count; ++v) {
                    const double x = sb[i]->nodes.vel_x[v], y = sb[i]->nodes.vel_y[v], z = sb[i]->nodes.vel_z[v];
                    fastest = fmax(fastest, x * x + y * y + z * z);
                }
            }
        }
        IVP_ASSERT_EQ(count_cuts(sb[0], sb[1]) + count_cuts(sb[1], sb[0]), 0);
        IVP_ASSERT_TRUE(fastest < 6.0 * 6.0);
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(sheet);
    }
    ivp_soft_mesh_release(cube);
}

/* Sheets that stick in one arm of a U or a ring, or in several, get out although the part
 * in the hollow meets the other arms on the way. */
IVP_TEST(cloth_gets_out_of_hollow_soft_volumes)
{
    static const double at[4][4] = { /* the middle, and the turn around x */
        { -0.09, 0.0, 0.0, 0.3 }, { -0.07, -0.05, 0.02, 1.3 }, { 0.0, 0.05, 0.03, 0.9 }, { 0.09, 0.02, 0.0, 1.5 }
    };
    for (int c = 0; c < 8; ++c) {
        uint8_t full[4 * 4 * 4];
        for (int i = 0; i < 64; ++i) {
            const int x = i % 4, y = i / 4 % 4;
            const bool slot = (x == 1 || x == 2) && (c < 4 ? y < 3 : y == 1 || y == 2);
            full[i] = slot ? 0u : 1u;
        }
        ivp_result_t res = IVP_OK;
        ivp_soft_mesh_t *mesh[2] = {
            ivp_soft_mesh_create_from_voxel_grid(full, 4, 4, 4, IVP_REAL(0.08), false, &res),
            make_cloth_grid_mesh(5, 5, IVP_REAL(0.06), IVP_REAL(0.06), false)
        };
        IVP_ASSERT_NOT_NULL(mesh[0]);
        ivp_environment_t *env = make_bare_env(0);
        ivp_softbody_inst_t *sb[2];
        ivp_softbody_handle_t h[2];
        for (int i = 0; i < 2; ++i) {
            ivp_softbody_desc_t d;
            ivp_softbody_desc_init(&d);
            d.mesh = mesh[i];
            d.material.thickness = IVP_REAL(0.008);
            d.material.youngs_modulus = IVP_REAL(1.0e5);
            IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
        }
        for (int i = 0; i < 2; ++i) sb[i] = &env->pl->soft_system->bodies[h[i].slot];
        double lo[3] = { 1.0e9, 1.0e9, 1.0e9 }, hi[3] = { -1.0e9, -1.0e9, -1.0e9 };
        for (uint32_t v = 0u; v < sb[0]->nodes.count; ++v) {
            const double p[3] = { (double)sb[0]->nodes.pos_x[v], (double)sb[0]->nodes.pos_y[v],
                                  (double)sb[0]->nodes.pos_z[v] };
            for (int k = 0; k < 3; ++k) {
                lo[k] = fmin(lo[k], p[k]);
                hi[k] = fmax(hi[k], p[k]);
            }
        }
        const double *const place = at[c % 4];
        for (uint32_t v = 0u; v < sb[1]->nodes.count; ++v) {
            const double y = (double)sb[1]->nodes.pos_y[v] - 0.15;
            sb[1]->nodes.pos_x[v] += (ivp_real_t)(0.5 * (lo[0] + hi[0]) + place[0]);
            sb[1]->nodes.pos_y[v] = (ivp_real_t)(0.5 * (lo[1] + hi[1]) + place[1] + y * cos(place[3]));
            sb[1]->nodes.pos_z[v] = (ivp_real_t)(0.5 * (lo[2] + hi[2]) + place[2] + y * sin(place[3]));
        }
        IVP_ASSERT_TRUE(count_cuts(sb[1], sb[0]) > 0);
        for (int k = 0; k < 120; ++k) ivp_environment_simulate_one_psi(env);
        IVP_ASSERT_EQ(count_cuts(sb[0], sb[1]) + count_cuts(sb[1], sb[0]), 0);
        ivp_environment_destroy(env);
        for (int i = 0; i < 2; ++i) ivp_soft_mesh_release(mesh[i]);
    }
}

/* So do rods that start in a cube, a U or a ring, calmly: through the whole body, with one
 * end in it, and inside of it. */
IVP_TEST(rods_that_start_inside_a_soft_volume_get_out)
{
    static const struct {
        int segments;
        double length, x, y, z, turn; /* of a segment; the middle; around z */
    } rods[4] = {
        { 12, 0.05, 0.01, 0.02, 0.01, 0.5 }, { 8, 0.05, 0.15, 0.03, 0.02, 0.2 },
        { 3, 0.04, 0.01, 0.02, 0.01, 1.0 }, { 1, 0.5, -0.02, 0.03, 0.01, 0.7 }
    };
    for (int c = 0; c < 12; ++c) {
        const int n = c < 4 ? 3 : 4;
        uint8_t full[4 * 4 * 4];
        for (int i = 0; i < n * n * n; ++i) {
            const int x = i % n, y = i / n % n;
            const bool slot = (x == 1 || x == 2) && (c < 8 ? y < 3 : y == 1 || y == 2);
            full[i] = c >= 4 && slot ? 0u : 1u;
        }
        ivp_result_t res = IVP_OK;
        ivp_soft_mesh_t *mesh[2] = {
            ivp_soft_mesh_create_from_voxel_grid(full, n, n, n, IVP_REAL(0.08), false, &res),
            make_rod_mesh((uint32_t)rods[c % 4].segments, (ivp_real_t)rods[c % 4].length, false)
        };
        IVP_ASSERT_NOT_NULL(mesh[0]);
        ivp_environment_t *env = make_bare_env(0);
        ivp_softbody_inst_t *sb[2];
        ivp_softbody_handle_t h[2];
        for (int i = 0; i < 2; ++i) {
            ivp_softbody_desc_t d;
            ivp_softbody_desc_init(&d);
            d.mesh = mesh[i];
            d.material.thickness = IVP_REAL(0.008);
            d.material.youngs_modulus = i ? IVP_REAL(1.0e6) : IVP_REAL(1.0e5);
            if (i) {
                const double turn = rods[c % 4].turn;
                d.world_from_mesh.rot.rows[0] = ivp_vec3r((ivp_real_t)cos(turn), (ivp_real_t)-sin(turn), 0);
                d.world_from_mesh.rot.rows[1] = ivp_vec3r((ivp_real_t)sin(turn), (ivp_real_t)cos(turn), 0);
            }
            IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
        }
        for (int i = 0; i < 2; ++i) sb[i] = &env->pl->soft_system->bodies[h[i].slot];
        double mid[2][3] = { { 0.0 } };
        for (int i = 0; i < 2; ++i) {
            for (uint32_t v = 0u; v < sb[i]->nodes.count; ++v) {
                mid[i][0] += (double)sb[i]->nodes.pos_x[v] / sb[i]->nodes.count;
                mid[i][1] += (double)sb[i]->nodes.pos_y[v] / sb[i]->nodes.count;
                mid[i][2] += (double)sb[i]->nodes.pos_z[v] / sb[i]->nodes.count;
            }
        }
        /* In the hollow ones, through the arm at the side */
        const double side = c >= 4 ? 0.12 : 0.0;
        for (uint32_t v = 0u; v < sb[1]->nodes.count; ++v) {
            sb[1]->nodes.pos_x[v] += (ivp_real_t)(mid[0][0] - mid[1][0] + rods[c % 4].x - side);
            sb[1]->nodes.pos_y[v] += (ivp_real_t)(mid[0][1] - mid[1][1] + rods[c % 4].y);
            sb[1]->nodes.pos_z[v] += (ivp_real_t)(mid[0][2] - mid[1][2] + rods[c % 4].z);
        }
        IVP_ASSERT_TRUE(c % 4 == 2 || count_cuts(sb[1], sb[0]) > 0);
        double fastest = 0.0;
        for (int k = 0; k < 100; ++k) {
            ivp_environment_simulate_one_psi(env);
            for (int i = 0; i < 2; ++i) {
                for (uint32_t v = 0u; v < sb[i]->nodes.count; ++v) {
                    const double x = sb[i]->nodes.vel_x[v], y = sb[i]->nodes.vel_y[v], z = sb[i]->nodes.vel_z[v];
                    fastest = fmax(fastest, x * x + y * y + z * z);
                }
            }
        }
        IVP_ASSERT_EQ(count_cuts(sb[1], sb[0]), 0);
        double lo[2][3], hi[2][3];
        for (int i = 0; i < 2; ++i) {
            for (int k = 0; k < 3; ++k) {
                lo[i][k] = 1.0e9;
                hi[i][k] = -1.0e9;
            }
            for (uint32_t v = 0u; v < sb[i]->nodes.count; ++v) {
                const double p[3] = { (double)sb[i]->nodes.pos_x[v], (double)sb[i]->nodes.pos_y[v],
                                      (double)sb[i]->nodes.pos_z[v] };
                for (int k = 0; k < 3; ++k) {
                    lo[i][k] = fmin(lo[i][k], p[k]);
                    hi[i][k] = fmax(hi[i][k], p[k]);
                }
            }
        }
        if (c == 2) { /* it started inside, where it cuts nothing */
            bool apart = false;
            for (int k = 0; k < 3; ++k) apart = apart || lo[1][k] > hi[0][k] || hi[1][k] < lo[0][k];
            IVP_ASSERT_TRUE(apart);
        }
        IVP_ASSERT_TRUE(fastest < 8.0 * 8.0);
        ivp_environment_destroy(env);
        for (int i = 0; i < 2; ++i) ivp_soft_mesh_release(mesh[i]);
    }
}

/* A rod that starts in a U on the floor and in the body next to it gets out as well: the
 * shortest way can lead down into the floor, or into the other body. The body that it is not
 * led out of yet does not bend it, which would throw it out. */
IVP_TEST(rods_that_start_inside_two_soft_volumes_get_out)
{
    static const double at[4][2] = { /* the middle of the rod: height, and across */
        { -0.05, 0.02 }, { -0.08, -0.03 }, { -0.12, 0.04 }, { -0.16, 0.0 }
    };
    ivp_compact_surface_t *floor_surface =
        ivp_build_box_surface(ivp_default_allocator(), 5.0f, 0.5f, 5.0f);
    uint8_t full[4 * 4 * 4];
    for (int i = 0; i < 64; ++i) full[i] = (i % 4 == 1 || i % 4 == 2) && i / 4 % 4 < 3 ? 0u : 1u;
    ivp_result_t res = IVP_OK;
    ivp_soft_mesh_t *const u = ivp_soft_mesh_create_from_voxel_grid(full, 4, 4, 4, IVP_REAL(0.08), false, &res);
    ivp_soft_mesh_t *const cube = make_voxel_cube_mesh(4, 4, 4, IVP_REAL(0.08), false);
    ivp_soft_mesh_t *const rod = make_rod_mesh(12u, IVP_REAL(0.06), false);
    IVP_ASSERT_NOT_NULL(u);
    for (int c = 0; c < 8; ++c) {
        ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
        ivp_object_template_t ot;
        ivp_object_template_init(&ot);
        ivp_surman_polygon_t sm;
        ivp_surman_polygon_init(&sm, floor_surface);
        ot.type = IVP_OBJECT_POLYGON;
        ot.mass = IVP_REAL(1000.0);
        ot.physical_unmoveable = true;
        ot.position = ivp_vec3r(0, IVP_REAL(0.5), 0);
        IVP_ASSERT_NOT_NULL(ivp_environment_create_object(env, &ot, &sm.base));
        ivp_soft_mesh_t *const mesh[3] = { u, c < 4 ? cube : u, rod };
        ivp_softbody_handle_t h[3];
        for (int i = 0; i < 3; ++i) {
            ivp_softbody_desc_t d;
            ivp_softbody_desc_init(&d);
            d.mesh = mesh[i];
            d.material.thickness = IVP_REAL(0.008);
            d.material.youngs_modulus = i < 2 ? IVP_REAL(1.0e5) : IVP_REAL(1.0e6);
            IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
        }
        ivp_softbody_inst_t *sb[3];
        for (int i = 0; i < 3; ++i) {
            /* The two bodies stand side by side, the rod lies across both. */
            const double want[3][3] = {
                { -0.18, -0.17, 0.0 }, { 0.18, -0.17, 0.0 }, { 0.0, at[c % 4][0], at[c % 4][1] }
            };
            sb[i] = &env->pl->soft_system->bodies[h[i].slot];
            double lo[3] = { 1.0e9, 1.0e9, 1.0e9 }, hi[3] = { -1.0e9, -1.0e9, -1.0e9 };
            for (uint32_t v = 0u; v < sb[i]->nodes.count; ++v) {
                const double p[3] = { (double)sb[i]->nodes.pos_x[v], (double)sb[i]->nodes.pos_y[v],
                                      (double)sb[i]->nodes.pos_z[v] };
                for (int k = 0; k < 3; ++k) {
                    lo[k] = fmin(lo[k], p[k]);
                    hi[k] = fmax(hi[k], p[k]);
                }
            }
            for (uint32_t v = 0u; v < sb[i]->nodes.count; ++v) {
                sb[i]->nodes.pos_x[v] += (ivp_real_t)(want[i][0] - 0.5 * (lo[0] + hi[0]));
                sb[i]->nodes.pos_y[v] += (ivp_real_t)(want[i][1] - 0.5 * (lo[1] + hi[1]));
                sb[i]->nodes.pos_z[v] += (ivp_real_t)(want[i][2] - 0.5 * (lo[2] + hi[2]));
            }
        }
        IVP_ASSERT_TRUE(count_cuts(sb[2], sb[0]) > 0 && count_cuts(sb[2], sb[1]) > 0);
        double fastest = 0.0; /* of the rod */
        for (int k = 0; k < 200; ++k) {
            ivp_environment_simulate_one_psi(env);
            for (uint32_t v = 0u; v < sb[2]->nodes.count; ++v) {
                const double x = sb[2]->nodes.vel_x[v], y = sb[2]->nodes.vel_y[v], z = sb[2]->nodes.vel_z[v];
                fastest = fmax(fastest, sqrt(x * x + y * y + z * z));
            }
        }
        IVP_ASSERT_EQ(count_cuts(sb[2], sb[0]) + count_cuts(sb[2], sb[1]), 0);
        IVP_ASSERT_TRUE(fastest < 3.5);
        ivp_environment_destroy(env);
    }
    ivp_compact_surface_free(ivp_default_allocator(), floor_surface);
    ivp_soft_mesh_release(u);
    ivp_soft_mesh_release(cube);
    ivp_soft_mesh_release(rod);
}

/* Layers that something else presses into one plane end a substep exactly touching:
 * the edges must go back to the side they came from. */
IVP_TEST(edges_that_end_up_touching_are_moved_apart)
{
    ivp_environment_t *env = make_bare_env(0);
    ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(1, 1, IVP_REAL(0.1), IVP_REAL(0.1), false);
    ivp_softbody_inst_t *sb[2];
    ivp_softbody_handle_t h[2];
    for (int i = 0; i < 2; ++i) {
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.005);
        d.world_from_mesh.pos = ivp_vec3r(IVP_REAL(0.0625) * (ivp_real_t)i, IVP_REAL(0.03125) * (ivp_real_t)i,
                                          IVP_REAL(0.0625) * (ivp_real_t)i);
        IVP_ASSERT_EQ(ivp_softbody_create(env, &d, &h[i]), IVP_OK);
    }
    for (int i = 0; i < 2; ++i) {
        sb[i] = &env->pl->soft_system->bodies[h[i].slot];
        memcpy(sb[i]->nodes.sub_prev_x, sb[i]->nodes.pos_x, sb[i]->nodes.count * sizeof(ivp_real_t));
        memcpy(sb[i]->nodes.sub_prev_y, sb[i]->nodes.pos_y, sb[i]->nodes.count * sizeof(ivp_real_t));
        memcpy(sb[i]->nodes.sub_prev_z, sb[i]->nodes.pos_z, sb[i]->nodes.count * sizeof(ivp_real_t));
        ivp_soft_collision_begin_substep(sb[i], false, true, 1);
    }
    for (uint32_t k = 0u; k < sb[1]->nodes.count; ++k) sb[1]->nodes.pos_z[k] = IVP_REAL(1.0e-9);
    ivp_soft_solve_collisions(sb, 2, true);
    IVP_ASSERT_TRUE(mean_z(sb[1]) - mean_z(sb[0]) > 1.0e-4);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);
}

/* The halves of a large folded sheet slam shut: far more triangles come close
 * than a fixed pair list held, and they cross a layer within one PSI. */
IVP_TEST(folded_cloth_never_passes_through_itself)
{
    static const float k_speed[4] = { 0.5f, 3.0f, 8.0f, 20.0f };
    const double r = 0.06, a = 1.5707963267948966 * r;
    for (int c = 0; c < 8; ++c) {
        const float v = k_speed[c & 3];
        ivp_environment_t *env = make_bare_env(0);
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(12, 12, IVP_REAL(0.05), IVP_REAL(0.05), false);
        d.mesh = mesh;
        d.material.thickness = c < 4 ? IVP_REAL(0.02) : IVP_REAL(0.005);
        d.self_collision = true;
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
            const double x = (double)mesh->rest_pos_x[i];
            const double over = fabs(x) - a;
            sb->nodes.pos_x[i] = (ivp_real_t)(over > 0.0 ? -over : r * cos(x / r));
            sb->nodes.pos_z[i] = (ivp_real_t)(over > 0.0 ? (x > 0.0 ? r : -r) : r * sin(x / r));
            if (over > 0.0) sb->nodes.vel_z[i] = x > 0.0 ? -v : v;
        }
        int cuts = 0;
        for (int i = 0; i < 40; ++i) {
            ivp_environment_simulate_one_psi(env);
            if (i < 12 || i % 4 == 0) cuts += count_self_cuts(sb);
        }
        IVP_ASSERT_EQ(cuts, 0);
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
}

/* A sheet dropped on its edge crumples into a pile. No layer may slip through
 * another one, not even under a heavy ball, and the pile has to come to rest. */
IVP_TEST(crumpled_cloth_stays_untangled_and_comes_to_rest)
{
    for (int ball = 0; ball < 2; ++ball) {
        ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
        ivp_object_template_t ot;
        ivp_object_template_init(&ot);
        ivp_compact_surface_t *floor_surface =
            ivp_build_box_surface(ivp_default_allocator(), 5.0f, 0.5f, 5.0f);
        ivp_surman_polygon_t sm;
        ivp_surman_polygon_init(&sm, floor_surface);
        ot.type = IVP_OBJECT_POLYGON;
        ot.mass = IVP_REAL(1000.0);
        ot.physical_unmoveable = true;
        ot.position = ivp_vec3r(0, IVP_REAL(0.5), 0);
        IVP_ASSERT_NOT_NULL(ivp_environment_create_object(env, &ot, &sm.base));

        const int n = ball ? 12 : 16;
        ivp_softbody_desc_t d;
        ivp_softbody_desc_init(&d);
        ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(n, n, IVP_REAL(0.05), IVP_REAL(0.05), false);
        d.mesh = mesh;
        d.material.thickness = IVP_REAL(0.015);
        d.material.youngs_modulus = IVP_REAL(1.0e5);
        d.self_collision = true;
        d.world_from_mesh.pos = ivp_vec3r(0, (ivp_real_t)(-0.05 * n - 0.1), 0);
        ivp_softbody_handle_t h;
        ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
            sb->nodes.pos_z[i] += (ivp_real_t)(0.02 * sin((double)mesh->rest_pos_x[i] * 5.0) +
                                               0.02 * sin((double)mesh->rest_pos_y[i] * 7.0));
        }
        int cuts = 0;
        for (int i = 0; i < (ball ? 160 : 600) && !sb->is_sleeping; ++i) {
            if (ball && i == 80) {
                ivp_object_template_init(&ot);
                ot.type = IVP_OBJECT_BALL;
                ot.ball_radius = IVP_REAL(0.12);
                ot.mass = IVP_REAL(50.0);
                ot.position = ivp_vec3r(0, IVP_REAL(-0.7), 0);
                ivp_object_t *obj = ivp_environment_create_object(env, &ot, NULL);
                IVP_ASSERT_NOT_NULL(obj);
                obj->physical_core->speed.k[1] = IVP_REAL(20.0);
            }
            ivp_environment_simulate_one_psi(env);
            if (i % 5 == 0) cuts += count_self_cuts(sb);
        }
        IVP_ASSERT_EQ(cuts, 0);
        if (!ball) IVP_ASSERT_TRUE(sb->is_sleeping);
        ivp_environment_destroy(env);
        ivp_compact_surface_free(ivp_default_allocator(), floor_surface);
        ivp_soft_mesh_release(mesh);
    }
}

/* Two triangles with a common edge open to different sides of it before and after a
 * substep, but swing through each other in between. */
IVP_TEST(neighbour_triangles_do_not_swing_through_each_other)
{
    ivp_environment_t *env = make_bare_env(0);
    ivp_softbody_desc_t d;
    ivp_softbody_desc_init(&d);
    ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(1, 1, IVP_REAL(0.1), IVP_REAL(0.1), false);
    d.mesh = mesh;
    d.material.thickness = IVP_REAL(0.001);
    d.self_collision = true;
    ivp_softbody_handle_t h;
    ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
    IVP_ASSERT_NOT_NULL(sb);
    /* The nodes 0 and 3 are the edge. */
    static const double k_start[4][3] = { { 0, 0, 0 }, { -0.03, 0.05, 0.03 }, { 0.06, 0.05, 0.05 }, { 0, 0.1, 0 } };
    for (int i = 0; i < 4; ++i) {
        sb->nodes.pos_x[i] = sb->nodes.sub_prev_x[i] = (ivp_real_t)k_start[i][0];
        sb->nodes.pos_y[i] = sb->nodes.sub_prev_y[i] = (ivp_real_t)k_start[i][1];
        sb->nodes.pos_z[i] = sb->nodes.sub_prev_z[i] = (ivp_real_t)k_start[i][2];
    }
    ivp_soft_collision_begin_substep(sb, true, true, 1);
    sb->nodes.pos_x[1] = IVP_REAL(0.03);
    sb->nodes.pos_x[2] = IVP_REAL(-0.06);
    ivp_soft_solve_collisions(&sb, 1, false);
    double tip[2][3];
    for (int i = 0; i < 2; ++i) {
        tip[i][0] = (double)(sb->nodes.pos_x[i + 1] - sb->nodes.pos_x[0]);
        tip[i][2] = (double)(sb->nodes.pos_z[i + 1] - sb->nodes.pos_z[0]);
    }
    IVP_ASSERT_TRUE(tip[0][0] * tip[1][2] - tip[0][2] * tip[1][0] < 0.0);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);
}

IVP_TEST(rods_keep_their_spin_and_their_length)
{
    /* Free rod turning about its middle */
    ivp_environment_t *env = make_bare_env(0);
    ivp_softbody_desc_t d;
    ivp_softbody_desc_init(&d);
    ivp_soft_mesh_t *mesh = make_rod_mesh(10u, IVP_REAL(0.1), false);
    d.mesh = mesh;
    d.material.thickness = IVP_REAL(0.05);
    ivp_softbody_handle_t h;
    ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
    IVP_ASSERT_NOT_NULL(sb);
    const uint32_t n = sb->nodes.count;
    double mx = 0.0, my = 0.0;
    for (uint32_t i = 0u; i < n; ++i) {
        mx += (double)sb->nodes.pos_x[i] / n;
        my += (double)sb->nodes.pos_y[i] / n;
    }
    for (uint32_t i = 0u; i < n; ++i) {
        sb->nodes.vel_x[i] = (float)(-4.0 * ((double)sb->nodes.pos_y[i] - my));
        sb->nodes.vel_y[i] = (float)(4.0 * ((double)sb->nodes.pos_x[i] - mx));
    }
    double spin[2] = { 0.0, 0.0 };
    for (int when = 0; when < 2; ++when) {
        for (uint32_t i = 0u; i < n; ++i) {
            spin[when] += (((double)sb->nodes.pos_x[i] - mx) * (double)sb->nodes.vel_y[i] -
                           ((double)sb->nodes.pos_y[i] - my) * (double)sb->nodes.vel_x[i]) /
                          (double)sb->nodes.rest_inv_mass[i];
        }
        for (int i = 0; when == 0 && i < 132; ++i) ivp_environment_simulate_one_psi(env);
    }
    IVP_ASSERT_TRUE(spin[1] > 0.85 * spin[0]);
    IVP_ASSERT_TRUE(spin[1] < 1.01 * spin[0]);
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);

    /* Hanging rods stretch by about half a percent, however thin. */
    static const double k_radius[3] = { 0.005, 0.02, 0.05 };
    for (int k = 0; k < 9; ++k) {
        env = make_bare_env(IVP_REAL(9.81));
        mesh = make_rod_mesh(10u, IVP_REAL(0.1), true);
        ivp_softbody_desc_init(&d);
        d.mesh = mesh;
        d.material.thickness = (ivp_real_t)k_radius[k % 3];
        d.material.youngs_modulus = IVP_REAL(1e6);
        d.substeps_per_psi = k < 3 ? 2 : (k < 6 ? 6 : 16);
        sb = make_bare_soft(env, &d, &h);
        IVP_ASSERT_NOT_NULL(sb);
        for (int i = 0; i < 330; ++i) ivp_environment_simulate_one_psi(env);
        double len = 0.0;
        for (uint32_t i = 1u; i < sb->nodes.count; ++i) {
            const double x = (double)(sb->nodes.pos_x[i] - sb->nodes.pos_x[i - 1u]);
            const double y = (double)(sb->nodes.pos_y[i] - sb->nodes.pos_y[i - 1u]);
            const double z = (double)(sb->nodes.pos_z[i] - sb->nodes.pos_z[i - 1u]);
            len += sqrt(x * x + y * y + z * z);
        }
        IVP_ASSERT_NEAR(len, 1.0, 0.05);
        ivp_environment_destroy(env);
        ivp_soft_mesh_release(mesh);
    }
}

/* One of the two triangles at an anchored corner tears: the other one still
 * hangs on the anchor. */
IVP_TEST(tear_next_to_an_anchor_leaves_the_rest_attached)
{
    ivp_environment_t *env = make_bare_env(IVP_REAL(9.81));
    ivp_softbody_desc_t d;
    ivp_softbody_desc_init(&d);
    ivp_soft_mesh_t *mesh = make_cloth_grid_mesh(4, 4, IVP_REAL(0.25), IVP_REAL(0.25), false);
    d.mesh = mesh;
    d.material.youngs_modulus = IVP_REAL(1e5);
    d.material.fracture_stress = IVP_REAL(4e4);
    ivp_softbody_handle_t h;
    ivp_softbody_inst_t *sb = make_bare_soft(env, &d, &h);
    IVP_ASSERT_NOT_NULL(sb);
    const ivp_vec3r_t p = ivp_vec3r(sb->nodes.pos_x[0], sb->nodes.pos_y[0], sb->nodes.pos_z[0]);
    ivp_soft_anchor_handle_t anchor;
    IVP_ASSERT_EQ(ivp_softbody_attach_node_to_object(env, h, 0u, NULL, &p, IVP_REAL(1e-9), 0, &anchor),
                  IVP_OK);
    sb->nodes.pos_x[1] += IVP_REAL(0.1125);
    ivp_soft_evaluate_fracture(env->pl->soft_system, sb);
    sb->nodes.pos_x[1] -= IVP_REAL(0.1125);
    sb->material.fracture_stress = 0;
    IVP_ASSERT_TRUE(sb->tear_count > 0u);
    int before = 0, after = 0;
    for (uint32_t t = 0u; t < mesh->tri_count; ++t) {
        for (uint32_t k = 0u; sb->tri_alive[t] && k < 3u; ++k) {
            before += mesh->tri_indices[t * 3u + k] == 0u;
            after += sb->tri_nodes[t * 3u + k] == 0u;
        }
    }
    IVP_ASSERT_TRUE(before > 0);
    IVP_ASSERT_EQ(after, before);
    ivp_softbody_stats_t s0, s1;
    ivp_softbody_get_stats(env, h, &s0);
    for (int i = 0; i < 66; ++i) ivp_environment_simulate_one_psi(env);
    ivp_softbody_get_stats(env, h, &s1);
    IVP_ASSERT_TRUE(s1.center_of_mass_ws.k[1] - s0.center_of_mass_ws.k[1] < IVP_REAL(1.0));
    ivp_environment_destroy(env);
    ivp_soft_mesh_release(mesh);
}

int main(void)
{
    IVP_REGISTER(soft_and_rigid_bodies_fall_asleep_together);
    IVP_REGISTER(fine_meshes_keep_their_size_with_self_collision);
    IVP_REGISTER(folded_cloth_gains_no_energy_from_self_collision);
    IVP_REGISTER(soft_bodies_never_pass_through_each_other);
    IVP_REGISTER(rods_never_pass_through_each_other);
    IVP_REGISTER(rods_rest_on_each_other);
    IVP_REGISTER(piles_of_rods_fall_asleep);
    IVP_REGISTER(rod_never_passes_through_itself);
    IVP_REGISTER(ropes_pile_up_on_themselves);
    IVP_REGISTER(bent_rods_do_not_push_themselves_apart);
    IVP_REGISTER(overlapping_soft_volumes_come_apart);
    IVP_REGISTER(nodes_beside_a_soft_volume_are_not_pushed_out_of_it);
    IVP_REGISTER(cloth_that_starts_inside_a_soft_volume_gets_out);
    IVP_REGISTER(cloth_gets_out_of_hollow_soft_volumes);
    IVP_REGISTER(rods_that_start_inside_a_soft_volume_get_out);
    IVP_REGISTER(rods_that_start_inside_two_soft_volumes_get_out);
    IVP_REGISTER(edges_that_end_up_touching_are_moved_apart);
    IVP_REGISTER(folded_cloth_never_passes_through_itself);
    IVP_REGISTER(crumpled_cloth_stays_untangled_and_comes_to_rest);
    IVP_REGISTER(neighbour_triangles_do_not_swing_through_each_other);
    IVP_REGISTER(rods_keep_their_spin_and_their_length);
    IVP_REGISTER(tear_next_to_an_anchor_leaves_the_rest_attached);
    IVP_REGISTER(tet_volume_never_gains_energy);
    IVP_REGISTER(cloth_holds_more_than_64_rigid_bodies);
    IVP_REGISTER(soft_nodes_see_all_faces_of_a_large_convex);
    IVP_REGISTER(impact_on_a_rigid_stack_conserves_momentum);
    IVP_REGISTER(sleeping_softbody_wakes_when_its_support_goes);
    IVP_REGISTER(controller_deletes_the_body_a_rod_hangs_on);
    IVP_REGISTER(heavy_softbody_rests_on_light_rigid_boxes);
    IVP_REGISTER(softbody_load_tips_and_lifts_rigid_bodies);
    IVP_REGISTER(capsule_pierces_oblique_cloth_face);
    IVP_REGISTER(soft_shapecast_equal_hits_follow_creation_order);
#if IVP_ENABLE_CHARACTER
    IVP_REGISTER(character_depenetration_ignores_recycled_soft_slots);
    IVP_REGISTER(character_soft_contact_prefix_follows_creation_order);
#endif
    IVP_REGISTER(static_overlap_conserves_two_way_momentum);
    IVP_REGISTER(fractured_tet_support_and_impulse);
    IVP_REGISTER(zero_perturbation_and_locality);
    IVP_REGISTER(neohookean_constitutive_and_inversion);
    IVP_REGISTER(cloth_fast_ball_ccd_and_wind);
    IVP_REGISTER(slope_coulomb_static_friction);
    IVP_REGISTER(slope_coulomb_initial_clearance);
    IVP_REGISTER(heavy_mass_ratio_and_flagpole_deletion);
    IVP_REGISTER(bridge_with_rigid_hinge_coupling);
    IVP_REGISTER(cosserat_fracture_embedding_and_at_raycast);
    IVP_REGISTER(cow_snapshot_cross_world_determinism);
#if !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
    IVP_REGISTER(multithread_determinism_1_vs_4);
#endif
    IVP_REGISTER(soft_vs_soft_and_concave_compound);
    IVP_REGISTER(cow_mesh_refcount_and_rewind_safety);
    IVP_REGISTER(world_anchor_handles_events_and_not_found);
    IVP_REGISTER(zero_alloc_matches_snapshot_many_softbodies);
    IVP_REGISTER(anisotropic_cloth_fem_and_tear_mass_conservation);
    IVP_REGISTER(fast_at_raycast_slot_order_and_single_bus_per_island);
    IVP_REGISTER(live_substep_uses_solved_hard_anchor_nodes);
    IVP_REGISTER(truncated_soft_overlap_keeps_creation_order);
    IVP_REGISTER(split_impulse_embedded_depenetration_no_explosion);
    IVP_REGISTER(thin_capsule_rests_on_softbody_triangles);
    IVP_REGISTER(contact_near_a_pin_does_not_throw_the_cloth);
    IVP_REGISTER(fast_soft_bodies_do_not_pass_through_thin_ones);
    IVP_REGISTER(cloth_stops_fast_bodies_at_long_psis);
    IVP_REGISTER(overlapping_bodies_part_slowly);
    IVP_REGISTER(soft_bodies_leave_fixed_ones_slowly);
    IVP_REGISTER(rods_bend_like_beams);
    IVP_REGISTER(shaken_rods_calm_down);
    IVP_REGISTER(pinned_node_holds_an_attached_body);
    IVP_RUN_ALL();
}
