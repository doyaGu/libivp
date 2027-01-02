/* test_world_cow.c -- Verification of the handle-based physics world API and
 * cross-thread zero-replay 4 KiB block-level atomic CoW snapshots.
 */
#if !defined(_WIN32) && !defined(__APPLE__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 199309L /* clock_gettime under -std=c17 */
#endif
#include "ivp_test.h"
#include "dynamics/ivp_world_shape_internal.h"

#include <ivp/builder/ivp_build_ledge.h>
#include <ivp/builder/ivp_build_ledge_soup.h>
#include <ivp/builder/ivp_build_surface.h>
#include <ivp/controllers/ivp_actuator_spring.h>
#include <ivp/controllers/ivp_constraint.h>
#include <ivp/controllers/ivp_controller_buoyancy.h>
#include <ivp/controllers/ivp_liquid_surface.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_phantom.h>
#include <ivp/dynamics/ivp_world.h>
#include <ivp/events/ivp_listener_collision.h>
#include <ivp/events/ivp_listener_object.h>
#include <ivp/geometry/ivp_compact_ledge.h>
#include <ivp/math/ivp_transform.h>

#include "dynamics/ivp_world_arena.h"
#ifdef IVP_WORLD_LZ4
#include <lz4.h>
#endif

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <process.h>
#include <windows.h>
#define WORLD_TEST_HAS_THREADS 1
#elif !defined(__EMSCRIPTEN__) || defined(__EMSCRIPTEN_PTHREADS__)
#include <pthread.h>
#define WORLD_TEST_HAS_THREADS 1
#else
#define WORLD_TEST_HAS_THREADS 0
#endif

static uint64_t test_now_ns(void)
{
#if defined(_WIN32)
    static LARGE_INTEGER freq = {{0, 0}};
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    LARGE_INTEGER cnt;
    QueryPerformanceCounter(&cnt);
    return (uint64_t)(((double)cnt.QuadPart * 1.0e9) / (double)freq.QuadPart);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * UINT64_C(1000000000) + (uint64_t)ts.tv_nsec;
#endif
}

/* Build a multi-ledge compound surface (4 convex sub-boxes) so QBVH is active. */
static ivp_compact_surface_t *make_compound_surface(void)
{
    const ivp_allocator_t *alloc = ivp_default_allocator();
    ivp_ledge_soup_t soup;
    ivp_ledge_soup_init(&soup, alloc);

    ivp_compact_ledge_t *ledges[4] = { NULL, NULL, NULL, NULL };
    static const float offsets[4][3] = {
        { -0.6f, 0.0f, -0.6f },
        {  0.6f, 0.0f, -0.6f },
        { -0.6f, 0.0f,  0.6f },
        {  0.6f, 0.0f,  0.6f }
    };
    for (int i = 0; i < 4; ++i) {
        ivp_vec3f_t pts[8];
        int p = 0;
        for (int dx = -1; dx <= 1; dx += 2) {
            for (int dy = -1; dy <= 1; dy += 2) {
                for (int dz = -1; dz <= 1; dz += 2) {
                    pts[p] = ivp_vec3f(
                        offsets[i][0] + 0.35f * (float)dx,
                        offsets[i][1] + 0.35f * (float)dy,
                        offsets[i][2] + 0.35f * (float)dz);
                    p++;
                }
            }
        }
        ledges[i] = ivp_build_convex_ledge(alloc, pts, 8);
        if (ledges[i]) {
            (void)ivp_ledge_soup_add(&soup, ledges[i]);
        }
    }
    ivp_compact_surface_t *surf = ivp_ledge_soup_compile(&soup);
    ivp_ledge_soup_destroy(&soup);
    for (int i = 0; i < 4; ++i) {
        if (ledges[i]) ivp_compact_ledge_free(alloc, ledges[i]);
    }
    return surf;
}

static ivp_shape_t *make_box_shape(float hx, float hy, float hz)
{
    ivp_compact_surface_t *surf =
        ivp_build_box_surface(ivp_default_allocator(), hx, hy, hz);
    if (!surf) return NULL;
    ivp_result_t res = IVP_OK;
    ivp_shape_t *sh = ivp_shape_create_polygon(surf, true, &res);
    if (res != IVP_OK) return NULL;
    return sh;
}

static ivp_shape_t *make_compound_shape(void)
{
    ivp_compact_surface_t *surf = make_compound_surface();
    if (!surf) return NULL;
    ivp_result_t res = IVP_OK;
    ivp_shape_t *sh = ivp_shape_create_polygon(surf, true, &res);
    if (res != IVP_OK) return NULL;
    return sh;
}

/* ── Test 1: Shapes, generational handles, adversarial client_ids ───────── */

IVP_TEST(shapes_handles_and_adversarial_client_ids)
{
    ivp_result_t res = IVP_OK;
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.5), &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_shape_kind(ball), IVP_SHAPE_BALL);

    ivp_shape_t *compound = make_compound_shape();
    IVP_ASSERT_EQ(ivp_shape_kind(compound), IVP_SHAPE_POLYGON);

    ivp_world_t *w1 = ivp_world_create(NULL, &res);
    ivp_world_t *w2 = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(w1 != NULL && w2 != NULL);

    /* Deliberately choose client_id values that look like raw heap addresses
     * to verify no_reloc exclusion never alters user client_id bits. */
    uint64_t adv_id_a = (uint64_t)(uintptr_t)w1 + UINT64_C(0x12340);
    uint64_t adv_id_b = UINT64_C(0xdeadbeefcafebabe);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = ball;
    bd.client_id = adv_id_a;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-2.0), IVP_REAL(0.0));
    ivp_body_h_t h1 = ivp_world_create_body(w1, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_body_is_alive(w1, h1));

    bd.shape = compound;
    bd.client_id = adv_id_b;
    bd.position = ivp_vec3r(IVP_REAL(3.0), IVP_REAL(-2.0), IVP_REAL(0.0));
    ivp_body_h_t h2 = ivp_world_create_body(w1, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_count(w1), (size_t)2);

    /* Destroy h1 and verify stale handle rejection & generation bump */
    IVP_ASSERT_EQ(ivp_world_destroy_body(w1, h1), IVP_OK);
    IVP_ASSERT_TRUE(!ivp_world_body_is_alive(w1, h1));
    IVP_ASSERT_EQ(ivp_world_destroy_body(w1, h1), IVP_NOT_FOUND);
    ivp_vec3r_t pos;
    IVP_ASSERT_EQ(ivp_world_body_get_pose(w1, h1, &pos, NULL), IVP_NOT_FOUND);

    /* Recreate in recycled slot: generation must differ from h1 */
    bd.shape = ball;
    bd.client_id = adv_id_a;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-2.0), IVP_REAL(0.0));
    ivp_body_h_t h1_new = ivp_world_create_body(w1, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(h1_new.slot, h1.slot);
    IVP_ASSERT_TRUE(h1_new.gen != h1.gen);
    IVP_ASSERT_TRUE(!ivp_world_body_is_alive(w1, h1));
    IVP_ASSERT_TRUE(ivp_world_body_is_alive(w1, h1_new));

    /* Capture w1, destroy w1 & release caller shape refs, restore into w2 */
    ivp_world_snapshot_t *snap = ivp_world_capture(w1, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(snap != NULL);

    ivp_shape_release(ball);
    ivp_shape_release(compound);
    ivp_world_destroy(w1);

    if (!ivp_world_snapshot_is_portable(snap)) {
        /* 32-bit target or no relocation window: refused, w2 untouched */
        const uint64_t before = ivp_world_state_hash(w2);
        IVP_ASSERT_EQ(ivp_world_restore(w2, snap), IVP_ERR_INVALID_STATE);
        IVP_ASSERT_EQ(ivp_world_state_hash(w2), before);
        ivp_world_snapshot_release(snap);
        ivp_world_destroy(w2);
        return;
    }
    IVP_ASSERT_EQ(ivp_world_restore(w2, snap), IVP_OK);
    uint64_t got_a = 0, got_b = 0;
    IVP_ASSERT_EQ(ivp_world_body_client_id(w2, h1_new, &got_a), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_client_id(w2, h2, &got_b), IVP_OK);
    IVP_ASSERT_EQ(got_a, adv_id_a);
    IVP_ASSERT_EQ(got_b, adv_id_b);
    IVP_ASSERT_TRUE(ivp_body_h_eq(
        ivp_world_body_find_by_client_id(w2, adv_id_b), h2));

    for (int i = 0; i < 15; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w2), IVP_OK);
    }

    ivp_world_snapshot_release(snap);
    ivp_world_destroy(w2);
}

/* ── Test 2: Owned event ring buffer & awake tracking ───────────────────── */

IVP_TEST(owned_events_and_awake_tracking)
{
    ivp_result_t res = IVP_OK;
    ivp_world_t *w = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(w != NULL);

    ivp_shape_t *ground_sh = make_box_shape(10.0f, 0.5f, 10.0f);
    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.5), &res);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = ground_sh;
    bd.client_id = 1001u;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(2.0), IVP_REAL(0.0));
    ivp_body_h_t ground = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_body_desc_init(&bd);
    bd.shape = ball_sh;
    bd.client_id = 2002u;
    bd.mass = IVP_REAL(2.0);
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.5), IVP_REAL(0.0));
    ivp_body_h_t ball = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_body_h_t awake[8];
    size_t n_awake = ivp_world_list_awake_bodies(w, awake, 8u);
    IVP_ASSERT_EQ(n_awake, (size_t)1);
    IVP_ASSERT_TRUE(ivp_body_h_eq(awake[0], ball));

    bool saw_collision = false;
    bool saw_friction = false;
    bool saw_deleted = false;

    for (int step = 0; step < 90; ++step) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        ivp_world_event_t evs[32];
        size_t n = ivp_world_poll_events(w, evs, 32u);
        for (size_t i = 0; i < n; ++i) {
            if (evs[i].kind == IVP_WORLD_EVENT_COLLISION) {
                saw_collision = true;
                IVP_ASSERT_TRUE(
                    (evs[i].client_id_a == 1001u && evs[i].client_id_b == 2002u) ||
                    (evs[i].client_id_a == 2002u && evs[i].client_id_b == 1001u));
            } else if (evs[i].kind == IVP_WORLD_EVENT_FRICTION_CREATED) {
                saw_friction = true;
            }
        }
    }
    IVP_ASSERT_TRUE(saw_collision);
    IVP_ASSERT_TRUE(saw_friction);

    IVP_ASSERT_EQ(ivp_world_destroy_body(w, ball), IVP_OK);
    ivp_world_event_t evs[16];
    size_t n = ivp_world_poll_events(w, evs, 16u);
    for (size_t i = 0; i < n; ++i) {
        if (evs[i].kind == IVP_WORLD_EVENT_BODY_DELETED && evs[i].client_id_a == 2002u) {
            saw_deleted = true;
        }
    }
    IVP_ASSERT_TRUE(saw_deleted);
    IVP_ASSERT_TRUE(ivp_world_body_is_alive(w, ground));

    ivp_shape_release(ground_sh);
    ivp_shape_release(ball_sh);
    ivp_world_destroy(w);
}

/* ── Test 3: Joints, buoyancy, large->small->large restores & rejections ── */

typedef struct rich_scene_handles {
    ivp_body_h_t   ground;
    ivp_body_h_t   compound_body;
    ivp_body_h_t   balls[6];
    ivp_body_h_t   pendulum;
    ivp_body_h_t   floater;
    ivp_joint_h_t  hinge;
    ivp_joint_h_t  spring;
    ivp_joint_h_t  force;
    ivp_liquid_h_t liquid;
} rich_scene_handles_t;

typedef struct rich_scene_shapes {
    ivp_shape_t *ground;
    ivp_shape_t *box;
    ivp_shape_t *compound;
    ivp_shape_t *ball;
} rich_scene_shapes_t;

static bool rich_shapes_init(rich_scene_shapes_t *s)
{
    ivp_result_t res = IVP_OK;
    s->ground = make_box_shape(15.0f, 0.5f, 15.0f);
    s->box = make_box_shape(0.45f, 0.45f, 0.45f);
    s->compound = make_compound_shape();
    s->ball = ivp_shape_create_ball(IVP_REAL(0.4), &res);
    return s->ground && s->box && s->compound && s->ball && res == IVP_OK;
}

static void rich_shapes_release(rich_scene_shapes_t *s)
{
    ivp_shape_release(s->ground);
    ivp_shape_release(s->box);
    ivp_shape_release(s->compound);
    ivp_shape_release(s->ball);
}

static bool build_rich_scene(ivp_world_t *w,
                             const rich_scene_shapes_t *sh,
                             rich_scene_handles_t *out)
{
    ivp_result_t res = IVP_OK;
    memset(out, 0, sizeof(*out));

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = sh->ground;
    bd.client_id = 10u;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(3.0), IVP_REAL(0.0));
    out->ground = ivp_world_create_body(w, &bd, &res);
    if (res != IVP_OK) return false;

    ivp_body_desc_init(&bd);
    bd.shape = sh->compound;
    bd.client_id = 20u;
    bd.mass = IVP_REAL(4.0);
    bd.position = ivp_vec3r(IVP_REAL(-2.0), IVP_REAL(1.2), IVP_REAL(0.0));
    out->compound_body = ivp_world_create_body(w, &bd, &res);
    if (res != IVP_OK) return false;

    for (int i = 0; i < 6; ++i) {
        ivp_body_desc_init(&bd);
        bd.shape = sh->ball;
        bd.client_id = (uint64_t)(100 + i);
        bd.mass = IVP_REAL(1.5);
        bd.position = ivp_vec3r(
            (ivp_real_t)(-2.5 + 0.9 * (double)i),
            (ivp_real_t)(-0.5 - 0.3 * (double)(i % 3)),
            (ivp_real_t)((i & 1) ? 0.35 : -0.35));
        out->balls[i] = ivp_world_create_body(w, &bd, &res);
        if (res != IVP_OK) return false;
    }

    ivp_body_desc_init(&bd);
    bd.shape = sh->box;
    bd.client_id = 300u;
    bd.mass = IVP_REAL(2.0);
    bd.position = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(0.0), IVP_REAL(0.0));
    out->pendulum = ivp_world_create_body(w, &bd, &res);
    if (res != IVP_OK) return false;

    ivp_joint_desc_t jd;
    ivp_joint_desc_init(&jd, IVP_JOINT_HINGE);
    jd.body_b = out->pendulum;
    jd.anchor_ws = ivp_vec3r(IVP_REAL(4.0), IVP_REAL(-1.5), IVP_REAL(0.0));
    jd.axis_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(1.0));
    out->hinge = ivp_world_create_joint(w, &jd, &res);
    if (res != IVP_OK) return false;

    ivp_joint_desc_init(&jd, IVP_JOINT_SPRING);
    jd.body_a = out->balls[0];
    jd.body_b = out->balls[1];
    jd.stiffness = IVP_REAL(35.0);
    jd.spring_damping = IVP_REAL(2.0);
    jd.rest_length = IVP_REAL(0.9);
    out->spring = ivp_world_create_joint(w, &jd, &res);
    if (res != IVP_OK) return false;

    ivp_joint_desc_init(&jd, IVP_JOINT_POINT_FORCE);
    jd.body_b = out->pendulum;
    jd.force_pos_cs = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.2), IVP_REAL(0.0));
    jd.force_ws = ivp_vec3r(IVP_REAL(6.0), IVP_REAL(0.0), IVP_REAL(0.0));
    out->force = ivp_world_create_joint(w, &jd, &res);
    if (res != IVP_OK) return false;

    ivp_body_desc_init(&bd);
    bd.shape = sh->box;
    bd.client_id = 400u;
    bd.mass = IVP_REAL(0.6);
    bd.position = ivp_vec3r(IVP_REAL(-6.0), IVP_REAL(1.2), IVP_REAL(2.0));
    out->floater = ivp_world_create_body(w, &bd, &res);
    if (res != IVP_OK) return false;

    ivp_liquid_desc_t ld;
    ivp_liquid_desc_init(&ld, IVP_REAL(1.0), IVP_REAL(2.5));
    out->liquid = ivp_world_create_liquid(w, &ld, &res);
    if (res != IVP_OK) return false;
    return ivp_world_liquid_add_body(w, out->liquid, out->floater) == IVP_OK;
}

IVP_TEST(sibling_restores_and_rejected_snapshots)
{
    rich_scene_shapes_t sh;
    IVP_ASSERT_TRUE(rich_shapes_init(&sh));

    ivp_result_t res = IVP_OK;
    ivp_world_t *w = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(w != NULL);
    rich_scene_handles_t h;
    IVP_ASSERT_TRUE(build_rich_scene(w, &sh, &h));

    for (int i = 0; i < 30; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }
    ivp_world_snapshot_t *snap_small = ivp_world_capture(w, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    uint64_t hash_at_30 = ivp_world_state_hash(w);

    for (int i = 0; i < 40; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }
    uint64_t hash_branch_a = ivp_world_state_hash(w);

    /* Grow arena heavily by adding 24 extra bodies -> capture snap_large */
    for (int i = 0; i < 24; ++i) {
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = (i & 1) ? sh.box : sh.ball;
        bd.client_id = (uint64_t)(1000 + i);
        bd.position = ivp_vec3r((ivp_real_t)(-5.0 + 0.5 * (double)i),
                                IVP_REAL(-2.0), IVP_REAL(3.0));
        ivp_body_h_t extra = ivp_world_create_body(w, &bd, &res);
        IVP_ASSERT_EQ(res, IVP_OK);
        IVP_ASSERT_TRUE(ivp_body_h_is_valid(extra));
    }
    for (int i = 0; i < 15; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }
    ivp_world_snapshot_t *snap_large = ivp_world_capture_with_parent(w, snap_small, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    uint64_t hash_large = ivp_world_state_hash(w);
    IVP_ASSERT_TRUE(ivp_world_memory_used(w) > 0u);

    /* Large -> Small -> Large -> Small sibling restore stress */
    IVP_ASSERT_EQ(ivp_world_restore(w, snap_small), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_state_hash(w), hash_at_30);

    IVP_ASSERT_EQ(ivp_world_restore(w, snap_large), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_state_hash(w), hash_large);
    IVP_ASSERT_EQ(ivp_world_restore_workspace_bytes(w), 0u);

    IVP_ASSERT_EQ(ivp_world_restore(w, snap_small), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_state_hash(w), hash_at_30);
    for (int i = 0; i < 40; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }
    IVP_ASSERT_EQ(ivp_world_state_hash(w), hash_branch_a);

    /* Rejected NULL snapshot must leave live world unchanged */
    IVP_ASSERT_EQ(ivp_world_restore(w, NULL), IVP_ERR_INVALID_ARG);
    IVP_ASSERT_EQ(ivp_world_state_hash(w), hash_branch_a);

    /* Rejected capacity-exceeded restore must leave target world unchanged */
    ivp_world_config_t tiny_cfg;
    ivp_world_config_init(&tiny_cfg);
    tiny_cfg.arena_capacity = 256u << 10;
    ivp_world_t *w_tiny = ivp_world_create(&tiny_cfg, &res);
    IVP_ASSERT_TRUE(w_tiny != NULL);
    uint64_t tiny_hash_before = ivp_world_state_hash(w_tiny);

    ivp_world_snapshot_stats_t large_stats;
    ivp_world_snapshot_get_stats(snap_large, &large_stats);
    if (large_stats.used_bytes > (256u << 10)) {
        IVP_ASSERT_EQ(ivp_world_restore(w_tiny, snap_large), IVP_ERR_CAPACITY_EXCEEDED);
        IVP_ASSERT_EQ(ivp_world_state_hash(w_tiny), tiny_hash_before);
    } else {
        IVP_ASSERT_EQ(ivp_world_restore(w_tiny, snap_large), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_state_hash(w_tiny), hash_large);
    }

    ivp_world_snapshot_release(snap_small);
    ivp_world_snapshot_release(snap_large);
    ivp_world_destroy(w_tiny);
    ivp_world_destroy(w);
    rich_shapes_release(&sh);
}

/* ── Test 4: 8 concurrent workers cross-thread zero-replay bit-exact ────── */

#define COW_WORKERS 8

typedef struct worker_task {
    int                         idx;
    const ivp_world_snapshot_t *root_snap;
    const ivp_world_snapshot_t *peer_snap;
    ivp_body_h_t                target_ball;
    ivp_world_snapshot_t       *out_child_snap;
    uint64_t                    hash_after_phase1;
    uint64_t                    hash_after_phase2;
    ivp_result_t                status;
} worker_task_t;

static ivp_result_t apply_branch_impulse(ivp_world_t *w, ivp_body_h_t ball, int branch)
{
    double vx = -3.0 + 0.85 * (double)branch;
    double vy = -1.5 - 0.25 * (double)(branch % 4);
    double vz = ((branch & 1) ? 1.2 : -1.2) * (1.0 + 0.1 * (double)branch);
    ivp_vec3r_t dv = ivp_vec3r((ivp_real_t)vx, (ivp_real_t)vy, (ivp_real_t)vz);
    return ivp_world_body_add_velocity(w, ball, &dv);
}

static void run_worker_phase1(worker_task_t *t)
{
    ivp_result_t res = IVP_OK;
    ivp_world_t *w = ivp_world_create(NULL, &res);
    if (!w) {
        t->status = res;
        return;
    }
    res = ivp_world_restore(w, t->root_snap);
    if (res != IVP_OK) {
        t->status = res;
        ivp_world_destroy(w);
        return;
    }
    res = apply_branch_impulse(w, t->target_ball, t->idx);
    if (res != IVP_OK) {
        t->status = res;
        ivp_world_destroy(w);
        return;
    }
    for (int i = 0; i < 60; ++i) {
        ivp_world_step_psi(w);
    }
    t->hash_after_phase1 = ivp_world_state_hash(w);
    t->out_child_snap = ivp_world_capture(w, &res);
    t->status = res;
    ivp_world_destroy(w);
}

static void run_worker_phase2(worker_task_t *t)
{
    ivp_result_t res = IVP_OK;
    ivp_world_t *w = ivp_world_create(NULL, &res);
    if (!w) {
        t->status = res;
        return;
    }
    res = ivp_world_restore(w, t->peer_snap);
    if (res != IVP_OK) {
        t->status = res;
        ivp_world_destroy(w);
        return;
    }
    for (int i = 0; i < 40; ++i) {
        ivp_world_step_psi(w);
    }
    t->hash_after_phase2 = ivp_world_state_hash(w);
    t->status = IVP_OK;
    ivp_world_destroy(w);
}

#if WORLD_TEST_HAS_THREADS
#if defined(_WIN32)
static unsigned __stdcall win_phase1_entry(void *arg) { run_worker_phase1((worker_task_t *)arg); return 0; }
static unsigned __stdcall win_phase2_entry(void *arg) { run_worker_phase2((worker_task_t *)arg); return 0; }
#else
static void *posix_phase1_entry(void *arg) { run_worker_phase1((worker_task_t *)arg); return NULL; }
static void *posix_phase2_entry(void *arg) { run_worker_phase2((worker_task_t *)arg); return NULL; }
#endif
#endif

IVP_TEST(cross_thread_zero_replay_8_workers_bit_exact)
{
    rich_scene_shapes_t sh;
    IVP_ASSERT_TRUE(rich_shapes_init(&sh));

    ivp_result_t res = IVP_OK;
    ivp_world_t *main_w = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(main_w != NULL);

    rich_scene_handles_t h;
    IVP_ASSERT_TRUE(build_rich_scene(main_w, &sh, &h));
    for (int i = 0; i < 45; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(main_w), IVP_OK);
    }

    ivp_world_snapshot_t *root_snap = ivp_world_capture(main_w, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(root_snap != NULL);

    if (!ivp_world_snapshot_is_portable(root_snap)) {
        /* 32-bit target or no relocation window: workers' worlds refuse it */
        ivp_world_t *other = ivp_world_create(NULL, &res);
        IVP_ASSERT_TRUE(other != NULL);
        IVP_ASSERT_EQ(ivp_world_restore(other, root_snap), IVP_ERR_INVALID_STATE);
        IVP_ASSERT_EQ(ivp_world_restore(main_w, root_snap), IVP_OK);
        printf("  [reloc] snapshots not portable here; cross-world restores skipped\n");
        ivp_world_destroy(other);
        ivp_world_snapshot_release(root_snap);
        ivp_world_destroy(main_w);
        rich_shapes_release(&sh);
        return;
    }

    /* Compute single-threaded reference hashes for all 8 branches */
    uint64_t ref_phase1[COW_WORKERS];
    uint64_t ref_phase2[COW_WORKERS];
    for (int b = 0; b < COW_WORKERS; ++b) {
        IVP_ASSERT_EQ(ivp_world_restore(main_w, root_snap), IVP_OK);
        IVP_ASSERT_EQ(apply_branch_impulse(main_w, h.balls[b % 6], b), IVP_OK);
        for (int i = 0; i < 60; ++i) {
            IVP_ASSERT_EQ(ivp_world_step_psi(main_w), IVP_OK);
        }
        ref_phase1[b] = ivp_world_state_hash(main_w);
        for (int i = 0; i < 40; ++i) {
            IVP_ASSERT_EQ(ivp_world_step_psi(main_w), IVP_OK);
        }
        ref_phase2[b] = ivp_world_state_hash(main_w);
    }

    /* Phase 1: 8 concurrent workers restore root_snap, branch, capture child */
    worker_task_t tasks[COW_WORKERS];
    memset(tasks, 0, sizeof(tasks));
    for (int b = 0; b < COW_WORKERS; ++b) {
        tasks[b].idx = b;
        tasks[b].root_snap = root_snap;
        tasks[b].target_ball = h.balls[b % 6];
    }

#if WORLD_TEST_HAS_THREADS
#if defined(_WIN32)
    HANDLE th[COW_WORKERS];
    for (int b = 0; b < COW_WORKERS; ++b) {
        th[b] = (HANDLE)_beginthreadex(NULL, 0, win_phase1_entry, &tasks[b], 0, NULL);
        IVP_ASSERT_TRUE(th[b] != NULL);
    }
    WaitForMultipleObjects(COW_WORKERS, th, TRUE, INFINITE);
    for (int b = 0; b < COW_WORKERS; ++b) CloseHandle(th[b]);
#else
    pthread_t th[COW_WORKERS];
    for (int b = 0; b < COW_WORKERS; ++b) {
        IVP_ASSERT_EQ(pthread_create(&th[b], NULL, posix_phase1_entry, &tasks[b]), 0);
    }
    for (int b = 0; b < COW_WORKERS; ++b) {
        IVP_ASSERT_EQ(pthread_join(th[b], NULL), 0);
    }
#endif
#else
    for (int b = 0; b < COW_WORKERS; ++b) run_worker_phase1(&tasks[b]);
#endif

    for (int b = 0; b < COW_WORKERS; ++b) {
        IVP_ASSERT_EQ(tasks[b].status, IVP_OK);
        IVP_ASSERT_TRUE(tasks[b].out_child_snap != NULL);
        IVP_ASSERT_EQ(tasks[b].hash_after_phase1, ref_phase1[b]);
    }

    /* Phase 2: Cross-worker handoff — worker b restores child snapshot captured
     * by worker (b + 1) % 8 on a different thread & VA, then steps 40 PSIs */
    for (int b = 0; b < COW_WORKERS; ++b) {
        int src = (b + 1) % COW_WORKERS;
        tasks[b].peer_snap = tasks[src].out_child_snap;
    }

#if WORLD_TEST_HAS_THREADS
#if defined(_WIN32)
    for (int b = 0; b < COW_WORKERS; ++b) {
        th[b] = (HANDLE)_beginthreadex(NULL, 0, win_phase2_entry, &tasks[b], 0, NULL);
        IVP_ASSERT_TRUE(th[b] != NULL);
    }
    WaitForMultipleObjects(COW_WORKERS, th, TRUE, INFINITE);
    for (int b = 0; b < COW_WORKERS; ++b) CloseHandle(th[b]);
#else
    for (int b = 0; b < COW_WORKERS; ++b) {
        IVP_ASSERT_EQ(pthread_create(&th[b], NULL, posix_phase2_entry, &tasks[b]), 0);
    }
    for (int b = 0; b < COW_WORKERS; ++b) {
        IVP_ASSERT_EQ(pthread_join(th[b], NULL), 0);
    }
#endif
#else
    for (int b = 0; b < COW_WORKERS; ++b) run_worker_phase2(&tasks[b]);
#endif

    for (int b = 0; b < COW_WORKERS; ++b) {
        int src = (b + 1) % COW_WORKERS;
        IVP_ASSERT_EQ(tasks[b].status, IVP_OK);
        IVP_ASSERT_EQ(tasks[b].hash_after_phase2, ref_phase2[src]);
        ivp_world_snapshot_release(tasks[b].out_child_snap);
    }

    ivp_world_snapshot_release(root_snap);
    ivp_world_destroy(main_w);
    rich_shapes_release(&sh);
}

/* ── Test 5: CoW page-sharing ratio & capture/restore latency metrics ───── */

IVP_TEST(cow_page_sharing_and_latency)
{
    rich_scene_shapes_t sh;
    IVP_ASSERT_TRUE(rich_shapes_init(&sh));

    ivp_result_t res = IVP_OK;
    ivp_world_t *w_src = ivp_world_create(NULL, &res);
    ivp_world_t *w_dst = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(w_src != NULL && w_dst != NULL);

    rich_scene_handles_t h;
    IVP_ASSERT_TRUE(build_rich_scene(w_src, &sh, &h));
    for (int i = 0; i < 30; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w_src), IVP_OK);
    }

    enum { CHAIN_N = 64 };
    ivp_world_snapshot_t *snaps[CHAIN_N];
    size_t total_pages_sum = 0u;
    size_t shared_pages_sum = 0u;
    size_t unique_bytes_sum = 0u;

    uint64_t cap_ns = 0u;
    for (int i = 0; i < CHAIN_N; ++i) {
        if (i > 0) {
            IVP_ASSERT_EQ(ivp_world_step_psi(w_src), IVP_OK);
        }
        uint64_t t0 = test_now_ns();
        snaps[i] = ivp_world_capture(w_src, &res);
        uint64_t t1 = test_now_ns();
        cap_ns += (t1 - t0);
        IVP_ASSERT_EQ(res, IVP_OK);
        ivp_world_snapshot_stats_t st;
        ivp_world_snapshot_get_stats(snaps[i], &st);
        if (i > 0) {
            total_pages_sum += st.total_pages;
            shared_pages_sum += st.shared_pages;
            unique_bytes_sum += st.unique_bytes;
        }
    }

    /* Non-portable snapshots (32-bit, no relocation window) restore only into
     * their own world: time those restores instead. */
    ivp_world_t *w_rst = w_dst;
    if (!ivp_world_snapshot_is_portable(snaps[0])) {
        IVP_ASSERT_EQ(ivp_world_restore(w_dst, snaps[0]), IVP_ERR_INVALID_STATE);
        w_rst = w_src;
    }
    uint64_t t_rst_0 = test_now_ns();
    for (int r = 0; r < 4; ++r) {
        for (int i = 0; i < CHAIN_N; ++i) {
            IVP_ASSERT_EQ(ivp_world_restore(w_rst, snaps[i]), IVP_OK);
        }
    }
    uint64_t t_rst_1 = test_now_ns();

    IVP_ASSERT_TRUE(total_pages_sum > 0u);
    IVP_ASSERT_TRUE(shared_pages_sum > total_pages_sum / 4u);

    double cap_us = (double)cap_ns / (1000.0 * (double)CHAIN_N);
    double rst_us = (double)(t_rst_1 - t_rst_0) / (1000.0 * (double)(CHAIN_N * 4));
    double share_pct = 100.0 * (double)shared_pages_sum / (double)total_pages_sum;
    double avg_unique_kib = (double)unique_bytes_sum / (1024.0 * (double)(CHAIN_N - 1));
    printf("  [CoW] used=%.1f KiB  shared=%.1f%%  avg_child=%.1f KiB  capture=%.1f us  %s=%.1f us\n",
           (double)ivp_world_memory_used(w_src) / 1024.0,
           share_pct, avg_unique_kib, cap_us,
           w_rst == w_dst ? "xworld_restore" : "self_restore", rst_us);

    for (int i = 0; i < CHAIN_N; ++i) {
        ivp_world_snapshot_release(snaps[i]);
    }
    ivp_world_destroy(w_dst);
    ivp_world_destroy(w_src);
    rich_shapes_release(&sh);
}

/* ── Test 6: Breaking spring event & step_dtime parity ──────────────────── */

IVP_TEST(breaking_spring_and_dtime_parity)
{
    ivp_result_t res = IVP_OK;
    ivp_world_t *w = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(w != NULL);

    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.4), &res);
    IVP_ASSERT_TRUE(ball_sh != NULL);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = ball_sh;
    bd.client_id = 700u;
    bd.unmovable = true;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_body_h_t anchor = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_body_desc_init(&bd);
    bd.shape = ball_sh;
    bd.client_id = 701u;
    bd.mass = IVP_REAL(1.0);
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.5), IVP_REAL(0.0));
    ivp_body_h_t weight = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_joint_desc_t jd;
    ivp_joint_desc_init(&jd, IVP_JOINT_SPRING);
    jd.body_a = anchor;
    jd.body_b = weight;
    jd.stiffness = IVP_REAL(1.0);
    jd.spring_damping = IVP_REAL(0.1);
    jd.rest_length = IVP_REAL(1.0);
    jd.break_max_len = IVP_REAL(2.0);
    ivp_joint_h_t spring = ivp_world_create_joint(w, &jd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_joint_is_alive(w, spring));
    IVP_ASSERT_TRUE(!ivp_world_joint_is_broken(w, spring));

    ivp_world_snapshot_t *snap0 = ivp_world_capture(w, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    bool saw_break = false;
    for (int i = 0; i < 60 && !saw_break; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_dtime(w, IVP_REAL(1.0 / 60.0)), IVP_OK);
        ivp_world_event_t evs[16];
        size_t n = ivp_world_poll_events(w, evs, 16u);
        for (size_t k = 0; k < n; ++k) {
            if (evs[k].kind == IVP_WORLD_EVENT_JOINT_BROKEN &&
                evs[k].client_id_a == 700u && evs[k].client_id_b == 701u) {
                saw_break = true;
            }
        }
    }
    IVP_ASSERT_TRUE(saw_break);
    IVP_ASSERT_TRUE(ivp_world_joint_is_broken(w, spring));

    /* Restoring snap0 brings back the unbroken spring */
    IVP_ASSERT_EQ(ivp_world_restore(w, snap0), IVP_OK);
    IVP_ASSERT_TRUE(!ivp_world_joint_is_broken(w, spring));

    ivp_world_snapshot_release(snap0);
    ivp_shape_release(ball_sh);
    ivp_world_destroy(w);
}

/* Arena placement in the relocation window, and the guard that keeps images
 * from arenas outside it at their own base. */
IVP_TEST(relocation_window_and_cross_base_guard)
{
    ivp_result_t res = IVP_OK;
    ivp_world_arena_t *a1 = ivp_world_arena_create(0u, &res);
    ivp_world_arena_t *a2 = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_TRUE(a1 != NULL && a2 != NULL);
    const uintptr_t b1 = (uintptr_t)ivp_world_arena_base(a1);
    const uintptr_t b2 = (uintptr_t)ivp_world_arena_base(a2);
    IVP_ASSERT_TRUE(b1 != b2);
    const bool safe = ivp_world_arena_cross_base_safe(a1);

#if UINTPTR_MAX > UINT32_MAX && !defined(__EMSCRIPTEN__)
    if (safe) {
        /* (H << 32) | 0x80000000 with H in [0x4000, 0x7ffe] */
        const uint64_t h = (uint64_t)b1 >> 32;
        IVP_ASSERT_EQ((uint64_t)b1 & UINT64_C(0xffffffff), UINT64_C(0x80000000));
        IVP_ASSERT_TRUE(h >= 0x4000u && h <= 0x7ffeu);
    } else {
        printf("  [reloc] window not granted here; cross-base restore disabled\n");
    }
#else
    IVP_ASSERT_TRUE(!safe);
#endif

    /* blk[0] points into the arena; blk[1] is data. */
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(a1, NULL);
    uintptr_t *blk = (uintptr_t *)ivp_alloc(ivp_world_global_allocator(),
                                            4u * sizeof(uintptr_t));
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_TRUE(blk != NULL);
    const uintptr_t off = (uintptr_t)blk - b1;
    blk[0] = (uintptr_t)&blk[2];
    blk[1] = (uintptr_t)0x2468u;
#if UINTPTR_MAX > UINT32_MAX
    if (safe) {
        /* An int pair (x, 1) whose low half matches the arena's: it collides
         * with arenas at 0x1xxxxxxxx (default macOS arm64 placement), not with
         * window arenas. */
        blk[1] = (uintptr_t)((UINT64_C(1) << 32) | (((uint64_t)b1 + off) & UINT64_C(0xffffffff)));
    }
#endif
    const uintptr_t data_word = blk[1];

    ivp_world_image_t img;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a1, NULL, NULL, 0u, &img), IVP_OK);
    IVP_ASSERT_EQ(img.source_base, b1);
    IVP_ASSERT_EQ(img.cross_base_safe, safe ? 1u : 0u);

    /* Same base: always allowed, relocation is the identity. */
    blk[0] = 0u;
    IVP_ASSERT_EQ(ivp_world_arena_restore(a1, &img), IVP_OK);
    IVP_ASSERT_EQ(blk[0], (uintptr_t)&blk[2]);
    IVP_ASSERT_EQ(blk[1], data_word);

    /* Another base, image not cross-base safe: refused, target untouched. */
    const uint32_t saved_safe = img.cross_base_safe;
    const size_t a2_used = ivp_world_arena_used(a2);
    img.cross_base_safe = 0u;
    IVP_ASSERT_EQ(ivp_world_arena_restore(a2, &img), IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ivp_world_arena_used(a2), a2_used);
    img.cross_base_safe = saved_safe;

    /* Another base, safe image: the pointer moves, the data word does not. */
    if (safe) {
        IVP_ASSERT_EQ(ivp_world_arena_restore(a2, &img), IVP_OK);
        const uintptr_t *blk2 = (const uintptr_t *)(b2 + off);
        IVP_ASSERT_EQ(blk2[0], b2 + off + 2u * sizeof(uintptr_t));
        IVP_ASSERT_EQ(blk2[1], data_word);
    }

    ivp_world_image_destroy(&img);
    ivp_world_arena_destroy(a1);
    ivp_world_arena_destroy(a2);
}

IVP_TEST(unchanged_bytes_can_change_relocation_mask)
{
    ivp_result_t res;
    ivp_world_arena_t *a = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_NOT_NULL(a);
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(a, NULL);
    void *mem = ivp_alloc(ivp_world_global_allocator(), 2u * IVP_COW_PAGE_SIZE);
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_NOT_NULL(mem);
    unsigned char *base = ivp_world_arena_base(a);
    uintptr_t *words = (uintptr_t *)(void *)(base + IVP_COW_PAGE_SIZE);
    const size_t top = ivp_world_arena_used(a);
    words[0] = (uintptr_t)base + top;
    words[63] = (uintptr_t)base + top + 16u;
    words[64] = words[0];
    words[IVP_COW_WORDS_PER_PAGE - 1u] = words[0];

    ivp_world_image_t small, large, filtered;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, NULL, NULL, 0u, &small), IVP_OK);
    IVP_ASSERT_EQ(small.pages[1]->reloc_mask[0], UINT64_C(1));
    scope = ivp_world_arena_tls_enter(a, NULL);
    mem = ivp_alloc(ivp_world_global_allocator(), 16u);
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_NOT_NULL(mem);
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &small, NULL, 0u, &large), IVP_OK);
    IVP_ASSERT_NE(large.pages[1], small.pages[1]);
    IVP_ASSERT_EQ(large.pages[1]->reloc_mask[0], UINT64_C(1) | (UINT64_C(1) << 63));
    IVP_ASSERT_EQ(large.pages[1]->reloc_mask[1], UINT64_C(1));

    /* Partial words at a mask boundary and a span across two pages. */
    const size_t boundary = IVP_COW_PAGE_SIZE + 64u * sizeof(uintptr_t);
    const ivp_no_reloc_span_t spans[] = {
        {boundary - 1u, boundary + 1u},
        {2u * IVP_COW_PAGE_SIZE - 1u, 2u * IVP_COW_PAGE_SIZE + 1u}
    };
    IVP_ASSERT_FALSE(ivp_world_arena_matches(a, &large, spans, 2u));
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &large, spans, 2u, &filtered), IVP_OK);
    IVP_ASSERT_NE(filtered.pages[1], large.pages[1]);
    IVP_ASSERT_EQ(filtered.pages[1]->reloc_mask[0], UINT64_C(1));
    for (size_t i = 1; i < IVP_COW_MASK_WORDS; ++i) {
        IVP_ASSERT_EQ(filtered.pages[1]->reloc_mask[i], UINT64_C(0));
    }
    IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &filtered, spans, 2u));
    IVP_ASSERT_FALSE(ivp_world_arena_matches(a, &filtered, NULL, 0u));
    ivp_world_image_destroy(&filtered);
    ivp_world_image_destroy(&large);
    ivp_world_image_destroy(&small);
    ivp_world_arena_destroy(a);
}

IVP_TEST(world_page_delta_lifetime_and_rejection)
{
    ivp_result_t res;
    ivp_world_arena_t *a = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_NOT_NULL(a);
    const size_t p = IVP_COW_PAGE_SIZE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(a, NULL);
    void *mem = ivp_alloc(ivp_world_global_allocator(), 2u * p);
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_NOT_NULL(mem);
    unsigned char *data = (unsigned char *)ivp_world_arena_base(a) + p;
    memset(data, 0x5a, p);
    ivp_world_image_t root, child, grand, dense, flat;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, NULL, NULL, 0u, &root), IVP_OK);
    data[0] = 1u;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &root, NULL, 0u, &child), IVP_OK);
    data[p - 1u] = 2u;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &child, NULL, 0u, &grand), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_arena_capture_ex(a, false, &grand, NULL, 0u, &flat), IVP_OK);
    IVP_ASSERT_EQ(flat.pages[1]->stored, p);
    ivp_world_image_destroy(&flat);
    ivp_world_image_destroy(&child);
    ivp_world_image_destroy(&root);
    memset(data, 0x77, p);
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &grand, NULL, 0u, &dense), IVP_OK);
    const size_t top = ivp_world_arena_used(a);
    ivp_world_image_t *images[] = {&grand, &dense, &grand};
    for (size_t i = 0; i < 3u; ++i) {
        ivp_world_image_t *image = images[i];
        uint16_t saved = image->pages[1]->stored;
        image->pages[1]->stored = 1u;
        data[0] = 0x88;
        IVP_ASSERT_EQ(ivp_world_arena_restore(a, image), IVP_ERR_INVALID_ARG);
        IVP_ASSERT_EQ(ivp_world_arena_used(a), top);
        IVP_ASSERT_EQ(data[0], 0x88);
        image->pages[1]->stored = saved;
        IVP_ASSERT_EQ(ivp_world_arena_restore(a, image), IVP_OK);
        IVP_ASSERT_TRUE(ivp_world_arena_matches(a, image, NULL, 0u));
        IVP_ASSERT_EQ(data[0], i == 1u ? 0x77 : 1);
        IVP_ASSERT_EQ(data[p - 1u], i == 1u ? 0x77 : 2);
    }
    ivp_world_image_destroy(&grand);
    ivp_world_image_destroy(&dense);
    ivp_world_arena_destroy(a);
}

IVP_TEST(dense_prefix_keeps_borrowed_pages_and_relocations)
{
    ivp_result_t res;
    ivp_world_arena_t *a = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_NOT_NULL(a);
    const size_t p = IVP_COW_PAGE_SIZE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(a, NULL);
    unsigned char *mem = ivp_alloc(ivp_world_global_allocator(), 32u * p);
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_NOT_NULL(mem);
    const uintptr_t base = (uintptr_t)ivp_world_arena_base(a);
    const size_t start = ((uintptr_t)mem - base + p - 1u) / p;
    unsigned char *data = (unsigned char *)(base + start * p);
    memset(data, 0x33, 30u * p);
    ivp_world_image_t root, child;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, NULL, NULL, 0u, &root), IVP_OK);
    /* Leave a shared page between dense pages, with a pointer to it
     * in the prefix that may be repacked when the last pages arrive. */
    memset(data, 0x55, p);
    memset(data + 2u * p, 0x77, 28u * p);
    uintptr_t target = (uintptr_t)(data + p);
    memcpy(data, &target, sizeof(target));
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &root, NULL, 0u, &child), IVP_OK);
    IVP_ASSERT_EQ(child.pages[start + 1u], root.pages[start + 1u]);
    size_t own = 0u;
    for (size_t i = 0; i < child.page_count; ++i)
        if (child.pages[i] != root.pages[i]) own += child.pages[i]->stored;
    IVP_ASSERT_EQ(child.unique_bytes, own);
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &root), IVP_OK);
    IVP_ASSERT_EQ(data[0], 0x33);
    ivp_world_image_destroy(&root);
    ivp_world_arena_t *b = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_NOT_NULL(b);
    ivp_world_arena_t *dst = ivp_world_arena_cross_base_safe(a) ? b : a;
    IVP_ASSERT_EQ(ivp_world_arena_prepare_snapshot(dst, &child), IVP_OK);
    ivp_world_arena_commit_snapshot(dst, &child);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(dst, &child, NULL, 0u));
    /* The checked import must produce identical bytes and relocations. */
    IVP_ASSERT_EQ(ivp_world_arena_restore(dst, &child), IVP_OK);
    unsigned char *out = (unsigned char *)ivp_world_arena_base(dst) + start * p;
    memcpy(&target, out, sizeof(target));
    IVP_ASSERT_EQ(target, (uintptr_t)(out + p));
    IVP_ASSERT_EQ(out[p - 1u], 0x55);
    IVP_ASSERT_EQ(out[p], 0x33);
    IVP_ASSERT_EQ(out[30u * p - 1u], 0x77);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(dst, &child, NULL, 0u));
    ivp_world_image_destroy(&child);
    ivp_world_arena_destroy(b);
    ivp_world_arena_destroy(a);
}

IVP_TEST(dense_word_patch_rejects_invalid_sizes_and_keeps_its_basis)
{
    ivp_result_t res;
    ivp_world_arena_t *a = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_NOT_NULL(a);
    const size_t p = IVP_COW_PAGE_SIZE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(a, NULL);
    unsigned char *mem = ivp_alloc(ivp_world_global_allocator(), 34u * p);
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_NOT_NULL(mem);
    const uintptr_t base = (uintptr_t)ivp_world_arena_base(a);
    const size_t start = ((uintptr_t)mem - base + p - 1u) / p;
    unsigned char *data = (unsigned char *)(base + start * p);
    memset(data, 0x33, 32u * p);
    ivp_world_image_t root, child;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, NULL, NULL, 0u, &root), IVP_OK);
    /* Compress a word patch both before and after the dense threshold. */
    memset(data, 0x55, 31u * p);
    memset(data + p / 2u, 0x33, p / 2u);
    memset(data + 31u * p, 0x55, p / 2u);
    uintptr_t target = (uintptr_t)(data + 31u * p);
    memcpy(data, &target, sizeof(target));
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &root, NULL, 0u, &child), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &child, NULL, 0u));
    /* This byte lies between sampled vectors. A sample hit must still
     * compare the entire reconstructed page. */
    data[23] ^= 1u;
    IVP_ASSERT_FALSE(ivp_world_arena_matches(a, &child, NULL, 0u));
    data[23] ^= 1u;
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &root), IVP_OK);
#ifdef IVP_WORLD_LZ4
    IVP_ASSERT_EQ(child.pages[start + 1u]->decoded, p);
    {
        for (size_t i = 0; i < 2u; ++i) {
            size_t index = start + 31u * i;
            ivp_cow_page_t *page = child.pages[index];
            IVP_ASSERT_EQ(page->basis, root.pages[index]);
            IVP_ASSERT_EQ(page->decoded, p / 2u + 64u);
            uint16_t saved = page->decoded;
            page->decoded = (uint16_t)(saved + 8u);
            IVP_ASSERT_EQ(ivp_world_arena_restore(a, &child), IVP_ERR_INVALID_ARG);
            IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &root, NULL, 0u));
            page->decoded = saved;

            /* A valid LZ4 stream of exactly the expected length, but
             * an empty bitmap cannot account for the payload words. */
            char empty[IVP_COW_PAGE_SIZE] = {0};
            unsigned char original[IVP_COW_PAGE_SIZE];
            uint16_t stored = page->stored;
            memcpy(original, page->data, stored);
            int n = LZ4_compress_default(empty, (char *)page->data, saved, stored);
            IVP_ASSERT_TRUE(n > 0);
            page->stored = (uint16_t)n;
            IVP_ASSERT_EQ(ivp_world_arena_validate_image(a, &child), IVP_ERR_INVALID_ARG);
            IVP_ASSERT_EQ(ivp_world_arena_restore(a, &child), IVP_ERR_INVALID_ARG);
            IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &root, NULL, 0u));
            memcpy(page->data, original, stored);
            page->stored = stored;
        }
    }
#endif
#ifdef IVP_COMPACT_WORLD_PAGES
    /* The capture hint is not part of the canonical image. */
    IVP_ASSERT_TRUE(child.pages[start]->stored < p);
    child.pages[start]->sample ^= 1u;
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &child), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &child, NULL, 0u));
    child.pages[start]->sample ^= 1u;
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &root), IVP_OK);
#endif
    ivp_world_image_destroy(&root);
    ivp_world_arena_t *b = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_NOT_NULL(b);
    ivp_world_arena_t *dst = ivp_world_arena_cross_base_safe(a) ? b : a;
    IVP_ASSERT_EQ(ivp_world_arena_restore(dst, &child), IVP_OK);
    unsigned char *out = (unsigned char *)ivp_world_arena_base(dst) + start * p;
    memcpy(&target, out, sizeof(target));
    IVP_ASSERT_EQ(target, (uintptr_t)(out + 31u * p));
    IVP_ASSERT_EQ(out[23], 0x55);
    IVP_ASSERT_EQ(out[p - 1u], 0x33);
    IVP_ASSERT_EQ(out[31u * p], 0x55);
    IVP_ASSERT_EQ(out[32u * p - 1u], 0x33);
    out[23] = 0;
    IVP_ASSERT_EQ(ivp_world_arena_prepare_snapshot(dst, &child), IVP_OK);
    ivp_world_arena_commit_snapshot(dst, &child);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(dst, &child, NULL, 0u));
    ivp_world_image_destroy(&child);
    ivp_world_arena_destroy(b);
    ivp_world_arena_destroy(a);
}

IVP_TEST(dense_growth_restores_mixed_pages_and_partial_tail)
{
    ivp_result_t res;
    ivp_world_arena_t *a = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_NOT_NULL(a);
    ivp_world_image_t root, child;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, NULL, NULL, 0u, &root), IVP_OK);

    const size_t p = IVP_COW_PAGE_SIZE;
    const size_t size = 32u * p + 37u;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(a, NULL);
    unsigned char *data = ivp_alloc(ivp_world_global_allocator(), size);
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_NOT_NULL(data);
    /* Interleave literal-heavy and repetitive blocks on both sides of
       the dense threshold. Keep a pointer in the final partial page. */
    uint32_t seed = 17u;
    for (size_t i = 0; i < size; ++i) {
        seed = seed * 1664525u + 1013904223u;
        data[i] = (i / p) % 2u ? (unsigned char)(seed >> 24) : 0x6d;
    }
    uintptr_t target = (uintptr_t)(data + 7u);
    memcpy(data + 32u * p, &target, sizeof(target));
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &root, NULL, 0u, &child), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &root), IVP_OK);
    ivp_world_image_destroy(&root);
    IVP_ASSERT_EQ(ivp_world_arena_prepare_snapshot(a, &child), IVP_OK);
    ivp_world_arena_commit_snapshot(a, &child);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &child, NULL, 0u));
    memcpy(&target, data + 32u * p, sizeof(target));
    IVP_ASSERT_EQ(target, (uintptr_t)(data + 7u));
    IVP_ASSERT_EQ(data[size - 1u], 0x6d);
    memset(data, 0, size);
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &child), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &child, NULL, 0u));
    ivp_world_image_destroy(&child);
    ivp_world_arena_destroy(a);
}

IVP_TEST(growth_reuses_only_matching_pages_from_a_sibling)
{
    ivp_result_t res;
    ivp_world_arena_t *a = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_NOT_NULL(a);
    ivp_world_image_t root, left, right;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, NULL, NULL, 0u, &root), IVP_OK);
    const size_t p = IVP_COW_PAGE_SIZE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(a, NULL);
    unsigned char *mem = ivp_alloc(ivp_world_global_allocator(), 36u * p);
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_NOT_NULL(mem);
    memset(mem, 0x31, 36u * p);
    unsigned char *base = ivp_world_arena_base(a);
    const size_t first = ((size_t)(mem - base) + p - 1u) / p;
    unsigned char *data = base + first * p;
    const uintptr_t target = (uintptr_t)(data + 42);
    memcpy(data + p, &target, sizeof(target));
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, &root, NULL, 0u, &left), IVP_OK);

    /* Same bytes but a different pointer classification must not share.
     * Dirty the suffix to force prefix compaction past a borrowed page. */
    ivp_no_reloc_span_t skip = {(first + 1u) * p, (first + 1u) * p + sizeof(target)};
    memset(data + 2u * p, 0x57, 32u * p);
    IVP_ASSERT_EQ(ivp_world_arena_capture_reusing(a, true, &root, &left, &skip, 1u, &right),
                  IVP_OK);
    IVP_ASSERT_EQ(right.pages[first], left.pages[first]);
    IVP_ASSERT_TRUE(right.pages[first + 1u] != left.pages[first + 1u]);
    IVP_ASSERT_TRUE(right.pages[first + 2u] != left.pages[first + 2u]);
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &left), IVP_OK);
    IVP_ASSERT_EQ(data[2u * p], 0x31);
    ivp_world_image_destroy(&left);
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &root), IVP_OK);
    ivp_world_image_destroy(&root);
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &right), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &right, &skip, 1u));
    IVP_ASSERT_EQ(data[0], 0x31);
    IVP_ASSERT_EQ(data[2u * p], 0x57);
    ivp_world_image_destroy(&right);
    ivp_world_arena_destroy(a);
}

IVP_TEST(shared_pages_from_different_worlds)
{
    ivp_result_t res;
    ivp_world_arena_t *a = ivp_world_arena_create(0u, &res);
    ivp_world_arena_t *b = ivp_world_arena_create(0u, &res);
    IVP_ASSERT_TRUE(a && b);
    if (!ivp_world_arena_cross_base_safe(a) || !ivp_world_arena_cross_base_safe(b)) {
        ivp_world_arena_destroy(b);
        ivp_world_arena_destroy(a);
        return;
    }
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(a, NULL);
    void *mem = ivp_alloc(ivp_world_global_allocator(), 3u * IVP_COW_PAGE_SIZE);
    ivp_world_arena_tls_leave(scope);
    IVP_ASSERT_NOT_NULL(mem);
    const uintptr_t ba = (uintptr_t)ivp_world_arena_base(a);
    const uintptr_t bb = (uintptr_t)ivp_world_arena_base(b);
    const size_t p = IVP_COW_PAGE_SIZE;
    uintptr_t *first = (uintptr_t *)(ba + p);
    uintptr_t *second = (uintptr_t *)(ba + 2u * p);
    first[0] = ba + 2u * p;
    second[0] = ba + p;
    second[1] = ba + 2u * p; /* client data that looks exactly like a pointer */
    const ivp_no_reloc_span_t skip = {2u * p + sizeof(uintptr_t), 2u * p + 2u * sizeof(uintptr_t)};
    ivp_world_image_t root, child;
    IVP_ASSERT_EQ(ivp_world_arena_capture(a, NULL, &skip, 1u, &root), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_arena_restore(b, &root), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(b, &root, &skip, 1u));
    uintptr_t *changed = (uintptr_t *)(bb + 2u * p);
    IVP_ASSERT_EQ(changed[0], bb + p);
    IVP_ASSERT_EQ(changed[1], second[1]);
    changed[0] += sizeof(uintptr_t);
    IVP_ASSERT_FALSE(ivp_world_arena_matches(b, &root, &skip, 1u));
    IVP_ASSERT_EQ(ivp_world_arena_capture(b, &root, &skip, 1u, &child), IVP_OK);
    IVP_ASSERT_EQ(child.shared_pages, child.page_count - 1u);
    IVP_ASSERT_EQ(child.pages[1], root.pages[1]);
    IVP_ASSERT_NE(child.pages[2], root.pages[2]);
    ivp_world_image_destroy(&root);
    ivp_world_arena_destroy(b);
    first[0] = 0u;
    IVP_ASSERT_EQ(ivp_world_arena_restore(a, &child), IVP_OK);
    IVP_ASSERT_EQ(first[0], ba + 2u * p);
    IVP_ASSERT_EQ(second[0], ba + p + sizeof(uintptr_t));
    IVP_ASSERT_EQ(second[1], ba + 2u * p);
    IVP_ASSERT_TRUE(ivp_world_arena_matches(a, &child, &skip, 1u));
    ivp_world_image_destroy(&child);
    ivp_world_arena_destroy(a);
}

/* ── Test 8: Bit-exact parity with raw IVP (physics_ivp.c patterns) ─────── */

typedef struct ref_body_rec {
    uint64_t                 entity_id;
    ivp_object_t            *obj;
    struct ref_body_rec     *prev_awake;
    struct ref_body_rec     *next_awake;
    ivp_collision_listener_t listener;
    struct ref_scene        *owner;
} ref_body_rec_t;

typedef struct ref_coll_log {
    int         kind; /* 1=coll, 2=fr_created, 3=fr_deleted */
    uint64_t    self_id;
    uint64_t    other_id;
    bool        self_first;
    ivp_time_t  time;
    ivp_vec3r_t point;
    ivp_vec3r_t normal;
    ivp_vec3r_t speed;
} ref_coll_log_t;

typedef struct ref_scene {
    ivp_environment_t *env;
    ref_body_rec_t    *last_awake;
    ref_coll_log_t     logs[512];
    size_t             log_count;
} ref_scene_t;

static bool ref_body_order_less(const void *a, const void *b)
{
    uint64_t ia = a ? ((const ref_body_rec_t *)a)->entity_id : 0u;
    uint64_t ib = b ? ((const ref_body_rec_t *)b)->entity_id : 0u;
    return ia < ib;
}

static void ref_remove_awake(ref_body_rec_t *b)
{
    if (b->next_awake) b->next_awake->prev_awake = b->prev_awake;
    else if (b->owner->last_awake == b) b->owner->last_awake = b->prev_awake;
    if (b->prev_awake) b->prev_awake->next_awake = b->next_awake;
    b->prev_awake = b->next_awake = NULL;
}

static void ref_on_revived(ivp_listener_object_t *l, ivp_event_object_t *ev)
{
    (void)l;
    ref_body_rec_t *b = (ref_body_rec_t *)ivp_object_get_client_data(ev->real_object);
    if (!b || ivp_object_is_unmoveable(ev->real_object)) return;
    if (b->next_awake || b->owner->last_awake == b) return;
    b->prev_awake = b->owner->last_awake;
    if (b->owner->last_awake) b->owner->last_awake->next_awake = b;
    b->owner->last_awake = b;
}

static void ref_on_left(ivp_listener_object_t *l, ivp_event_object_t *ev)
{
    (void)l;
    ref_body_rec_t *b = (ref_body_rec_t *)ivp_object_get_client_data(ev->real_object);
    if (b) ref_remove_awake(b);
}

static void ref_on_post_coll(void *ctx, const ivp_collision_event_t *ev)
{
    ref_body_rec_t *b = (ref_body_rec_t *)ctx;
    ref_scene_t *s = b->owner;
    if (s->log_count >= 512u) return;
    ivp_object_t *other = (ev->obj_a == b->obj) ? ev->obj_b : ev->obj_a;
    const ref_body_rec_t *ob = other ? (const ref_body_rec_t *)ivp_object_get_client_data(other) : NULL;
    ref_coll_log_t *e = &s->logs[s->log_count++];
    memset(e, 0, sizeof(*e));
    e->kind = 1;
    e->self_id = b->entity_id;
    e->other_id = ob ? ob->entity_id : 0u;
    e->self_first = (ev->obj_a == b->obj);
    e->time = ivp_environment_get_time(s->env);
    e->point = ev->contact_point;
    e->normal = ev->contact_normal;
    e->speed = ev->speed;
}

static void ref_on_fr_created(void *ctx, const ivp_friction_event_t *ev)
{
    ref_body_rec_t *b = (ref_body_rec_t *)ctx;
    ref_scene_t *s = b->owner;
    if (s->log_count >= 512u) return;
    ivp_object_t *other = (ev->obj_a == b->obj) ? ev->obj_b : ev->obj_a;
    const ref_body_rec_t *ob = other ? (const ref_body_rec_t *)ivp_object_get_client_data(other) : NULL;
    ref_coll_log_t *e = &s->logs[s->log_count++];
    memset(e, 0, sizeof(*e));
    e->kind = 2;
    e->self_id = b->entity_id;
    e->other_id = ob ? ob->entity_id : 0u;
    e->self_first = (ev->obj_a == b->obj);
    e->time = ivp_environment_get_time(s->env);
}

static void ref_on_fr_deleted(void *ctx, const ivp_friction_event_t *ev)
{
    ref_body_rec_t *b = (ref_body_rec_t *)ctx;
    ref_scene_t *s = b->owner;
    if (s->log_count >= 512u) return;
    ivp_object_t *other = (ev->obj_a == b->obj) ? ev->obj_b : ev->obj_a;
    const ref_body_rec_t *ob = other ? (const ref_body_rec_t *)ivp_object_get_client_data(other) : NULL;
    ref_coll_log_t *e = &s->logs[s->log_count++];
    memset(e, 0, sizeof(*e));
    e->kind = 3;
    e->self_id = b->entity_id;
    e->other_id = ob ? ob->entity_id : 0u;
    e->self_first = (ev->obj_a == b->obj);
    e->time = ivp_environment_get_time(s->env);
}

typedef struct ref_force_ctx {
    ivp_object_t *obj;
    ivp_vec3r_t   pos_cs;
    ivp_vec3r_t   force_ws;
} ref_force_ctx_t;

static void ref_force_controller(const ivp_event_sim_t *event_sim, ivp_object_t *obj, void *ctx)
{
    (void)obj;
    ref_force_ctx_t *f = (ref_force_ctx_t *)ctx;
    ivp_core_t *core = ivp_object_get_core(f->obj);
    ivp_transform_r_t m;
    ivp_core_calc_at_matrix(core, ivp_environment_get_time(event_sim->environment), &m);
    ivp_vec3r_t local;
    ivp_transform_inv_dir(&local, &m, &f->force_ws);
    const ivp_vec3f_t point_cs = ivp_vec3f_from_r(&f->pos_cs);
    const ivp_vec3f_t force_cs = ivp_vec3f_from_r(&local);
    const ivp_vec3f_t force_ws = ivp_vec3f_from_r(&f->force_ws);
    ivp_core_async_push_core(core, &point_cs, &force_cs, &force_ws);
}

IVP_TEST(physics_ivp_constraints_forces_and_impulses_bit_exact_parity)
{
    ivp_result_t res = IVP_OK;
    ivp_shape_t *ground_sh = make_box_shape(16.0f, 0.5f, 16.0f);
    ivp_shape_t *box_sh = make_box_shape(0.45f, 0.45f, 0.45f);
    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.45), &res);
    IVP_ASSERT_TRUE(ground_sh && box_sh && ball_sh && res == IVP_OK);

    const ivp_vec3r_t grav = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-9.81), IVP_REAL(0.0));

    /* 1. Build raw IVP reference environment following physics_ivp.c exactly */
    ref_scene_t rscene;
    memset(&rscene, 0, sizeof(rscene));
    ivp_environment_config_t ecfg;
    ivp_environment_config_init(&ecfg);
    ecfg.gravity = grav;
    ecfg.disable_performance_counter = true;
    rscene.env = ivp_environment_create(&ecfg);
    IVP_ASSERT_TRUE(rscene.env != NULL);
    ivp_environment_set_client_data_compare(rscene.env, ref_body_order_less);
    ivp_environment_set_gravity(rscene.env, &grav);
    ivp_listener_object_t ref_obj_l;
    memset(&ref_obj_l, 0, sizeof(ref_obj_l));
    ref_obj_l.event_object_revived = ref_on_revived;
    ref_obj_l.event_object_frozen = ref_on_left;
    ref_obj_l.event_object_deleted = ref_on_left;
    ivp_environment_add_listener_object_global(rscene.env, &ref_obj_l);

    /* 2. Build ivp_world_t with matching config */
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = grav;
    wcfg.collision_filter = IVP_WORLD_FILTER_NONE;
    ivp_world_t *w = ivp_world_create(&wcfg, &res);
    IVP_ASSERT_TRUE(w != NULL && res == IVP_OK);

    /* Create 6 matching bodies:
     *   0: static ground (y = -3.0)
     *   1: hinged box (limited rotation)
     *   2: slider box (limited translation)
     *   3: two-anchor tense ball-socket box
     *   4: spring-coupled ball
     *   5: core-impulse-force + listened colliding ball */
    enum { NB = 6 };
    ref_body_rec_t rb[NB];
    ivp_body_h_t   wb[NB];
    memset(rb, 0, sizeof(rb));
    const uint64_t ids[NB] = { 10u, 20u, 30u, 40u, 50u, 60u };
    ivp_shape_t *shapes[NB] = { ground_sh, box_sh, box_sh, box_sh, ball_sh, ball_sh };
    const bool unmov[NB] = { true, false, false, false, false, false };
    const ivp_real_t masses[NB] = { 1.0, 2.0, 1.5, 2.5, 1.2, 1.8 };
    const ivp_vec3r_t positions[NB] = {
        ivp_vec3r(0.0, -3.0, 0.0),
        ivp_vec3r(-4.0, 1.0, 0.0),
        ivp_vec3r(0.0, 1.0, 0.0),
        ivp_vec3r(4.0, 1.0, 0.0),
        ivp_vec3r(-2.0, -1.5, 2.0),
        ivp_vec3r(2.0, -1.6, 2.0)
    };
    const char *nocoll[NB] = { "", "", "", "", "grp1", "grp2" };

    for (int i = 0; i < NB; ++i) {
        rb[i].entity_id = ids[i];
        rb[i].owner = &rscene;
        ivp_object_template_t ot;
        ivp_object_template_init(&ot);
        ot.type = (ivp_shape_kind(shapes[i]) == IVP_SHAPE_BALL) ? IVP_OBJECT_BALL : IVP_OBJECT_POLYGON;
        ot.ball_radius = ivp_shape_ball_radius(shapes[i]);
        ot.mass = masses[i];
        ot.material = ivp_material_default();
        ot.material.friction = IVP_REAL(0.6);
        ot.material.elasticity = IVP_REAL(0.35);
        ot.physical_unmoveable = unmov[i];
        ot.rot_inertia_is_factor = true;
        ot.speed_damp_factor = IVP_REAL(0.02);
        ot.rot_speed_damp_factor = ivp_vec3r(0.02, 0.02, 0.02);
        ot.position = positions[i];
        ot.nocoll_group_ident = nocoll[i][0] ? nocoll[i] : NULL;
        ot.client_data = &rb[i];
        ot.enable_collision_detection = true;
        ot.start_in_simulation = false;
        rb[i].obj = ivp_environment_create_object(rscene.env, &ot, ivp_shape_surman(shapes[i]));
        IVP_ASSERT_TRUE(rb[i].obj != NULL);
        if (!unmov[i]) ivp_object_ensure_in_simulation(rb[i].obj);

        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = shapes[i];
        bd.client_id = ids[i];
        bd.mass = masses[i];
        bd.material.friction = IVP_REAL(0.6);
        bd.material.elasticity = IVP_REAL(0.35);
        bd.unmovable = unmov[i];
        bd.speed_damp_factor = IVP_REAL(0.02);
        bd.rot_speed_damp_factor = ivp_vec3r(0.02, 0.02, 0.02);
        bd.position = positions[i];
        if (nocoll[i][0]) {
            memcpy(bd.nocoll_group_ident, nocoll[i], strlen(nocoll[i]) + 1u);
        }
        bd.enable_collision = true;
        bd.start_in_simulation = false;
        bd.listen_collisions = false;
        wb[i] = ivp_world_create_body(w, &bd, &res);
        IVP_ASSERT_EQ(res, IVP_OK);
        if (!unmov[i]) {
            IVP_ASSERT_EQ(ivp_world_body_ensure_in_simulation(w, wb[i]), IVP_OK);
        }
    }

    /* Enable dynamic collision listening on BOTH ground (body 0) and body 5
     * to verify dual-listener ordering (obj_a first, then obj_b) matches raw IVP. */
    ivp_collision_listener_init(&rb[0].listener,
                                IVP_COLLISION_CB_POST_COLLISION |
                                    IVP_COLLISION_CB_FRICTION_CREATED |
                                    IVP_COLLISION_CB_FRICTION_DELETED,
                                &rb[0]);
    rb[0].listener.post_collision_fn = ref_on_post_coll;
    rb[0].listener.friction_created_fn = ref_on_fr_created;
    rb[0].listener.friction_deleted_fn = ref_on_fr_deleted;
    IVP_ASSERT_EQ(ivp_object_add_collision_listener(rb[0].obj, &rb[0].listener), 0);

    ivp_collision_listener_init(&rb[5].listener,
                                IVP_COLLISION_CB_POST_COLLISION |
                                    IVP_COLLISION_CB_FRICTION_CREATED |
                                    IVP_COLLISION_CB_FRICTION_DELETED,
                                &rb[5]);
    rb[5].listener.post_collision_fn = ref_on_post_coll;
    rb[5].listener.friction_created_fn = ref_on_fr_created;
    rb[5].listener.friction_deleted_fn = ref_on_fr_deleted;
    IVP_ASSERT_EQ(ivp_object_add_collision_listener(rb[5].obj, &rb[5].listener), 0);

    IVP_ASSERT_TRUE(!ivp_world_body_get_listen_collisions(w, wb[0]));
    IVP_ASSERT_TRUE(!ivp_world_body_get_listen_collisions(w, wb[5]));
    IVP_ASSERT_EQ(ivp_world_body_set_listen_collisions(w, wb[0], true), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_set_listen_collisions(w, wb[5], true), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_body_get_listen_collisions(w, wb[0]));
    IVP_ASSERT_TRUE(ivp_world_body_get_listen_collisions(w, wb[5]));

    /* Joint 1: Limited Hinge between ground (0) and body 1 */
    const ivp_vec3r_t h_anchor = ivp_vec3r(-4.0, 2.2, 0.0);
    const ivp_vec3r_t h_axis = ivp_vec3r(0.0, 0.0, 1.0);
    ivp_constraint_state_t ref_hinge;
    {
        ivp_constraint_template_t ct;
        ivp_constraint_template_init(&ct);
        ivp_constraint_template_set_constraint_ws(&ct, rb[0].obj, &h_anchor, &h_axis, 3u, 2u, rb[1].obj, NULL);
        ivp_constraint_template_limit_axis(&ct, 5, IVP_REAL(-0.35), IVP_REAL(0.45));
        ivp_constraint_init_from_template(&ref_hinge, &ct);
        IVP_ASSERT_TRUE(ivp_controller_handle_is_valid(
            ivp_environment_add_controller(rscene.env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &ref_hinge)));
    }
    ivp_joint_desc_t jd;
    ivp_joint_desc_init(&jd, IVP_JOINT_HINGE);
    jd.body_a = wb[0];
    jd.body_b = wb[1];
    jd.anchor_ws = h_anchor;
    jd.axis_ws = h_axis;
    jd.axis_limited = true;
    jd.axis_lower = IVP_REAL(-0.35);
    jd.axis_upper = IVP_REAL(0.45);
    ivp_joint_h_t w_hinge = ivp_world_create_joint(w, &jd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Joint 2: Limited Slider between ground (0) and body 2 */
    const ivp_vec3r_t s_anchor = ivp_vec3r(0.0, 1.0, 0.0);
    const ivp_vec3r_t s_axis = ivp_vec3r(0.6, 0.8, 0.0);
    ivp_constraint_state_t ref_slider;
    {
        ivp_constraint_template_t ct;
        ivp_constraint_template_init(&ct);
        ivp_constraint_template_set_constraint_ws(&ct, rb[0].obj, &s_anchor, &s_axis, 2u, 3u, rb[2].obj, NULL);
        ivp_constraint_template_limit_axis(&ct, 2, IVP_REAL(-0.4), IVP_REAL(0.5));
        ivp_constraint_init_from_template(&ref_slider, &ct);
        IVP_ASSERT_TRUE(ivp_controller_handle_is_valid(
            ivp_environment_add_controller(rscene.env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &ref_slider)));
    }
    ivp_joint_desc_init(&jd, IVP_JOINT_SLIDER);
    jd.body_a = wb[0];
    jd.body_b = wb[2];
    jd.anchor_ws = s_anchor;
    jd.axis_ws = s_axis;
    jd.axis_limited = true;
    jd.axis_lower = IVP_REAL(-0.4);
    jd.axis_upper = IVP_REAL(0.5);
    ivp_joint_h_t w_slider = ivp_world_create_joint(w, &jd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Joint 3: Two-anchor tense ball socket between ground (0) and body 3 */
    const ivp_vec3r_t tb_a = ivp_vec3r(4.0, 2.0, 0.0);
    const ivp_vec3r_t tb_b = ivp_vec3r(4.2, 1.6, 0.1);
    ivp_constraint_state_t ref_tense;
    {
        ivp_transform_r_t ref_m;
        ivp_object_get_m_world_f_object_AT(rb[0].obj, &ref_m);
        ivp_vec3r_t a_os, d_os;
        ivp_vec3r_t delta = ivp_vec3r(tb_b.k[0] - tb_a.k[0], tb_b.k[1] - tb_a.k[1], tb_b.k[2] - tb_a.k[2]);
        ivp_transform_inv_point(&a_os, &ref_m, &tb_a);
        ivp_transform_inv_dir(&d_os, &ref_m, &delta);
        ivp_constraint_template_t ct;
        ivp_constraint_template_init(&ct);
        ivp_constraint_template_set_ballsocket_tense_Ros(&ct, rb[0].obj, &a_os, rb[3].obj, &d_os);
        ivp_constraint_init_from_template(&ref_tense, &ct);
        IVP_ASSERT_TRUE(ivp_controller_handle_is_valid(
            ivp_environment_add_controller(rscene.env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &ref_tense)));
    }
    ivp_joint_desc_init(&jd, IVP_JOINT_BALL_SOCKET_TENSE);
    jd.body_a = wb[0];
    jd.body_b = wb[3];
    jd.use_world_anchor = true;
    jd.anchor_ws = tb_a;
    jd.anchor_b_ws = tb_b;
    ivp_joint_h_t w_tense = ivp_world_create_joint(w, &jd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Joint 4: World-space Spring between ground (0) and ball 4 */
    const ivp_vec3r_t sp_a = ivp_vec3r(-2.0, 0.0, 2.0);
    const ivp_vec3r_t sp_b = ivp_vec3r(-2.0, -1.2, 2.0);
    ivp_spring_state_t ref_spring;
    {
        ivp_transform_r_t ma, mb;
        ivp_object_get_m_world_f_object_AT(rb[0].obj, &ma);
        ivp_object_get_m_world_f_object_AT(rb[4].obj, &mb);
        ivp_vec3r_t a_os, b_os;
        ivp_transform_inv_point(&a_os, &ma, &sp_a);
        ivp_transform_inv_point(&b_os, &mb, &sp_b);
        ivp_spring_state_init(&ref_spring);
        ivp_spring_state_setup(&ref_spring, rb[0].obj, &a_os, rb[4].obj, &b_os,
                               IVP_REAL(28.0), IVP_REAL(1.5), IVP_REAL(1.0));
        ref_spring.rel_pos_damp = (ivp_real_t)0.25f;
        IVP_ASSERT_TRUE(ivp_controller_handle_is_valid(
            ivp_environment_add_controller(rscene.env, IVP_CP_ACTUATOR, ivp_controller_spring, &ref_spring)));
    }
    ivp_joint_desc_init(&jd, IVP_JOINT_SPRING);
    jd.body_a = wb[0];
    jd.body_b = wb[4];
    jd.use_world_anchor = true;
    jd.anchor_ws = sp_a;
    jd.anchor_b_ws = sp_b;
    jd.stiffness = IVP_REAL(28.0);
    jd.spring_damping = IVP_REAL(1.5);
    jd.rest_length = IVP_REAL(1.0);
    jd.rel_pos_damp = (ivp_real_t)0.25f;
    ivp_joint_h_t w_spring = ivp_world_create_joint(w, &jd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* Joint 5: Core-impulse constant force on body 5 with world anchor converted to core space */
    const ivp_vec3r_t f_world_pt = ivp_vec3r(2.05, -1.5, 2.0);
    const ivp_vec3r_t f_vec = ivp_vec3r(0.18, 0.0, -0.09);
    ref_force_ctx_t ref_fctx;
    {
        ivp_transform_r_t cm;
        ivp_core_calc_at_matrix(ivp_object_get_core(rb[5].obj),
                                ivp_environment_get_time(rscene.env), &cm);
        ivp_transform_inv_point(&ref_fctx.pos_cs, &cm, &f_world_pt);
        ref_fctx.force_ws = f_vec;
        ref_fctx.obj = rb[5].obj;
        ivp_controller_handle_t fc = ivp_environment_create_core_controller(
            rscene.env, IVP_CP_ACTUATOR, ref_force_controller, &ref_fctx);
        IVP_ASSERT_TRUE(ivp_controller_handle_is_valid(fc));
        IVP_ASSERT_TRUE(ivp_environment_add_controller_to_core(rscene.env, fc, rb[5].obj));
    }
    ivp_joint_desc_init(&jd, IVP_JOINT_CORE_IMPULSE_FORCE);
    jd.body_a = wb[5]; /* test body_a fallback when body_b is invalid */
    jd.use_world_anchor = true;
    jd.anchor_ws = f_world_pt;
    jd.force_ws = f_vec;
    ivp_joint_h_t w_force = ivp_world_create_joint(w, &jd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_world_joint_count(w), (size_t)5);
    IVP_ASSERT_TRUE(ivp_joint_h_eq(w_hinge, w_hinge));

    /* Apply an explicit core-space impulse to body 1 (NeMo2 projection path) */
    const ivp_vec3f_t push_pt = ivp_vec3f(0.1f, -0.2f, 0.05f);
    const ivp_vec3r_t push_ws = ivp_vec3r(2.5, 0.4, -0.8);
    {
        ivp_transform_r_t o2w;
        ivp_object_get_m_world_f_object_AT(rb[1].obj, &o2w);
        ivp_vec3r_t local;
        ivp_transform_inv_dir(&local, &o2w, &push_ws);
        const ivp_vec3f_t lf = ivp_vec3f_from_r(&local);
        const ivp_vec3f_t wf = ivp_vec3f_from_r(&push_ws);
        ivp_core_async_push_core(ivp_object_get_core(rb[1].obj), &push_pt, &lf, &wf);
    }
    IVP_ASSERT_EQ(ivp_world_body_apply_impulse_core_ws(w, wb[1], &push_pt, &push_ws), IVP_OK);

    /* Step both worlds 90 frames of 1/60s and compare events + states bit-for-bit */
    ref_coll_log_t wlogs[512];
    size_t wlog_count = 0u;
    const ivp_real_t dt = (ivp_real_t)(1.0 / 60.0);
    for (int step = 0; step < 90; ++step) {
        ivp_environment_simulate_dtime(rscene.env, dt);
        IVP_ASSERT_EQ(ivp_world_step_dtime(w, dt), IVP_OK);

        ivp_world_event_t evs[64];
        size_t n;
        while ((n = ivp_world_poll_events(w, evs, 64u)) > 0u) {
            for (size_t k = 0; k < n; ++k) {
                const ivp_world_event_t *e = &evs[k];
                if (e->kind != IVP_WORLD_EVENT_COLLISION &&
                    e->kind != IVP_WORLD_EVENT_FRICTION_CREATED &&
                    e->kind != IVP_WORLD_EVENT_FRICTION_DELETED) {
                    continue;
                }
                if ((e->flags & IVP_WORLD_EVENT_FLAG_LISTEN_A) && wlog_count < 512u) {
                    ref_coll_log_t *dst = &wlogs[wlog_count++];
                    memset(dst, 0, sizeof(*dst));
                    dst->kind = (int)e->kind;
                    dst->self_id = e->client_id_a;
                    dst->other_id = e->client_id_b;
                    dst->self_first = true;
                    dst->time = e->time;
                    if (e->kind == IVP_WORLD_EVENT_COLLISION) {
                        dst->point = e->contact_point_ws;
                        dst->normal = e->contact_normal_ws;
                        dst->speed = e->contact_speed_ws;
                    }
                }
                if ((e->flags & IVP_WORLD_EVENT_FLAG_LISTEN_B) && wlog_count < 512u) {
                    ref_coll_log_t *dst = &wlogs[wlog_count++];
                    memset(dst, 0, sizeof(*dst));
                    dst->kind = (int)e->kind;
                    dst->self_id = e->client_id_b;
                    dst->other_id = e->client_id_a;
                    dst->self_first = false;
                    dst->time = e->time;
                    if (e->kind == IVP_WORLD_EVENT_COLLISION) {
                        dst->point = e->contact_point_ws;
                        dst->normal = e->contact_normal_ws;
                        dst->speed = e->contact_speed_ws;
                    }
                }
            }
        }
    }

    /* Diagnostics must match 0-bit */
    const double r_now = (double)ivp_environment_get_time(rscene.env);
    const double w_now = (double)ivp_world_time(w);
    IVP_ASSERT_EQ(memcmp(&r_now, &w_now, sizeof(double)), 0);
    const double r_next = (double)ivp_environment_get_next_psi_time(rscene.env);
    const double w_next = (double)ivp_world_next_psi_time(w);
    IVP_ASSERT_EQ(memcmp(&r_next, &w_next, sizeof(double)), 0);
    IVP_ASSERT_EQ((int)ivp_world_movement_check_countdown(w),
                  (int)ivp_environment_get_movement_check_countdown(rscene.env));

    /* Every body's last-PSI state, AT object transform, and AT core transform must match 0-bit */
    for (int i = 0; i < NB; ++i) {
        ivp_world_body_state_t ws_st;
        IVP_ASSERT_EQ(ivp_world_body_get_state(w, wb[i], &ws_st), IVP_OK);
        ivp_vec3r_t rpos, rvel;
        ivp_quatr_t rq;
        ivp_vec3f_t rspin;
        ivp_object_get_position(rb[i].obj, &rpos);
        ivp_object_get_orientation(rb[i].obj, &rq);
        ivp_object_get_speed(rb[i].obj, &rvel);
        ivp_object_get_rot_speed(rb[i].obj, &rspin);
        IVP_ASSERT_EQ(ws_st.client_id, rb[i].entity_id);
        IVP_ASSERT_EQ((int)ws_st.movement_state, (int)rb[i].obj->object_movement_state);
        IVP_ASSERT_EQ(ws_st.unmovable, ivp_object_is_unmoveable(rb[i].obj));
        IVP_ASSERT_EQ(memcmp(ws_st.position.k, rpos.k, sizeof(rpos.k)), 0);
        IVP_ASSERT_EQ(memcmp(&ws_st.orientation, &rq, sizeof(rq)), 0);
        IVP_ASSERT_EQ(memcmp(ws_st.linear_velocity.k, rvel.k, sizeof(rvel.k)), 0);
        IVP_ASSERT_EQ(memcmp(ws_st.angular_velocity.k, rspin.k, sizeof(rspin.k)), 0);

        ivp_transform_r_t r_at, w_at, r_cat, w_cat;
        ivp_object_get_m_world_f_object_AT(rb[i].obj, &r_at);
        IVP_ASSERT_EQ(ivp_world_body_get_transform_at(w, wb[i], &w_at), IVP_OK);
        IVP_ASSERT_EQ(memcmp(r_at.pos.k, w_at.pos.k, sizeof(r_at.pos.k)), 0);
        for (int row = 0; row < 3; ++row) {
            IVP_ASSERT_EQ(memcmp(r_at.rot.rows[row].k, w_at.rot.rows[row].k,
                                 sizeof(r_at.rot.rows[row].k)), 0);
        }

        ivp_core_calc_at_matrix(ivp_object_get_core(rb[i].obj),
                                ivp_environment_get_time(rscene.env), &r_cat);
        IVP_ASSERT_EQ(ivp_world_body_get_core_transform_at(w, wb[i], &w_cat), IVP_OK);
        IVP_ASSERT_EQ(memcmp(r_cat.pos.k, w_cat.pos.k, sizeof(r_cat.pos.k)), 0);
        for (int row = 0; row < 3; ++row) {
            IVP_ASSERT_EQ(memcmp(r_cat.rot.rows[row].k, w_cat.rot.rows[row].k,
                                 sizeof(r_cat.rot.rows[row].k)), 0);
        }
    }

    /* Reverse-revival awake order must match raw CKIpionManager linked list identically */
    ivp_body_h_t awake_rev[NB];
    size_t n_awake_rev = ivp_world_list_awake_bodies_revival_order(w, awake_rev, NB);
    IVP_ASSERT_EQ(n_awake_rev, ivp_world_awake_body_count(w));
    size_t ref_awake_n = 0u;
    for (ref_body_rec_t *cur = rscene.last_awake; cur != NULL; cur = cur->prev_awake) {
        if (ivp_object_is_unmoveable(cur->obj) || ivp_object_is_frozen(cur->obj)) continue;
        IVP_ASSERT_TRUE(ref_awake_n < n_awake_rev);
        uint64_t cid = 0u;
        IVP_ASSERT_EQ(ivp_world_body_client_id(w, awake_rev[ref_awake_n], &cid), IVP_OK);
        IVP_ASSERT_EQ(cid, cur->entity_id);
        ref_awake_n++;
    }
    IVP_ASSERT_EQ(ref_awake_n, n_awake_rev);
    IVP_ASSERT_TRUE(n_awake_rev > 0u);

    /* Collision & friction event log (timestamps, 3D speed, normals, points) must match 0-bit */
    IVP_ASSERT_TRUE(rscene.log_count > 0u);
    IVP_ASSERT_EQ(wlog_count, rscene.log_count);
    for (size_t i = 0; i < rscene.log_count; ++i) {
        IVP_ASSERT_EQ(wlogs[i].kind, rscene.logs[i].kind);
        IVP_ASSERT_EQ(wlogs[i].self_id, rscene.logs[i].self_id);
        IVP_ASSERT_EQ(wlogs[i].other_id, rscene.logs[i].other_id);
        IVP_ASSERT_EQ(wlogs[i].self_first, rscene.logs[i].self_first);
        IVP_ASSERT_EQ(memcmp(&wlogs[i].time, &rscene.logs[i].time, sizeof(ivp_time_t)), 0);
        if (wlogs[i].kind == 1) {
            IVP_ASSERT_EQ(memcmp(wlogs[i].point.k, rscene.logs[i].point.k, sizeof(wlogs[i].point.k)), 0);
            IVP_ASSERT_EQ(memcmp(wlogs[i].normal.k, rscene.logs[i].normal.k, sizeof(wlogs[i].normal.k)), 0);
            IVP_ASSERT_EQ(memcmp(wlogs[i].speed.k, rscene.logs[i].speed.k, sizeof(wlogs[i].speed.k)), 0);
        }
    }

    /* Cross-world CoW snapshot & restore preserves all 5 new joint types with 0-bit parity */
    ivp_world_snapshot_t *snap = ivp_world_capture(w, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(w, snap));
    ivp_world_t *w2 = ivp_world_create(&wcfg, &res);
    IVP_ASSERT_TRUE(w2 != NULL && res == IVP_OK);
    if (ivp_world_snapshot_is_portable(snap)) {
        IVP_ASSERT_EQ(ivp_world_prepare_restore(w2, snap), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_restore(w2, snap), IVP_OK);
        IVP_ASSERT_TRUE(ivp_world_matches_snapshot(w2, snap));
        for (int step = 0; step < 45; ++step) {
            IVP_ASSERT_EQ(ivp_world_step_dtime(w, dt), IVP_OK);
            IVP_ASSERT_EQ(ivp_world_step_dtime(w2, dt), IVP_OK);
        }
        IVP_ASSERT_EQ(ivp_world_state_hash(w), ivp_world_state_hash(w2));
    }

    (void)w_slider;
    (void)w_tense;
    (void)w_spring;
    (void)w_force;
    ivp_world_snapshot_release(snap);
    ivp_world_destroy(w2);
    ivp_world_destroy(w);
    ivp_environment_destroy(rscene.env);
    ivp_shape_release(ground_sh);
    ivp_shape_release(box_sh);
    ivp_shape_release(ball_sh);
}

/* ── Test 9: Phantom-based buoyancy parity, CoW, deletion & OOM rollback ── */

static void ref_buoy_deleted_noop(void *ctx, ivp_buoyancy_attacher_t *att)
{
    (void)att;
    *(ivp_buoyancy_attacher_t **)ctx = NULL;
}

IVP_TEST(phantom_buoyancy_parity_deletion_and_rollback)
{
    ivp_result_t res = IVP_OK;
    ivp_shape_t *basin_sh = make_box_shape(6.0f, 3.0f, 6.0f);
    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.5), &res);
    ivp_shape_t *box_sh = make_box_shape(0.4f, 0.4f, 0.4f);
    IVP_ASSERT_TRUE(basin_sh && ball_sh && box_sh && res == IVP_OK);

    const ivp_vec3r_t grav = ivp_vec3r(0.0, -9.81, 0.0);
    const ivp_vec3r_t out_normal = ivp_vec3r(0.0, 1.0, 0.0); /* Y-up: liquid for y < 0 */
    const ivp_real_t  height = IVP_REAL(0.0);
    const ivp_vec3r_t current = ivp_vec3r(1.2, 0.0, -0.5);

    /* Raw reference IVP environment */
    ivp_environment_config_t ecfg;
    ivp_environment_config_init(&ecfg);
    ecfg.gravity = grav;
    ecfg.disable_performance_counter = true;
    ivp_environment_t *env = ivp_environment_create(&ecfg);
    IVP_ASSERT_TRUE(env != NULL);

    ivp_object_template_t ot;
    ivp_object_template_init(&ot);
    ot.type = IVP_OBJECT_POLYGON;
    ot.physical_unmoveable = true;
    ot.position = ivp_vec3r(0.0, -3.0, 0.0);
    ot.start_in_simulation = false;
    ivp_object_t *r_basin = ivp_environment_create_object(env, &ot, ivp_shape_surman(basin_sh));
    IVP_ASSERT_TRUE(r_basin != NULL);

    ivp_template_phantom_t pt;
    ivp_template_phantom_init(&pt);
    pt.manage_intruding_cores = true;
    ivp_controller_phantom_t *r_ph = ivp_object_convert_to_phantom(r_basin, &pt);
    IVP_ASSERT_TRUE(r_ph != NULL);
    ivp_set_active_t *r_cores = ivp_controller_phantom_get_intruding_cores(r_ph);
    IVP_ASSERT_TRUE(r_cores != NULL);

    ivp_liquid_surface_simple_t r_surf;
    ivp_liquid_surface_simple_init_plane(&r_surf, &out_normal, height, IVP_REAL(2.2));
    r_surf.flow_velocity = current;
    ivp_buoyancy_state_t r_bt;
    ivp_buoyancy_init_plane(&r_bt, &out_normal, height, IVP_REAL(2.2));
    ivp_buoyancy_set_liquid_surface(&r_bt, &r_surf.base);
    r_bt.linear_drag = IVP_REAL(0.15);
    r_bt.friction_damp_factor = IVP_REAL(0.08);
    r_bt.angular_drag = IVP_REAL(0.02);
    r_bt.torque_factor = IVP_REAL(0.8);
    r_bt.viscosity_factor = IVP_REAL(0.03);
    r_bt.viscosity_input_factor = IVP_REAL(1.5);
    ivp_buoyancy_attacher_t *r_att = ivp_buoyancy_attacher_create(env, &r_bt, r_cores);
    IVP_ASSERT_TRUE(r_att != NULL);
    ivp_buoyancy_attacher_set_deleted_listener(r_att, ref_buoy_deleted_noop, &r_att);

    ivp_object_template_init(&ot);
    ot.type = IVP_OBJECT_BALL;
    ot.ball_radius = IVP_REAL(0.5);
    ot.mass = IVP_REAL(0.7);
    ot.position = ivp_vec3r(-1.0, -0.8, 0.0);
    ot.start_in_simulation = false;
    ivp_object_t *r_ball = ivp_environment_create_object(env, &ot, ivp_shape_surman(ball_sh));
    ivp_object_ensure_in_simulation(r_ball);

    ivp_object_template_init(&ot);
    ot.type = IVP_OBJECT_POLYGON;
    ot.mass = IVP_REAL(0.6);
    ot.position = ivp_vec3r(1.0, -0.7, 0.0);
    ot.start_in_simulation = false;
    ivp_object_t *r_box = ivp_environment_create_object(env, &ot, ivp_shape_surman(box_sh));
    ivp_object_ensure_in_simulation(r_box);

    /* Matching ivp_world_t with phantom-based liquid */
    ivp_world_config_t wcfg;
    ivp_world_config_init(&wcfg);
    wcfg.gravity = grav;
    wcfg.collision_filter = IVP_WORLD_FILTER_NONE;
    ivp_world_t *w = ivp_world_create(&wcfg, &res);
    IVP_ASSERT_TRUE(w != NULL && res == IVP_OK);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = basin_sh;
    bd.client_id = 1u;
    bd.unmovable = true;
    bd.start_in_simulation = false;
    bd.listen_collisions = false;
    bd.position = ivp_vec3r(0.0, -3.0, 0.0);
    ivp_body_h_t w_basin = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(!ivp_world_body_is_phantom(w, w_basin));

    ivp_liquid_desc_t ld;
    ivp_liquid_desc_init(&ld, IVP_REAL(0.0), IVP_REAL(2.2));
    ld.phantom_body = w_basin;
    ld.surface_normal = out_normal;
    ld.surface_height = height;
    ld.flow_velocity = current;
    ld.linear_drag = IVP_REAL(0.15);
    ld.friction_damp_factor = IVP_REAL(0.08);
    ld.angular_drag = IVP_REAL(0.02);
    ld.torque_factor = IVP_REAL(0.8);
    ld.viscosity_factor = IVP_REAL(0.03);
    ld.viscosity_input_factor = IVP_REAL(1.5);
    ivp_liquid_h_t w_liq = ivp_world_create_liquid(w, &ld, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_body_is_phantom(w, w_basin));
    IVP_ASSERT_TRUE(ivp_world_liquid_is_alive(w, w_liq));
    IVP_ASSERT_TRUE(ivp_liquid_h_eq(w_liq, w_liq));
    IVP_ASSERT_EQ(ivp_world_liquid_count(w), (size_t)1);

    ivp_body_desc_init(&bd);
    bd.shape = ball_sh;
    bd.client_id = 2u;
    bd.mass = IVP_REAL(0.7);
    bd.start_in_simulation = false;
    bd.listen_collisions = false;
    bd.position = ivp_vec3r(-1.0, -0.8, 0.0);
    ivp_body_h_t w_ball = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_ensure_in_simulation(w, w_ball), IVP_OK);

    ivp_body_desc_init(&bd);
    bd.shape = box_sh;
    bd.client_id = 3u;
    bd.mass = IVP_REAL(0.6);
    bd.start_in_simulation = false;
    bd.listen_collisions = false;
    bd.position = ivp_vec3r(1.0, -0.7, 0.0);
    ivp_body_h_t w_box = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_ensure_in_simulation(w, w_box), IVP_OK);

    /* Manual add/remove must be rejected on a phantom-driven liquid */
    IVP_ASSERT_EQ(ivp_world_liquid_add_body(w, w_liq, w_ball), IVP_ERR_INVALID_STATE);
    IVP_ASSERT_EQ(ivp_world_liquid_remove_body(w, w_liq, w_ball), IVP_ERR_INVALID_STATE);

    for (int i = 0; i < 60; ++i) {
        ivp_environment_simulate_one_psi(env);
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }

    /* 0-bit exact parity for both submerged ball and submerged box */
    ivp_world_body_state_t sb, sx;
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, w_ball, &sb), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, w_box, &sx), IVP_OK);
    ivp_vec3r_t rb_pos, rx_pos, rb_vel, rx_vel;
    ivp_quatr_t rb_q, rx_q;
    ivp_object_get_position(r_ball, &rb_pos);
    ivp_object_get_position(r_box, &rx_pos);
    ivp_object_get_speed(r_ball, &rb_vel);
    ivp_object_get_speed(r_box, &rx_vel);
    ivp_object_get_orientation(r_ball, &rb_q);
    ivp_object_get_orientation(r_box, &rx_q);
    IVP_ASSERT_EQ(memcmp(sb.position.k, rb_pos.k, sizeof(rb_pos.k)), 0);
    IVP_ASSERT_EQ(memcmp(sb.linear_velocity.k, rb_vel.k, sizeof(rb_vel.k)), 0);
    IVP_ASSERT_EQ(memcmp(&sb.orientation, &rb_q, sizeof(rb_q)), 0);
    IVP_ASSERT_EQ(memcmp(sx.position.k, rx_pos.k, sizeof(rx_pos.k)), 0);
    IVP_ASSERT_EQ(memcmp(sx.linear_velocity.k, rx_vel.k, sizeof(rx_vel.k)), 0);
    IVP_ASSERT_EQ(memcmp(&sx.orientation, &rx_q, sizeof(rx_q)), 0);
    /* Verify buoyancy actually lifted & pushed bodies with the current */
    IVP_ASSERT_TRUE(sb.position.k[0] > -0.95);
    IVP_ASSERT_TRUE(sb.position.k[1] > -1.0);

    /* Capture mid-buoyancy snapshot and verify cross-world 0-bit continuation */
    ivp_world_snapshot_t *snap = ivp_world_capture(w, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_world_t *w2 = ivp_world_create(&wcfg, &res);
    IVP_ASSERT_TRUE(w2 != NULL);
    if (ivp_world_snapshot_is_portable(snap)) {
        IVP_ASSERT_EQ(ivp_world_restore(w2, snap), IVP_OK);
        for (int i = 0; i < 30; ++i) {
            IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
            IVP_ASSERT_EQ(ivp_world_step_psi(w2), IVP_OK);
        }
        IVP_ASSERT_EQ(ivp_world_state_hash(w), ivp_world_state_hash(w2));
    }

    /* Destroying phantom body must cleanly retire its phantom liquid */
    IVP_ASSERT_EQ(ivp_world_destroy_body(w, w_basin), IVP_OK);
    IVP_ASSERT_TRUE(!ivp_world_liquid_is_alive(w, w_liq));
    IVP_ASSERT_EQ(ivp_world_liquid_count(w), (size_t)0);
    IVP_ASSERT_EQ(ivp_world_destroy_liquid(w, w_liq), IVP_NOT_FOUND);
    for (int i = 0; i < 10; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }

    /* Deleting a body inside a manual liquid must detach cleanly */
    ivp_liquid_desc_init(&ld, IVP_REAL(0.0), IVP_REAL(2.0));
    ivp_liquid_h_t manual_liq = ivp_world_create_liquid(w, &ld, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_world_liquid_add_body(w, manual_liq, w_ball), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_destroy_body(w, w_ball), IVP_OK);
    for (int i = 0; i < 10; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }
    IVP_ASSERT_EQ(ivp_world_destroy_liquid(w, manual_liq), IVP_OK);

    /* OOM rollback on phantom conversion in a tightly capped arena */
    ivp_world_config_t tight_cfg;
    ivp_world_config_init(&tight_cfg);
    tight_cfg.arena_capacity = 256u << 10;
    ivp_world_t *w_tight = ivp_world_create(&tight_cfg, &res);
    IVP_ASSERT_TRUE(w_tight != NULL);
    ivp_body_desc_init(&bd);
    bd.shape = basin_sh;
    bd.client_id = 900u;
    bd.unmovable = true;
    bd.position = ivp_vec3r(0.0, -3.0, 0.0);
    ivp_body_h_t target = ivp_world_create_body(w_tight, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    /* Fill arena until nearly full so phantom+buoyancy conversion hits OOM */
    for (int i = 0; i < 200; ++i) {
        ivp_body_desc_init(&bd);
        bd.shape = box_sh;
        bd.client_id = (uint64_t)(1000 + i);
        bd.position = ivp_vec3r((ivp_real_t)(i * 3), 0.0, 0.0);
        bd.start_in_simulation = false;
        ivp_result_t r2 = IVP_OK;
        ivp_body_h_t h = ivp_world_create_body(w_tight, &bd, &r2);
        if (!ivp_body_h_is_valid(h)) break;
    }
    ivp_liquid_desc_init(&ld, IVP_REAL(0.0), IVP_REAL(2.0));
    ld.phantom_body = target;
    ivp_liquid_h_t failed_liq = ivp_world_create_liquid(w_tight, &ld, &res);
    if (!ivp_liquid_h_is_valid(failed_liq)) {
        IVP_ASSERT_EQ(res, IVP_ERR_OUT_OF_MEMORY);
        IVP_ASSERT_TRUE(!ivp_world_body_is_phantom(w_tight, target));
        IVP_ASSERT_TRUE(ivp_world_allocation_failures(w_tight) > 0u);
    }

    ivp_world_destroy(w_tight);
    ivp_world_snapshot_release(snap);
    ivp_world_destroy(w2);
    ivp_world_destroy(w);
    if (r_att) ivp_buoyancy_attacher_destroy(r_att);
    ivp_environment_destroy(env);
    ivp_shape_release(basin_sh);
    ivp_shape_release(ball_sh);
    ivp_shape_release(box_sh);
}

/* ── Test 10: Checkpoint contract, explicit parent, event rings, filters */

IVP_TEST(checkpoint_contract_events_shapes_and_filters)
{
    ivp_result_t res = IVP_OK;
    ivp_compact_surface_t *csurf = make_compound_surface();
    IVP_ASSERT_TRUE(csurf != NULL);
    ivp_shape_t *sh_qbvh = ivp_shape_create_polygon_ex(csurf, true, true, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_shape_compact_surface(sh_qbvh), csurf);
    IVP_ASSERT_TRUE(ivp_shape_surface_bytes(sh_qbvh) > 0u);
    IVP_ASSERT_TRUE(ivp_shape_memory_bytes(sh_qbvh) > ivp_shape_surface_bytes(sh_qbvh));

    ivp_shape_t *sh_noqbvh = ivp_shape_create_polygon_ex(csurf, false, false, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_shape_memory_bytes(sh_noqbvh) < ivp_shape_memory_bytes(sh_qbvh));
    ivp_shape_release(sh_noqbvh);

    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.4), &res);
    IVP_ASSERT_TRUE(ball_sh && res == IVP_OK);
    IVP_ASSERT_TRUE(ivp_shape_compact_surface(ball_sh) == NULL);
    IVP_ASSERT_EQ(ivp_shape_surface_bytes(ball_sh), (size_t)0);
    IVP_ASSERT_TRUE(ivp_shape_memory_bytes(ball_sh) > 0u);

    /* Default event ring: fixed 256 events, the oldest dropped when full */
    ivp_world_t *w_default = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(w_default != NULL);
    for (int i = 0; i < 180; ++i) {
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = ball_sh;
        bd.client_id = (uint64_t)(i + 1);
        bd.position = ivp_vec3r((ivp_real_t)(i * 2), 0.0, 0.0);
        bd.start_in_simulation = true;
        ivp_body_h_t h = ivp_world_create_body(w_default, &bd, &res);
        IVP_ASSERT_EQ(res, IVP_OK);
        IVP_ASSERT_EQ(ivp_world_destroy_body(w_default, h), IVP_OK);
    }
    IVP_ASSERT_EQ(ivp_world_pending_event_count(w_default), (size_t)256);
    IVP_ASSERT_EQ(ivp_world_dropped_event_count(w_default), UINT64_C(104));
    ivp_world_destroy(w_default);

    /* Opt-in event ring growth: >300 events with zero drops */
    ivp_world_config_t grow_cfg;
    ivp_world_config_init(&grow_cfg);
    grow_cfg.grow_event_ring = true;
    ivp_world_t *w = ivp_world_create(&grow_cfg, &res);
    IVP_ASSERT_TRUE(w != NULL);
    for (int i = 0; i < 180; ++i) {
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = ball_sh;
        bd.client_id = (uint64_t)(i + 1);
        bd.position = ivp_vec3r((ivp_real_t)(i * 2), 0.0, 0.0);
        bd.start_in_simulation = true;
        ivp_body_h_t h = ivp_world_create_body(w, &bd, &res);
        IVP_ASSERT_EQ(res, IVP_OK);
        IVP_ASSERT_EQ(ivp_world_destroy_body(w, h), IVP_OK);
    }
    /* 180 AWAKE + 180 DELETED = 360 events (> initial 256 cap) */
    IVP_ASSERT_EQ(ivp_world_dropped_event_count(w), UINT64_C(0));
    IVP_ASSERT_EQ(ivp_world_pending_event_count(w), (size_t)360);
    uint64_t last_seq = 0u;
    size_t drained = 0u;
    ivp_world_event_t evs[64];
    size_t n;
    while ((n = ivp_world_poll_events(w, evs, 64u)) > 0u) {
        for (size_t k = 0; k < n; ++k) {
            IVP_ASSERT_TRUE(evs[k].sequence > last_seq);
            last_seq = evs[k].sequence;
            drained++;
        }
    }
    IVP_ASSERT_EQ(drained, (size_t)360);

    /* Fixed event ring wraps and increments dropped_event_count */
    ivp_world_config_t fixed_cfg;
    ivp_world_config_init(&fixed_cfg);
    fixed_cfg.event_ring_capacity = 8u;
    ivp_world_t *w_fixed = ivp_world_create(&fixed_cfg, &res);
    IVP_ASSERT_TRUE(w_fixed != NULL);
    for (int i = 0; i < 10; ++i) {
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = ball_sh;
        bd.client_id = (uint64_t)(i + 1);
        bd.position = ivp_vec3r((ivp_real_t)(i * 2), 0.0, 0.0);
        ivp_body_h_t h = ivp_world_create_body(w_fixed, &bd, &res);
        IVP_ASSERT_EQ(res, IVP_OK);
        IVP_ASSERT_EQ(ivp_world_destroy_body(w_fixed, h), IVP_OK);
    }
    IVP_ASSERT_EQ(ivp_world_pending_event_count(w_fixed), (size_t)8);
    IVP_ASSERT_EQ(ivp_world_dropped_event_count(w_fixed), UINT64_C(12));
    ivp_world_destroy(w_fixed);

    /* Layer mask + collision group filter verification */
    ivp_world_t *wf = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(wf != NULL);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = ball_sh;
    bd.client_id = 1u;
    bd.unmovable = true;
    bd.layer_mask = 0x01u;
    bd.position = ivp_vec3r(0.0, 2.0, 0.0);
    ivp_body_h_t floor_l1 = ivp_world_create_body(wf, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    ivp_body_desc_init(&bd);
    bd.shape = ball_sh;
    bd.client_id = 2u;
    bd.layer_mask = 0x02u; /* disjoint from floor_l1 -> should pass through! */
    bd.position = ivp_vec3r(0.0, 0.5, 0.0);
    ivp_body_h_t ghost_ball = ivp_world_create_body(wf, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    for (int i = 0; i < 60; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(wf), IVP_OK);
    }
    ivp_vec3r_t gpos;
    IVP_ASSERT_EQ(ivp_world_body_get_pose(wf, ghost_ball, &gpos, NULL), IVP_OK);
    IVP_ASSERT_TRUE(gpos.k[1] > 3.0); /* Y-down default gravity: passed straight through y=2 */
    (void)floor_l1;
    ivp_world_destroy(wf);

    /* Explicit parent capture, validate/prepare/matches & replay clock helpers */
    ivp_body_desc_init(&bd);
    bd.shape = sh_qbvh;
    bd.client_id = 42u;
    bd.position = ivp_vec3r(0.0, 0.0, 0.0);
    ivp_body_h_t cb = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_world_set_movement_check_countdown(w, 7);
    IVP_ASSERT_EQ(ivp_world_movement_check_countdown(w), (int16_t)7);
    ivp_world_reset_replay_clock(w, 1.0 / 66.0);
    IVP_ASSERT_EQ(ivp_world_time(w), 0.0);
    IVP_ASSERT_EQ(ivp_world_next_psi_time(w), 1.0 / 66.0);

    ivp_world_snapshot_t *root_snap = ivp_world_capture(w, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_world_validate_snapshot(w, root_snap), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_matches_snapshot(w, root_snap));

    ivp_world_snapshot_stats_t rstats;
    ivp_world_snapshot_get_stats(root_snap, &rstats);
    IVP_ASSERT_TRUE(rstats.snapshot_own_bytes >= rstats.unique_bytes);

    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_TRUE(!ivp_world_matches_snapshot(w, root_snap));

    /* Capture child A, then restore root and capture child B explicitly against root_snap */
    ivp_world_snapshot_t *snap_a = ivp_world_capture(w, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_snapshot_t *snap_b = ivp_world_capture_with_parent(w, root_snap, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_world_snapshot_stats_t bstats;
    ivp_world_snapshot_get_stats(snap_b, &bstats);
    IVP_ASSERT_TRUE(bstats.shared_pages > 0u);

    /* prepare_restore must not mutate target before restore */
    ivp_world_t *w_dst = ivp_world_create(NULL, &res);
    IVP_ASSERT_TRUE(w_dst != NULL);
    uint64_t dst_hash_before = ivp_world_state_hash(w_dst);
    if (ivp_world_snapshot_is_portable(root_snap)) {
        IVP_ASSERT_EQ(ivp_world_prepare_restore(w_dst, root_snap), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_state_hash(w_dst), dst_hash_before);
        IVP_ASSERT_TRUE(!ivp_world_matches_snapshot(w_dst, root_snap));
        IVP_ASSERT_EQ(ivp_world_restore(w_dst, root_snap), IVP_OK);
        IVP_ASSERT_TRUE(ivp_world_matches_snapshot(w_dst, root_snap));
    }
    (void)cb;

    ivp_world_snapshot_release(snap_b);
    ivp_world_snapshot_release(snap_a);
    ivp_world_snapshot_release(root_snap);
    ivp_world_destroy(w_dst);
    ivp_world_destroy(w);
    ivp_shape_release(ball_sh);
    ivp_shape_release(sh_qbvh);
}

/* ── Test 11: A growing event ring that runs out of arena drops events
 * without counting an allocation failure (create calls read that count to
 * detect OOM inside engine calls). */

IVP_TEST(event_ring_growth_failure_is_not_an_allocation_failure)
{
    ivp_result_t res = IVP_OK;
    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.4), &res);
    IVP_ASSERT_TRUE(ball_sh && res == IVP_OK);

    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    cfg.arena_capacity = (size_t)1u << 20;
    cfg.grow_event_ring = true;
    ivp_world_t *w = ivp_world_create(&cfg, &res);
    IVP_ASSERT_TRUE(w != NULL);
    const size_t failures_before = ivp_world_allocation_failures(w);

    /* Each create/destroy pair reuses the same freed blocks and adds two
     * events, so only the doubling ring competes for the 1 MiB arena. */
    int pairs = 0;
    for (; pairs < 200000 && ivp_world_dropped_event_count(w) == 0u; ++pairs) {
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = ball_sh;
        bd.client_id = (uint64_t)(pairs + 1);
        bd.start_in_simulation = true;
        ivp_body_h_t h = ivp_world_create_body(w, &bd, &res);
        IVP_ASSERT_EQ(res, IVP_OK);
        IVP_ASSERT_EQ(ivp_world_destroy_body(w, h), IVP_OK);
    }
    IVP_ASSERT_TRUE(ivp_world_dropped_event_count(w) > 0u);
    IVP_ASSERT_EQ(ivp_world_allocation_failures(w), failures_before);

    /* With the ring full and the arena unable to grow it, creation still
     * succeeds and reports no false OOM. */
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = ball_sh;
    bd.client_id = UINT64_C(0xFFFF);
    bd.start_in_simulation = true;
    ivp_body_h_t h = ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(h));
    IVP_ASSERT_EQ(ivp_world_allocation_failures(w), failures_before);

    ivp_world_destroy(w);
    ivp_shape_release(ball_sh);
}

/* ── Test 12: Joints of bodies that stop moving or go away ──────────────── */

/* A ball joint holds while one of its bodies is made unmovable and movable
 * again, and deleting a body removes all its joints. */
IVP_TEST(joints_follow_unmovable_and_deleted_bodies)
{
    enum { LEAVES = 100 };
    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    ivp_result_t res;
    ivp_world_t *w = ivp_world_create(&cfg, &res);
    IVP_ASSERT_NOT_NULL(w);
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.1), &res);
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = ball;
    bd.mass = IVP_REAL(1.0);
    bd.rot_inertia = ivp_vec3r(1, 1, 1);
    bd.client_id = 1u;
    const ivp_body_h_t a = ivp_world_create_body(w, &bd, &res);
    bd.client_id = 2u;
    bd.position = ivp_vec3r(1, 0, 0);
    const ivp_body_h_t b = ivp_world_create_body(w, &bd, &res);
    ivp_joint_desc_t jd;
    ivp_joint_desc_init(&jd, IVP_JOINT_BALL_SOCKET);
    jd.body_a = a;
    jd.body_b = b;
    jd.anchor_ws = ivp_vec3r(IVP_REAL(0.5), 0, 0);
    const ivp_joint_h_t joint = ivp_world_create_joint(w, &jd, &res);
    IVP_ASSERT_TRUE(ivp_joint_h_is_valid(joint));
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_set_unmovable(w, a, true), IVP_OK);
    for (int i = 0; i < 60; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_body_state_t sa, sb;
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, a, &sa), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, b, &sb), IVP_OK);
    IVP_ASSERT_NEAR(sa.position.k[1], 0.0, 0.01); /* b hangs on a */
    IVP_ASSERT_TRUE(sb.position.k[1] < 1.02);
    IVP_ASSERT_EQ(ivp_world_body_set_unmovable(w, a, false), IVP_OK);
    const ivp_vec3r_t left = ivp_vec3r(-3, 0, 0), right = ivp_vec3r(3, 0, 0);
    const ivp_vec3f_t none = { { 0.0f, 0.0f, 0.0f } };
    IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, a, &left, &none), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_set_velocity(w, b, &right, &none), IVP_OK);
    for (int i = 0; i < 66; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_TRUE(ivp_world_joint_is_alive(w, joint));
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, a, &sa), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_get_state(w, b, &sb), IVP_OK);
    double d2 = 0.0;
    for (int k = 0; k < 3; ++k) {
        const double d = (double)sa.position.k[k] - (double)sb.position.k[k];
        d2 += d * d;
    }
    IVP_ASSERT_TRUE(d2 < 1.05 * 1.05);

    ivp_body_h_t leaves[LEAVES];
    for (int i = 0; i < LEAVES; ++i) {
        bd.client_id = 10u + (uint64_t)i;
        bd.position = ivp_vec3r((ivp_real_t)(20 + i), 0, 0);
        leaves[i] = ivp_world_create_body(w, &bd, &res);
        ivp_joint_desc_init(&jd, IVP_JOINT_SPRING);
        jd.body_a = a;
        jd.body_b = leaves[i];
        jd.stiffness = IVP_REAL(0.01);
        jd.rest_length = IVP_REAL(1.0);
        IVP_ASSERT_TRUE(ivp_joint_h_is_valid(ivp_world_create_joint(w, &jd, &res)));
    }
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_joint_count(w), (size_t)LEAVES + 1u);
    IVP_ASSERT_EQ(ivp_world_destroy_body(w, a), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_joint_count(w), (size_t)0);
    for (int i = 0; i < 3; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    for (int i = 0; i < LEAVES; ++i) IVP_ASSERT_EQ(ivp_world_destroy_body(w, leaves[i]), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_destroy(w);
    ivp_shape_release(ball);
}

/* ── Steps of any length count the PSIs that ran ────────────────────────── */

IVP_TEST(psi_count_follows_steps_of_any_length)
{
    const double k_dt[5] = { 1.0 / 120.0, 1.0 / 60.0, 1.0 / 30.0, 0.016, 1.0 / 66.0 };
    for (int k = 0; k < 5; ++k) {
        ivp_world_t *w = ivp_world_create(NULL, NULL);
        IVP_ASSERT_NOT_NULL(w);
        const double first = ivp_world_next_psi_time(w);
        const int calls = (int)(5.0 / k_dt[k] + 0.5);
        for (int i = 0; i < calls; ++i) IVP_ASSERT_EQ(ivp_world_step_dtime(w, (ivp_real_t)k_dt[k]), IVP_OK);
        /* The t=0 PSI fires without advancing next_psi_time from its initial 1/66;
         * every subsequent PSI advances next_psi_time by 1/66. */
        const double psis = 1.0 + (ivp_world_next_psi_time(w) - first) * 66.0;
        IVP_ASSERT_TRUE(psis > 320.0);
        IVP_ASSERT_NEAR((double)ivp_world_psi_count(w), psis, 0.01);
        ivp_world_destroy(w);
    }
}

/* ── Shapes live as long as something uses them ─────────────────────────── */

static unsigned shape_refs(const ivp_shape_t *shape)
{
    return (unsigned)atomic_load(&((ivp_shape_t *)(uintptr_t)shape)->refcount);
}

IVP_TEST(unused_shapes_are_released)
{
    enum { SHAPES = 400 };
    ivp_world_t *w = ivp_world_create(NULL, NULL);
    ivp_shape_t *shapes[SHAPES];
    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    ivp_shape_t *kept = ivp_shape_create_ball(IVP_REAL(0.5), NULL);
    bd.shape = kept;
    (void)ivp_world_create_body(w, &bd, NULL);

    /* a snapshot keeps the shape of a body that is gone from the world */
    ivp_shape_t *snapped = ivp_shape_create_ball(IVP_REAL(0.4), NULL);
    bd.shape = snapped;
    bd.position = ivp_vec3r(IVP_REAL(5.0), IVP_REAL(0.0), IVP_REAL(0.0));
    const ivp_body_h_t gone = ivp_world_create_body(w, &bd, NULL);
    ivp_world_snapshot_t *snap = ivp_world_capture(w, NULL);
    IVP_ASSERT_NOT_NULL(snap);
    IVP_ASSERT_EQ(ivp_world_destroy_body(w, gone), IVP_OK);

    unsigned held = 0u;
    for (int i = 0; i < SHAPES; ++i) {
        shapes[i] = ivp_shape_create_ball((ivp_real_t)(0.1 + 1e-4 * i), NULL);
        bd.shape = shapes[i];
        bd.position = ivp_vec3r(IVP_REAL(9.0), IVP_REAL(0.0), IVP_REAL(0.0));
        const ivp_body_h_t h = ivp_world_create_body(w, &bd, NULL);
        IVP_ASSERT_TRUE(ivp_body_h_is_valid(h));
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
        IVP_ASSERT_EQ(ivp_world_destroy_body(w, h), IVP_OK);
    }
    for (int i = 0; i < SHAPES; ++i) held += shape_refs(shapes[i]) - 1u;
    IVP_ASSERT_TRUE(held <= 32u);
    IVP_ASSERT_EQ(shape_refs(kept), 3u);      /* this test, the world, the snapshot */
    IVP_ASSERT_EQ(shape_refs(snapped), 2u);   /* this test and the snapshot */

    IVP_ASSERT_EQ(ivp_world_restore(w, snap), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_body_count(w), (size_t)2);
    for (int i = 0; i < 10; ++i) IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    ivp_world_snapshot_release(snap);
    ivp_world_destroy(w);
    IVP_ASSERT_EQ(shape_refs(kept), 1u);
    IVP_ASSERT_EQ(shape_refs(snapped), 1u);
    for (int i = 0; i < SHAPES; ++i) {
        IVP_ASSERT_EQ(shape_refs(shapes[i]), 1u);
        ivp_shape_release(shapes[i]);
    }
    ivp_shape_release(kept);
    ivp_shape_release(snapped);
}

/* The largest raster of the broadphase takes whatever does not fit the others. */
IVP_TEST(huge_bodies_stay_inside_the_broadphase_tables)
{
    static const double k_extra[3] = { 1e10, 1e13, 1e15 };
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.5), NULL);
    for (int k = 0; k < 3; ++k) {
        ivp_world_t *w = ivp_world_create(NULL, NULL);
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = ball;
        bd.extra_radius = (ivp_real_t)k_extra[k];
        const ivp_body_h_t h = ivp_world_create_body(w, &bd, NULL);
        if (ivp_body_h_is_valid(h)) IVP_ASSERT_EQ(ivp_world_destroy_body(w, h), IVP_OK);
        /* and far away */
        bd.extra_radius = IVP_REAL(0.0);
        bd.position = ivp_vec3r((ivp_real_t)k_extra[k], (ivp_real_t)-k_extra[k], IVP_REAL(0.0));
        (void)ivp_world_create_body(w, &bd, NULL);
        ivp_world_destroy(w);
    }
    ivp_shape_release(ball);
}

IVP_TEST(world_api_rejects_nonfinite_steps_huge_shapes_and_terrain_mutations)
{
    ivp_result_t res = IVP_OK;
    IVP_ASSERT_NULL(ivp_shape_create_ball((ivp_real_t)1.0e25, &res));
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);
    IVP_ASSERT_NULL(ivp_shape_create_capsule(IVP_REAL(1.0), (ivp_real_t)1.0e25, &res));
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_ARG);

    ivp_world_t *w = ivp_world_create(NULL, &res);
    IVP_ASSERT_NOT_NULL(w);
    IVP_ASSERT_EQ(ivp_world_step_dtime(w, (ivp_real_t)INFINITY), IVP_ERR_INVALID_ARG);
    IVP_ASSERT_EQ(ivp_world_step_dtime(w, (ivp_real_t)NAN), IVP_ERR_INVALID_ARG);
    IVP_ASSERT_EQ(ivp_world_psi_count(w), UINT64_C(0));

#if IVP_ENABLE_TERRAIN
    ivp_terrain_desc_t td;
    ivp_terrain_desc_init(&td);
    td.tiles_x = 2u;
    td.tiles_y = 2u;
    td.tiles_z = 2u;
    td.tile_size[0] = 4.0f;
    td.tile_size[1] = 4.0f;
    td.tile_size[2] = 4.0f;
    ivp_terrain_h_t th = ivp_world_create_terrain(w, &td, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    ivp_body_h_t tb = ivp_world_terrain_get_body(w, th);
    IVP_ASSERT_TRUE(ivp_body_h_is_valid(tb));

    /* Terrain-owned body must refuse unmovable toggling and phantom-liquid conversion */
    IVP_ASSERT_EQ(ivp_world_body_set_unmovable(w, tb, false), IVP_ERR_INVALID_STATE);
    ivp_liquid_desc_t ld;
    ivp_liquid_desc_init(&ld, IVP_REAL(0.0), IVP_REAL(1.0));
    ld.phantom_body = tb;
    ivp_liquid_h_t lh = ivp_world_create_liquid(w, &ld, &res);
    IVP_ASSERT_FALSE(ivp_liquid_h_is_valid(lh));
    IVP_ASSERT_EQ(res, IVP_ERR_INVALID_STATE);
    IVP_ASSERT_FALSE(ivp_world_body_is_phantom(w, tb));
#endif

    ivp_world_destroy(w);
}

/* ── Test 13: A step that runs out of arena reports it ──────────────────── */

/* With asserts, IVP stops on some failed allocations instead of going on. */
#ifndef IVP_ENABLE_ASSERTS
IVP_TEST(step_reports_a_full_arena)
{
    ivp_result_t res = IVP_OK;
    ivp_shape_t *ground_sh = ivp_shape_create_ball(IVP_REAL(1000.0), &res);
    ivp_shape_t *ball_sh = ivp_shape_create_ball(IVP_REAL(0.25), &res);
    IVP_ASSERT_TRUE(ground_sh && ball_sh && res == IVP_OK);

    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    cfg.arena_capacity = (size_t)1u << 20;
    ivp_world_t *w = ivp_world_create(&cfg, &res);
    IVP_ASSERT_TRUE(w != NULL);

    ivp_body_desc_t bd;
    ivp_body_desc_init(&bd);
    bd.shape = ground_sh;
    bd.unmovable = true;
    bd.client_id = 1u;
    bd.position = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1000.0), IVP_REAL(0.0));
    ivp_world_create_body(w, &bd, &res);
    IVP_ASSERT_EQ(res, IVP_OK);

    /* A pile of balls fits as bodies but not with all its contacts. */
    for (int i = 0; i < 64; ++i) {
        ivp_body_desc_init(&bd);
        bd.shape = ball_sh;
        bd.client_id = (uint64_t)(100 + i);
        bd.position = ivp_vec3r((ivp_real_t)(0.6 * (double)(i % 4)),
                                (ivp_real_t)(-0.3 - 0.6 * (double)(i / 16)),
                                (ivp_real_t)(0.6 * (double)((i / 4) % 4)));
        ivp_world_create_body(w, &bd, &res);
        IVP_ASSERT_EQ(res, IVP_OK);
    }
    IVP_ASSERT_EQ(ivp_world_allocation_failures(w), (size_t)0u);

    /* Every step reports exactly whether it lost an allocation. */
    bool reported = false;
    for (int step = 0; step < 600 && !reported; ++step) {
        const size_t before = ivp_world_allocation_failures(w);
        const ivp_result_t r = ivp_world_step_psi(w);
        const bool failed = ivp_world_allocation_failures(w) != before;
        IVP_ASSERT_EQ(r, failed ? IVP_ERR_OUT_OF_MEMORY : IVP_OK);
        reported = failed;
    }
    IVP_ASSERT_TRUE(reported);
    IVP_ASSERT_EQ(ivp_world_step_dtime(w, IVP_REAL(0.1)), IVP_ERR_OUT_OF_MEMORY);

    ivp_world_destroy(w);
    ivp_shape_release(ball_sh);
    ivp_shape_release(ground_sh);
}

IVP_TEST(body_creation_reports_a_full_arena)
{
    ivp_world_config_t cfg;
    ivp_world_config_init(&cfg);
    cfg.arena_capacity = (size_t)512u * 1024u;
    ivp_world_t *w = ivp_world_create(&cfg, NULL);
    IVP_ASSERT_NOT_NULL(w);
    ivp_shape_t *ball = ivp_shape_create_ball(IVP_REAL(0.5), NULL);
    ivp_result_t rc = IVP_OK;
    size_t made = 0u;
    for (int i = 0; i < 3000 && rc == IVP_OK; ++i) {
        ivp_body_desc_t bd;
        ivp_body_desc_init(&bd);
        bd.shape = ball;
        bd.client_id = (uint64_t)(i + 1);
        bd.position = ivp_vec3r((ivp_real_t)(0.9 * (i % 30)), (ivp_real_t)(0.9 * (i / 30)), IVP_REAL(0.0));
        const size_t before = ivp_world_allocation_failures(w);
        const ivp_body_h_t h = ivp_world_create_body(w, &bd, &rc);
        IVP_ASSERT_EQ(rc, ivp_world_allocation_failures(w) != before ? IVP_ERR_OUT_OF_MEMORY : IVP_OK);
        IVP_ASSERT_EQ(ivp_body_h_is_valid(h), rc == IVP_OK);
        if (rc == IVP_OK) made++;
        IVP_ASSERT_EQ(ivp_world_body_count(w), made);
    }
    IVP_ASSERT_EQ(rc, IVP_ERR_OUT_OF_MEMORY);
    ivp_world_destroy(w);
    ivp_shape_release(ball);
}
#endif

int main(void)
{
    IVP_REGISTER(relocation_window_and_cross_base_guard);
    IVP_REGISTER(unchanged_bytes_can_change_relocation_mask);
    IVP_REGISTER(world_page_delta_lifetime_and_rejection);
    IVP_REGISTER(dense_prefix_keeps_borrowed_pages_and_relocations);
    IVP_REGISTER(dense_word_patch_rejects_invalid_sizes_and_keeps_its_basis);
    IVP_REGISTER(dense_growth_restores_mixed_pages_and_partial_tail);
    IVP_REGISTER(growth_reuses_only_matching_pages_from_a_sibling);
    IVP_REGISTER(shared_pages_from_different_worlds);
    IVP_REGISTER(shapes_handles_and_adversarial_client_ids);
    IVP_REGISTER(owned_events_and_awake_tracking);
    IVP_REGISTER(sibling_restores_and_rejected_snapshots);
    IVP_REGISTER(cross_thread_zero_replay_8_workers_bit_exact);
    IVP_REGISTER(cow_page_sharing_and_latency);
    IVP_REGISTER(breaking_spring_and_dtime_parity);
    IVP_REGISTER(physics_ivp_constraints_forces_and_impulses_bit_exact_parity);
    IVP_REGISTER(phantom_buoyancy_parity_deletion_and_rollback);
    IVP_REGISTER(checkpoint_contract_events_shapes_and_filters);
    IVP_REGISTER(event_ring_growth_failure_is_not_an_allocation_failure);
    IVP_REGISTER(joints_follow_unmovable_and_deleted_bodies);
    IVP_REGISTER(psi_count_follows_steps_of_any_length);
    IVP_REGISTER(unused_shapes_are_released);
    IVP_REGISTER(huge_bodies_stay_inside_the_broadphase_tables);
    IVP_REGISTER(world_api_rejects_nonfinite_steps_huge_shapes_and_terrain_mutations);
#ifndef IVP_ENABLE_ASSERTS
    IVP_REGISTER(step_reports_a_full_arena);
    IVP_REGISTER(body_creation_reports_a_full_arena);
#endif
    IVP_RUN_ALL();
}
