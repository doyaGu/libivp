/* test_world_cow.c -- Verification of the handle-based physics world API and
 * cross-thread zero-replay 4 KiB block-level atomic CoW snapshots.
 */
#if !defined(_WIN32) && !defined(__APPLE__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 199309L /* clock_gettime under -std=c17 */
#endif
#include "ivp_test.h"

#include <ivp/builder/ivp_build_ledge.h>
#include <ivp/builder/ivp_build_ledge_soup.h>
#include <ivp/builder/ivp_build_surface.h>
#include <ivp/dynamics/ivp_world.h>
#include <ivp/geometry/ivp_compact_ledge.h>

#include "dynamics/ivp_world_arena.h"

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
            IVP_REAL(-2.5 + 0.9 * (double)i),
            IVP_REAL(-0.5 - 0.3 * (double)(i % 3)),
            IVP_REAL((i & 1) ? 0.35 : -0.35));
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
        bd.position = ivp_vec3r(IVP_REAL(-5.0 + 0.5 * (double)i),
                                IVP_REAL(-2.0), IVP_REAL(3.0));
        ivp_body_h_t extra = ivp_world_create_body(w, &bd, &res);
        IVP_ASSERT_EQ(res, IVP_OK);
        IVP_ASSERT_TRUE(ivp_body_h_is_valid(extra));
    }
    for (int i = 0; i < 15; ++i) {
        IVP_ASSERT_EQ(ivp_world_step_psi(w), IVP_OK);
    }
    ivp_world_snapshot_t *snap_large = ivp_world_capture(w, &res);
    IVP_ASSERT_EQ(res, IVP_OK);
    uint64_t hash_large = ivp_world_state_hash(w);
    IVP_ASSERT_TRUE(ivp_world_memory_used(w) > 0u);

    /* Large -> Small -> Large -> Small sibling restore stress */
    IVP_ASSERT_EQ(ivp_world_restore(w, snap_small), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_state_hash(w), hash_at_30);

    IVP_ASSERT_EQ(ivp_world_restore(w, snap_large), IVP_OK);
    IVP_ASSERT_EQ(ivp_world_state_hash(w), hash_large);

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

int main(void)
{
    IVP_REGISTER(relocation_window_and_cross_base_guard);
    IVP_REGISTER(shapes_handles_and_adversarial_client_ids);
    IVP_REGISTER(owned_events_and_awake_tracking);
    IVP_REGISTER(sibling_restores_and_rejected_snapshots);
    IVP_REGISTER(cross_thread_zero_replay_8_workers_bit_exact);
    IVP_REGISTER(cow_page_sharing_and_latency);
    IVP_REGISTER(breaking_spring_and_dtime_parity);
    IVP_RUN_ALL();
}
