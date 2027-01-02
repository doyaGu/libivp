#include "ivp_test.h"
#include <ivp/dynamics/ivp_anomaly_manager.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/dynamics/ivp_core.h>
#include <ivp/builder/ivp_build_surface.h>
#include <ivp/collision/ivp_hull_mgr.h>
#include <ivp/diagnostics/ivp_statistic_manager.h>
#include <ivp/geometry/ivp_surman.h>
#include <ivp/math/ivp_vec3.h>
#include <ivp/math/ivp_quat.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>

/* Callback tracking for tests */
static int s_cb_count = 0;
static ivp_anomaly_type_t s_cb_type = 0;
static void anomaly_cb(void *ctx, ivp_object_t *obj, ivp_anomaly_type_t type, const char *msg) {
    (void)ctx;
    (void)obj;
    (void)msg;
    s_cb_count++;
    s_cb_type = type;
}

/* Helper: create environment with zero gravity for testing */
static ivp_environment_t *create_test_env(void) {
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    cfg.delta_psi_time = IVP_REAL(1.0) / IVP_REAL(60.0);
    ivp_vec3r_set(&cfg.gravity, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    return ivp_environment_create(&cfg);
}

/* Helper: create a basic test object */
static ivp_object_t *create_test_object(ivp_environment_t *env) {
    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.ball_radius = IVP_REAL(0.5); /* IVP_Template_Ball::radius */
    t.mass = IVP_REAL(1.0);
    ivp_vec3r_set(&t.rot_inertia, IVP_REAL(0.1), IVP_REAL(0.1), IVP_REAL(0.1));
    t.rot_inertia_is_factor = false; /* absolute inertia */
    t.speed_damp_factor = IVP_REAL(0.0);
    ivp_vec3r_set(&t.rot_speed_damp_factor, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_vec3r_set(&t.position, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    t.orientation = ivp_quatr_identity();
    return ivp_environment_create_object(env, &t, NULL);
}

IVP_TEST(anomaly_detect_nan_velocity) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj = create_test_object(env);

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.auto_correct = false;
    ivp_anomaly_manager_init(&mgr, &cfg);

    /* Inject NaN into velocity */
    obj->physical_core->speed.k[0] = NAN;

    int result = ivp_anomaly_check_object(&mgr, obj);

    IVP_ASSERT(result & IVP_ANOMALY_NAN_VELOCITY);
    IVP_ASSERT(mgr.anomalies_detected > 0);

    ivp_environment_destroy(env);
}

IVP_TEST(anomaly_detect_nan_position) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj = create_test_object(env);

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.auto_correct = false;
    ivp_anomaly_manager_init(&mgr, &cfg);

    /* Inject NaN into position */
    obj->physical_core->pos_world_f_core_last_psi.k[1] = NAN;

    int result = ivp_anomaly_check_object(&mgr, obj);

    IVP_ASSERT(result & IVP_ANOMALY_NAN_POSITION);
    IVP_ASSERT(mgr.anomalies_detected > 0);

    ivp_environment_destroy(env);
}

IVP_TEST(anomaly_detect_nan_angular) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj = create_test_object(env);

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.auto_correct = false;
    ivp_anomaly_manager_init(&mgr, &cfg);

    /* Inject NaN into angular velocity */
    obj->physical_core->rot_speed.k[2] = NAN;

    int result = ivp_anomaly_check_object(&mgr, obj);

    IVP_ASSERT(result & IVP_ANOMALY_NAN_VELOCITY);
    IVP_ASSERT(mgr.anomalies_detected > 0);

    ivp_environment_destroy(env);
}

IVP_TEST(anomaly_detect_excessive_speed) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj = create_test_object(env);

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.auto_correct = false;
    cfg.max_speed = IVP_REAL(1000.0);
    ivp_anomaly_manager_init(&mgr, &cfg);

    /* Set excessive linear speed */
    obj->physical_core->speed.k[0] = IVP_REAL(5000.0);

    int result = ivp_anomaly_check_object(&mgr, obj);

    IVP_ASSERT(result & IVP_ANOMALY_EXCESSIVE_SPEED);
    IVP_ASSERT(mgr.anomalies_detected > 0);

    ivp_environment_destroy(env);
}

IVP_TEST(anomaly_detect_excessive_angular) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj = create_test_object(env);

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.auto_correct = false;
    cfg.max_angular_speed = IVP_REAL(100.0);
    ivp_anomaly_manager_init(&mgr, &cfg);

    /* Set excessive angular speed */
    obj->physical_core->rot_speed.k[0] = IVP_REAL(500.0);
    obj->physical_core->rot_speed.k[1] = IVP_REAL(500.0);
    obj->physical_core->rot_speed.k[2] = IVP_REAL(500.0);

    int result = ivp_anomaly_check_object(&mgr, obj);

    IVP_ASSERT(result & IVP_ANOMALY_EXCESSIVE_SPEED);
    IVP_ASSERT(mgr.anomalies_detected > 0);

    ivp_environment_destroy(env);
}

IVP_TEST(anomaly_callback_fires) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj = create_test_object(env);

    /* Reset callback tracking */
    s_cb_count = 0;
    s_cb_type = 0;

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.auto_correct = false;
    cfg.callback = anomaly_cb;
    cfg.callback_ctx = NULL;
    ivp_anomaly_manager_init(&mgr, &cfg);

    /* Inject NaN to trigger callback */
    obj->physical_core->speed.k[0] = NAN;

    ivp_anomaly_check_object(&mgr, obj);

    IVP_ASSERT(s_cb_count > 0);
    IVP_ASSERT(s_cb_type & IVP_ANOMALY_NAN_VELOCITY);

    ivp_environment_destroy(env);
}

IVP_TEST(anomaly_auto_correct_zeros_nan) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj = create_test_object(env);

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.auto_correct = true;
    ivp_anomaly_manager_init(&mgr, &cfg);

    /* Inject NaN into velocity, cached transform pos, and PSI delta */
    ivp_core_t *core = obj->physical_core;
    core->speed.k[0] = NAN;
    core->speed_change.k[0] = NAN;
    core->rot_speed_change.k[1] = NAN;
    core->pos_world_f_core_last_psi.k[1] = NAN;
    core->m_world_f_core_last_psi.pos.k[1] = NAN;
    core->delta_world_f_core_psis.k[1] = (ivp_real_t)NAN;

    int result = ivp_anomaly_check_object(&mgr, obj);

    IVP_ASSERT_TRUE((result & IVP_ANOMALY_NAN_VELOCITY) != 0);
    IVP_ASSERT_TRUE((result & IVP_ANOMALY_NAN_POSITION) != 0);
    IVP_ASSERT_TRUE(!isnan(core->speed.k[0]));
    IVP_ASSERT_TRUE(!isnan(core->speed_change.k[0]));
    IVP_ASSERT_TRUE(!isnan(core->rot_speed_change.k[1]));
    IVP_ASSERT_TRUE(!isnan(core->pos_world_f_core_last_psi.k[1]));
    IVP_ASSERT_TRUE(!isnan(core->m_world_f_core_last_psi.pos.k[1]));
    IVP_ASSERT_TRUE(!isnan(core->delta_world_f_core_psis.k[1]));
    IVP_ASSERT_TRUE(mgr.anomalies_corrected > 0);

    ivp_environment_destroy(env);
}

IVP_TEST(anomaly_auto_correct_clamps_speed) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj = create_test_object(env);

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.auto_correct = true;
    cfg.max_speed = IVP_REAL(1000.0);
    ivp_anomaly_manager_init(&mgr, &cfg);

    /* Set excessive speed */
    obj->physical_core->speed.k[0] = IVP_REAL(5000.0);
    obj->physical_core->speed.k[1] = IVP_REAL(0.0);
    obj->physical_core->speed.k[2] = IVP_REAL(0.0);

    int result = ivp_anomaly_check_object(&mgr, obj);

    IVP_ASSERT(result & IVP_ANOMALY_EXCESSIVE_SPEED);

    /* Verify speed was clamped */
    ivp_real_t speed_mag = ivp_vec3r_length(&obj->physical_core->speed);
    IVP_ASSERT(speed_mag <= cfg.max_speed + IVP_REAL(0.1));
    IVP_ASSERT(mgr.anomalies_corrected > 0);

    ivp_environment_destroy(env);
}

IVP_TEST(anomaly_collision_cap_per_object) {
    ivp_environment_t *env = create_test_env();
    ivp_object_t *obj_a = create_test_object(env);
    ivp_object_t *obj_b = create_test_object(env);

    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t cfg;
    ivp_anomaly_config_init(&cfg);
    cfg.max_collisions_per_psi = 1;
    cfg.freeze_on_max_collisions = true;
    ivp_anomaly_manager_init(&mgr, &cfg);

    ivp_anomaly_manager_begin_psi(&mgr);
    IVP_ASSERT_TRUE(ivp_anomaly_manager_count_collision(&mgr, obj_a));
    IVP_ASSERT_TRUE(ivp_anomaly_manager_count_collision(&mgr, obj_b));
    IVP_ASSERT_TRUE(obj_a->physical_core->movement_state != IVP_MT_NOT_SIM);
    IVP_ASSERT_TRUE(obj_b->physical_core->movement_state != IVP_MT_NOT_SIM);

    /* over the limit: reported, but the movement state is owned by the sim
     * unit manager and is not touched */
    ivp_movement_type_t before = obj_a->physical_core->movement_state;
    IVP_ASSERT_FALSE(ivp_anomaly_manager_count_collision(&mgr, obj_a));
    IVP_ASSERT_EQ((int)obj_a->physical_core->movement_state, (int)before);
    IVP_ASSERT_TRUE(mgr.anomalies_detected > 0);

    /* In the real simulation, impacts_since_last_PSI is reset at the
     * start of each sim unit PSI.  Simulate that here. */
    obj_a->physical_core->impacts_since_last_PSI = 0;
    obj_b->physical_core->impacts_since_last_PSI = 0;
    ivp_anomaly_manager_begin_psi(&mgr);
    IVP_ASSERT_TRUE(ivp_anomaly_manager_count_collision(&mgr, obj_a));
    IVP_ASSERT_TRUE(ivp_anomaly_manager_count_collision(&mgr, obj_b));

    ivp_environment_destroy(env);
}

/* IVP_Hull_Manager::get_synapse_check_count: one hull check dispatches at
 * most 100 synapses (or fewer with a lower anomaly limit) and defers the
 * rest to the next PSI.  The counter is decremented after each dispatch, so
 * the limit n dispatches n + 2 synapses (reference legacy_defects
 * hull_check_budget). */
typedef struct recording_hull_event {
    ivp_listener_hull_t base;
    bool fired;
} recording_hull_event_t;

static void recording_hull_limit_exceeded(ivp_listener_hull_t *lh, ivp_hull_mgr_t *hm, float value) {
    (void)value;
    ((recording_hull_event_t *)lh)->fired = true;
    ivp_hull_mgr_remove_synapse(hm, lh);
}

static void recording_hull_deleted(ivp_listener_hull_t *lh, ivp_hull_mgr_t *hm) {
    ivp_hull_mgr_remove_synapse(hm, lh);
}

static const ivp_listener_hull_vt_t recording_hull_vt = {
    IVP_HULL_ELEM_POLYGON, recording_hull_limit_exceeded, recording_hull_deleted, NULL
};

IVP_TEST(hull_prediction_matches_next_accumulation) {
    ivp_hull_mgr_t hm;
    IVP_ASSERT_EQ(ivp_hull_mgr_init(&hm, NULL), IVP_OK);
    const float dt = 0.0151515156f;
    hm.hull_value_last_vpsi = hm.hull_center_value_last_vpsi = 3.36657453f;
    ivp_hull_mgr_increase_hull_by_x(&hm, 0.0, dt, 3.3984127044677734f, 3.398446798324585f);
    const float expected = IVP_X87_ARITHMETIC ? 3.4180662631988525f : 3.4180660247802734f;
    IVP_ASSERT_EQ(hm.hull_value_next_psi, expected);
    ivp_hull_mgr_increase_hull_by_x(&hm, dt, dt, 0.0f, 0.0f);
    IVP_ASSERT_EQ(hm.hull_value_last_vpsi, expected);
    IVP_ASSERT_EQ(hm.hull_center_value_last_vpsi, expected);
    ivp_hull_mgr_destroy(&hm);
}

IVP_TEST(hull_swept_distance_rounding) {
    ivp_hull_mgr_t hm;
    IVP_ASSERT_EQ(ivp_hull_mgr_init(&hm, NULL), IVP_OK);
    hm.hull_value_last_vpsi = 0.2f;
    hm.hull_center_value_last_vpsi = 0.1f;
    hm.gradient = 0.4f;
    hm.center_gradient = 0.3f;
    ivp_hull_mgr_increase_hull_by_x(&hm, 0.3, 0.1f, 0.0f, 0.0f);
#if IVP_X87_ARITHMETIC
    IVP_ASSERT_TRUE(hm.hull_value_last_vpsi == 0.32000002265f);
    IVP_ASSERT_TRUE(hm.hull_center_value_last_vpsi == 0.19000001252f);
#else
    IVP_ASSERT_TRUE(hm.hull_value_last_vpsi == 0.32f);
    IVP_ASSERT_TRUE(hm.hull_center_value_last_vpsi == 0.19f);
#endif
    IVP_ASSERT_TRUE(hm.hull_value_next_psi == hm.hull_value_last_vpsi);
    ivp_hull_mgr_destroy(&hm);
}

typedef struct hull_limited_alloc {
    ivp_allocator_t base;
    bool fail;
} hull_limited_alloc_t;

static void *hull_limited_allocate(size_t size, void *ctx) {
    return ((hull_limited_alloc_t *)ctx)->fail ? NULL : malloc(size);
}

static void hull_limited_free(void *p, size_t size, void *ctx) {
    (void)size;
    (void)ctx;
    free(p);
}

/* A synapse that found no room is in no list.  Removing it is harmless and
 * the next update inserts it. */
IVP_TEST(hull_synapse_without_memory_can_be_updated_and_removed) {
    hull_limited_alloc_t alloc = { { hull_limited_allocate, NULL, hull_limited_free, NULL }, false };
    alloc.base.ctx = &alloc;
    ivp_hull_mgr_t hm;
    IVP_ASSERT_EQ(ivp_hull_mgr_init(&hm, &alloc.base), IVP_OK);
    recording_hull_event_t events[64];
    alloc.fail = true;
    int inserted = 0;
    for (; inserted < 64; inserted++) {
        ivp_listener_hull_init(&events[inserted].base, &recording_hull_vt);
        ivp_hull_mgr_insert_synapse(&hm, &events[inserted].base, 0.0, 1.0);
        if (events[inserted].base.minlist_index == IVP_MINLIST_UNUSED) break;
    }
    IVP_ASSERT_TRUE(inserted < 64);
    ivp_listener_hull_t *left_out = &events[inserted].base;
    ivp_hull_mgr_remove_synapse(&hm, left_out);
    ivp_hull_mgr_update_synapse(&hm, left_out, 0.0, 0.5);
    IVP_ASSERT_EQ(left_out->minlist_index, IVP_MINLIST_UNUSED);
    alloc.fail = false;
    ivp_hull_mgr_update_lazy_synapse(&hm, left_out, 0.0, 0.5);
    IVP_ASSERT_TRUE(ivp_minlist_find_min_elem(&hm.sorted_synapses) == (void *)left_out);
    for (int i = 0; i <= inserted; i++) ivp_hull_mgr_remove_synapse(&hm, &events[i].base);
    IVP_ASSERT_FALSE(ivp_minlist_has_elements(&hm.sorted_synapses));
    ivp_hull_mgr_destroy(&hm);
}

IVP_TEST(anomaly_hull_check_budget) {
    const int expected_first_pass[] = { 102, 7 };
    for (int scenario = 0; scenario < 2; scenario++) {
        ivp_environment_t *env = create_test_env();
        IVP_ASSERT_TRUE(env != NULL);
        if (scenario == 1) env->anomaly_manager.config.max_collision_checks_per_psi = 5;

        recording_hull_event_t events[105];
        ivp_hull_mgr_t hm;
        IVP_ASSERT_EQ(ivp_hull_mgr_init(&hm, NULL), IVP_OK);
        const ivp_time_t now = env->current_time;
        const int event_count = expected_first_pass[scenario] + 3;

        ivp_hull_mgr_increase_hull_by_x(&hm, now, 1.0f, 1.0f, 1.0f);
        for (int i = 0; i < event_count; i++) {
            ivp_listener_hull_init(&events[i].base, &recording_hull_vt);
            events[i].fired = false;
            ivp_hull_mgr_insert_synapse(&hm, &events[i].base, now, 0.5);
        }

        ivp_hull_mgr_check_hull_synapses(&hm, env);
        /* equal keys are dispatched in reverse insertion order */
        for (int i = 0; i < event_count; i++) IVP_ASSERT_EQ(events[i].fired, i >= 3);

        ivp_hull_mgr_increase_hull_by_x(&hm, now + 1.0, 1.0f, 1.0f, 1.0f);
        ivp_hull_mgr_check_hull_synapses(&hm, env);
        IVP_ASSERT_TRUE(!ivp_minlist_has_elements(&hm.sorted_synapses));
        IVP_ASSERT_TRUE(events[0].fired && events[1].fired && events[2].fired);

        ivp_hull_mgr_destroy(&hm);
        ivp_environment_destroy(env);
    }
}

IVP_TEST(anomaly_wedged_body_collision_cap_no_overflow) {
    /* Exercise the same per-core increments as the anomaly API, including
     * the reference short conversion and the full mainline limit. */
    ivp_environment_t *env0 = create_test_env();
    ivp_object_t *obj0 = create_test_object(env0);
    ivp_anomaly_manager_t mgr;
    ivp_anomaly_config_t config;
    ivp_anomaly_config_init(&config);
    ivp_anomaly_manager_init(&mgr, &config);
    IVP_ASSERT_EQ(config.max_collisions_per_psi, 70000);
    for (int i = 0; i < config.max_collisions_per_psi; ++i) {
        IVP_ASSERT_TRUE(ivp_anomaly_manager_count_collision(&mgr, obj0));
#if !IVP_STABLE_INTERNAL_STATE
        IVP_ASSERT_EQ(obj0->physical_core->impacts_since_last_PSI, (short)(i + 1));
#endif
    }
#if IVP_STABLE_INTERNAL_STATE
    IVP_ASSERT_EQ(obj0->physical_core->impacts_since_last_PSI, config.max_collisions_per_psi);
    IVP_ASSERT_FALSE(ivp_anomaly_manager_count_collision(&mgr, obj0));
#endif
    ivp_environment_destroy(env0);

    /* Wedge a 0.52m-diameter ball into a 0.35m static wall slot and verify
     *    max_collisions_per_psi cleanly pauses the body for the PSI instead of
     *    spinning through millions of impacts.  An impact system stops after
     *    push 5001 and deletes the mindist that started it, so each side has
     *    several walls in the same place: with one, the ball is free after two
     *    systems, long before the mainline limit. */
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    cfg.delta_psi_time = IVP_REAL(1.0) / IVP_REAL(60.0);
    ivp_vec3r_set(&cfg.gravity, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
#if IVP_STABLE_INTERNAL_STATE
    cfg.anomaly_config.max_collisions_per_psi = SHRT_MAX + 1;
#else
    cfg.anomaly_config.max_collisions_per_psi = 256;
#endif
    ivp_environment_t *env = ivp_environment_create(&cfg);
    IVP_ASSERT_TRUE(env != NULL);

    ivp_compact_surface_t *wall_surf = ivp_build_box_surface(NULL, 1.0f, 1.0f, 0.5f);
    IVP_ASSERT_TRUE(wall_surf != NULL);
    enum { WALLS_PER_SIDE = 8 };
    ivp_surman_polygon_t wall_sm[2 * WALLS_PER_SIDE];

    ivp_object_template_t wt;
    ivp_object_template_init(&wt);
    wt.type = IVP_OBJECT_POLYGON;
    wt.mass = IVP_REAL(1e6);
    wt.physical_unmoveable = true;
    wt.start_in_simulation = false;
    for (int i = 0; i < 2 * WALLS_PER_SIDE; ++i) {
        ivp_surman_polygon_init(&wall_sm[i], wall_surf);
        ivp_vec3r_set(&wt.position, IVP_REAL(0.0), IVP_REAL(0.0),
                      i % 2 ? IVP_REAL(0.675) : IVP_REAL(-0.675));
        IVP_ASSERT_TRUE(ivp_environment_create_object(env, &wt, &wall_sm[i].base) != NULL);
    }

    ivp_object_template_t bt;
    ivp_object_template_init(&bt);
    bt.type = IVP_OBJECT_BALL;
    bt.ball_radius = IVP_REAL(0.26);
    bt.mass = IVP_REAL(1.0);
    bt.material.elasticity = IVP_REAL(0.5);
    ivp_vec3r_set(&bt.position, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_object_t *ball = ivp_environment_create_object(env, &bt, NULL);
    IVP_ASSERT_TRUE(ball != NULL);
    ivp_vec3r_t v0 = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.5));
    ivp_object_async_add_speed_ws(ball, &v0);

    ivp_statistic_manager_t *sm = ivp_environment_get_statistic_manager(env);
    int total_unmov = 0;
    int max_impacts = 0;
    for (int f = 0; f < 5; ++f) {
        ivp_statistic_manager_clear(sm);
        ivp_environment_simulate_dtime(env, IVP_REAL(1.0) / IVP_REAL(60.0));
        IVP_ASSERT_TRUE(sm->impact_counter <= 2 * cfg.anomaly_config.max_collisions_per_psi);
        if (sm->impact_counter > max_impacts) max_impacts = sm->impact_counter;
        total_unmov += sm->impact_unmov;
    }
    IVP_ASSERT_TRUE(total_unmov >= 1);
    IVP_ASSERT_TRUE(max_impacts >= cfg.anomaly_config.max_collisions_per_psi);

    ivp_environment_destroy(env);
    ivp_compact_surface_free(NULL, wall_surf);
}

int main(void) {
    IVP_REGISTER(anomaly_detect_nan_velocity);
    IVP_REGISTER(anomaly_detect_nan_position);
    IVP_REGISTER(anomaly_detect_nan_angular);
    IVP_REGISTER(anomaly_detect_excessive_speed);
    IVP_REGISTER(anomaly_detect_excessive_angular);
    IVP_REGISTER(anomaly_callback_fires);
    IVP_REGISTER(anomaly_auto_correct_zeros_nan);
    IVP_REGISTER(anomaly_auto_correct_clamps_speed);
    IVP_REGISTER(anomaly_collision_cap_per_object);
    IVP_REGISTER(hull_prediction_matches_next_accumulation);
    IVP_REGISTER(hull_swept_distance_rounding);
    IVP_REGISTER(hull_synapse_without_memory_can_be_updated_and_removed);
    IVP_REGISTER(anomaly_hull_check_budget);
    IVP_REGISTER(anomaly_wedged_body_collision_cap_no_overflow);

    IVP_RUN_ALL();
}
