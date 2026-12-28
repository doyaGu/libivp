/* test_retail_contact.c -- contact decisions of the 2002 physics_RT.dll
 *
 * The push limit of an impact system.  The reference has the same case in
 * tests/core/legacy_defects.cxx (impact_push_limit).
 */
#include "ivp_test.h"

#include <ivp/diagnostics/ivp_statistic_manager.h>
#include <ivp/dynamics/ivp_core.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/events/ivp_listener_collision.h>

static ivp_environment_t *make_env(void)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_vec3r_set(&cfg.gravity, IVP_REAL(0.0), IVP_REAL(0.0), IVP_REAL(0.0));
    return ivp_environment_create(&cfg);
}

static ivp_object_t *make_ball(ivp_environment_t *env, double x, double y, double z, bool fixed)
{
    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.ball_radius = IVP_REAL(0.5);
    t.mass = IVP_REAL(1.0);
    t.physical_unmoveable = fixed;
    t.rot_inertia_is_factor = false;
    ivp_vec3r_set(&t.rot_inertia, IVP_REAL(0.1), IVP_REAL(0.1), IVP_REAL(0.1));
    t.speed_damp_factor = IVP_REAL(0.0);
    t.material.friction = IVP_REAL(0.0);
    t.material.elasticity = IVP_REAL(1.0);
    ivp_vec3r_set(&t.position, (ivp_real_t)x, (ivp_real_t)y, (ivp_real_t)z);
    return ivp_environment_create_object(env, &t, NULL);
}

/* ── IVP_Impact_System: push limit ─────────────────────────────────────── */

/* Counts the pushes of the first impact system that runs into its limit. */
typedef struct push_limit {
    ivp_collision_listener_t listener;
    ivp_statistic_manager_t *stats;
    bool refuse_pair;            /* filter out each pair while it collides */
    const ivp_object_t *refused[2];
    int sum_before, deleted_before;
    int pushes, deleted;
} push_limit_t;

static bool push_limit_filter(const ivp_object_t *a, const ivp_object_t *b, void *ctx)
{
    const push_limit_t *p = (const push_limit_t *)ctx;
    return !((a == p->refused[0] && b == p->refused[1]) ||
             (a == p->refused[1] && b == p->refused[0]));
}

static void push_limit_pre(void *ctx, const ivp_collision_event_t *event)
{
    push_limit_t *p = (push_limit_t *)ctx;
    if (p->refuse_pair) {
        /* the pair's mindist is the one that calls us: its deletion is
         * put off to the end of the impact */
        p->refused[0] = event->obj_a;
        p->refused[1] = event->obj_b;
        ivp_object_recheck_collision_filter(event->obj_a);
    }
    p->sum_before = p->stats->impact_sum_sys;
    p->deleted_before = p->stats->mindists_deleted;
}

static void push_limit_post(void *ctx, const ivp_collision_event_t *event)
{
    push_limit_t *p = (push_limit_t *)ctx;
    (void)event;
    /* the statistics count one for the system itself */
    int count = p->stats->impact_sum_sys - p->sum_before - 1;
    if (p->pushes || count < 1000) return;
    p->pushes = count;
    p->deleted = p->stats->mindists_deleted - p->deleted_before;
}

/* A ball that bounces without loss between two fixed ones is pushed to and
 * fro inside one impact system. */
static void run_push_limit(push_limit_t *p, bool refuse_pair)
{
    memset(p, 0, sizeof(*p));
    p->refuse_pair = refuse_pair;
    ivp_environment_t *env = make_env();
    p->stats = ivp_environment_get_statistic_manager(env);
    env->collision_filter = ivp_collision_filter_callback(push_limit_filter, p);
    ivp_collision_listener_init(&p->listener,
                                IVP_COLLISION_CB_PRE_COLLISION | IVP_COLLISION_CB_POST_COLLISION, p);
    p->listener.pre_collision_fn = push_limit_pre;
    p->listener.post_collision_fn = push_limit_post;
    ivp_environment_add_collision_listener_global(env, &p->listener);

    make_ball(env, -1.01, 0.0, 0.0, true);
    make_ball(env, 1.01, 0.0, 0.0, true);
    ivp_object_t *ball = make_ball(env, 0.0, 0.0, 0.0, false);
    ivp_object_ensure_in_simulation(ball);
    ivp_vec3r_set(&ball->physical_core->speed, (ivp_real_t)0.1f, IVP_REAL(0.0), IVP_REAL(0.0));
    ivp_environment_simulate_dtime(env, 1.0 / 66.0);

    ivp_environment_remove_collision_listener_global(env, &p->listener);
    ivp_environment_destroy(env);
}

/* RVA 0x243FD-0x2442B: the system stops after push 5001 and deletes the
 * mindist whose impact started it. */
IVP_TEST(impact_system_stops_after_push_5001)
{
    push_limit_t p;
    run_push_limit(&p, false);
    IVP_ASSERT_EQ(p.pushes, 5001);
    IVP_ASSERT_EQ(p.deleted, 1);
}

/* The mindist was already due for deletion at the end of the impact: it is
 * deleted once (ASan reports a second deletion). */
IVP_TEST(impact_system_limit_deletes_a_deferred_mindist_once)
{
    push_limit_t p;
    run_push_limit(&p, true);
    IVP_ASSERT_EQ(p.pushes, 5001);
    IVP_ASSERT_EQ(p.deleted, 1);
}

int main(void)
{
    IVP_REGISTER(impact_system_stops_after_push_5001);
    IVP_REGISTER(impact_system_limit_deletes_a_deferred_mindist_once);
    IVP_RUN_ALL();
}
