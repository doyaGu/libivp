/* test_deferred_deletion.c — deferred object deletion reentrancy
 *
 * Reference c90899a (tests/core/deferred_deletion_reentrancy.cxx): the
 * deletion queue stays deferred while end_deferred_deletion drains it.  A
 * deletion callback that deletes another object appends it to the queue
 * (it is deleted once, after the current object); one that deletes the
 * object being deleted is a no-op.
 */
#include "ivp_test.h"

#include <ivp/controllers/ivp_actuator_check_dist.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/events/ivp_listener_object.h>
#include <ivp/math/ivp_quat.h>
#include "dynamics/ivp_env_pipeline.h"
#include "dynamics/ivp_sim_internal.h"

#include <string.h>

typedef struct cascade {
    ivp_listener_object_t listener;
    ivp_environment_t *env;
    ivp_object_t *trigger;   /* deleting it deletes 'victim' */
    ivp_object_t *victim;
    int deleted;
} cascade_t;

static void cascade_deleted(ivp_listener_object_t *self, ivp_event_object_t *ev)
{
    cascade_t *c = (cascade_t *)self->user_data;
    c->deleted++;
    if (ev->real_object == c->trigger && c->victim) {
        ivp_object_t *o = c->victim;
        c->victim = NULL;
        ivp_environment_destroy_object(c->env, o);
    }
}

static ivp_object_t *make_ball(ivp_environment_t *env, ivp_real_t x)
{
    ivp_object_template_t t;
    ivp_object_template_init(&t);
    t.type = IVP_OBJECT_BALL;
    t.ball_radius = IVP_REAL(0.5);
    t.mass = IVP_REAL(1.0);
    t.rot_inertia_is_factor = false;
    ivp_vec3r_set(&t.rot_inertia, IVP_REAL(0.1), IVP_REAL(0.1), IVP_REAL(0.1));
    ivp_vec3r_set(&t.position, x, IVP_REAL(0.0), IVP_REAL(0.0));
    t.orientation = ivp_quatr_identity();
    return ivp_environment_create_object(env, &t, NULL);
}

static ivp_environment_t *make_env(cascade_t *c)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_environment_t *env = ivp_environment_create(&cfg);
    memset(c, 0, sizeof(*c));
    c->env = env;
    c->listener.event_object_deleted = cascade_deleted;
    c->listener.user_data = c;
    return env;
}

/* the reference scenario: both objects queued, deleting the first deletes
 * the second (already queued) */
IVP_TEST(deferred_deletion_callback_deletes_queued_object)
{
    cascade_t c;
    ivp_environment_t *env = make_env(&c);
    c.trigger = make_ball(env, IVP_REAL(0.0));
    c.victim = make_ball(env, IVP_REAL(2.0));
    ivp_object_t *second = c.victim;
    int n0 = ivp_environment_get_object_count(env);
    ivp_environment_add_listener_object_global(env, &c.listener);

    ivp_env_begin_deferred_deletion(env);
    ivp_environment_destroy_object(env, c.trigger);
    ivp_environment_destroy_object(env, second);
    IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0);
    ivp_env_end_deferred_deletion(env);

    IVP_ASSERT_EQ(c.deleted, 2);
    IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0 - 2);
    ivp_environment_remove_listener_object_global(env, &c.listener);
    ivp_environment_destroy(env);
}

/* a callback during the drain deletes an object that was not queued: it is
 * appended and deleted after the current one */
IVP_TEST(deferred_deletion_callback_appends_to_queue)
{
    cascade_t c;
    ivp_environment_t *env = make_env(&c);
    c.trigger = make_ball(env, IVP_REAL(0.0));
    c.victim = make_ball(env, IVP_REAL(2.0));
    int n0 = ivp_environment_get_object_count(env);
    ivp_environment_add_listener_object_global(env, &c.listener);

    ivp_env_begin_deferred_deletion(env);
    ivp_environment_destroy_object(env, c.trigger);
    ivp_env_end_deferred_deletion(env);

    IVP_ASSERT_EQ(c.deleted, 2);
    IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0 - 2);
    ivp_environment_remove_listener_object_global(env, &c.listener);
    ivp_environment_destroy(env);
}

/* a callback deletes the object whose deletion is running */
IVP_TEST(deferred_deletion_callback_deletes_current_object)
{
    cascade_t c;
    ivp_environment_t *env = make_env(&c);
    c.trigger = make_ball(env, IVP_REAL(0.0));
    c.victim = c.trigger;
    int n0 = ivp_environment_get_object_count(env);
    ivp_environment_add_listener_object_global(env, &c.listener);

    ivp_env_begin_deferred_deletion(env);
    ivp_environment_destroy_object(env, c.trigger);
    ivp_env_end_deferred_deletion(env);

    IVP_ASSERT_EQ(c.deleted, 1);
    IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0 - 1);
    ivp_environment_remove_listener_object_global(env, &c.listener);
    ivp_environment_destroy(env);
}

/* the same outside a deferred scope */
IVP_TEST(immediate_deletion_callback_deletes_current_object)
{
    cascade_t c;
    ivp_environment_t *env = make_env(&c);
    c.trigger = make_ball(env, IVP_REAL(0.0));
    c.victim = c.trigger;
    int n0 = ivp_environment_get_object_count(env);
    ivp_environment_add_listener_object_global(env, &c.listener);

    ivp_environment_destroy_object(env, c.trigger);

    IVP_ASSERT_EQ(c.deleted, 1);
    IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0 - 1);
    ivp_environment_remove_listener_object_global(env, &c.listener);
    ivp_environment_destroy(env);
}

IVP_TEST(deferred_deletion_queue_failure_preserves_object)
{
    cascade_t c;
    ivp_environment_t *env = make_env(&c);
    ivp_object_t *obj = make_ball(env, IVP_REAL(0.0));
    IVP_ASSERT_TRUE(obj != NULL);
    const ivp_object_handle_t handle = ivp_environment_get_object_handle(obj);
    const int object_count = ivp_environment_get_object_count(env);

    ivp_env_begin_deferred_deletion(env);
    ivp_pvec_t saved = env->pl->deferred_deletions;
    env->pl->deferred_deletions.elems = NULL;
    env->pl->deferred_deletions.n = 0;
    env->pl->deferred_deletions.cap = -1;

    IVP_ASSERT_FALSE(ivp_environment_destroy_object_by_handle(env, handle));
    IVP_ASSERT_FALSE(obj->object_deletion_deferred);
    IVP_ASSERT_FALSE(obj->check_vicinity_on_deferred_deletion);
    IVP_ASSERT_EQ(ivp_environment_get_object_count(env), object_count);

    env->pl->deferred_deletions = saved;
    ivp_env_end_deferred_deletion(env);
    IVP_ASSERT_TRUE(ivp_environment_destroy_object_by_handle(env, handle));
    ivp_environment_destroy(env);
}

/* ── deleting objects from callbacks of the simulation ─────────────────── */

typedef struct kill_switch {
    ivp_listener_object_t listener;
    ivp_environment_t *env;
    ivp_object_t *victim;
    int calls;
    int countdown;
} kill_switch_t;

static void kill_victim(kill_switch_t *k)
{
    k->calls++;
    if (!k->victim || --k->countdown > 0) return;
    ivp_object_t *o = k->victim;
    k->victim = NULL;
    ivp_environment_destroy_object(k->env, o);
}

static void kill_from_controller(const ivp_event_sim_t *es, ivp_object_t *obj, void *ctx)
{
    (void)es;
    (void)obj;
    kill_victim((kill_switch_t *)ctx);
}

static void kill_from_listener(ivp_listener_object_t *self, ivp_event_object_t *ev)
{
    (void)ev;
    kill_victim((kill_switch_t *)self->user_data);
}

static void count_event(ivp_listener_object_t *self, ivp_event_object_t *ev)
{
    (void)ev;
    ++*(int *)self->user_data;
}

static ivp_environment_t *make_weightless_env(void)
{
    ivp_environment_config_t cfg;
    ivp_environment_config_init(&cfg);
    ivp_vec3r_set_zero(&cfg.gravity);
    return ivp_environment_create(&cfg);
}

/* The object is the only one of its simulation unit, or it is in a unit that
 * was simulated before or comes after the running one. */
IVP_TEST(controller_deletes_objects_of_any_unit)
{
    for (int victim = 0; victim < 3; victim++) {
        ivp_environment_t *env = make_weightless_env();
        ivp_object_t *o[3];
        for (int i = 0; i < 3; i++) o[i] = make_ball(env, (ivp_real_t)(10 * i));
        kill_switch_t k = { .env = env, .victim = o[victim], .countdown = 5 };
        ivp_environment_add_controller(env, IVP_CP_MOTION, kill_from_controller, &k);
        const int n0 = ivp_environment_get_object_count(env);
        for (int i = 0; i < 6; i++) ivp_environment_simulate_dtime(env, IVP_REAL(1.0 / 66.0));
        IVP_ASSERT_TRUE(k.victim == NULL);
        IVP_ASSERT_TRUE(k.calls > 5);
        IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0 - 1);
        ivp_environment_destroy(env);
    }
}

IVP_TEST(listener_deletes_its_object_when_it_freezes)
{
    ivp_environment_t *env = make_weightless_env();
    ivp_object_t *o = make_ball(env, IVP_REAL(0.0));
    make_ball(env, IVP_REAL(20.0));
    kill_switch_t k = { .env = env, .victim = o, .countdown = 1 };
    k.listener.event_object_frozen = kill_from_listener;
    k.listener.user_data = &k;
    ivp_object_add_listener_object(o, &k.listener);
    int global_calls = 0;
    ivp_listener_object_t global = { .event_object_frozen = count_event, .user_data = &global_calls };
    ivp_environment_add_listener_object_global(env, &global);
    const int n0 = ivp_environment_get_object_count(env);
    for (int i = 0; i < 400 && k.victim; i++) {
        ivp_environment_simulate_dtime(env, IVP_REAL(1.0 / 66.0));
    }
    IVP_ASSERT_TRUE(k.victim == NULL);
    IVP_ASSERT_TRUE(global_calls >= 1);   /* the other listeners still hear of it */
    IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0 - 1);
    ivp_environment_remove_listener_object_global(env, &global);
    ivp_environment_destroy(env);
}

/* queued revival in a PSI, and at once by the application */
IVP_TEST(listener_deletes_its_object_when_it_wakes_up)
{
    for (int now = 0; now < 2; now++) {
        ivp_environment_t *env = make_weightless_env();
        ivp_object_template_t t;
        ivp_object_template_init(&t);
        t.type = IVP_OBJECT_BALL;
        t.ball_radius = IVP_REAL(0.5);
        t.start_in_simulation = false;
        ivp_object_t *o = ivp_environment_create_object(env, &t, NULL);
        IVP_ASSERT_TRUE(o != NULL);
        kill_switch_t k = { .env = env, .victim = o, .countdown = 1 };
        k.listener.event_object_revived = kill_from_listener;
        k.listener.user_data = &k;
        ivp_object_add_listener_object(o, &k.listener);
        const int n0 = ivp_environment_get_object_count(env);
        if (now) {
            ivp_object_ensure_in_simulation_now(o);
        } else {
            ivp_object_ensure_in_simulation(o);
            ivp_environment_simulate_dtime(env, IVP_REAL(2.0 / 66.0));
        }
        IVP_ASSERT_TRUE(k.victim == NULL);
        IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0 - 1);
        ivp_environment_simulate_dtime(env, IVP_REAL(2.0 / 66.0));
        ivp_environment_destroy(env);
    }
}

static void kill_from_distance(void *ctx, ivp_object_t *a, ivp_object_t *b,
                               ivp_real_t distance, bool entered)
{
    (void)a;
    (void)b;
    (void)distance;
    if (entered) kill_victim((kill_switch_t *)ctx);
}

IVP_TEST(check_distance_event_deletes_an_object)
{
    for (int victim = 0; victim < 2; victim++) {
        ivp_environment_t *env = make_weightless_env();
        ivp_object_t *o[2] = { make_ball(env, IVP_REAL(0.0)), make_ball(env, IVP_REAL(5.0)) };
        ivp_vec3r_t pa, pb, speed;
        ivp_vec3r_set_zero(&pa);
        ivp_vec3r_set(&pb, IVP_REAL(5.0), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_vec3r_set(&speed, IVP_REAL(5.0), IVP_REAL(0.0), IVP_REAL(0.0));
        ivp_check_dist_state_t state;
        ivp_check_dist_state_setup(&state, o[0], &pa, o[1], &pb, IVP_REAL(2.0));
        kill_switch_t k = { .env = env, .victim = o[victim], .countdown = 1 };
        ivp_check_dist_set_callback(&state, kill_from_distance, &k);
        IVP_ASSERT_TRUE(ivp_check_dist_attach(&state, env));
        ivp_object_async_add_speed_ws(o[0], &speed);
        const int n0 = ivp_environment_get_object_count(env);
        for (int i = 0; i < 60; i++) ivp_environment_simulate_dtime(env, IVP_REAL(1.0 / 66.0));
        IVP_ASSERT_TRUE(k.victim == NULL);
        IVP_ASSERT_FALSE(state.attached);
        IVP_ASSERT_EQ(ivp_environment_get_object_count(env), n0 - 1);
        ivp_environment_destroy(env);
    }
}

int main(void)
{
    IVP_REGISTER(deferred_deletion_callback_deletes_queued_object);
    IVP_REGISTER(deferred_deletion_callback_appends_to_queue);
    IVP_REGISTER(deferred_deletion_callback_deletes_current_object);
    IVP_REGISTER(immediate_deletion_callback_deletes_current_object);
    IVP_REGISTER(deferred_deletion_queue_failure_preserves_object);
    IVP_REGISTER(controller_deletes_objects_of_any_unit);
    IVP_REGISTER(listener_deletes_its_object_when_it_freezes);
    IVP_REGISTER(listener_deletes_its_object_when_it_wakes_up);
    IVP_REGISTER(check_distance_event_deletes_an_object);
    IVP_RUN_ALL();
}
