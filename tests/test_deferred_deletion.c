/* test_deferred_deletion.c — deferred object deletion reentrancy
 *
 * Reference c90899a (tests/core/deferred_deletion_reentrancy.cxx): the
 * deletion queue stays deferred while end_deferred_deletion drains it.  A
 * deletion callback that deletes another object appends it to the queue
 * (it is deleted once, after the current object); one that deletes the
 * object being deleted is a no-op.
 */
#include "ivp_test.h"
#include "ivp_test_fault_allocator.h"

#include <ivp/controllers/ivp_actuator_check_dist.h>
#include <ivp/controllers/ivp_actuator_spring.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/dynamics/ivp_object_attach.h>
#include <ivp/events/ivp_listener_collision.h>
#include <ivp/events/ivp_listener_object.h>
#include <ivp/math/ivp_quat.h>
#include "dynamics/ivp_env_pipeline.h"
#include "dynamics/ivp_sim_internal.h"

#include <math.h>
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

/* ── joining and splitting simulation units in a controller ────────────── */

typedef enum unit_change {
    UNIT_JOIN_OWN,            /* a spring between the running and another unit */
    UNIT_JOIN_OTHERS,
    UNIT_JOIN_AND_REMOVE,
    UNIT_JOIN_AND_DELETE,     /* the partner is deleted in the same PSI */
    UNIT_JOIN_AND_FIX,        /* ... or becomes unmovable */
    UNIT_FIX_OWN,
    UNIT_FIX_OTHER,
    UNIT_ATTACH,              /* both objects on one core, the other core is deleted */
    UNIT_CHANGE_COUNT
} unit_change_t;

typedef struct unit_changer {
    ivp_object_t *o[6];
    ivp_spring_state_t spring;
    unit_change_t change;
    int running;
    int countdown;
} unit_changer_t;

static ivp_controller_handle_t add_test_spring(ivp_environment_t *env, unit_changer_t *u,
                                               ivp_object_t *a, ivp_object_t *b)
{
    ivp_vec3r_t zero;
    ivp_vec3r_set_zero(&zero);
    ivp_spring_state_init(&u->spring);
    ivp_spring_state_setup(&u->spring, a, &zero, b, &zero, IVP_REAL(1.0), IVP_REAL(50.0), IVP_REAL(1.0));
    return ivp_environment_add_controller(env, 0, ivp_controller_spring, &u->spring);
}

static void change_units(const ivp_event_sim_t *es, ivp_object_t *obj, void *ctx)
{
    unit_changer_t *u = (unit_changer_t *)ctx;
    ivp_object_t *own = u->o[u->running], *other = u->o[(u->running + 2) % 6];
    if (obj != own || --u->countdown != 0) return;
    ivp_environment_t *env = es->environment;
    switch (u->change) {
    case UNIT_JOIN_OWN: add_test_spring(env, u, own, other); break;
    case UNIT_JOIN_OTHERS: add_test_spring(env, u, u->o[(u->running + 1) % 6], other); break;
    case UNIT_JOIN_AND_REMOVE:
        ivp_environment_remove_controller(env, add_test_spring(env, u, own, other));
        break;
    case UNIT_JOIN_AND_DELETE:
        add_test_spring(env, u, own, other);
        ivp_environment_destroy_object(env, other);
        break;
    case UNIT_JOIN_AND_FIX:
        add_test_spring(env, u, own, other);
        ivp_object_change_unmovable_flag(other, true);
        break;
    case UNIT_FIX_OWN: ivp_object_change_unmovable_flag(own, true); break;
    case UNIT_FIX_OTHER: ivp_object_change_unmovable_flag(other, true); break;
    default: ivp_object_attach_object(own, other, IVP_OBJECT_ATTACH_CURRENT_DISTANCE); break;
    }
}

/* The walk over the simulation units has read some of them ahead. */
IVP_TEST(controller_joins_and_splits_units_of_the_running_psi)
{
    for (int change = 0; change < UNIT_CHANGE_COUNT; change++) {
        for (int running = 0; running < 6; running++) {
            ivp_environment_t *env = make_weightless_env();
            unit_changer_t u = { .change = (unit_change_t)change, .running = running, .countdown = 3 };
            for (int i = 0; i < 6; i++) u.o[i] = make_ball(env, (ivp_real_t)(10 * i));
            ivp_environment_add_controller(env, IVP_CP_MOTION, change_units, &u);
            for (int i = 0; i < 20; i++) ivp_environment_simulate_dtime(env, IVP_REAL(1.0 / 66.0));
            IVP_ASSERT_TRUE(u.countdown <= 0);
            ivp_core_t *own = u.o[running]->physical_core;
            if (change == UNIT_JOIN_OWN) {
                /* joined, and the spring pulls */
                ivp_core_t *other = u.o[(running + 2) % 6]->physical_core;
                IVP_ASSERT_TRUE(own->sim_unit == other->sim_unit);
                IVP_ASSERT_TRUE(fabs((double)own->speed.k[0]) > 0.1);
                IVP_ASSERT_TRUE(fabs((double)other->speed.k[0]) > 0.1);
            } else if (change == UNIT_JOIN_AND_REMOVE) {
                IVP_ASSERT_TRUE(own->sim_unit !=
                                u.o[(running + 2) % 6]->physical_core->sim_unit);
                IVP_ASSERT_NEAR((double)own->speed.k[0], 0.0, 1e-9);
            } else if (change == UNIT_FIX_OWN) {
                IVP_ASSERT_TRUE(own->physical_unmoveable);
            } else if (change == UNIT_ATTACH) {
                IVP_ASSERT_TRUE(own == u.o[(running + 2) % 6]->physical_core);
            }
            ivp_environment_destroy(env);
        }
    }
}

typedef struct reviver {
    ivp_object_t *running, *partner;
    int countdown;
} reviver_t;

static void fix_and_free_partner(const ivp_event_sim_t *es, ivp_object_t *obj, void *ctx)
{
    (void)es;
    reviver_t *r = (reviver_t *)ctx;
    if (obj != r->running || --r->countdown != 0) return;
    ivp_object_change_unmovable(r->partner, true);
    ivp_object_change_unmovable(r->partner, false);
}

/* The freed partner touches the running unit: the contact must not join the
 * units, and delete one of them, before the walk is over. */
IVP_TEST(controller_revives_an_object_that_touches_its_own)
{
    for (int priority = 0; priority < 4; priority++) {
        for (int running = 0; running < 2; running++) {
            static const int priorities[4] = { 2500, 1500, 500, -5 };
            ivp_environment_t *env = make_weightless_env();
            ivp_object_t *o[2];
            for (int i = 0; i < 2; i++) {
                o[i] = make_ball(env, IVP_REAL(1.05) * (ivp_real_t)i);
                ivp_object_enable_collision_detection(o[i], true);
                const ivp_vec3r_t v = ivp_vec3r(i ? IVP_REAL(-1.0) : IVP_REAL(1.0), IVP_REAL(0.0), IVP_REAL(0.0));
                ivp_object_async_add_speed_ws(o[i], &v);
            }
            for (int i = 0; i < 30 && !o[0]->fr_synapses; i++) ivp_environment_simulate_one_psi(env);
            IVP_ASSERT_NOT_NULL(o[0]->fr_synapses);
            reviver_t r = { .running = o[running], .partner = o[1 - running], .countdown = 1 };
            ivp_environment_add_controller(env, priorities[priority], fix_and_free_partner, &r);
            ivp_environment_simulate_one_psi(env);
            IVP_ASSERT_TRUE(r.countdown <= 0);
            /* joined once the controllers are done */
            IVP_ASSERT_NOT_NULL(o[0]->fr_synapses);
            IVP_ASSERT_TRUE(o[0]->physical_core->sim_unit == o[1]->physical_core->sim_unit);
            for (int i = 0; i < 20; i++) ivp_environment_simulate_one_psi(env);
            ivp_environment_destroy(env);
        }
    }
}

/* ── changes made by collision listeners ─────────────────────────────── */

typedef enum contact_change {
    CHANGE_DELETE, CHANGE_UNMOVABLE, CHANGE_COLLISION, CHANGE_PINNED, CHANGE_FREEZE, CHANGE_RECOMPILE, CHANGE_ATTACH, CHANGE_COUNT
} contact_change_t;

typedef struct contact_changer {
    ivp_collision_listener_t listener;
    ivp_environment_t *env;
    contact_change_t change;
    int calls, trigger;
    ivp_object_t *changed;
} contact_changer_t;

static void contact_changer_act(contact_changer_t *c, ivp_object_t *a, ivp_object_t *b)
{
    if (c->changed || ++c->calls < c->trigger) return;
    ivp_object_t *o = a->physical_core->physical_unmoveable ? b : a;
    ivp_object_t *other = o == a ? b : a;
    c->changed = o;
    switch (c->change) {
    case CHANGE_DELETE: ivp_environment_destroy_object(c->env, o); break;
    case CHANGE_UNMOVABLE: ivp_object_change_unmovable(o, true); break;
    case CHANGE_COLLISION: ivp_object_enable_collision_detection(o, false); break;
    case CHANGE_PINNED: ivp_object_set_pinned(o, true); break;
    case CHANGE_FREEZE: (void)ivp_object_disable_simulation(o); break;
    case CHANGE_RECOMPILE: ivp_object_recompile(o); break;
    case CHANGE_ATTACH:
        ivp_object_set_collision_group(o, 7);   /* the objects of a core do not collide */
        ivp_object_set_collision_group(other, 7);
        ivp_object_attach_object(other, o, IVP_OBJECT_ATTACH_CURRENT_DISTANCE);
        break;
    case CHANGE_COUNT: break;
    }
}

static void contact_changer_collision(void *ctx, const ivp_collision_event_t *ev)
{
    contact_changer_act((contact_changer_t *)ctx, ev->obj_a, ev->obj_b);
}

static void contact_changer_friction(void *ctx, const ivp_friction_event_t *ev)
{
    contact_changer_act((contact_changer_t *)ctx, ev->obj_a, ev->obj_b);
}

/* The running impact or friction system must not lose its contact points, and
 * the cores of an impact that was given up must not stay synchronized. */
IVP_TEST(collision_listeners_change_the_colliding_objects)
{
    static const int kinds[3] = { IVP_COLLISION_CB_PRE_COLLISION, IVP_COLLISION_CB_FRICTION_CREATED,
                                  IVP_COLLISION_CB_FRICTION_DELETED };
    for (int run = 0; run < 3 * (int)CHANGE_COUNT * 3; run++) {
        cascade_t unused;
        ivp_environment_t *env = make_env(&unused);
        contact_changer_t c;
        memset(&c, 0, sizeof(c));
        c.env = env;
        c.change = (contact_change_t)((run / 3) % (int)CHANGE_COUNT);
        c.trigger = 1 + 3 * (run / (3 * (int)CHANGE_COUNT));
        ivp_collision_listener_init(&c.listener, kinds[run % 3], &c);
        c.listener.pre_collision_fn = contact_changer_collision;
        c.listener.friction_created_fn = contact_changer_friction;
        c.listener.friction_deleted_fn = contact_changer_friction;

        /* three balls in a row run into a fixed one */
        ivp_object_t *o[4];
        for (int i = 0; i < 4; i++) {
            o[i] = make_ball(env, IVP_REAL(1.02) * (ivp_real_t)i);
            ivp_object_enable_collision_detection(o[i], true);
            const ivp_vec3r_t v = ivp_vec3r(IVP_REAL(3.0) - IVP_REAL(2.0) * (ivp_real_t)i,
                                            IVP_REAL(0.1) * (ivp_real_t)i, IVP_REAL(0.0));
            ivp_object_async_add_speed_ws(o[i], &v);
            (void)ivp_object_add_collision_listener(o[i], &c.listener);
        }
        ivp_object_change_unmovable(o[3], true);
        for (int s = 0; s < 120; s++) {
            ivp_environment_simulate_one_psi(env);
            for (int i = 0; i < 4; i++) {
                if (o[i] == c.changed && c.change == CHANGE_DELETE) o[i] = NULL;
                if (!o[i]) continue;
                IVP_ASSERT_NULL(o[i]->physical_core->old_sync_rot);
                IVP_ASSERT_TRUE(isfinite((double)o[i]->physical_core->speed.k[0]));
            }
        }
        if (c.changed && c.trigger == 1) {
            if (c.change == CHANGE_UNMOVABLE) IVP_ASSERT_TRUE(c.changed->physical_core->physical_unmoveable);
            if (c.change == CHANGE_PINNED) IVP_ASSERT_TRUE(c.changed->physical_core->pinned);
            if (c.change == CHANGE_COLLISION) IVP_ASSERT_FALSE(c.changed->collision_detection_enabled);
            if (c.change == CHANGE_ATTACH) IVP_ASSERT_TRUE(ivp_pvec_len(&c.changed->physical_core->objects) > 1);
        }
        if (run % 3 != 2 && c.trigger == 1) IVP_ASSERT_NOT_NULL(c.changed);
        ivp_environment_destroy(env);
    }
}

static void count_assert(const char *expr, const char *file, int line, const char *func, const char *msg, void *ctx)
{
    (void)expr; (void)file; (void)line; (void)func; (void)msg;
    ++*(int *)ctx;
}

/* An impact that runs out of memory is given up as a whole.  Debug builds
 * report the lost memory with assertions. */
IVP_TEST(impacts_survive_failed_allocations)
{
    int asserts = 0;
    ivp_set_assert_handler(count_assert, &asserts);
    for (int fail_at = 1;; fail_at++) {
        ivp_test_fault_allocator_t fault;
        ivp_test_fault_allocator_init(&fault, NULL);
        ivp_environment_config_t cfg;
        ivp_environment_config_init(&cfg);
        cfg.allocator = &fault.allocator;
        ivp_environment_t *env = ivp_environment_create(&cfg);
        IVP_ASSERT_NOT_NULL(env);
        ivp_object_t *o[4];
        for (int i = 0; i < 4; i++) {
            o[i] = make_ball(env, IVP_REAL(1.02) * (ivp_real_t)i);
            IVP_ASSERT_NOT_NULL(o[i]);
            ivp_object_enable_collision_detection(o[i], true);
            const ivp_vec3r_t v = ivp_vec3r(IVP_REAL(3.0) - IVP_REAL(2.0) * (ivp_real_t)i,
                                            IVP_REAL(0.1) * (ivp_real_t)i, IVP_REAL(0.0));
            ivp_object_async_add_speed_ws(o[i], &v);
        }
        ivp_test_fault_allocator_reset(&fault, fail_at);
        for (int step = 0; step < 20; step++) {
            ivp_environment_simulate_one_psi(env);
            for (int i = 0; i < 4; i++) {
                IVP_ASSERT_NULL(o[i]->physical_core->old_sync_rot);
                IVP_ASSERT_TRUE(isfinite((double)o[i]->physical_core->speed.k[0]));
            }
        }
        const bool done = fault.attempts < fail_at;
        ivp_test_fault_allocator_reset(&fault, INT_MAX);
        ivp_environment_destroy(env);
        if (done) {
            IVP_ASSERT_TRUE(fail_at > 10);
            break;
        }
    }
    ivp_set_assert_handler(NULL, NULL);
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
    IVP_REGISTER(controller_joins_and_splits_units_of_the_running_psi);
    IVP_REGISTER(controller_revives_an_object_that_touches_its_own);
    IVP_REGISTER(collision_listeners_change_the_colliding_objects);
    IVP_REGISTER(impacts_survive_failed_allocations);
    IVP_RUN_ALL();
}
