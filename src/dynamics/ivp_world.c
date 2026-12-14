/* ivp_world.c -- Handle-based physics world, immutable refcounted shapes,
 * joints, liquids, owned event ring buffer, and cross-thread zero-replay
 * atomic CoW snapshots.
 */
#include <ivp/dynamics/ivp_world.h>

#include <ivp/base/ivp_allocator.h>
#include <ivp/base/ivp_assert.h>
#include <ivp/containers/ivp_set.h>
#include <ivp/controllers/ivp_actuator_spring.h>
#include <ivp/controllers/ivp_constraint.h>
#include <ivp/controllers/ivp_controller_buoyancy.h>
#include <ivp/controllers/ivp_liquid_surface.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/events/ivp_listener_collision.h>
#include <ivp/events/ivp_listener_object.h>
#include <ivp/geometry/ivp_qbvh.h>
#include <ivp/math/ivp_transform.h>

#include "base/ivp_arena_internal.h"
#include "dynamics/ivp_env_pipeline.h"
#include "dynamics/ivp_world_arena.h"

#include <math.h>
#include <stdalign.h>
#include <stdatomic.h>
#include <string.h>

#define WORLD_EVENT_RING_CAP 256u

/* ── Portable 64-byte aligned host allocation (for refcounted structs) ──── */

static void *world_aligned64_alloc(size_t size)
{
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = size + align + sizeof(void *);
    unsigned char *raw = (unsigned char *)ivp_alloc(host, total);
    if (!raw) return NULL;
    uintptr_t addr = (uintptr_t)(raw + sizeof(void *));
    uintptr_t aligned = (addr + (align - 1u)) & ~(align - 1u);
    void **back = (void **)(aligned - sizeof(void *));
    *back = raw;
    memset((void *)aligned, 0, size);
    return (void *)aligned;
}

static void world_aligned64_free(void *ptr, size_t size)
{
    if (!ptr) return;
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t align = 64u;
    const size_t total = size + align + sizeof(void *);
    void **back = (void **)((uintptr_t)ptr - sizeof(void *));
    ivp_free(host, *back, total);
}

/* ── Immutable refcounted shape ─────────────────────────────────────────── */

struct ivp_shape {
    _Alignas(64) atomic_uint_fast32_t refcount;
    ivp_shape_kind_t       kind;
    ivp_real_t             ball_radius;
    bool                   owns_surface;
    ivp_compact_surface_t *surface;
    ivp_qbvh_t            *qbvh;
    ivp_surman_ball_t      ball_surman;
    ivp_surman_polygon_t   poly_surman;
};

ivp_shape_t *ivp_shape_create_ball(ivp_real_t radius, ivp_result_t *result)
{
    if (!(radius > IVP_REAL(0.0))) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    ivp_shape_t *shape = (ivp_shape_t *)world_aligned64_alloc(sizeof(*shape));
    if (!shape) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    atomic_init(&shape->refcount, 1u);
    shape->kind = IVP_SHAPE_BALL;
    shape->ball_radius = radius;
    ivp_surman_ball_init(&shape->ball_surman, (float)radius);
    ivp_result_set(result, IVP_OK);
    return shape;
}

ivp_shape_t *ivp_shape_create_polygon(ivp_compact_surface_t *surface,
                                      bool take_ownership,
                                      ivp_result_t *result)
{
    if (!surface) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }
    ivp_shape_t *shape = (ivp_shape_t *)world_aligned64_alloc(sizeof(*shape));
    if (!shape) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    atomic_init(&shape->refcount, 1u);
    shape->kind = IVP_SHAPE_POLYGON;
    shape->surface = surface;
    shape->owns_surface = take_ownership;
    ivp_surman_polygon_init(&shape->poly_surman, surface);

    if (!ivp_surface_get_single_convex(surface)) {
        shape->qbvh = ivp_qbvh_build(surface, ivp_default_allocator());
        if (shape->qbvh) {
            ivp_surman_polygon_set_qbvh(&shape->poly_surman, shape->qbvh);
        }
    }

    ivp_result_set(result, IVP_OK);
    return shape;
}

ivp_shape_t *ivp_shape_retain(ivp_shape_t *shape)
{
    if (!shape) return NULL;
    atomic_fetch_add_explicit(&shape->refcount, 1u, memory_order_relaxed);
    return shape;
}

void ivp_shape_release(ivp_shape_t *shape)
{
    if (!shape) return;
    if (atomic_fetch_sub_explicit(&shape->refcount, 1u, memory_order_acq_rel) == 1u) {
        if (shape->qbvh) {
            ivp_surman_polygon_set_qbvh(&shape->poly_surman, NULL);
            ivp_qbvh_destroy(shape->qbvh, ivp_default_allocator());
        }
        if (shape->owns_surface && shape->surface) {
            ivp_compact_surface_free(ivp_default_allocator(), shape->surface);
        }
        world_aligned64_free(shape, sizeof(*shape));
    }
}

ivp_shape_kind_t ivp_shape_kind(const ivp_shape_t *shape)
{
    return shape ? shape->kind : IVP_SHAPE_BALL;
}

ivp_real_t ivp_shape_ball_radius(const ivp_shape_t *shape)
{
    return (shape && shape->kind == IVP_SHAPE_BALL) ? shape->ball_radius : IVP_REAL(0.0);
}

const ivp_surman_t *ivp_shape_surman(const ivp_shape_t *shape)
{
    if (!shape) return NULL;
    return shape->kind == IVP_SHAPE_BALL
               ? &shape->ball_surman.base
               : &shape->poly_surman.base;
}

/* ── Arena-resident mutable world state ─────────────────────────────────── */

typedef struct world_body_slot {
    ivp_object_t *obj;
    ivp_shape_t  *shape;
    uint32_t      gen;
    uint32_t      next_free;
    uint8_t       alive;
    uint8_t       awake;
    uint8_t       listen_collisions;
    uint8_t       unmovable;
} world_body_slot_t;

typedef struct world_joint_record {
    ivp_joint_kind_t        kind;
    uint32_t                slot;
    uint32_t                gen;
    ivp_body_h_t            body_a;
    ivp_body_h_t            body_b;
    ivp_controller_handle_t controller;
    bool                    alive;
    bool                    broken;

    ivp_constraint_state_t  constraint;
    ivp_spring_state_t      spring;
    ivp_object_t           *force_obj;
    ivp_vec3r_t             force_pos_cs;
    ivp_vec3r_t             force_ws;
} world_joint_record_t;

typedef struct world_joint_slot {
    world_joint_record_t *rec;
    uint32_t              gen;
    uint32_t              next_free;
} world_joint_slot_t;

typedef struct world_liquid_record {
    uint32_t                    slot;
    uint32_t                    gen;
    bool                        alive;
    ivp_liquid_surface_simple_t surface;
    ivp_set_active_t            core_set;
    ivp_buoyancy_attacher_t    *attacher;
} world_liquid_record_t;

typedef struct world_liquid_slot {
    world_liquid_record_t *rec;
    uint32_t               gen;
    uint32_t               next_free;
} world_liquid_slot_t;

/* Always allocated at offset ivp_world_arena_header_size() inside arena. */
typedef struct world_state {
    ivp_environment_t        *env;
    uint64_t                  psi_count;
    uint64_t                  next_event_seq;
    uint64_t                  dropped_events;
    bool                      clear_scratch_arenas;
    bool                      record_events;

    world_body_slot_t        *bodies;
    uint64_t                 *body_client_ids;
    uint32_t                  body_cap;
    uint32_t                  body_count;
    uint32_t                  body_free_head;

    world_joint_slot_t       *joints;
    uint32_t                  joint_cap;
    uint32_t                  joint_count;
    uint32_t                  joint_free_head;

    world_liquid_slot_t      *liquids;
    uint32_t                  liquid_cap;
    uint32_t                  liquid_count;
    uint32_t                  liquid_free_head;

    ivp_world_event_t        *events;
    uint32_t                  event_cap;
    uint32_t                  event_head;
    uint32_t                  event_count;

    ivp_listener_object_t     object_listener;
    ivp_collision_listener_t  collision_listener;
} world_state_t;

/* ── Host-side world shell & immutable snapshot ─────────────────────────── */

struct ivp_world_snapshot {
    _Alignas(64) atomic_uint_fast32_t refcount;
    ivp_world_image_t  image;
    ivp_shape_t      **shapes;
    size_t             shape_count;
    uint64_t           psi_count;
    ivp_time_t         time;
};

struct ivp_world {
    ivp_world_arena_t    *arena;
    ivp_world_snapshot_t *last_snap;
    ivp_shape_t         **retained_shapes;
    size_t                retained_count;
    size_t                retained_cap;
};

static inline world_state_t *world_state_of(const ivp_world_t *world)
{
    return (world_state_t *)(void *)(ivp_world_arena_base(world->arena) +
                                     ivp_world_arena_header_size());
}

/* ── Shape pinning on host world shell ──────────────────────────────────── */

static bool world_pin_shape(ivp_world_t *world, ivp_shape_t *shape)
{
    if (!shape) return true;
    for (size_t i = 0; i < world->retained_count; ++i) {
        if (world->retained_shapes[i] == shape) return true;
    }
    if (world->retained_count == world->retained_cap) {
        size_t new_cap = world->retained_cap ? world->retained_cap * 2u : 16u;
        const ivp_allocator_t *host = ivp_default_allocator();
        ivp_shape_t **arr = (ivp_shape_t **)ivp_realloc(
            host, world->retained_shapes,
            world->retained_cap * sizeof(*arr),
            new_cap * sizeof(*arr));
        if (!arr) return false;
        world->retained_shapes = arr;
        world->retained_cap = new_cap;
    }
    world->retained_shapes[world->retained_count++] = ivp_shape_retain(shape);
    return true;
}

static bool world_reserve_shapes(ivp_world_t *world, size_t needed)
{
    if (needed <= world->retained_cap) return true;
    size_t new_cap = world->retained_cap ? world->retained_cap : 16u;
    while (new_cap < needed) new_cap *= 2u;
    const ivp_allocator_t *host = ivp_default_allocator();
    ivp_shape_t **arr = (ivp_shape_t **)ivp_realloc(
        host, world->retained_shapes,
        world->retained_cap * sizeof(*arr),
        new_cap * sizeof(*arr));
    if (!arr) return false;
    world->retained_shapes = arr;
    world->retained_cap = new_cap;
    return true;
}

/* ── Internal body/joint/liquid slot lookup ─────────────────────────────── */

static inline bool world_slot_from_obj(const world_state_t *ws,
                                       const ivp_object_t *obj,
                                       uint32_t *out_slot)
{
    if (!ws || !obj) return false;
    uintptr_t tag = (uintptr_t)ivp_object_get_client_data(obj);
    if (tag == 0u) return false;
    uint32_t slot = (uint32_t)(tag - 1u);
    if (slot >= ws->body_cap || !ws->bodies[slot].alive || ws->bodies[slot].obj != obj) {
        return false;
    }
    *out_slot = slot;
    return true;
}

static inline world_body_slot_t *world_get_body_slot(const world_state_t *ws,
                                                     ivp_body_h_t h)
{
    if (!ws || !ivp_body_h_is_valid(h) || h.slot >= ws->body_cap) return NULL;
    world_body_slot_t *s = &ws->bodies[h.slot];
    if (!s->alive || s->gen != h.gen || !s->obj) return NULL;
    return s;
}

static inline world_joint_record_t *world_get_joint_rec(const world_state_t *ws,
                                                        ivp_joint_h_t h)
{
    if (!ws || !ivp_joint_h_is_valid(h) || h.slot >= ws->joint_cap) return NULL;
    world_joint_slot_t *s = &ws->joints[h.slot];
    if (!s->rec || !s->rec->alive || s->gen != h.gen) return NULL;
    return s->rec;
}

static inline world_liquid_record_t *world_get_liquid_rec(const world_state_t *ws,
                                                          ivp_liquid_h_t h)
{
    if (!ws || !ivp_liquid_h_is_valid(h) || h.slot >= ws->liquid_cap) return NULL;
    world_liquid_slot_t *s = &ws->liquids[h.slot];
    if (!s->rec || !s->rec->alive || s->gen != h.gen) return NULL;
    return s->rec;
}

/* ── Event ring push ────────────────────────────────────────────────────── */

static void world_push_event(world_state_t *ws, const ivp_world_event_t *ev_in)
{
    if (!ws || !ws->record_events || !ws->events || ws->event_cap == 0u) return;
    ivp_world_event_t ev = *ev_in;
    ev.sequence = ++ws->next_event_seq;
    ev.time = ws->env ? ivp_environment_get_time(ws->env) : 0.0;
    if (ws->event_count == ws->event_cap) {
        ws->events[ws->event_head] = ev;
        ws->event_head = (ws->event_head + 1u) % ws->event_cap;
        ws->dropped_events++;
    } else {
        uint32_t idx = (ws->event_head + ws->event_count) % ws->event_cap;
        ws->events[idx] = ev;
        ws->event_count++;
    }
}

/* ── Deterministic client_id comparator (stateless function pointer) ────── */

static bool world_client_id_compare(const void *a, const void *b)
{
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    uintptr_t ta = (uintptr_t)a;
    uintptr_t tb = (uintptr_t)b;
    if (!world || ta == 0u || tb == 0u) {
        return ta < tb;
    }
    const world_state_t *ws = world_state_of(world);
    uint32_t sa = (uint32_t)(ta - 1u);
    uint32_t sb = (uint32_t)(tb - 1u);
    if (sa >= ws->body_cap || sb >= ws->body_cap) {
        return sa < sb;
    }
    uint64_t ida = ws->body_client_ids[sa];
    uint64_t idb = ws->body_client_ids[sb];
    if (ida != idb) return ida < idb;
    return sa < sb;
}

/* ── Global IVP listeners (zero host pointers: fetch world from TLS) ────── */

static void world_on_object_revived(ivp_listener_object_t *self, ivp_event_object_t *ev)
{
    (void)self;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    if (!world || !ev || !ev->real_object) return;
    world_state_t *ws = world_state_of(world);
    uint32_t slot = 0u;
    if (!world_slot_from_obj(ws, ev->real_object, &slot)) return;
    ws->bodies[slot].awake = 1u;

    ivp_world_event_t out;
    memset(&out, 0, sizeof(out));
    out.kind = IVP_WORLD_EVENT_BODY_AWAKE;
    out.body_a.slot = slot;
    out.body_a.gen = ws->bodies[slot].gen;
    out.body_b = ivp_body_invalid();
    out.joint = ivp_joint_invalid();
    out.client_id_a = ws->body_client_ids[slot];
    world_push_event(ws, &out);
}

static void world_on_object_frozen(ivp_listener_object_t *self, ivp_event_object_t *ev)
{
    (void)self;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    if (!world || !ev || !ev->real_object) return;
    world_state_t *ws = world_state_of(world);
    uint32_t slot = 0u;
    if (!world_slot_from_obj(ws, ev->real_object, &slot)) return;
    ws->bodies[slot].awake = 0u;

    ivp_world_event_t out;
    memset(&out, 0, sizeof(out));
    out.kind = IVP_WORLD_EVENT_BODY_ASLEEP;
    out.body_a.slot = slot;
    out.body_a.gen = ws->bodies[slot].gen;
    out.body_b = ivp_body_invalid();
    out.joint = ivp_joint_invalid();
    out.client_id_a = ws->body_client_ids[slot];
    world_push_event(ws, &out);
}

static void world_on_object_deleted(ivp_listener_object_t *self, ivp_event_object_t *ev)
{
    (void)self;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    if (!world || !ev || !ev->real_object) return;
    world_state_t *ws = world_state_of(world);
    uint32_t slot = 0u;
    if (!world_slot_from_obj(ws, ev->real_object, &slot)) return;

    ivp_world_event_t out;
    memset(&out, 0, sizeof(out));
    out.kind = IVP_WORLD_EVENT_BODY_DELETED;
    out.body_a.slot = slot;
    out.body_a.gen = ws->bodies[slot].gen;
    out.body_b = ivp_body_invalid();
    out.joint = ivp_joint_invalid();
    out.client_id_a = ws->body_client_ids[slot];
    world_push_event(ws, &out);

    ivp_body_h_t dying = out.body_a;
    for (uint32_t j = 0; j < ws->joint_cap; ++j) {
        world_joint_record_t *rec = ws->joints[j].rec;
        if (!rec || !rec->alive) continue;
        if (ivp_body_h_eq(rec->body_a, dying) ||
            ivp_body_h_eq(rec->body_b, dying)) {
            if (rec->kind == IVP_JOINT_POINT_FORCE &&
                ivp_controller_handle_is_valid(rec->controller)) {
                ivp_environment_remove_controller(ws->env, rec->controller);
                rec->controller = ivp_controller_handle_invalid();
            }
            rec->alive = false;
            ivp_free(ivp_world_global_allocator(), rec, sizeof(*rec));
            ws->joints[j].rec = NULL;
            ws->joints[j].gen++;
            if (ws->joints[j].gen == 0u) ws->joints[j].gen = 1u;
            ws->joints[j].next_free = ws->joint_free_head;
            ws->joint_free_head = j;
            ws->joint_count--;
        }
    }

    world_body_slot_t *bs = &ws->bodies[slot];
    bs->alive = 0u;
    bs->awake = 0u;
    bs->obj = NULL;
    bs->shape = NULL;
    bs->gen++;
    if (bs->gen == 0u) bs->gen = 1u;
    bs->next_free = ws->body_free_head;
    ws->body_free_head = slot;
    ws->body_client_ids[slot] = 0u;
    ws->body_count--;
}

static void world_fill_pair_event(const world_state_t *ws,
                                  const ivp_object_t *oa,
                                  const ivp_object_t *ob,
                                  ivp_world_event_t *out,
                                  bool *should_emit)
{
    uint32_t sa = UINT32_MAX, sb = UINT32_MAX;
    bool ok_a = world_slot_from_obj(ws, oa, &sa);
    bool ok_b = world_slot_from_obj(ws, ob, &sb);
    bool listen = (ok_a && ws->bodies[sa].listen_collisions) ||
                  (ok_b && ws->bodies[sb].listen_collisions);
    *should_emit = listen;
    out->body_a = ok_a ? (ivp_body_h_t){ sa, ws->bodies[sa].gen } : ivp_body_invalid();
    out->body_b = ok_b ? (ivp_body_h_t){ sb, ws->bodies[sb].gen } : ivp_body_invalid();
    out->joint = ivp_joint_invalid();
    out->client_id_a = ok_a ? ws->body_client_ids[sa] : 0u;
    out->client_id_b = ok_b ? ws->body_client_ids[sb] : 0u;
}

static void world_on_post_collision(void *ctx, const ivp_collision_event_t *ev)
{
    (void)ctx;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    if (!world || !ev) return;
    world_state_t *ws = world_state_of(world);
    ivp_world_event_t out;
    memset(&out, 0, sizeof(out));
    bool emit = false;
    world_fill_pair_event(ws, ev->obj_a, ev->obj_b, &out, &emit);
    if (!emit) return;
    out.kind = IVP_WORLD_EVENT_COLLISION;
    out.contact_point_ws = ev->contact_point;
    out.contact_normal_ws = ev->contact_normal;
    out.speed_or_force = ev->closing_speed;
    world_push_event(ws, &out);
}

static void world_on_friction_created(void *ctx, const ivp_friction_event_t *ev)
{
    (void)ctx;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    if (!world || !ev) return;
    world_state_t *ws = world_state_of(world);
    ivp_world_event_t out;
    memset(&out, 0, sizeof(out));
    bool emit = false;
    world_fill_pair_event(ws, ev->obj_a, ev->obj_b, &out, &emit);
    if (!emit) return;
    out.kind = IVP_WORLD_EVENT_FRICTION_CREATED;
    out.contact_point_ws = ev->contact_point;
    out.contact_normal_ws = ev->contact_normal;
    out.speed_or_force = ev->normal_force;
    world_push_event(ws, &out);
}

static void world_on_friction_deleted(void *ctx, const ivp_friction_event_t *ev)
{
    (void)ctx;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    if (!world || !ev) return;
    world_state_t *ws = world_state_of(world);
    ivp_world_event_t out;
    memset(&out, 0, sizeof(out));
    bool emit = false;
    world_fill_pair_event(ws, ev->obj_a, ev->obj_b, &out, &emit);
    if (!emit) return;
    out.kind = IVP_WORLD_EVENT_FRICTION_DELETED;
    out.contact_point_ws = ev->contact_point;
    out.contact_normal_ws = ev->contact_normal;
    out.speed_or_force = ev->normal_force;
    world_push_event(ws, &out);
}

static void world_on_spring_broken(void *ctx, ivp_spring_state_t *spring)
{
    (void)spring;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    uintptr_t tag = (uintptr_t)ctx;
    if (!world || tag == 0u) return;
    world_state_t *ws = world_state_of(world);
    uint32_t slot = (uint32_t)(tag - 1u);
    if (slot >= ws->joint_cap || !ws->joints[slot].rec) return;
    world_joint_record_t *rec = ws->joints[slot].rec;
    rec->broken = true;

    ivp_world_event_t out;
    memset(&out, 0, sizeof(out));
    out.kind = IVP_WORLD_EVENT_JOINT_BROKEN;
    out.body_a = rec->body_a;
    out.body_b = rec->body_b;
    out.joint.slot = rec->slot;
    out.joint.gen = rec->gen;
    if (ivp_body_h_is_valid(rec->body_a) && rec->body_a.slot < ws->body_cap) {
        out.client_id_a = ws->body_client_ids[rec->body_a.slot];
    }
    if (ivp_body_h_is_valid(rec->body_b) && rec->body_b.slot < ws->body_cap) {
        out.client_id_b = ws->body_client_ids[rec->body_b.slot];
    }
    world_push_event(ws, &out);
}

static void world_point_force_controller(const ivp_event_sim_t *event_sim,
                                         ivp_object_t *obj,
                                         void *ctx)
{
    world_joint_record_t *rec = (world_joint_record_t *)ctx;
    if (!rec || !rec->alive || !obj || obj != rec->force_obj) return;
    ivp_core_t *core = ivp_object_get_core(obj);
    if (!core || core->physical_unmoveable || core->pinned) return;

    ivp_vec3r_t pos_ws;
    ivp_vec3r_t imp_ws;
    ivp_transform_point(&pos_ws, &core->m_world_f_core_last_psi, &rec->force_pos_cs);
    ivp_vec3r_scale(&imp_ws, &rec->force_ws, event_sim->delta_time);
    ivp_core_async_push_ws(core, &pos_ws, &imp_ws);
}

/* ── Growth helpers (inside arena) ──────────────────────────────────────── */

static bool world_grow_bodies(world_state_t *ws, uint32_t new_cap)
{
    const ivp_allocator_t *a = ivp_world_global_allocator();
    world_body_slot_t *new_slots =
        (world_body_slot_t *)ivp_alloc(a, new_cap * sizeof(*new_slots));
    uint64_t *new_ids = (uint64_t *)ivp_alloc(a, new_cap * sizeof(*new_ids));
    if (!new_slots || !new_ids) {
        if (new_slots) ivp_free(a, new_slots, new_cap * sizeof(*new_slots));
        if (new_ids) ivp_free(a, new_ids, new_cap * sizeof(*new_ids));
        return false;
    }
    if (ws->body_cap > 0u) {
        memcpy(new_slots, ws->bodies, ws->body_cap * sizeof(*new_slots));
        memcpy(new_ids, ws->body_client_ids, ws->body_cap * sizeof(*new_ids));
        ivp_free(a, ws->bodies, ws->body_cap * sizeof(*ws->bodies));
        ivp_free(a, ws->body_client_ids, ws->body_cap * sizeof(*ws->body_client_ids));
    }
    for (uint32_t i = ws->body_cap; i < new_cap; ++i) {
        new_slots[i].gen = 1u;
        new_slots[i].next_free = (i + 1u < new_cap) ? (i + 1u) : ws->body_free_head;
    }
    ws->body_free_head = ws->body_cap;
    ws->bodies = new_slots;
    ws->body_client_ids = new_ids;
    ws->body_cap = new_cap;
    return true;
}

static bool world_grow_joints(world_state_t *ws, uint32_t new_cap)
{
    const ivp_allocator_t *a = ivp_world_global_allocator();
    world_joint_slot_t *new_slots =
        (world_joint_slot_t *)ivp_alloc(a, new_cap * sizeof(*new_slots));
    if (!new_slots) return false;
    if (ws->joint_cap > 0u) {
        memcpy(new_slots, ws->joints, ws->joint_cap * sizeof(*new_slots));
        ivp_free(a, ws->joints, ws->joint_cap * sizeof(*ws->joints));
    }
    for (uint32_t i = ws->joint_cap; i < new_cap; ++i) {
        new_slots[i].gen = 1u;
        new_slots[i].next_free = (i + 1u < new_cap) ? (i + 1u) : ws->joint_free_head;
    }
    ws->joint_free_head = ws->joint_cap;
    ws->joints = new_slots;
    ws->joint_cap = new_cap;
    return true;
}

static bool world_grow_liquids(world_state_t *ws, uint32_t new_cap)
{
    const ivp_allocator_t *a = ivp_world_global_allocator();
    world_liquid_slot_t *new_slots =
        (world_liquid_slot_t *)ivp_alloc(a, new_cap * sizeof(*new_slots));
    if (!new_slots) return false;
    if (ws->liquid_cap > 0u) {
        memcpy(new_slots, ws->liquids, ws->liquid_cap * sizeof(*new_slots));
        ivp_free(a, ws->liquids, ws->liquid_cap * sizeof(*ws->liquids));
    }
    for (uint32_t i = ws->liquid_cap; i < new_cap; ++i) {
        new_slots[i].gen = 1u;
        new_slots[i].next_free = (i + 1u < new_cap) ? (i + 1u) : ws->liquid_free_head;
    }
    ws->liquid_free_head = ws->liquid_cap;
    ws->liquids = new_slots;
    ws->liquid_cap = new_cap;
    return true;
}

/* ── World config & lifecycle ───────────────────────────────────────────── */

void ivp_world_config_init(ivp_world_config_t *cfg)
{
    if (!cfg) return;
    ivp_environment_config_t env_cfg;
    ivp_environment_config_init(&env_cfg);
    memset(cfg, 0, sizeof(*cfg));
    cfg->gravity = env_cfg.gravity;
    cfg->delta_psi_time = env_cfg.delta_psi_time;
    cfg->freeze_params = env_cfg.freeze_params;
    cfg->anomaly_config = env_cfg.anomaly_config;
    cfg->arena_capacity = 0u;
    cfg->initial_body_capacity = 64u;
    cfg->initial_joint_capacity = 32u;
    cfg->clear_scratch_arenas = true;
    cfg->record_events = true;
}

ivp_world_t *ivp_world_create(const ivp_world_config_t *cfg_in, ivp_result_t *result)
{
    ivp_world_config_t cfg;
    if (cfg_in) {
        cfg = *cfg_in;
    } else {
        ivp_world_config_init(&cfg);
    }

    const ivp_allocator_t *host = ivp_default_allocator();
    ivp_world_t *world = (ivp_world_t *)ivp_alloc(host, sizeof(*world));
    if (!world) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    memset(world, 0, sizeof(*world));

    ivp_result_t arena_res = IVP_OK;
    world->arena = ivp_world_arena_create(cfg.arena_capacity, &arena_res);
    if (!world->arena) {
        ivp_free(host, world, sizeof(*world));
        ivp_result_set(result, arena_res);
        return NULL;
    }

    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);

    const ivp_allocator_t *ra = ivp_world_global_allocator();
    world_state_t *ws = (world_state_t *)ivp_alloc(ra, sizeof(*ws));
    if (!ws) {
        ivp_world_arena_tls_leave(scope);
        ivp_world_destroy(world);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    IVP_ASSERT((unsigned char *)ws ==
               ivp_world_arena_base(world->arena) + ivp_world_arena_header_size());

    ws->clear_scratch_arenas = cfg.clear_scratch_arenas;
    ws->record_events = cfg.record_events;
    ws->body_free_head = UINT32_MAX;
    ws->joint_free_head = UINT32_MAX;
    ws->liquid_free_head = UINT32_MAX;

    uint32_t init_bodies = cfg.initial_body_capacity ? cfg.initial_body_capacity : 64u;
    uint32_t init_joints = cfg.initial_joint_capacity ? cfg.initial_joint_capacity : 32u;
    ws->events = (ivp_world_event_t *)ivp_alloc(ra, WORLD_EVENT_RING_CAP * sizeof(*ws->events));
    ws->event_cap = WORLD_EVENT_RING_CAP;

    if (!ws->events ||
        !world_grow_bodies(ws, init_bodies) ||
        !world_grow_joints(ws, init_joints) ||
        !world_grow_liquids(ws, 8u)) {
        ivp_world_arena_tls_leave(scope);
        ivp_world_destroy(world);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    ivp_environment_config_t env_cfg;
    ivp_environment_config_init(&env_cfg);
    env_cfg.gravity = cfg.gravity;
    env_cfg.delta_psi_time = cfg.delta_psi_time;
    env_cfg.freeze_params = cfg.freeze_params;
    env_cfg.anomaly_config = cfg.anomaly_config;
    env_cfg.allocator = (ivp_allocator_t *)(uintptr_t)ra;
    env_cfg.initial_object_capacity = (int)init_bodies;
    env_cfg.initial_controller_capacity = (int)init_joints;
    env_cfg.parallel_worker_count = 1;
    env_cfg.disable_performance_counter = true;
    env_cfg.collision_filter = ivp_collision_filter_group();

    ws->env = ivp_environment_create(&env_cfg);
    if (!ws->env) {
        ivp_world_arena_tls_leave(scope);
        ivp_world_destroy(world);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    if (ws->clear_scratch_arenas && ws->env->pl) {
        ivp_arena_set_clear_on_allocate(&ws->env->pl->sim_unit_mem, true);
        ivp_arena_set_clear_on_allocate(&ws->env->pl->short_term_mem, true);
    }

    ivp_environment_set_client_data_compare(ws->env, world_client_id_compare);

    ws->object_listener.event_object_revived = world_on_object_revived;
    ws->object_listener.event_object_frozen = world_on_object_frozen;
    ws->object_listener.event_object_deleted = world_on_object_deleted;
    ws->object_listener.user_data = NULL;
    ivp_environment_add_listener_object_global(ws->env, &ws->object_listener);

    ivp_collision_listener_init(&ws->collision_listener,
                                IVP_COLLISION_CB_POST_COLLISION |
                                    IVP_COLLISION_CB_FRICTION_CREATED |
                                    IVP_COLLISION_CB_FRICTION_DELETED,
                                NULL);
    ws->collision_listener.post_collision_fn = world_on_post_collision;
    ws->collision_listener.friction_created_fn = world_on_friction_created;
    ws->collision_listener.friction_deleted_fn = world_on_friction_deleted;
    ivp_environment_add_collision_listener_global(ws->env, &ws->collision_listener);

    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return world;
}

void ivp_world_destroy(ivp_world_t *world)
{
    if (!world) return;
    if (world->last_snap) {
        ivp_world_snapshot_release(world->last_snap);
        world->last_snap = NULL;
    }
    const ivp_allocator_t *host = ivp_default_allocator();
    if (world->retained_shapes) {
        for (size_t i = 0; i < world->retained_count; ++i) {
            ivp_shape_release(world->retained_shapes[i]);
        }
        ivp_free(host, world->retained_shapes,
                 world->retained_cap * sizeof(*world->retained_shapes));
    }
    ivp_world_arena_destroy(world->arena);
    ivp_free(host, world, sizeof(*world));
}

/* ── Simulation & world queries ─────────────────────────────────────────── */

ivp_result_t ivp_world_step_psi(ivp_world_t *world)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    ivp_environment_simulate_one_psi(ws->env);
    ws->psi_count++;
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_step_dtime(ivp_world_t *world, ivp_real_t elapsed_time)
{
    if (!world || !(elapsed_time >= IVP_REAL(0.0))) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    ivp_time_t before = ivp_environment_get_time(ws->env);
    ivp_real_t dpsi = ivp_environment_get_delta_psi_time(ws->env);
    ivp_environment_simulate_dtime(ws->env, elapsed_time);
    ivp_time_t after = ivp_environment_get_time(ws->env);
    if (dpsi > IVP_REAL(0.0) && after > before) {
        double steps = floor((after - before) / (double)dpsi + 1e-6);
        if (steps > 0.0) ws->psi_count += (uint64_t)steps;
    }
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_time_t ivp_world_time(const ivp_world_t *world)
{
    if (!world) return 0.0;
    const world_state_t *ws = world_state_of(world);
    return ws->env ? ivp_environment_get_time(ws->env) : 0.0;
}

uint64_t ivp_world_psi_count(const ivp_world_t *world)
{
    return world ? world_state_of(world)->psi_count : 0u;
}

void ivp_world_set_gravity(ivp_world_t *world, const ivp_vec3r_t *gravity)
{
    if (!world || !gravity) return;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    ivp_environment_set_gravity(world_state_of(world)->env, gravity);
    ivp_world_arena_tls_leave(scope);
}

void ivp_world_get_gravity(const ivp_world_t *world, ivp_vec3r_t *out_gravity)
{
    if (!world || !out_gravity) return;
    ivp_environment_get_gravity(world_state_of(world)->env, out_gravity);
}

void ivp_world_set_collision_tolerance(ivp_world_t *world, ivp_real_t tolerance)
{
    if (!world) return;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    ivp_environment_set_global_collision_tolerance(world_state_of(world)->env, tolerance);
    ivp_world_arena_tls_leave(scope);
}

size_t ivp_world_memory_used(const ivp_world_t *world)
{
    return world ? ivp_world_arena_used(world->arena) : 0u;
}

static uint64_t world_fnv_bytes(uint64_t h, const void *data, size_t n)
{
    const unsigned char *p = (const unsigned char *)data;
    for (size_t i = 0; i < n; ++i) {
        h ^= (uint64_t)p[i];
        h *= UINT64_C(0x100000001b3);
    }
    return h;
}

static uint64_t world_fnv_double(uint64_t h, double v)
{
    if (v == 0.0) v = 0.0;
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return world_fnv_bytes(h, &bits, sizeof(bits));
}

static uint64_t world_fnv_float(uint64_t h, float v)
{
    if (v == 0.0f) v = 0.0f;
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return world_fnv_bytes(h, &bits, sizeof(bits));
}

uint64_t ivp_world_state_hash(const ivp_world_t *world)
{
    if (!world) return 0u;
    const world_state_t *ws = world_state_of(world);
    uint64_t h = UINT64_C(0xcbf29ce484222325);
    h = world_fnv_bytes(h, &ws->psi_count, sizeof(ws->psi_count));
    double t = ws->env ? (double)ivp_environment_get_time(ws->env) : 0.0;
    h = world_fnv_double(h, t);
    h = world_fnv_bytes(h, &ws->body_count, sizeof(ws->body_count));

    for (uint32_t i = 0; i < ws->body_cap; ++i) {
        const world_body_slot_t *bs = &ws->bodies[i];
        if (!bs->alive || !bs->obj) continue;
        h = world_fnv_bytes(h, &i, sizeof(i));
        h = world_fnv_bytes(h, &bs->gen, sizeof(bs->gen));
        h = world_fnv_bytes(h, &ws->body_client_ids[i], sizeof(uint64_t));
        h = world_fnv_bytes(h, &bs->awake, sizeof(bs->awake));

        ivp_vec3r_t pos, vel;
        ivp_quatr_t q;
        ivp_vec3f_t w;
        ivp_object_get_position(bs->obj, &pos);
        ivp_object_get_orientation(bs->obj, &q);
        ivp_object_get_speed(bs->obj, &vel);
        ivp_object_get_rot_speed(bs->obj, &w);

        h = world_fnv_double(h, (double)pos.k[0]);
        h = world_fnv_double(h, (double)pos.k[1]);
        h = world_fnv_double(h, (double)pos.k[2]);
        h = world_fnv_double(h, (double)q.x);
        h = world_fnv_double(h, (double)q.y);
        h = world_fnv_double(h, (double)q.z);
        h = world_fnv_double(h, (double)q.w);
        h = world_fnv_double(h, (double)vel.k[0]);
        h = world_fnv_double(h, (double)vel.k[1]);
        h = world_fnv_double(h, (double)vel.k[2]);
        h = world_fnv_float(h, w.k[0]);
        h = world_fnv_float(h, w.k[1]);
        h = world_fnv_float(h, w.k[2]);
    }
    return h;
}

/* ── Bodies ─────────────────────────────────────────────────────────────── */

void ivp_body_desc_init(ivp_body_desc_t *desc)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    desc->mass = IVP_REAL(1.0);
    desc->rot_inertia = ivp_vec3r(IVP_REAL(1.0), IVP_REAL(1.0), IVP_REAL(1.0));
    desc->rot_inertia_is_factor = true;
    desc->auto_check_rot_inertia = IVP_REAL(0.03);
    desc->orientation = ivp_quatr_identity();
    desc->speed_damp_factor = IVP_REAL(0.01);
    desc->rot_speed_damp_factor = ivp_vec3r(IVP_REAL(0.01), IVP_REAL(0.01), IVP_REAL(0.01));
    desc->material = ivp_material_default();
    desc->layer_mask = 0xFFFFFFFFu;
    desc->enable_collision = true;
    desc->start_in_simulation = true;
    desc->listen_collisions = true;
}

ivp_body_h_t ivp_world_create_body(ivp_world_t *world,
                                   const ivp_body_desc_t *desc,
                                   ivp_result_t *result)
{
    if (!world || !desc || !desc->shape) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_body_invalid();
    }
    if (!world_pin_shape(world, desc->shape)) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_body_invalid();
    }

    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);

    if (ws->body_free_head == UINT32_MAX) {
        uint32_t next_cap = ws->body_cap ? ws->body_cap * 2u : 64u;
        if (!world_grow_bodies(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_body_invalid();
        }
    }

    uint32_t slot = ws->body_free_head;
    ws->body_free_head = ws->bodies[slot].next_free;

    ivp_object_template_t tmpl;
    ivp_object_template_init(&tmpl);
    tmpl.type = (desc->shape->kind == IVP_SHAPE_BALL)
                    ? IVP_OBJECT_BALL
                    : IVP_OBJECT_POLYGON;
    tmpl.ball_radius = desc->shape->ball_radius;
    tmpl.mass = desc->mass;
    tmpl.rot_inertia = desc->rot_inertia;
    tmpl.rot_inertia_is_factor = desc->rot_inertia_is_factor;
    tmpl.auto_check_rot_inertia = desc->auto_check_rot_inertia;
    tmpl.position = desc->position;
    tmpl.orientation = desc->orientation;
    tmpl.speed_damp_factor = desc->speed_damp_factor;
    tmpl.rot_speed_damp_factor = desc->rot_speed_damp_factor;
    tmpl.material = desc->material;
    tmpl.extra_radius = desc->extra_radius;
    tmpl.physical_unmoveable = desc->unmovable;
    tmpl.pinned = desc->pinned;
    tmpl.enable_piling_optimization = desc->enable_piling_optimization;
    tmpl.use_mass_center_override = desc->use_mass_center_override;
    tmpl.mass_center_override = desc->mass_center_override;
    tmpl.enable_collision_detection = desc->enable_collision;
    tmpl.start_in_simulation = desc->start_in_simulation;
    tmpl.name = NULL;
    tmpl.client_data = (void *)(uintptr_t)(slot + 1u);
    if (desc->nocoll_group_ident[0] != '\0') {
        tmpl.nocoll_group_ident = desc->nocoll_group_ident;
    }

    ws->body_client_ids[slot] = desc->client_id;
    world_body_slot_t *bs = &ws->bodies[slot];
    bs->shape = desc->shape;
    bs->alive = 1u;
    bs->unmovable = desc->unmovable ? 1u : 0u;
    bs->awake = (!desc->unmovable && desc->start_in_simulation) ? 1u : 0u;
    bs->listen_collisions = desc->listen_collisions ? 1u : 0u;

    ivp_object_t *obj = ivp_environment_create_object(
        ws->env, &tmpl, ivp_shape_surman(desc->shape));
    if (!obj) {
        bs->alive = 0u;
        bs->awake = 0u;
        bs->shape = NULL;
        bs->next_free = ws->body_free_head;
        ws->body_free_head = slot;
        ws->body_client_ids[slot] = 0u;
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_body_invalid();
    }

    bs->obj = obj;
    ws->body_count++;

    if (desc->collision_group != 0) {
        ivp_object_set_collision_group(obj, desc->collision_group);
    }
    if (desc->layer_mask != 0xFFFFFFFFu) {
        ivp_object_set_layer_mask(obj, desc->layer_mask);
    }

    ivp_body_h_t handle;
    handle.slot = slot;
    handle.gen = bs->gen;

    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return handle;
}

ivp_result_t ivp_world_destroy_body(ivp_world_t *world, ivp_body_h_t body)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_t *obj = bs->obj;
    ivp_environment_destroy_object(ws->env, obj);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

bool ivp_world_body_is_alive(const ivp_world_t *world, ivp_body_h_t body)
{
    return world && world_get_body_slot(world_state_of(world), body) != NULL;
}

size_t ivp_world_body_count(const ivp_world_t *world)
{
    return world ? (size_t)world_state_of(world)->body_count : 0u;
}

ivp_body_h_t ivp_world_body_find_by_client_id(const ivp_world_t *world,
                                              uint64_t client_id)
{
    if (!world) return ivp_body_invalid();
    const world_state_t *ws = world_state_of(world);
    for (uint32_t i = 0; i < ws->body_cap; ++i) {
        if (ws->bodies[i].alive && ws->body_client_ids[i] == client_id) {
            ivp_body_h_t h;
            h.slot = i;
            h.gen = ws->bodies[i].gen;
            return h;
        }
    }
    return ivp_body_invalid();
}

ivp_result_t ivp_world_body_client_id(const ivp_world_t *world,
                                      ivp_body_h_t body,
                                      uint64_t *out_client_id)
{
    if (!world || !out_client_id) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    if (!world_get_body_slot(ws, body)) return IVP_NOT_FOUND;
    *out_client_id = ws->body_client_ids[body.slot];
    return IVP_OK;
}

ivp_result_t ivp_world_body_get_pose(const ivp_world_t *world,
                                     ivp_body_h_t body,
                                     ivp_vec3r_t *out_pos,
                                     ivp_quatr_t *out_quat)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs) return IVP_NOT_FOUND;
    ivp_transform_r_t xf;
    ivp_object_get_m_world_f_object_AT(bs->obj, &xf);
    if (out_pos) *out_pos = xf.pos;
    if (out_quat) ivp_quat_from_mat3(out_quat, &xf.rot);
    return IVP_OK;
}

ivp_result_t ivp_world_body_get_core_pose(const ivp_world_t *world,
                                          ivp_body_h_t body,
                                          ivp_vec3r_t *out_pos,
                                          ivp_quatr_t *out_quat)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs) return IVP_NOT_FOUND;
    if (out_pos) ivp_object_get_position(bs->obj, out_pos);
    if (out_quat) ivp_object_get_orientation(bs->obj, out_quat);
    return IVP_OK;
}

ivp_result_t ivp_world_body_get_velocity(const ivp_world_t *world,
                                         ivp_body_h_t body,
                                         ivp_vec3r_t *out_linear_ws,
                                         ivp_vec3f_t *out_angular_cs)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs) return IVP_NOT_FOUND;
    if (out_linear_ws) ivp_object_get_speed(bs->obj, out_linear_ws);
    if (out_angular_cs) ivp_object_get_rot_speed(bs->obj, out_angular_cs);
    return IVP_OK;
}

ivp_result_t ivp_world_body_set_velocity(ivp_world_t *world,
                                         ivp_body_h_t body,
                                         const ivp_vec3r_t *linear_ws,
                                         const ivp_vec3f_t *angular_cs)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_core_t *core = ivp_object_get_core(bs->obj);
    if (linear_ws) core->speed = *linear_ws;
    if (angular_cs) core->rot_speed = *angular_cs;
    if (!core->physical_unmoveable) {
        ivp_object_ensure_in_simulation(bs->obj);
    }
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_add_velocity(ivp_world_t *world,
                                         ivp_body_h_t body,
                                         const ivp_vec3r_t *delta_linear_ws)
{
    if (!world || !delta_linear_ws) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_async_add_speed_ws(bs->obj, delta_linear_ws);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_add_rot_velocity(ivp_world_t *world,
                                             ivp_body_h_t body,
                                             const ivp_vec3r_t *delta_angular_cs)
{
    if (!world || !delta_angular_cs) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_async_add_rot_speed_cs(bs->obj, delta_angular_cs);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_apply_impulse_ws(ivp_world_t *world,
                                             ivp_body_h_t body,
                                             const ivp_vec3r_t *point_ws,
                                             const ivp_vec3r_t *impulse_ws)
{
    if (!world || !point_ws || !impulse_ws) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_async_push_ws(bs->obj, point_ws, impulse_ws);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_beam(ivp_world_t *world,
                                 ivp_body_h_t body,
                                 const ivp_vec3r_t *pos_ws,
                                 const ivp_quatr_t *quat_ws,
                                 bool optimize_repeated)
{
    if (!world || !pos_ws || !quat_ws) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_beam_to_new_position(bs->obj, quat_ws, pos_ws, optimize_repeated);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_set_pinned(ivp_world_t *world,
                                       ivp_body_h_t body,
                                       bool pinned)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_set_pinned(bs->obj, pinned);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_set_unmovable(ivp_world_t *world,
                                          ivp_body_h_t body,
                                          bool unmovable)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_change_unmovable(bs->obj, unmovable);
    bs->unmovable = unmovable ? 1u : 0u;
    if (unmovable) bs->awake = 0u;
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_set_collision_enabled(ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  bool enable)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_enable_collision_detection(bs->obj, enable);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_set_collision_group(ivp_world_t *world,
                                                ivp_body_h_t body,
                                                int group)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_set_collision_group(bs->obj, group);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_set_layer_mask(ivp_world_t *world,
                                           ivp_body_h_t body,
                                           uint32_t mask)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_set_layer_mask(bs->obj, mask);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_wake(ivp_world_t *world, ivp_body_h_t body)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_ensure_in_simulation_now(bs->obj);
    if (!bs->unmovable) bs->awake = 1u;
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

bool ivp_world_body_is_awake(const ivp_world_t *world, ivp_body_h_t body)
{
    if (!world) return false;
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs || bs->unmovable) return false;
    return !ivp_object_is_frozen(bs->obj);
}

size_t ivp_world_list_awake_bodies(const ivp_world_t *world,
                                   ivp_body_h_t *out_handles,
                                   size_t max_handles)
{
    if (!world) return 0u;
    const world_state_t *ws = world_state_of(world);
    size_t count = 0u;
    for (uint32_t i = 0; i < ws->body_cap; ++i) {
        const world_body_slot_t *bs = &ws->bodies[i];
        if (!bs->alive || bs->unmovable || !bs->obj) continue;
        if (!ivp_object_is_frozen(bs->obj)) {
            if (out_handles && count < max_handles) {
                out_handles[count].slot = i;
                out_handles[count].gen = bs->gen;
            }
            count++;
        }
    }
    return count;
}

/* ── Joints (constraints, springs, constant point forces) ───────────────── */

void ivp_joint_desc_init(ivp_joint_desc_t *desc, ivp_joint_kind_t kind)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    desc->kind = kind;
    desc->body_a = ivp_body_invalid();
    desc->body_b = ivp_body_invalid();
    desc->use_world_anchor = true;
    desc->axis_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
    desc->tau = IVP_REAL(1.0);
    desc->damping = IVP_REAL(1.0);
}

ivp_joint_h_t ivp_world_create_joint(ivp_world_t *world,
                                     const ivp_joint_desc_t *desc,
                                     ivp_result_t *result)
{
    if (!world || !desc) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_joint_invalid();
    }

    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);

    ivp_object_t *obj_a = NULL;
    ivp_object_t *obj_b = NULL;
    if (ivp_body_h_is_valid(desc->body_a)) {
        world_body_slot_t *sa = world_get_body_slot(ws, desc->body_a);
        if (!sa) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_NOT_FOUND);
            return ivp_joint_invalid();
        }
        obj_a = sa->obj;
    }
    if (ivp_body_h_is_valid(desc->body_b)) {
        world_body_slot_t *sb = world_get_body_slot(ws, desc->body_b);
        if (!sb) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_NOT_FOUND);
            return ivp_joint_invalid();
        }
        obj_b = sb->obj;
    }

    if (desc->kind != IVP_JOINT_SPRING && !obj_b) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_joint_invalid();
    }
    if (desc->kind == IVP_JOINT_SPRING && !obj_a && !obj_b) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_joint_invalid();
    }

    if (ws->joint_free_head == UINT32_MAX) {
        uint32_t next_cap = ws->joint_cap ? ws->joint_cap * 2u : 32u;
        if (!world_grow_joints(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_joint_invalid();
        }
    }

    const ivp_allocator_t *ra = ivp_world_global_allocator();
    world_joint_record_t *rec = (world_joint_record_t *)ivp_alloc(ra, sizeof(*rec));
    if (!rec) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_joint_invalid();
    }

    uint32_t slot = ws->joint_free_head;
    ws->joint_free_head = ws->joints[slot].next_free;
    rec->kind = desc->kind;
    rec->slot = slot;
    rec->gen = ws->joints[slot].gen;
    rec->body_a = desc->body_a;
    rec->body_b = desc->body_b;
    rec->alive = true;
    rec->broken = false;
    rec->controller = ivp_controller_handle_invalid();

    switch (desc->kind) {
    case IVP_JOINT_BALL_SOCKET:
        if (desc->use_world_anchor) {
            ivp_constraint_init_ball_socket_ws(&rec->constraint, obj_a,
                                               &desc->anchor_ws, obj_b);
        } else {
            ivp_constraint_init_ball_socket(&rec->constraint, obj_a,
                                            &desc->anchor_a_os, obj_b,
                                            &desc->anchor_b_os);
        }
        rec->constraint.tau = desc->tau;
        rec->constraint.damping = desc->damping;
        rec->constraint.break_force_threshold = desc->break_force_threshold;
        rec->constraint.break_torque_threshold = desc->break_torque_threshold;
        rec->constraint.force_exceed_action = desc->force_exceed_action;
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;

    case IVP_JOINT_HINGE:
        ivp_constraint_init_hinge_ws(&rec->constraint, obj_a, &desc->anchor_ws,
                                     &desc->axis_ws, obj_b);
        rec->constraint.tau = desc->tau;
        rec->constraint.damping = desc->damping;
        rec->constraint.break_force_threshold = desc->break_force_threshold;
        rec->constraint.break_torque_threshold = desc->break_torque_threshold;
        rec->constraint.force_exceed_action = desc->force_exceed_action;
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;

    case IVP_JOINT_FIXED:
        if (desc->use_world_anchor) {
            ivp_constraint_init_fixed_ws(&rec->constraint, obj_a, obj_b);
        } else {
            ivp_constraint_init_fixed(&rec->constraint, obj_a, &desc->anchor_a_os,
                                      obj_b, &desc->anchor_b_os);
        }
        rec->constraint.tau = desc->tau;
        rec->constraint.damping = desc->damping;
        rec->constraint.break_force_threshold = desc->break_force_threshold;
        rec->constraint.break_torque_threshold = desc->break_torque_threshold;
        rec->constraint.force_exceed_action = desc->force_exceed_action;
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;

    case IVP_JOINT_CARDAN:
        ivp_constraint_init_cardan_ws(&rec->constraint, obj_a, &desc->anchor_ws,
                                      &desc->axis_ws, obj_b);
        rec->constraint.tau = desc->tau;
        rec->constraint.damping = desc->damping;
        rec->constraint.break_force_threshold = desc->break_force_threshold;
        rec->constraint.break_torque_threshold = desc->break_torque_threshold;
        rec->constraint.force_exceed_action = desc->force_exceed_action;
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;

    case IVP_JOINT_SPRING:
        ivp_spring_state_init(&rec->spring);
        ivp_spring_state_setup(&rec->spring, obj_a, &desc->anchor_a_os,
                               obj_b, &desc->anchor_b_os,
                               desc->stiffness, desc->spring_damping,
                               desc->rest_length);
        rec->spring.rel_pos_damp = desc->rel_pos_damp;
        rec->spring.spring_force_only_on_stretch = desc->spring_force_only_on_stretch;
        if (desc->spring_values_relative) {
            ivp_spring_state_make_relative(&rec->spring);
        }
        if (desc->break_max_len > IVP_REAL(0.0)) {
            rec->spring.break_max_len = desc->break_max_len;
            rec->spring.max_len_exceed_type = IVP_SFE_BREAK;
        }
        ivp_spring_set_broken_listener(&rec->spring, world_on_spring_broken,
                                       (void *)(uintptr_t)(slot + 1u));
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_ACTUATOR, ivp_controller_spring, &rec->spring);
        break;

    case IVP_JOINT_POINT_FORCE:
        rec->force_obj = obj_b;
        rec->force_pos_cs = desc->force_pos_cs;
        rec->force_ws = desc->force_ws;
        rec->controller = ivp_environment_create_core_controller(
            ws->env, IVP_CP_FORCEFIELDS, world_point_force_controller, rec);
        if (ivp_controller_handle_is_valid(rec->controller)) {
            ivp_environment_add_controller_to_core(ws->env, rec->controller, obj_b);
            ivp_object_ensure_in_simulation(obj_b);
        }
        break;

    default:
        break;
    }

    if (!ivp_controller_handle_is_valid(rec->controller)) {
        ivp_free(ra, rec, sizeof(*rec));
        ws->joints[slot].next_free = ws->joint_free_head;
        ws->joint_free_head = slot;
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_joint_invalid();
    }

    ws->joints[slot].rec = rec;
    ws->joint_count++;

    ivp_joint_h_t h;
    h.slot = slot;
    h.gen = rec->gen;

    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return h;
}

ivp_result_t ivp_world_destroy_joint(ivp_world_t *world, ivp_joint_h_t joint)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_joint_record_t *rec = world_get_joint_rec(ws, joint);
    if (!rec) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    if (ivp_controller_handle_is_valid(rec->controller)) {
        ivp_environment_remove_controller(ws->env, rec->controller);
    }
    rec->alive = false;
    ivp_free(ivp_world_global_allocator(), rec, sizeof(*rec));
    ws->joints[joint.slot].rec = NULL;
    ws->joints[joint.slot].gen++;
    if (ws->joints[joint.slot].gen == 0u) ws->joints[joint.slot].gen = 1u;
    ws->joints[joint.slot].next_free = ws->joint_free_head;
    ws->joint_free_head = joint.slot;
    ws->joint_count--;

    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

bool ivp_world_joint_is_alive(const ivp_world_t *world, ivp_joint_h_t joint)
{
    return world && world_get_joint_rec(world_state_of(world), joint) != NULL;
}

bool ivp_world_joint_is_broken(const ivp_world_t *world, ivp_joint_h_t joint)
{
    if (!world) return false;
    world_joint_record_t *rec = world_get_joint_rec(world_state_of(world), joint);
    if (!rec) return false;
    if (rec->kind == IVP_JOINT_SPRING) {
        return rec->broken || rec->spring.broken;
    }
    if (rec->kind == IVP_JOINT_POINT_FORCE) {
        return false;
    }
    return rec->broken || rec->constraint.is_broken;
}

ivp_result_t ivp_world_joint_set_force(ivp_world_t *world,
                                       ivp_joint_h_t joint,
                                       const ivp_vec3r_t *force_pos_cs,
                                       const ivp_vec3r_t *force_ws)
{
    if (!world || !force_pos_cs || !force_ws) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_joint_record_t *rec = world_get_joint_rec(world_state_of(world), joint);
    if (!rec || rec->kind != IVP_JOINT_POINT_FORCE) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    rec->force_pos_cs = *force_pos_cs;
    rec->force_ws = *force_ws;
    if (rec->force_obj) {
        ivp_object_ensure_in_simulation(rec->force_obj);
    }
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

/* ── Liquids (buoyancy) ─────────────────────────────────────────────────── */

void ivp_liquid_desc_init(ivp_liquid_desc_t *desc,
                          ivp_real_t surface_y,
                          ivp_real_t fluid_density)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    desc->surface_normal = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    desc->surface_height = -surface_y;
    desc->fluid_density = fluid_density > IVP_REAL(0.0) ? fluid_density : IVP_REAL(0.3);
    desc->linear_drag = IVP_REAL(0.1);
    desc->friction_damp_factor = IVP_REAL(0.05);
    desc->angular_drag = IVP_REAL(0.01);
    desc->torque_factor = IVP_REAL(1.0);
    desc->viscosity_factor = IVP_REAL(0.01);
}

ivp_liquid_h_t ivp_world_create_liquid(ivp_world_t *world,
                                       const ivp_liquid_desc_t *desc,
                                       ivp_result_t *result)
{
    if (!world || !desc) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_liquid_invalid();
    }
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);

    if (ws->liquid_free_head == UINT32_MAX) {
        uint32_t next_cap = ws->liquid_cap ? ws->liquid_cap * 2u : 8u;
        if (!world_grow_liquids(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_liquid_invalid();
        }
    }

    const ivp_allocator_t *ra = ivp_world_global_allocator();
    world_liquid_record_t *rec = (world_liquid_record_t *)ivp_alloc(ra, sizeof(*rec));
    if (!rec) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_liquid_invalid();
    }

    uint32_t slot = ws->liquid_free_head;
    ws->liquid_free_head = ws->liquids[slot].next_free;
    rec->slot = slot;
    rec->gen = ws->liquids[slot].gen;
    rec->alive = true;

    ivp_liquid_surface_simple_init_plane(&rec->surface, &desc->surface_normal,
                                         desc->surface_height, desc->fluid_density);
    rec->surface.flow_velocity = desc->flow_velocity;

    ivp_set_active_init(&rec->core_set, ra, 16);

    ivp_buoyancy_state_t tmpl;
    ivp_buoyancy_init_plane(&tmpl, &desc->surface_normal,
                            desc->surface_height, desc->fluid_density);
    tmpl.flow_velocity = desc->flow_velocity;
    tmpl.linear_drag = desc->linear_drag;
    tmpl.friction_damp_factor = desc->friction_damp_factor;
    tmpl.angular_drag = desc->angular_drag;
    tmpl.torque_factor = desc->torque_factor;
    tmpl.viscosity_factor = desc->viscosity_factor;
    ivp_buoyancy_set_liquid_surface(&tmpl, &rec->surface.base);

    rec->attacher = ivp_buoyancy_attacher_create(ws->env, &tmpl, &rec->core_set);
    if (!rec->attacher) {
        ivp_set_active_destroy(&rec->core_set);
        ivp_free(ra, rec, sizeof(*rec));
        ws->liquids[slot].next_free = ws->liquid_free_head;
        ws->liquid_free_head = slot;
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_liquid_invalid();
    }

    ws->liquids[slot].rec = rec;
    ws->liquid_count++;

    ivp_liquid_h_t h;
    h.slot = slot;
    h.gen = rec->gen;
    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return h;
}

ivp_result_t ivp_world_destroy_liquid(ivp_world_t *world, ivp_liquid_h_t liquid)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_liquid_record_t *rec = world_get_liquid_rec(ws, liquid);
    if (!rec) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    if (rec->attacher) {
        ivp_buoyancy_attacher_destroy(rec->attacher);
        rec->attacher = NULL;
    }
    ivp_set_active_destroy(&rec->core_set);
    rec->alive = false;
    ivp_free(ivp_world_global_allocator(), rec, sizeof(*rec));
    ws->liquids[liquid.slot].rec = NULL;
    ws->liquids[liquid.slot].gen++;
    if (ws->liquids[liquid.slot].gen == 0u) ws->liquids[liquid.slot].gen = 1u;
    ws->liquids[liquid.slot].next_free = ws->liquid_free_head;
    ws->liquid_free_head = liquid.slot;
    ws->liquid_count--;

    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_liquid_add_body(ivp_world_t *world,
                                       ivp_liquid_h_t liquid,
                                       ivp_body_h_t body)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_liquid_record_t *rec = world_get_liquid_rec(ws, liquid);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!rec || !bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_core_t *core = ivp_object_get_core(bs->obj);
    if (core && !core->physical_unmoveable) {
        ivp_set_active_install(&rec->core_set, core);
        ivp_object_ensure_in_simulation(bs->obj);
    }
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_liquid_remove_body(ivp_world_t *world,
                                          ivp_liquid_h_t liquid,
                                          ivp_body_h_t body)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_liquid_record_t *rec = world_get_liquid_rec(ws, liquid);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!rec || !bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_core_t *core = ivp_object_get_core(bs->obj);
    if (core && ivp_set_find(&rec->core_set.set, core)) {
        ivp_set_active_remove(&rec->core_set, core);
    }
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

/* ── Event ring polling ─────────────────────────────────────────────────── */

size_t ivp_world_poll_events(ivp_world_t *world,
                             ivp_world_event_t *out_events,
                             size_t max_events)
{
    if (!world || !out_events || max_events == 0u) return 0u;
    world_state_t *ws = world_state_of(world);
    size_t n = ws->event_count < max_events ? (size_t)ws->event_count : max_events;
    for (size_t i = 0; i < n; ++i) {
        out_events[i] = ws->events[ws->event_head];
        ws->event_head = (ws->event_head + 1u) % ws->event_cap;
        ws->event_count--;
    }
    return n;
}

size_t ivp_world_pending_event_count(const ivp_world_t *world)
{
    return world ? (size_t)world_state_of(world)->event_count : 0u;
}

uint64_t ivp_world_dropped_event_count(const ivp_world_t *world)
{
    return world ? world_state_of(world)->dropped_events : 0u;
}

void ivp_world_clear_events(ivp_world_t *world)
{
    if (!world) return;
    world_state_t *ws = world_state_of(world);
    ws->event_head = 0u;
    ws->event_count = 0u;
}

/* ── Cross-thread zero-replay atomic CoW snapshots ──────────────────────── */

static void world_clear_idle_arena(ivp_arena_t *arena)
{
    if (!arena || !arena->clear_on_allocate) return;
    if (arena->transaction_depth == 0 &&
        arena->position == 0u &&
        arena->current_block == arena->first_block &&
        arena->block_data != NULL &&
        arena->limit > 0u) {
        memset(arena->block_data, 0, arena->limit);
    }
}

ivp_world_snapshot_t *ivp_world_capture(ivp_world_t *world, ivp_result_t *result)
{
    if (!world) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    world_state_t *ws = world_state_of(world);
    if (ws->clear_scratch_arenas && ws->env && ws->env->pl) {
        world_clear_idle_arena(&ws->env->pl->sim_unit_mem);
        world_clear_idle_arena(&ws->env->pl->short_term_mem);
    }

    ivp_world_snapshot_t *snap =
        (ivp_world_snapshot_t *)world_aligned64_alloc(sizeof(*snap));
    if (!snap) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    atomic_init(&snap->refcount, 1u);
    snap->psi_count = ws->psi_count;
    snap->time = ws->env ? ivp_environment_get_time(ws->env) : 0.0;

    const ivp_allocator_t *host = ivp_default_allocator();
    if (ws->body_count > 0u) {
        ivp_shape_t **tmp = (ivp_shape_t **)ivp_alloc(
            host, (size_t)ws->body_count * sizeof(*tmp));
        if (!tmp) {
            world_aligned64_free(snap, sizeof(*snap));
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
        size_t unique_shapes = 0u;
        for (uint32_t i = 0; i < ws->body_cap; ++i) {
            ivp_shape_t *sh = ws->bodies[i].alive ? ws->bodies[i].shape : NULL;
            if (!sh) continue;
            bool seen = false;
            for (size_t k = 0; k < unique_shapes; ++k) {
                if (tmp[k] == sh) {
                    seen = true;
                    break;
                }
            }
            if (!seen) {
                tmp[unique_shapes++] = sh;
            }
        }
        if (unique_shapes > 0u) {
            snap->shapes = (ivp_shape_t **)ivp_alloc(
                host, unique_shapes * sizeof(*snap->shapes));
            if (!snap->shapes) {
                ivp_free(host, tmp, (size_t)ws->body_count * sizeof(*tmp));
                world_aligned64_free(snap, sizeof(*snap));
                ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
                return NULL;
            }
            for (size_t k = 0; k < unique_shapes; ++k) {
                snap->shapes[k] = ivp_shape_retain(tmp[k]);
            }
            snap->shape_count = unique_shapes;
        }
        ivp_free(host, tmp, (size_t)ws->body_count * sizeof(*tmp));
    }

    const uintptr_t base_u = (uintptr_t)ivp_world_arena_base(world->arena);
    ivp_no_reloc_span_t spans[2];
    size_t span_count = 0u;
    if (ws->body_client_ids && ws->body_cap > 0u) {
        size_t start = (size_t)((uintptr_t)ws->body_client_ids - base_u);
        spans[span_count].start = start;
        spans[span_count].end = start + (size_t)ws->body_cap * sizeof(uint64_t);
        span_count++;
    }
    if (ws->events && ws->event_cap > 0u) {
        size_t start = (size_t)((uintptr_t)ws->events - base_u);
        spans[span_count].start = start;
        spans[span_count].end = start + (size_t)ws->event_cap * sizeof(ivp_world_event_t);
        span_count++;
    }

    const ivp_world_image_t *parent_img =
        world->last_snap ? &world->last_snap->image : NULL;
    ivp_result_t cap_res = ivp_world_arena_capture(
        world->arena, parent_img, spans, span_count, &snap->image);
    if (cap_res != IVP_OK) {
        ivp_world_snapshot_release(snap);
        ivp_result_set(result, cap_res);
        return NULL;
    }

    ivp_world_snapshot_t *old_last = world->last_snap;
    world->last_snap = ivp_world_snapshot_retain(snap);
    if (old_last) ivp_world_snapshot_release(old_last);

    ivp_result_set(result, IVP_OK);
    return snap;
}

ivp_result_t ivp_world_restore(ivp_world_t *world,
                               const ivp_world_snapshot_t *snap)
{
    if (!world || !snap) return IVP_ERR_INVALID_ARG;

    ivp_result_t valid = ivp_world_arena_validate_image(world->arena, &snap->image);
    if (valid != IVP_OK) return valid;

    if (!world_reserve_shapes(world, snap->shape_count)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }

    ivp_result_t res = ivp_world_arena_restore(world->arena, &snap->image);
    if (res != IVP_OK) return res;

    for (size_t i = 0; i < snap->shape_count; ++i) {
        ivp_shape_retain(snap->shapes[i]);
    }
    for (size_t i = 0; i < world->retained_count; ++i) {
        ivp_shape_release(world->retained_shapes[i]);
    }
    for (size_t i = 0; i < snap->shape_count; ++i) {
        world->retained_shapes[i] = snap->shapes[i];
    }
    world->retained_count = snap->shape_count;

    ivp_world_snapshot_t *old_last = world->last_snap;
    world->last_snap = ivp_world_snapshot_retain((ivp_world_snapshot_t *)(uintptr_t)snap);
    if (old_last) ivp_world_snapshot_release(old_last);

    return IVP_OK;
}

bool ivp_world_snapshot_is_portable(const ivp_world_snapshot_t *snap)
{
    return snap != NULL && snap->image.cross_base_safe != 0u;
}

ivp_world_snapshot_t *ivp_world_snapshot_retain(ivp_world_snapshot_t *snap)
{
    if (!snap) return NULL;
    atomic_fetch_add_explicit(&snap->refcount, 1u, memory_order_relaxed);
    return snap;
}

void ivp_world_snapshot_release(ivp_world_snapshot_t *snap)
{
    if (!snap) return;
    if (atomic_fetch_sub_explicit(&snap->refcount, 1u, memory_order_acq_rel) == 1u) {
        ivp_world_image_destroy(&snap->image);
        if (snap->shapes) {
            for (size_t i = 0; i < snap->shape_count; ++i) {
                ivp_shape_release(snap->shapes[i]);
            }
            ivp_free(ivp_default_allocator(), snap->shapes,
                     snap->shape_count * sizeof(*snap->shapes));
        }
        world_aligned64_free(snap, sizeof(*snap));
    }
}

void ivp_world_snapshot_get_stats(const ivp_world_snapshot_t *snap,
                                  ivp_world_snapshot_stats_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!snap) return;
    out->used_bytes = snap->image.used_bytes;
    out->page_size = IVP_COW_PAGE_SIZE;
    out->total_pages = snap->image.page_count;
    out->shared_pages = snap->image.shared_pages;
    out->unique_bytes = snap->image.unique_bytes;
    out->retained_shapes = snap->shape_count;
    out->psi_count = snap->psi_count;
    out->time = snap->time;
}
