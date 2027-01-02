/* ivp_world.c -- Handle-based physics world, immutable refcounted shapes,
 * joints, liquids, owned event ring buffer, and cross-thread zero-replay
 * atomic CoW snapshots.
 */
#include <ivp/dynamics/ivp_world.h>

#include <ivp/base/ivp_allocator.h>
#include <ivp/base/ivp_assert.h>
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/containers/ivp_set.h>
#include <ivp/controllers/ivp_actuator_spring.h>
#include <ivp/controllers/ivp_constraint.h>
#include <ivp/controllers/ivp_controller_buoyancy.h>
#include <ivp/controllers/ivp_liquid_surface.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_phantom.h>
#include <ivp/events/ivp_listener_collision.h>
#include <ivp/events/ivp_listener_object.h>
#include <ivp/math/ivp_transform.h>

#include "base/ivp_arena_internal.h"
#if IVP_ENABLE_TERRAIN
#include "collision/ivp_mindist_region_internal.h"
#include "geometry/ivp_surman_mutable_tiles_internal.h"
#endif
#include "dynamics/ivp_env_pipeline.h"
#include "dynamics/ivp_world_arena.h"
#include "dynamics/ivp_world_shape_internal.h"
#include "math/ivp_finite.h"
#if IVP_ENABLE_SOFTBODY
#include "softbody/ivp_soft_internal.h"
#endif
#if IVP_ENABLE_CHARACTER
#include "controllers/ivp_character_internal.h"
#endif

#include <float.h>
#include <math.h>
#include <stdalign.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#define WORLD_EVENT_RING_CAP 256u

/* ── Arena-resident mutable world state ─────────────────────────────────── */

typedef struct world_body_slot {
    ivp_object_t *obj;
    ivp_shape_t  *shape;
    uint32_t      gen;
    uint32_t      next_free;
    uint32_t      prev_awake;    /* UINT32_MAX = none */
    uint32_t      next_awake;    /* UINT32_MAX = none */
    uint8_t       alive;
    uint8_t       awake;         /* 1 = currently linked in awake list */
    uint8_t       listen_collisions;
    uint8_t       unmovable;
    uint8_t       terrain_owned; /* 1 = backing static body owned by ivp_terrain_h_t */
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
    bool                        uses_phantom;
    ivp_body_h_t                phantom_body;
    ivp_liquid_surface_simple_t surface;
    ivp_set_active_t            core_set; /* initialized only when !uses_phantom */
    ivp_buoyancy_attacher_t    *attacher;
} world_liquid_record_t;

typedef struct world_liquid_slot {
    world_liquid_record_t *rec;
    uint32_t               gen;
    uint32_t               next_free;
} world_liquid_slot_t;

#if IVP_ENABLE_TERRAIN
typedef struct world_terrain_record {
    uint32_t                   slot;
    uint32_t                   gen;
    bool                       alive;
    ivp_body_h_t               body;
    ivp_surman_mutable_tiles_t surman;
    ivp_terrain_update_stats_t last_update;
} world_terrain_record_t;

typedef struct world_terrain_slot {
    world_terrain_record_t *rec;
    uint32_t                gen;
    uint32_t                next_free;
} world_terrain_slot_t;
#endif

#if IVP_ENABLE_SOFTBODY
typedef struct world_soft_slot {
    ivp_softbody_handle_t env_handle;
    ivp_soft_mesh_t      *mesh;
    uint32_t              gen;
    uint32_t              next_free;
    uint8_t               alive;
    uint8_t               listen_events;
} world_soft_slot_t;

typedef struct world_soft_anchor_slot {
    ivp_soft_anchor_handle_t env_handle;
    uint32_t                 soft_slot;
    uint32_t                 soft_gen;
    ivp_body_h_t             rigid_body;
    uint32_t                 gen;
    uint32_t                 next_free;
    uint8_t                  alive;
} world_soft_anchor_slot_t;
#endif

#if IVP_ENABLE_CHARACTER
typedef struct world_char_slot {
    ivp_character_handle_t env_handle;
    uint32_t               gen;
    uint32_t               next_free;
    uint8_t                alive;
} world_char_slot_t;
#endif

/* Always allocated at offset ivp_world_arena_header_size() inside arena. */
typedef struct world_state {
    ivp_environment_t        *env;
    uint64_t                  psi_count;
    uint64_t                  next_event_seq;
    uint64_t                  dropped_events;
    bool                      clear_scratch_arenas;
    bool                      record_events;
    bool                      grow_event_ring;

    world_body_slot_t        *bodies;
    uint64_t                 *body_client_ids;
    uint32_t                  body_cap;
    uint32_t                  body_count;
    uint32_t                  body_free_head;
    uint32_t                  awake_head;
    uint32_t                  awake_tail;
    uint32_t                  awake_count;

    world_joint_slot_t       *joints;
    uint32_t                  joint_cap;
    uint32_t                  joint_count;
    uint32_t                  joint_free_head;

    world_liquid_slot_t      *liquids;
    uint32_t                  liquid_cap;
    uint32_t                  liquid_count;
    uint32_t                  liquid_free_head;

#if IVP_ENABLE_TERRAIN
    world_terrain_slot_t     *terrains;
    uint32_t                  terrain_cap;
    uint32_t                  terrain_count;
    uint32_t                  terrain_free_head;
#endif

    ivp_world_event_t        *events;
    uint32_t                  event_cap;
    uint32_t                  event_head;
    uint32_t                  event_count;

    ivp_listener_object_t     object_listener;
    ivp_collision_listener_t  collision_listener;
#if IVP_ENABLE_SOFTBODY
    world_soft_slot_t        *softs;
    uint64_t                 *soft_client_ids;
    uint32_t                  soft_cap;
    uint32_t                  soft_count;
    uint32_t                  soft_free_head;
    world_soft_anchor_slot_t *soft_anchors;
    uint32_t                  soft_anchor_cap;
    uint32_t                  soft_anchor_count;
    uint32_t                  soft_anchor_free_head;
#endif
#if IVP_ENABLE_CHARACTER
    world_char_slot_t        *chars;
    uint64_t                 *char_client_ids;
    uint32_t                  char_cap;
    uint32_t                  char_count;
    uint32_t                  char_free_head;
#endif
} world_state_t;

/* ── Host-side world shell & immutable snapshot ─────────────────────────── */

struct ivp_world_snapshot {
    _Alignas(64) atomic_uint_fast32_t refcount;
    ivp_world_image_t          image;
    ivp_shape_t              **shapes;
    size_t                     shape_count;
#if IVP_ENABLE_TERRAIN
    ivp_terrain_tile_asset_t **tile_assets;
    size_t                     tile_asset_count;
#endif
    size_t                     no_reloc_span_count;
#if IVP_ENABLE_SOFTBODY
    ivp_soft_mesh_t          **soft_meshes;
    size_t                     soft_mesh_count;
#endif
    uint64_t                   psi_count;
    ivp_time_t                 time;
};

#if IVP_ENABLE_TERRAIN
/* Host stack, outside the snapshot. A builder may grow the body's slot
 * table or update another terrain, but its own record must remain valid. */
typedef struct world_tile_build {
    const world_terrain_record_t *terrain;
    const struct world_tile_build *parent;
} world_tile_build_t;
#endif

struct ivp_world {
    ivp_world_arena_t         *arena;
    ivp_world_snapshot_t      *last_snap;
    ivp_world_snapshot_t      *prepared;
    ivp_shape_t              **retained_shapes;
    size_t                     retained_count;
    bool                       stepping;
    size_t                     retained_cap;
#if IVP_ENABLE_TERRAIN
    const world_tile_build_t *tile_build;
    ivp_terrain_tile_asset_t **retained_tile_assets;
    size_t                     retained_tile_asset_count;
    size_t                     retained_tile_asset_cap;
#endif
    ivp_no_reloc_span_t       *no_reloc_scratch;
    size_t                     no_reloc_scratch_cap;
#if IVP_ENABLE_SOFTBODY
    ivp_soft_mesh_t          **retained_soft_meshes;
    size_t                     retained_soft_mesh_count;
    size_t                     retained_soft_mesh_cap;
#endif
};

static inline world_state_t *world_state_of(const ivp_world_t *world)
{
    return (world_state_t *)(void *)(ivp_world_arena_base(world->arena) +
                                     ivp_world_arena_header_size());
}

/* ── Shape pinning on host world shell ──────────────────────────────────── */

/* Whether nothing in the engine can still refer to what a deleted body used. */
static bool world_is_idle(const ivp_world_t *world)
{
    const world_state_t *ws = world_state_of(world);
    return !world->stepping && ws->env && ws->env->pl && !ws->env->pl->object_being_deleted &&
           !ws->env->pl->deferred_deletion_draining && ws->env->pl->deferred_deletion_depth == 0;
}

static int world_compare_pointers(const void *a, const void *b)
{
    const uintptr_t pa = (uintptr_t)*(void *const *)a, pb = (uintptr_t)*(void *const *)b;
    return (pa > pb) - (pa < pb);
}

/* Release the shapes that no body uses any more. Called when the list is full, so
 * that it costs little per body; snapshots hold the shapes of their own bodies. */
static void world_release_unused_shapes(ivp_world_t *world)
{
    const world_state_t *ws = world_state_of(world);
    if (!world_is_idle(world)) return;
    const ivp_allocator_t *host = ivp_default_allocator();
    const size_t used_cap = (size_t)ws->body_count + 1u;
    void **used = (void **)ivp_alloc(host, used_cap * sizeof(*used));
    if (!used) return;
    size_t n = 0u;
    for (uint32_t i = 0u; i < ws->body_cap; ++i) {
        if (ws->bodies[i].alive && ws->bodies[i].shape) used[n++] = ws->bodies[i].shape;
    }
    qsort(used, n, sizeof(*used), world_compare_pointers);
    size_t kept = 0u;
    for (size_t i = 0u; i < world->retained_count; ++i) {
        ivp_shape_t *sh = world->retained_shapes[i];
        if (bsearch(&sh, used, n, sizeof(*used), world_compare_pointers)) {
            world->retained_shapes[kept++] = sh;
        } else {
            ivp_shape_release(sh);
        }
    }
    world->retained_count = kept;
    ivp_free(host, used, used_cap * sizeof(*used));
}

static bool world_pin_shape(ivp_world_t *world, ivp_shape_t *shape)
{
    if (!shape) return true;
    for (size_t i = 0; i < world->retained_count; ++i) {
        if (world->retained_shapes[i] == shape) return true;
    }
    const bool full = world->retained_count == world->retained_cap;
    if (full) world_release_unused_shapes(world);
    /* unless that freed half of the list, it would soon be full again */
    if (full && world->retained_count >= world->retained_cap - world->retained_cap / 2u) {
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

#if IVP_ENABLE_TERRAIN
static bool world_pin_tile_asset(ivp_world_t *world, ivp_terrain_tile_asset_t *tile)
{
    if (!tile) return true;
    for (size_t i = 0u; i < world->retained_tile_asset_count; ++i) {
        if (world->retained_tile_assets[i] == tile) return true;
    }
    if (world->retained_tile_asset_count == world->retained_tile_asset_cap) {
        size_t new_cap = world->retained_tile_asset_cap ? world->retained_tile_asset_cap * 2u : 16u;
        const ivp_allocator_t *host = ivp_default_allocator();
        ivp_terrain_tile_asset_t **arr = (ivp_terrain_tile_asset_t **)ivp_realloc(
            host, world->retained_tile_assets,
            world->retained_tile_asset_cap * sizeof(*arr),
            new_cap * sizeof(*arr));
        if (!arr) return false;
        world->retained_tile_assets = arr;
        world->retained_tile_asset_cap = new_cap;
    }
    world->retained_tile_assets[world->retained_tile_asset_count++] =
        ivp_terrain_tile_retain(tile);
    return true;
}

static bool world_reserve_tile_assets(ivp_world_t *world, size_t needed)
{
    if (needed <= world->retained_tile_asset_cap) return true;
    size_t new_cap = world->retained_tile_asset_cap ? world->retained_tile_asset_cap : 16u;
    while (new_cap < needed) new_cap *= 2u;
    const ivp_allocator_t *host = ivp_default_allocator();
    ivp_terrain_tile_asset_t **arr = (ivp_terrain_tile_asset_t **)ivp_realloc(
        host, world->retained_tile_assets,
        world->retained_tile_asset_cap * sizeof(*arr),
        new_cap * sizeof(*arr));
    if (!arr) return false;
    world->retained_tile_assets = arr;
    world->retained_tile_asset_cap = new_cap;
    return true;
}

static void world_maybe_unpin_tile_asset(ivp_world_t *world,
                                         const world_state_t *ws,
                                         ivp_terrain_tile_asset_t *tile)
{
    if (!world || !ws || !tile) return;
    for (uint32_t i = 0u; i < ws->terrain_cap; ++i) {
        const world_terrain_record_t *rec = ws->terrains[i].rec;
        if (!rec || !rec->alive || !rec->surman.tiles) continue;
        for (uint32_t t = 0u; t < rec->surman.tile_count; ++t) {
            if (rec->surman.tiles[t] == tile) return;
        }
    }
    for (size_t i = 0u; i < world->retained_tile_asset_count; ++i) {
        if (world->retained_tile_assets[i] == tile) {
            world->retained_tile_assets[i] =
                world->retained_tile_assets[world->retained_tile_asset_count - 1u];
            world->retained_tile_asset_count--;
            ivp_terrain_tile_release(tile);
            return;
        }
    }
}

static inline world_terrain_record_t *world_get_terrain_rec(const world_state_t *ws,
                                                            ivp_terrain_h_t h)
{
    if (!ws || !ws->terrains || !ivp_terrain_h_is_valid(h) || h.slot >= ws->terrain_cap) {
        return NULL;
    }
    world_terrain_slot_t *s = &ws->terrains[h.slot];
    if (!s->rec || !s->rec->alive || s->gen != h.gen) return NULL;
    return s->rec;
}
#endif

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

/* ── Pure-integer O(1) awake doubly-linked list ─────────────────────────── */

static void world_awake_list_push_tail(world_state_t *ws, uint32_t slot)
{
    world_body_slot_t *bs = &ws->bodies[slot];
    if (bs->awake) return;
    bs->prev_awake = ws->awake_tail;
    bs->next_awake = UINT32_MAX;
    if (ws->awake_tail != UINT32_MAX) {
        ws->bodies[ws->awake_tail].next_awake = slot;
    } else {
        ws->awake_head = slot;
    }
    ws->awake_tail = slot;
    bs->awake = 1u;
    ws->awake_count++;
}

static void world_awake_list_remove(world_state_t *ws, uint32_t slot)
{
    world_body_slot_t *bs = &ws->bodies[slot];
    if (!bs->awake) return;
    uint32_t prev = bs->prev_awake;
    uint32_t next = bs->next_awake;
    if (prev != UINT32_MAX) {
        ws->bodies[prev].next_awake = next;
    } else {
        ws->awake_head = next;
    }
    if (next != UINT32_MAX) {
        ws->bodies[next].prev_awake = prev;
    } else {
        ws->awake_tail = prev;
    }
    bs->prev_awake = UINT32_MAX;
    bs->next_awake = UINT32_MAX;
    bs->awake = 0u;
    ws->awake_count--;
}

/* ── Event ring push ────────────────────────────────────────────────────── */

static bool world_mul_fits(size_t count, size_t elem_size)
{
    return elem_size == 0u || count <= SIZE_MAX / elem_size;
}

static void world_push_event(world_state_t *ws, const ivp_world_event_t *ev_in)
{
    if (!ws || !ws->record_events || !ws->events || ws->event_cap == 0u) return;
    ivp_world_event_t ev = *ev_in;
    ev.sequence = ++ws->next_event_seq;
    ev.time = ws->env ? ivp_environment_get_time(ws->env) : 0.0;
    if (ws->event_count == ws->event_cap) {
        if (ws->grow_event_ring && ws->event_cap <= UINT32_MAX / 2u &&
            world_mul_fits((size_t)(ws->event_cap * 2u), sizeof(ivp_world_event_t))) {
            uint32_t new_cap = ws->event_cap * 2u;
            const ivp_allocator_t *ra = ivp_world_global_allocator();
            /* A failed growth falls back to dropping the oldest event, so it
             * must not count as an allocation failure: create calls read
             * that count to detect OOM inside engine calls. */
            ivp_world_event_t *grown = (ivp_world_event_t *)ivp_world_arena_try_alloc(
                (size_t)new_cap * sizeof(*grown));
            if (grown) {
                uint32_t first = ws->event_cap - ws->event_head;
                memcpy(grown, &ws->events[ws->event_head],
                       (size_t)first * sizeof(*grown));
                if (ws->event_head > 0u) {
                    memcpy(grown + first, ws->events,
                           (size_t)ws->event_head * sizeof(*grown));
                }
                ivp_free(ra, ws->events, (size_t)ws->event_cap * sizeof(*ws->events));
                ws->events = grown;
                ws->event_cap = new_cap;
                ws->event_head = 0u;
                ws->events[ws->event_count++] = ev;
                return;
            }
        }
        ws->events[ws->event_head] = ev;
        ws->event_head = (ws->event_head + 1u) % ws->event_cap;
        ws->dropped_events++;
    } else {
        uint32_t idx = (ws->event_head + ws->event_count) % ws->event_cap;
        ws->events[idx] = ev;
        ws->event_count++;
    }
}

/* ── Stateless group + layer collision filter (zero host pointers) ──────── */

static bool world_group_and_layer_filter(const struct ivp_object *a,
                                         const struct ivp_object *b,
                                         void *ud)
{
    (void)ud;
    if (a->collision_group != 0 && a->collision_group == b->collision_group) {
        return false;
    }
    return (a->layer_mask & b->layer_mask) != 0u;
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
    if (!ivp_object_is_unmoveable(ev->real_object)) {
        world_awake_list_push_tail(ws, slot);
    }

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
    world_awake_list_remove(ws, slot);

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

    world_awake_list_remove(ws, slot);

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
            if ((rec->kind == IVP_JOINT_POINT_FORCE ||
                 rec->kind == IVP_JOINT_CORE_IMPULSE_FORCE) &&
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

    ivp_core_t *dying_core = ivp_object_get_core(ev->real_object);
    for (uint32_t l = 0; l < ws->liquid_cap; ++l) {
        world_liquid_record_t *lrec = ws->liquids[l].rec;
        if (!lrec || !lrec->alive) continue;
        if (lrec->uses_phantom && ivp_body_h_eq(lrec->phantom_body, dying)) {
            if (lrec->attacher) {
                ivp_buoyancy_attacher_set_deleted_listener(lrec->attacher, NULL, NULL);
                ivp_buoyancy_attacher_destroy(lrec->attacher);
                lrec->attacher = NULL;
            }
            lrec->alive = false;
            ivp_free(ivp_world_global_allocator(), lrec, sizeof(*lrec));
            ws->liquids[l].rec = NULL;
            ws->liquids[l].gen++;
            if (ws->liquids[l].gen == 0u) ws->liquids[l].gen = 1u;
            ws->liquids[l].next_free = ws->liquid_free_head;
            ws->liquid_free_head = l;
            ws->liquid_count--;
        } else if (!lrec->uses_phantom && dying_core &&
                   ivp_set_find(&lrec->core_set.set, dying_core)) {
            ivp_set_active_remove(&lrec->core_set, dying_core);
        }
    }

    world_body_slot_t *bs = &ws->bodies[slot];
#if IVP_ENABLE_SOFTBODY
    for (uint32_t a = 0u; a < ws->soft_anchor_cap; ++a) {
        if (ws->soft_anchors[a].alive &&
            ivp_body_h_eq(ws->soft_anchors[a].rigid_body, dying)) {
            ws->soft_anchors[a].alive = 0u;
            ws->soft_anchors[a].rigid_body = ivp_body_invalid();
            ws->soft_anchors[a].gen++;
            if (ws->soft_anchors[a].gen == 0u) ws->soft_anchors[a].gen = 1u;
            ws->soft_anchors[a].next_free = ws->soft_anchor_free_head;
            ws->soft_anchor_free_head = a;
            if (ws->soft_anchor_count > 0u) ws->soft_anchor_count--;
        }
    }
#endif
    bs->alive = 0u;
    bs->awake = 0u;
    bs->terrain_owned = 0u;
    bs->prev_awake = UINT32_MAX;
    bs->next_awake = UINT32_MAX;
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
    bool listen_a = ok_a && ws->bodies[sa].listen_collisions != 0u;
    bool listen_b = ok_b && ws->bodies[sb].listen_collisions != 0u;
    *should_emit = listen_a || listen_b;
    out->flags = (listen_a ? IVP_WORLD_EVENT_FLAG_LISTEN_A : 0u) |
                 (listen_b ? IVP_WORLD_EVENT_FLAG_LISTEN_B : 0u);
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
    out.contact_speed_ws = ev->speed;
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

static void world_on_buoyancy_attacher_deleted(void *ctx,
                                               ivp_buoyancy_attacher_t *attacher)
{
    (void)attacher;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    uintptr_t tag = (uintptr_t)ctx;
    if (!world || tag == 0u) return;
    world_state_t *ws = world_state_of(world);
    uint32_t slot = (uint32_t)(tag - 1u);
    if (slot >= ws->liquid_cap || !ws->liquids[slot].rec) return;
    ws->liquids[slot].rec->attacher = NULL;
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

static void world_core_impulse_force_controller(const ivp_event_sim_t *event_sim,
                                                ivp_object_t *obj,
                                                void *ctx)
{
    world_joint_record_t *rec = (world_joint_record_t *)ctx;
    if (!rec || !rec->alive || !obj || obj != rec->force_obj) return;
    ivp_core_t *core = ivp_object_get_core(obj);
    if (!core) return;
    ivp_transform_r_t m;
    ivp_core_calc_at_matrix(core, ivp_environment_get_time(event_sim->environment), &m);
    ivp_vec3r_t local;
    ivp_transform_inv_dir(&local, &m, &rec->force_ws);
    const ivp_vec3f_t point_cs = ivp_vec3f_from_r(&rec->force_pos_cs);
    const ivp_vec3f_t force_cs = ivp_vec3f_from_r(&local);
    const ivp_vec3f_t force_ws = ivp_vec3f_from_r(&rec->force_ws);
    ivp_core_async_push_core(core, &point_cs, &force_cs, &force_ws);
}

/* ── Growth helpers (inside arena) ──────────────────────────────────────── */

static bool world_grow_bodies(world_state_t *ws, uint32_t new_cap)
{
    const ivp_allocator_t *a = ivp_world_global_allocator();
    if (new_cap <= ws->body_cap ||
        !world_mul_fits((size_t)new_cap, sizeof(world_body_slot_t)) ||
        !world_mul_fits((size_t)new_cap, sizeof(uint64_t))) {
        return false;
    }
    world_body_slot_t *new_slots =
        (world_body_slot_t *)ivp_alloc(a, (size_t)new_cap * sizeof(*new_slots));
    uint64_t *new_ids = (uint64_t *)ivp_alloc(a, (size_t)new_cap * sizeof(*new_ids));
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
        new_slots[i].prev_awake = UINT32_MAX;
        new_slots[i].next_awake = UINT32_MAX;
    }
    ws->body_free_head = ws->body_cap;
    ws->bodies = new_slots;
    ws->body_client_ids = new_ids;
    ws->body_cap = new_cap;
    return true;
}

static bool world_grow_joints(world_state_t *ws, uint32_t new_cap)
{
    if (new_cap <= ws->joint_cap ||
        !world_mul_fits((size_t)new_cap, sizeof(world_joint_slot_t))) {
        return false;
    }
    const ivp_allocator_t *a = ivp_world_global_allocator();
    world_joint_slot_t *new_slots =
        (world_joint_slot_t *)ivp_alloc(a, (size_t)new_cap * sizeof(*new_slots));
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
    if (new_cap <= ws->liquid_cap ||
        !world_mul_fits((size_t)new_cap, sizeof(world_liquid_slot_t))) {
        return false;
    }
    const ivp_allocator_t *a = ivp_world_global_allocator();
    world_liquid_slot_t *new_slots =
        (world_liquid_slot_t *)ivp_alloc(a, (size_t)new_cap * sizeof(*new_slots));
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
    cfg->collision_filter = IVP_WORLD_FILTER_GROUP_AND_LAYER;
    cfg->arena_capacity = 0u;
    cfg->initial_body_capacity = 64u;
    cfg->initial_joint_capacity = 32u;
    cfg->event_ring_capacity = 0u;
    cfg->clear_scratch_arenas = true;
    cfg->record_events = true;
    cfg->grow_event_ring = false;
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
    ws->grow_event_ring = cfg.grow_event_ring;
    ws->body_free_head = UINT32_MAX;
    ws->awake_head = UINT32_MAX;
    ws->awake_tail = UINT32_MAX;
    ws->awake_count = 0u;
    ws->joint_free_head = UINT32_MAX;
    ws->liquid_free_head = UINT32_MAX;
#if IVP_ENABLE_TERRAIN
    ws->terrain_free_head = UINT32_MAX;
#endif
#if IVP_ENABLE_SOFTBODY
    ws->soft_free_head = UINT32_MAX;
    ws->soft_anchor_free_head = UINT32_MAX;
#endif
#if IVP_ENABLE_CHARACTER
    ws->char_free_head = UINT32_MAX;
#endif

    uint32_t init_bodies = cfg.initial_body_capacity ? cfg.initial_body_capacity : 64u;
    uint32_t init_joints = cfg.initial_joint_capacity ? cfg.initial_joint_capacity : 32u;
    uint32_t init_events = cfg.event_ring_capacity ? cfg.event_ring_capacity : WORLD_EVENT_RING_CAP;
    if (!world_mul_fits((size_t)init_events, sizeof(*ws->events))) {
        ivp_world_arena_tls_leave(scope);
        ivp_world_destroy(world);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    ws->events = (ivp_world_event_t *)ivp_alloc(ra, (size_t)init_events * sizeof(*ws->events));
    ws->event_cap = init_events;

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
    env_cfg.initial_object_capacity = init_bodies > (uint32_t)INT_MAX ? INT_MAX : (int)init_bodies;
    env_cfg.initial_controller_capacity = init_joints > (uint32_t)INT_MAX ? INT_MAX : (int)init_joints;
    env_cfg.parallel_worker_count = 1;
    env_cfg.disable_performance_counter = true;
    if (cfg.collision_filter == IVP_WORLD_FILTER_NONE) {
        env_cfg.collision_filter = ivp_collision_filter_allow_all();
    } else {
        env_cfg.collision_filter =
            ivp_collision_filter_callback(world_group_and_layer_filter, NULL);
    }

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

    const size_t failures_before = ivp_world_arena_failures(world->arena);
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
    if (ivp_environment_add_collision_listener_global(ws->env, &ws->collision_listener) != 0 ||
        ivp_world_arena_failures(world->arena) != failures_before) {
        ivp_world_arena_tls_leave(scope);
        ivp_world_destroy(world);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return world;
}

void ivp_world_destroy(ivp_world_t *world)
{
    if (!world) return;
    ivp_world_discard_prepared(world);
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
#if IVP_ENABLE_TERRAIN
    if (world->retained_tile_assets) {
        for (size_t i = 0; i < world->retained_tile_asset_count; ++i) {
            ivp_terrain_tile_release(world->retained_tile_assets[i]);
        }
        ivp_free(host, world->retained_tile_assets,
                 world->retained_tile_asset_cap * sizeof(*world->retained_tile_assets));
    }
#endif
    if (world->no_reloc_scratch) {
        ivp_free(host, world->no_reloc_scratch,
                 world->no_reloc_scratch_cap * sizeof(*world->no_reloc_scratch));
    }
#if IVP_ENABLE_SOFTBODY
    if (world->retained_soft_meshes) {
        for (size_t i = 0; i < world->retained_soft_mesh_count; ++i) {
            ivp_soft_mesh_release(world->retained_soft_meshes[i]);
        }
        ivp_free(host, world->retained_soft_meshes,
                 world->retained_soft_mesh_cap * sizeof(*world->retained_soft_meshes));
    }
#endif
    ivp_world_arena_destroy(world->arena);
    ivp_free(host, world, sizeof(*world));
}

/* ── Simulation & world queries ─────────────────────────────────────────── */

/* The engine has no failure path for most of its allocations: it skips the
 * work they were for and goes on.  A step or a terrain edit that hit a full
 * arena therefore finished, but without some contacts or events. */
static ivp_result_t world_step_result(const ivp_world_t *world, size_t failures_before)
{
    return ivp_world_arena_failures(world->arena) != failures_before
               ? IVP_ERR_OUT_OF_MEMORY
               : IVP_OK;
}

ivp_result_t ivp_world_step_psi(ivp_world_t *world)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    if (world->stepping) return IVP_ERR_INVALID_STATE;
#if IVP_ENABLE_TERRAIN
    if (world->tile_build) return IVP_ERR_INVALID_STATE;
#endif
    const size_t failures_before = ivp_world_arena_failures(world->arena);
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    const uint64_t psi_before = ws->env && ws->env->pl ? ws->env->pl->psi_index : 0u;
    world->stepping = true;
    ivp_environment_simulate_one_psi(ws->env);
    world->stepping = false;
    const uint64_t psi_after = ws->env && ws->env->pl ? ws->env->pl->psi_index : 0u;
    ws->psi_count += (psi_after - psi_before);
    ivp_world_arena_tls_leave(scope);
    return world_step_result(world, failures_before);
}

ivp_result_t ivp_world_step_dtime(ivp_world_t *world, ivp_real_t elapsed_time)
{
    if (!world || !ivp_is_finite_double((double)elapsed_time) ||
        !(elapsed_time >= IVP_REAL(0.0))) {
        return IVP_ERR_INVALID_ARG;
    }
    if (world->stepping) return IVP_ERR_INVALID_STATE;
#if IVP_ENABLE_TERRAIN
    if (world->tile_build) return IVP_ERR_INVALID_STATE;
#endif
    const size_t failures_before = ivp_world_arena_failures(world->arena);
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    const uint64_t psi_before = ws->env && ws->env->pl ? ws->env->pl->psi_index : 0u;
    world->stepping = true;
    ivp_environment_simulate_dtime(ws->env, elapsed_time);
    world->stepping = false;
    const uint64_t psi_after = ws->env && ws->env->pl ? ws->env->pl->psi_index : 0u;
    ws->psi_count += (psi_after - psi_before);
    ivp_world_arena_tls_leave(scope);
    return world_step_result(world, failures_before);
}

ivp_time_t ivp_world_time(const ivp_world_t *world)
{
    if (!world) return 0.0;
    const world_state_t *ws = world_state_of(world);
    return ws->env ? ivp_environment_get_time(ws->env) : 0.0;
}

ivp_time_t ivp_world_next_psi_time(const ivp_world_t *world)
{
    if (!world) return 0.0;
    const world_state_t *ws = world_state_of(world);
    return ws->env ? ivp_environment_get_next_psi_time(ws->env) : 0.0;
}

uint64_t ivp_world_psi_count(const ivp_world_t *world)
{
    return world ? world_state_of(world)->psi_count : 0u;
}

int16_t ivp_world_movement_check_countdown(const ivp_world_t *world)
{
    if (!world) return 0;
    const world_state_t *ws = world_state_of(world);
    return ws->env ? (int16_t)ivp_environment_get_movement_check_countdown(ws->env) : 0;
}

void ivp_world_set_movement_check_countdown(ivp_world_t *world, int16_t countdown)
{
    if (!world) return;
    world_state_t *ws = world_state_of(world);
    if (ws->env) {
        ivp_environment_set_movement_check_countdown(ws->env, (short)countdown);
    }
}

void ivp_world_reset_replay_clock(ivp_world_t *world, ivp_time_t next_psi_time)
{
    if (!world) return;
    world_state_t *ws = world_state_of(world);
    if (ws->env) {
        ivp_environment_reset_replay_clock(ws->env, next_psi_time);
    }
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

size_t ivp_world_allocation_failures(const ivp_world_t *world)
{
    return world ? ivp_world_arena_failures(world->arena) : 0u;
}

size_t ivp_world_joint_count(const ivp_world_t *world)
{
    return world ? (size_t)world_state_of(world)->joint_count : 0u;
}

size_t ivp_world_liquid_count(const ivp_world_t *world)
{
    return world ? (size_t)world_state_of(world)->liquid_count : 0u;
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
#if IVP_ENABLE_TERRAIN
    if (ws->terrain_count > 0u) {
        h = world_fnv_bytes(h, &ws->terrain_count, sizeof(ws->terrain_count));
        for (uint32_t i = 0u; i < ws->terrain_cap; ++i) {
            const world_terrain_record_t *rec = ws->terrains[i].rec;
            if (!rec || !rec->alive) continue;
            h = world_fnv_bytes(h, &i, sizeof(i));
            h = world_fnv_bytes(h, &rec->gen, sizeof(rec->gen));
            h = world_fnv_bytes(h, &rec->surman.populated_tiles, sizeof(uint32_t));
            h = world_fnv_bytes(h, &rec->surman.total_ledges, sizeof(uint32_t));
            for (uint32_t ti = 0u; ti < rec->surman.tile_count; ++ti) {
                const ivp_terrain_tile_asset_t *ta = rec->surman.tiles[ti];
                if (!ta) continue;
                const uint64_t th = ivp_terrain_tile_content_hash(ta);
                h = world_fnv_bytes(h, &ti, sizeof(ti));
                h = world_fnv_bytes(h, &th, sizeof(th));
            }
        }
    }
#endif
#if IVP_ENABLE_SOFTBODY
    /* Only fold soft bodies when live so pure rigid worlds match bit-for-bit! */
    if (ws->soft_count > 0u) {
        h = world_fnv_bytes(h, &ws->soft_count, sizeof(ws->soft_count));
        for (uint32_t i = 0u; i < ws->soft_cap; ++i) {
            const world_soft_slot_t *ss = &ws->softs[i];
            if (!ss->alive) continue;
            h = world_fnv_bytes(h, &i, sizeof(i));
            h = world_fnv_bytes(h, &ss->gen, sizeof(ss->gen));
            h = world_fnv_bytes(h, &ws->soft_client_ids[i], sizeof(uint64_t));
            h = ivp_soft_system_hash_body(ws->env, ss->env_handle, h);
        }
    }
#endif
#if IVP_ENABLE_CHARACTER
    if (ws->char_count > 0u) {
        h = world_fnv_bytes(h, &ws->char_count, sizeof(ws->char_count));
        for (uint32_t i = 0u; i < ws->char_cap; ++i) {
            const world_char_slot_t *cs = &ws->chars[i];
            if (!cs->alive) continue;
            h = world_fnv_bytes(h, &i, sizeof(i));
            h = world_fnv_bytes(h, &cs->gen, sizeof(cs->gen));
            h = world_fnv_bytes(h, &ws->char_client_ids[i], sizeof(uint64_t));
            h = ivp_char_system_hash_char(ws->env, cs->env_handle, h);
        }
    }
#endif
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
    tmpl.extra_radius = desc->extra_radius + desc->shape->convex_radius;
    tmpl.physical_unmoveable = desc->unmovable;
    tmpl.pinned = desc->pinned;
    tmpl.enable_piling_optimization = desc->enable_piling_optimization;
    tmpl.use_mass_center_override = desc->use_mass_center_override;
    tmpl.mass_center_override = desc->mass_center_override;
    tmpl.enable_collision_detection = desc->enable_collision;
    tmpl.start_in_simulation = false;
    tmpl.name = NULL;
    tmpl.client_data = (void *)(uintptr_t)(slot + 1u);
    char nocoll_buf[8];
    if (desc->nocoll_group_ident[0] != '\0') {
        memcpy(nocoll_buf, desc->nocoll_group_ident, 7u);
        nocoll_buf[7] = '\0';
        tmpl.nocoll_group_ident = nocoll_buf;
    }

    ws->body_client_ids[slot] = desc->client_id;
    world_body_slot_t *bs = &ws->bodies[slot];
    bs->shape = desc->shape;
    bs->alive = 1u;
    bs->unmovable = desc->unmovable ? 1u : 0u;
    bs->terrain_owned = 0u;
    bs->awake = 0u;
    bs->prev_awake = UINT32_MAX;
    bs->next_awake = UINT32_MAX;
    bs->listen_collisions = desc->listen_collisions ? 1u : 0u;

    const size_t failures_before = ivp_world_arena_failures(world->arena);
    ivp_object_t *obj = ivp_environment_create_object(
        ws->env, &tmpl, ivp_shape_surman(desc->shape));
    if (!obj) {
        bs->alive = 0u;
        bs->awake = 0u;
        bs->prev_awake = UINT32_MAX;
        bs->next_awake = UINT32_MAX;
        bs->shape = NULL;
        bs->next_free = ws->body_free_head;
        ws->body_free_head = slot;
        ws->body_client_ids[slot] = 0u;
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result,
                       ivp_world_arena_failures(world->arena) != failures_before
                           ? IVP_ERR_OUT_OF_MEMORY
                           : IVP_ERR_INVALID_ARG);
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
    if (desc->start_in_simulation && !desc->unmovable) {
        ivp_object_ensure_in_simulation_now(obj);
        if (!ivp_object_is_frozen(obj) && !bs->awake) {
            world_awake_list_push_tail(ws, slot);
        }
    }

    ivp_body_h_t handle;
    handle.slot = slot;
    handle.gen = bs->gen;

    if (ivp_world_arena_failures(world->arena) != failures_before) {
        /* the body lacks a part the engine had no room for, such as its place
         * in the broadphase */
        ivp_environment_destroy_object(ws->env, obj);
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_body_invalid();
    }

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
    if (bs->terrain_owned) {
        ivp_world_arena_tls_leave(scope);
        return IVP_ERR_INVALID_STATE;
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

ivp_result_t ivp_world_body_get_state(const ivp_world_t *world,
                                      ivp_body_h_t body,
                                      ivp_world_body_state_t *out_state)
{
    if (!world || !out_state) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs) return IVP_NOT_FOUND;
    memset(out_state, 0, sizeof(*out_state));
    out_state->client_id = ws->body_client_ids[body.slot];
    ivp_object_get_position(bs->obj, &out_state->position);
    ivp_object_get_orientation(bs->obj, &out_state->orientation);
    ivp_object_get_speed(bs->obj, &out_state->linear_velocity);
    ivp_object_get_rot_speed(bs->obj, &out_state->angular_velocity);
    out_state->movement_state = (ivp_movement_type_t)bs->obj->object_movement_state;
    out_state->unmovable = ivp_object_is_unmoveable(bs->obj);
    out_state->pinned = ivp_object_get_core_const(bs->obj)->pinned;
    out_state->phantom = ivp_object_get_controller_phantom(bs->obj) != NULL;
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

ivp_result_t ivp_world_body_get_transform_at(const ivp_world_t *world,
                                             ivp_body_h_t body,
                                             ivp_transform_r_t *out_world_f_object)
{
    if (!world || !out_world_f_object) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs) return IVP_NOT_FOUND;
    ivp_object_get_m_world_f_object_AT(bs->obj, out_world_f_object);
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

ivp_result_t ivp_world_body_get_core_transform_at(const ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  ivp_transform_r_t *out_world_f_core)
{
    if (!world || !out_world_f_core) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs || !ws->env) return IVP_NOT_FOUND;
    ivp_core_calc_at_matrix(ivp_object_get_core_const(bs->obj),
                            ivp_environment_get_time(ws->env),
                            out_world_f_core);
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

/* The builder may edit other bodies, even in a nested update. Keep every
 * active terrain fixed until its saved pose and old contacts have been used. */
static inline bool world_body_in_tile_build(const ivp_world_t *world, ivp_body_h_t body)
{
#if IVP_ENABLE_TERRAIN
    for (const world_tile_build_t *b = world->tile_build; b; b = b->parent) {
        if (ivp_body_h_eq(b->terrain->body, body)) return true;
    }
#else
    (void)world;
    (void)body;
#endif
    return false;
}

ivp_result_t ivp_world_body_set_velocity(ivp_world_t *world,
                                         ivp_body_h_t body,
                                         const ivp_vec3r_t *linear_ws,
                                         const ivp_vec3f_t *angular_cs)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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

ivp_result_t ivp_world_body_apply_impulse_core(ivp_world_t *world,
                                               ivp_body_h_t body,
                                               const ivp_vec3f_t *point_cs,
                                               const ivp_vec3f_t *impulse_cs,
                                               const ivp_vec3f_t *impulse_ws)
{
    if (!world || !point_cs || !impulse_cs || !impulse_ws) return IVP_ERR_INVALID_ARG;
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_core_async_push_core(ivp_object_get_core(bs->obj),
                             point_cs, impulse_cs, impulse_ws);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_apply_impulse_core_ws(ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  const ivp_vec3f_t *point_cs,
                                                  const ivp_vec3r_t *impulse_ws)
{
    if (!world || !point_cs || !impulse_ws) return IVP_ERR_INVALID_ARG;
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_core_t *core = ivp_object_get_core(bs->obj);
    ivp_transform_r_t object_to_world;
    ivp_object_get_m_world_f_object_AT(bs->obj, &object_to_world);
    ivp_vec3r_t object_direction;
    ivp_transform_inv_dir(&object_direction, &object_to_world, impulse_ws);
    const ivp_vec3f_t local = ivp_vec3f_from_r(&object_direction);
    const ivp_vec3f_t rounded_world = ivp_vec3f_from_r(impulse_ws);
    ivp_core_async_push_core(core, point_cs, &local, &rounded_world);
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
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    if (bs->terrain_owned) {
        ivp_world_arena_tls_leave(scope);
        return IVP_ERR_INVALID_STATE;
    }
    ivp_object_change_unmovable(bs->obj, unmovable);
    bs->unmovable = unmovable ? 1u : 0u;
    if (unmovable) {
        world_awake_list_remove(ws, body.slot);
    } else if (!ivp_object_is_frozen(bs->obj)) {
        world_awake_list_push_tail(ws, body.slot);
    }
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_set_collision_enabled(ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  bool enable)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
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

ivp_result_t ivp_world_body_set_listen_collisions(ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  bool enable)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) return IVP_NOT_FOUND;
    bs->listen_collisions = enable ? 1u : 0u;
    return IVP_OK;
}

bool ivp_world_body_get_listen_collisions(const ivp_world_t *world,
                                          ivp_body_h_t body)
{
    if (!world) return false;
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    return bs != NULL && bs->listen_collisions != 0u;
}

ivp_result_t ivp_world_body_wake(ivp_world_t *world, ivp_body_h_t body)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_body_slot_t *bs = world_get_body_slot(ws, body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_ensure_in_simulation_now(bs->obj);
    if (!bs->unmovable && !ivp_object_is_frozen(bs->obj)) {
        world_awake_list_push_tail(ws, body.slot);
    }
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

ivp_result_t ivp_world_body_ensure_in_simulation(ivp_world_t *world, ivp_body_h_t body)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    if (world_body_in_tile_build(world, body)) return IVP_ERR_INVALID_STATE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    if (!bs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    ivp_object_ensure_in_simulation(bs->obj);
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

bool ivp_world_body_is_phantom(const ivp_world_t *world, ivp_body_h_t body)
{
    if (!world) return false;
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    return bs != NULL && ivp_object_get_controller_phantom(bs->obj) != NULL;
}

size_t ivp_world_awake_body_count(const ivp_world_t *world)
{
    return world ? (size_t)world_state_of(world)->awake_count : 0u;
}

size_t ivp_world_list_awake_bodies(const ivp_world_t *world,
                                   ivp_body_h_t *out_handles,
                                   size_t max_handles)
{
    if (!world) return 0u;
    const world_state_t *ws = world_state_of(world);
    if (ws->awake_count == 0u) return 0u;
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
            if (count == (size_t)ws->awake_count) break;
        }
    }
    return count;
}

size_t ivp_world_list_awake_bodies_revival_order(const ivp_world_t *world,
                                                 ivp_body_h_t *out_handles,
                                                 size_t max_handles)
{
    if (!world) return 0u;
    const world_state_t *ws = world_state_of(world);
    size_t count = 0u;
    for (uint32_t s = ws->awake_tail; s != UINT32_MAX; s = ws->bodies[s].prev_awake) {
        const world_body_slot_t *bs = &ws->bodies[s];
        if (!bs->alive || bs->unmovable || !bs->obj || ivp_object_is_frozen(bs->obj)) {
            continue;
        }
        if (out_handles && count < max_handles) {
            out_handles[count].slot = s;
            out_handles[count].gen = bs->gen;
        }
        count++;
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
    desc->use_world_anchor = (kind != IVP_JOINT_SPRING &&
                              kind != IVP_JOINT_POINT_FORCE &&
                              kind != IVP_JOINT_CORE_IMPULSE_FORCE);
    desc->axis_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
    desc->tau = IVP_REAL(1.0);
    desc->damping = IVP_REAL(1.0);
}

static void world_apply_constraint_break_params(ivp_constraint_state_t *st,
                                                const ivp_joint_desc_t *desc)
{
    st->tau = desc->tau;
    st->damping = desc->damping;
    st->break_force_threshold = desc->break_force_threshold;
    st->break_torque_threshold = desc->break_torque_threshold;
    st->force_exceed_action = desc->force_exceed_action;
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

    if (!obj_a && !obj_b) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_joint_invalid();
    }

    if (ws->joint_free_head == UINT32_MAX) {
        if (ws->joint_cap > UINT32_MAX / 2u) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_CAPACITY_EXCEEDED);
            return ivp_joint_invalid();
        }
        uint32_t next_cap = ws->joint_cap ? ws->joint_cap * 2u : 32u;
        if (!world_grow_joints(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_joint_invalid();
        }
    }

    const size_t failures_before = ivp_world_arena_failures(world->arena);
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
            ivp_constraint_template_t tmpl;
            ivp_constraint_template_init(&tmpl);
            ivp_constraint_template_set_ballsocket_ws(&tmpl, obj_a, &desc->anchor_ws, obj_b);
            tmpl.force_factor = desc->tau;
            tmpl.damp_factor = desc->damping;
            ivp_constraint_init_from_template(&rec->constraint, &tmpl);
        } else {
            ivp_constraint_init_ball_socket(&rec->constraint, obj_a,
                                            &desc->anchor_a_os, obj_b,
                                            &desc->anchor_b_os);
        }
        world_apply_constraint_break_params(&rec->constraint, desc);
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;

    case IVP_JOINT_BALL_SOCKET_TENSE: {
        ivp_constraint_template_t tmpl;
        ivp_constraint_template_init(&tmpl);
        if (desc->use_world_anchor) {
            ivp_vec3r_t anchor_os = desc->anchor_ws;
            ivp_vec3r_t delta_os = ivp_vec3r(
                desc->anchor_b_ws.k[0] - desc->anchor_ws.k[0],
                desc->anchor_b_ws.k[1] - desc->anchor_ws.k[1],
                desc->anchor_b_ws.k[2] - desc->anchor_ws.k[2]);
            if (obj_a) {
                ivp_transform_r_t ref;
                ivp_object_get_m_world_f_object_AT(obj_a, &ref);
                ivp_vec3r_t delta_ws = delta_os;
                ivp_transform_inv_point(&anchor_os, &ref, &desc->anchor_ws);
                ivp_transform_inv_dir(&delta_os, &ref, &delta_ws);
            }
            ivp_constraint_template_set_ballsocket_tense_Ros(
                &tmpl, obj_a, &anchor_os, obj_b, &delta_os);
        } else {
            ivp_constraint_template_set_ballsocket_tense_Ros(
                &tmpl, obj_a, &desc->anchor_a_os, obj_b, &desc->anchor_b_os);
        }
        tmpl.force_factor = desc->tau;
        tmpl.damp_factor = desc->damping;
        ivp_constraint_init_from_template(&rec->constraint, &tmpl);
        world_apply_constraint_break_params(&rec->constraint, desc);
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;
    }

    case IVP_JOINT_HINGE: {
        ivp_constraint_template_t tmpl;
        ivp_constraint_template_init(&tmpl);
        ivp_constraint_template_set_constraint_ws(&tmpl, obj_a, &desc->anchor_ws,
                                                  &desc->axis_ws, 3u, 2u, obj_b, NULL);
        if (desc->axis_limited) {
            ivp_constraint_template_limit_axis(&tmpl, 5, desc->axis_lower, desc->axis_upper);
        }
        tmpl.force_factor = desc->tau;
        tmpl.damp_factor = desc->damping;
        if (desc->limit_stiffness > IVP_REAL(0.0)) {
            tmpl.limited_axis_stiffness = desc->limit_stiffness;
        }
        ivp_constraint_init_from_template(&rec->constraint, &tmpl);
        world_apply_constraint_break_params(&rec->constraint, desc);
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;
    }

    case IVP_JOINT_SLIDER: {
        ivp_constraint_template_t tmpl;
        ivp_constraint_template_init(&tmpl);
        ivp_constraint_template_set_constraint_ws(&tmpl, obj_a, &desc->anchor_ws,
                                                  &desc->axis_ws, 2u, 3u, obj_b, NULL);
        if (desc->axis_limited) {
            ivp_constraint_template_limit_axis(&tmpl, 2, desc->axis_lower, desc->axis_upper);
        }
        tmpl.force_factor = desc->tau;
        tmpl.damp_factor = desc->damping;
        if (desc->limit_stiffness > IVP_REAL(0.0)) {
            tmpl.limited_axis_stiffness = desc->limit_stiffness;
        }
        ivp_constraint_init_from_template(&rec->constraint, &tmpl);
        world_apply_constraint_break_params(&rec->constraint, desc);
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;
    }

    case IVP_JOINT_FIXED:
        if (desc->use_world_anchor) {
            ivp_constraint_init_fixed_ws(&rec->constraint, obj_a, obj_b);
        } else {
            ivp_constraint_init_fixed(&rec->constraint, obj_a, &desc->anchor_a_os,
                                      obj_b, &desc->anchor_b_os);
        }
        world_apply_constraint_break_params(&rec->constraint, desc);
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;

    case IVP_JOINT_CARDAN:
        ivp_constraint_init_cardan_ws(&rec->constraint, obj_a, &desc->anchor_ws,
                                      &desc->axis_ws, obj_b);
        world_apply_constraint_break_params(&rec->constraint, desc);
        rec->controller = ivp_environment_add_controller(
            ws->env, IVP_CP_CONSTRAINTS, ivp_controller_constraint, &rec->constraint);
        break;

    case IVP_JOINT_SPRING: {
        ivp_vec3r_t a_os = desc->anchor_a_os;
        ivp_vec3r_t b_os = desc->anchor_b_os;
        if (desc->use_world_anchor) {
            if (obj_a) {
                ivp_transform_r_t ma;
                ivp_object_get_m_world_f_object_AT(obj_a, &ma);
                ivp_transform_inv_point(&a_os, &ma, &desc->anchor_ws);
            } else {
                a_os = desc->anchor_ws;
            }
            if (obj_b) {
                ivp_transform_r_t mb;
                ivp_object_get_m_world_f_object_AT(obj_b, &mb);
                ivp_transform_inv_point(&b_os, &mb, &desc->anchor_b_ws);
            } else {
                b_os = desc->anchor_b_ws;
            }
        }
        ivp_spring_state_init(&rec->spring);
        ivp_spring_state_setup(&rec->spring, obj_a, &a_os, obj_b, &b_os,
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
    }

    case IVP_JOINT_POINT_FORCE: {
        ivp_object_t *target = obj_b ? obj_b : obj_a;
        rec->force_obj = target;
        rec->force_pos_cs = desc->force_pos_cs;
        rec->force_ws = desc->force_ws;
        rec->controller = ivp_environment_create_core_controller(
            ws->env, IVP_CP_FORCEFIELDS, world_point_force_controller, rec);
        if (ivp_controller_handle_is_valid(rec->controller)) {
            if (!ivp_environment_add_controller_to_core(ws->env, rec->controller, target)) {
                ivp_environment_remove_controller(ws->env, rec->controller);
                rec->controller = ivp_controller_handle_invalid();
            } else {
                ivp_object_ensure_in_simulation(target);
            }
        }
        break;
    }

    case IVP_JOINT_CORE_IMPULSE_FORCE: {
        ivp_object_t *target = obj_b ? obj_b : obj_a;
        rec->force_obj = target;
        if (desc->use_world_anchor) {
            ivp_transform_r_t core_m;
            ivp_core_t *core = ivp_object_get_core(target);
            ivp_core_calc_at_matrix(core, ivp_environment_get_time(ws->env), &core_m);
            ivp_transform_inv_point(&rec->force_pos_cs, &core_m, &desc->anchor_ws);
        } else {
            rec->force_pos_cs = desc->force_pos_cs;
        }
        rec->force_ws = desc->force_ws;
        rec->controller = ivp_environment_create_core_controller(
            ws->env, IVP_CP_ACTUATOR, world_core_impulse_force_controller, rec);
        if (ivp_controller_handle_is_valid(rec->controller)) {
            if (!ivp_environment_add_controller_to_core(ws->env, rec->controller, target)) {
                ivp_environment_remove_controller(ws->env, rec->controller);
                rec->controller = ivp_controller_handle_invalid();
            }
        }
        break;
    }

    default:
        break;
    }

    const bool had_alloc_failure =
        ivp_world_arena_failures(world->arena) != failures_before;
    if (!ivp_controller_handle_is_valid(rec->controller) || had_alloc_failure) {
        if (ivp_controller_handle_is_valid(rec->controller)) {
            ivp_environment_remove_controller(ws->env, rec->controller);
        }
        ivp_free(ra, rec, sizeof(*rec));
        ws->joints[slot].next_free = ws->joint_free_head;
        ws->joint_free_head = slot;
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, had_alloc_failure ? IVP_ERR_OUT_OF_MEMORY
                                                 : IVP_ERR_INVALID_ARG);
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
    if (rec->kind == IVP_JOINT_POINT_FORCE ||
        rec->kind == IVP_JOINT_CORE_IMPULSE_FORCE) {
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
    if (!rec || (rec->kind != IVP_JOINT_POINT_FORCE &&
                 rec->kind != IVP_JOINT_CORE_IMPULSE_FORCE)) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    rec->force_pos_cs = *force_pos_cs;
    rec->force_ws = *force_ws;
    if (rec->kind == IVP_JOINT_POINT_FORCE && rec->force_obj) {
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
    desc->phantom_body = ivp_body_invalid();
    desc->surface_normal = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(-1.0), IVP_REAL(0.0));
    desc->surface_height = -surface_y;
    desc->fluid_density = fluid_density > IVP_REAL(0.0) ? fluid_density : IVP_REAL(0.3);
    desc->linear_drag = IVP_REAL(0.1);
    desc->friction_damp_factor = IVP_REAL(0.05);
    desc->angular_drag = IVP_REAL(0.01);
    desc->torque_factor = IVP_REAL(1.0);
    desc->viscosity_factor = IVP_REAL(0.01);
    desc->viscosity_input_factor = IVP_REAL(2.0);
    desc->buoyancy_eps = (ivp_real_t)1.0e-10;
    desc->simulate_wing_behavior = false;
}

ivp_liquid_h_t ivp_world_create_liquid(ivp_world_t *world,
                                       const ivp_liquid_desc_t *desc,
                                       ivp_result_t *result)
{
    if (!world || !desc) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_liquid_invalid();
    }
    /* A phantom liquid converts its backing body in place. */
    if (world_body_in_tile_build(world, desc->phantom_body)) {
        ivp_result_set(result, IVP_ERR_INVALID_STATE);
        return ivp_liquid_invalid();
    }
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);

    const bool uses_phantom = ivp_body_h_is_valid(desc->phantom_body);
    world_body_slot_t *phantom_slot = NULL;
    if (uses_phantom) {
        phantom_slot = world_get_body_slot(ws, desc->phantom_body);
        if (!phantom_slot) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_NOT_FOUND);
            return ivp_liquid_invalid();
        }
        if (phantom_slot->terrain_owned) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_INVALID_STATE);
            return ivp_liquid_invalid();
        }
    }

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

    const size_t failures_before = ivp_world_arena_failures(world->arena);
    ivp_set_active_t *target_core_set = NULL;
    bool new_phantom = false;
    if (uses_phantom) {
        ivp_controller_phantom_t *phantom = ivp_object_get_controller_phantom(phantom_slot->obj);
        new_phantom = (phantom == NULL);
        if (new_phantom) {
            ivp_template_phantom_t pt;
            ivp_template_phantom_init(&pt);
            pt.manage_intruding_cores = true;
            phantom = ivp_object_convert_to_phantom(phantom_slot->obj, &pt);
        }
        if (!phantom) {
            ivp_free(ra, rec, sizeof(*rec));
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result,
                           ivp_world_arena_failures(world->arena) != failures_before
                               ? IVP_ERR_OUT_OF_MEMORY
                               : IVP_ERR_INVALID_ARG);
            return ivp_liquid_invalid();
        }
        if (new_phantom && ivp_world_arena_failures(world->arena) != failures_before) {
            ivp_object_rollback_phantom_conversion(phantom_slot->obj);
            ivp_free(ra, rec, sizeof(*rec));
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_liquid_invalid();
        }
        target_core_set = ivp_controller_phantom_get_intruding_cores(phantom);
        if (!target_core_set) {
            if (new_phantom) {
                ivp_object_rollback_phantom_conversion(phantom_slot->obj);
            }
            ivp_free(ra, rec, sizeof(*rec));
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_INVALID_STATE);
            return ivp_liquid_invalid();
        }
    } else {
        ivp_set_active_init(&rec->core_set, ra, 16);
        if (!rec->core_set.set.hash.elems) {
            ivp_set_active_destroy(&rec->core_set);
            ivp_free(ra, rec, sizeof(*rec));
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_liquid_invalid();
        }
        target_core_set = &rec->core_set;
    }

    uint32_t slot = ws->liquid_free_head;
    ws->liquid_free_head = ws->liquids[slot].next_free;
    rec->slot = slot;
    rec->gen = ws->liquids[slot].gen;
    rec->alive = true;
    rec->uses_phantom = uses_phantom;
    rec->phantom_body = uses_phantom ? desc->phantom_body : ivp_body_invalid();

    ivp_liquid_surface_simple_init_plane(&rec->surface, &desc->surface_normal,
                                         desc->surface_height, desc->fluid_density);
    rec->surface.flow_velocity = desc->flow_velocity;

    ivp_buoyancy_state_t tmpl;
    ivp_buoyancy_init_plane(&tmpl, &desc->surface_normal,
                            desc->surface_height, desc->fluid_density);
    tmpl.flow_velocity = desc->flow_velocity;
    tmpl.linear_drag = desc->linear_drag;
    tmpl.friction_damp_factor = desc->friction_damp_factor;
    tmpl.angular_drag = desc->angular_drag;
    tmpl.torque_factor = desc->torque_factor;
    tmpl.viscosity_factor = desc->viscosity_factor;
    tmpl.viscosity_input_factor = desc->viscosity_input_factor;
    if (desc->buoyancy_eps > IVP_REAL(0.0)) {
        tmpl.buoyancy_eps = desc->buoyancy_eps;
    }
    tmpl.simulate_wing_behavior = desc->simulate_wing_behavior;
    ivp_buoyancy_set_liquid_surface(&tmpl, &rec->surface.base);

    rec->attacher = ivp_buoyancy_attacher_create(ws->env, &tmpl, target_core_set);
    if (!rec->attacher || ivp_world_arena_failures(world->arena) != failures_before) {
        const ivp_result_t cause =
            ivp_world_arena_failures(world->arena) != failures_before
                ? IVP_ERR_OUT_OF_MEMORY
                : IVP_ERR_INVALID_ARG;
        if (rec->attacher) {
            ivp_buoyancy_attacher_destroy(rec->attacher);
            rec->attacher = NULL;
        }
        if (!uses_phantom) {
            ivp_set_active_destroy(&rec->core_set);
        } else if (new_phantom) {
            ivp_object_rollback_phantom_conversion(phantom_slot->obj);
        }
        ivp_free(ra, rec, sizeof(*rec));
        ws->liquids[slot].next_free = ws->liquid_free_head;
        ws->liquid_free_head = slot;
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, cause);
        return ivp_liquid_invalid();
    }

    ivp_buoyancy_attacher_set_deleted_listener(
        rec->attacher, world_on_buoyancy_attacher_deleted,
        (void *)(uintptr_t)(slot + 1u));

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
        ivp_buoyancy_attacher_set_deleted_listener(rec->attacher, NULL, NULL);
        ivp_buoyancy_attacher_destroy(rec->attacher);
        rec->attacher = NULL;
    }
    if (!rec->uses_phantom) {
        ivp_set_active_destroy(&rec->core_set);
    }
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

bool ivp_world_liquid_is_alive(const ivp_world_t *world, ivp_liquid_h_t liquid)
{
    return world && world_get_liquid_rec(world_state_of(world), liquid) != NULL;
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
    if (rec->uses_phantom) {
        ivp_world_arena_tls_leave(scope);
        return IVP_ERR_INVALID_STATE;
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
    if (rec->uses_phantom) {
        ivp_world_arena_tls_leave(scope);
        return IVP_ERR_INVALID_STATE;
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

typedef struct world_no_reloc_list {
    ivp_no_reloc_span_t  inline_spans[64];
    ivp_no_reloc_span_t *spans;
    size_t               count;
    size_t               cap;
} world_no_reloc_list_t;

static void world_no_reloc_init(world_no_reloc_list_t *list)
{
    list->spans = list->inline_spans;
    list->count = 0u;
    list->cap = 64u;
}

static void world_no_reloc_destroy(world_no_reloc_list_t *list)
{
    if (list->spans && list->spans != list->inline_spans) {
        ivp_free(ivp_default_allocator(), list->spans,
                 list->cap * sizeof(ivp_no_reloc_span_t));
    }
    list->spans = list->inline_spans;
    list->count = 0u;
    list->cap = 64u;
}

static bool world_no_reloc_reserve(world_no_reloc_list_t *list, size_t needed, bool allow_alloc)
{
    if (needed <= list->cap) return true;
    if (!allow_alloc) return false;
    size_t new_cap = list->cap ? list->cap : 64u;
    while (new_cap < needed) new_cap *= 2u;
    const ivp_allocator_t *host = ivp_default_allocator();
    ivp_no_reloc_span_t *arr = (ivp_no_reloc_span_t *)ivp_alloc(
        host, new_cap * sizeof(ivp_no_reloc_span_t));
    if (!arr) return false;
    if (list->count > 0u) {
        memcpy(arr, list->spans, list->count * sizeof(ivp_no_reloc_span_t));
    }
    if (list->spans && list->spans != list->inline_spans) {
        ivp_free(host, list->spans, list->cap * sizeof(ivp_no_reloc_span_t));
    }
    list->spans = arr;
    list->cap = new_cap;
    return true;
}

static bool world_no_reloc_push(world_no_reloc_list_t *list, size_t start, size_t end, bool allow_alloc)
{
    if (end <= start) return true;
    if (!world_no_reloc_reserve(list, list->count + 1u, allow_alloc)) return false;
    list->spans[list->count].start = start;
    list->spans[list->count].end = end;
    list->count++;
    return true;
}

static void world_no_reloc_sort(ivp_no_reloc_span_t *spans, size_t count)
{
    for (size_t i = 1u; i < count; ++i) {
        ivp_no_reloc_span_t key = spans[i];
        size_t j = i;
        while (j > 0u && spans[j - 1u].start > key.start) {
            spans[j] = spans[j - 1u];
            j--;
        }
        spans[j] = key;
    }
}

static bool world_collect_no_reloc_spans(const ivp_world_t *world,
                                         const world_state_t *ws,
                                         world_no_reloc_list_t *list,
                                         bool allow_alloc)
{
    const uintptr_t base_u = (uintptr_t)ivp_world_arena_base(world->arena);
    const size_t used = ivp_world_arena_used(world->arena);
    (void)used;
    if (ws->body_client_ids && ws->body_cap > 0u) {
        size_t start = (size_t)((uintptr_t)ws->body_client_ids - base_u);
        if (!world_no_reloc_push(list, start, start + (size_t)ws->body_cap * sizeof(uint64_t), allow_alloc)) {
            return false;
        }
    }
    if (ws->events && ws->event_cap > 0u) {
        size_t start = (size_t)((uintptr_t)ws->events - base_u);
        if (!world_no_reloc_push(list, start, start + (size_t)ws->event_cap * sizeof(ivp_world_event_t), allow_alloc)) {
            return false;
        }
    }
#if IVP_ENABLE_TERRAIN
    if (ws->terrain_count > 0u && ws->terrains) {
        for (uint32_t i = 0u; i < ws->terrain_cap; ++i) {
            const world_terrain_record_t *rec = ws->terrains[i].rec;
            if (!rec || !rec->alive) continue;
            size_t needed = ivp_surman_mutable_tiles_collect_no_reloc_spans(
                &rec->surman, base_u, used, NULL, 0u);
            if (needed > 0u) {
                if (!world_no_reloc_reserve(list, list->count + needed, allow_alloc)) {
                    return false;
                }
                size_t added = ivp_surman_mutable_tiles_collect_no_reloc_spans(
                    &rec->surman, base_u, used, list->spans + list->count, list->cap - list->count);
                list->count += added;
            }
        }
    }
#endif
#if IVP_ENABLE_SOFTBODY
    if (ws->soft_client_ids && ws->soft_cap > 0u) {
        size_t start = (size_t)((uintptr_t)ws->soft_client_ids - base_u);
        if (!world_no_reloc_push(list, start, start + (size_t)ws->soft_cap * sizeof(uint64_t), allow_alloc)) {
            return false;
        }
    }
    if (ws->env && ws->env->pl && ws->env->pl->soft_system) {
        size_t needed = ivp_soft_system_collect_no_reloc_spans(
            ws->env, base_u, used, NULL, 0u);
        if (needed > 0u) {
            if (!world_no_reloc_reserve(list, list->count + needed, allow_alloc)) {
                return false;
            }
            size_t added = ivp_soft_system_collect_no_reloc_spans(
                ws->env, base_u, used, list->spans + list->count, list->cap - list->count);
            list->count += added;
        }
    }
#endif
#if IVP_ENABLE_CHARACTER
    if (ws->char_client_ids && ws->char_cap > 0u) {
        size_t start = (size_t)((uintptr_t)ws->char_client_ids - base_u);
        if (!world_no_reloc_push(list, start, start + (size_t)ws->char_cap * sizeof(uint64_t), allow_alloc)) {
            return false;
        }
    }
    if (ws->env && ws->env->pl && ws->env->pl->char_system) {
        size_t needed = ivp_char_system_collect_no_reloc_spans(
            ws->env, base_u, used, NULL, 0u);
        if (needed > 0u) {
            if (!world_no_reloc_reserve(list, list->count + needed, allow_alloc)) {
                return false;
            }
            size_t added = ivp_char_system_collect_no_reloc_spans(
                ws->env, base_u, used, list->spans + list->count, list->cap - list->count);
            list->count += added;
        }
    }
#endif
    world_no_reloc_sort(list->spans, list->count);
    return true;
}

static bool world_reserve_no_reloc_scratch(ivp_world_t *world, size_t needed)
{
    if (needed <= 64u || needed <= world->no_reloc_scratch_cap) return true;
    size_t new_cap = world->no_reloc_scratch_cap ? world->no_reloc_scratch_cap : 128u;
    while (new_cap < needed) new_cap *= 2u;
    const ivp_allocator_t *host = ivp_default_allocator();
    ivp_no_reloc_span_t *arr = (ivp_no_reloc_span_t *)ivp_realloc(
        host, world->no_reloc_scratch,
        world->no_reloc_scratch_cap * sizeof(*arr),
        new_cap * sizeof(*arr));
    if (!arr) return false;
    world->no_reloc_scratch = arr;
    world->no_reloc_scratch_cap = new_cap;
    return true;
}

#if IVP_ENABLE_TERRAIN || IVP_ENABLE_SOFTBODY || IVP_ENABLE_CHARACTER
static size_t world_count_no_reloc_spans(const ivp_world_t *world, const world_state_t *ws)
{
    const uintptr_t base_u = (uintptr_t)ivp_world_arena_base(world->arena);
    const size_t used = ivp_world_arena_used(world->arena);
    size_t total = 2u; /* body_client_ids + events */
#if IVP_ENABLE_TERRAIN
    if (ws->terrain_count > 0u && ws->terrains) {
        for (uint32_t i = 0u; i < ws->terrain_cap; ++i) {
            const world_terrain_record_t *rec = ws->terrains[i].rec;
            if (!rec || !rec->alive) continue;
            total += ivp_surman_mutable_tiles_collect_no_reloc_spans(
                &rec->surman, base_u, used, NULL, 0u);
        }
    }
#endif
#if IVP_ENABLE_SOFTBODY
    if (ws->soft_client_ids && ws->soft_cap > 0u) total += 1u;
    if (ws->env && ws->env->pl && ws->env->pl->soft_system) {
        total += ivp_soft_system_collect_no_reloc_spans(ws->env, base_u, used, NULL, 0u);
    }
#endif
#if IVP_ENABLE_CHARACTER
    if (ws->char_client_ids && ws->char_cap > 0u) total += 1u;
    if (ws->env && ws->env->pl && ws->env->pl->char_system) {
        total += ivp_char_system_collect_no_reloc_spans(ws->env, base_u, used, NULL, 0u);
    }
#endif
    return total;
}
#endif

#if IVP_ENABLE_SOFTBODY
/* The same for the meshes of soft bodies, of which there are few. */
static void world_release_unused_soft_meshes(ivp_world_t *world)
{
    const world_state_t *ws = world_state_of(world);
    if (!world_is_idle(world)) return;
    size_t kept = 0u;
    for (size_t i = 0u; i < world->retained_soft_mesh_count; ++i) {
        ivp_soft_mesh_t *mesh = world->retained_soft_meshes[i];
        bool used = false;
        for (uint32_t k = 0u; k < ws->soft_cap && !used; ++k) {
            used = ws->softs[k].alive && ws->softs[k].mesh == mesh;
        }
        if (used) world->retained_soft_meshes[kept++] = mesh;
        else ivp_soft_mesh_release(mesh);
    }
    world->retained_soft_mesh_count = kept;
}

static bool world_pin_soft_mesh(ivp_world_t *world, ivp_soft_mesh_t *mesh)
{
    if (!mesh) return true;
    for (size_t i = 0; i < world->retained_soft_mesh_count; ++i) {
        if (world->retained_soft_meshes[i] == mesh) return true;
    }
    const bool full = world->retained_soft_mesh_count == world->retained_soft_mesh_cap;
    if (full) world_release_unused_soft_meshes(world);
    if (full && world->retained_soft_mesh_count >=
                    world->retained_soft_mesh_cap - world->retained_soft_mesh_cap / 2u) {
        size_t new_cap = world->retained_soft_mesh_cap ? world->retained_soft_mesh_cap * 2u : 8u;
        const ivp_allocator_t *host = ivp_default_allocator();
        ivp_soft_mesh_t **arr = (ivp_soft_mesh_t **)ivp_realloc(
            host, world->retained_soft_meshes,
            world->retained_soft_mesh_cap * sizeof(*arr),
            new_cap * sizeof(*arr));
        if (!arr) return false;
        world->retained_soft_meshes = arr;
        world->retained_soft_mesh_cap = new_cap;
    }
    world->retained_soft_meshes[world->retained_soft_mesh_count++] = ivp_soft_mesh_retain(mesh);
    return true;
}

static bool world_reserve_soft_meshes(ivp_world_t *world, size_t needed)
{
    if (needed <= world->retained_soft_mesh_cap) return true;
    size_t new_cap = world->retained_soft_mesh_cap ? world->retained_soft_mesh_cap : 8u;
    while (new_cap < needed) new_cap *= 2u;
    const ivp_allocator_t *host = ivp_default_allocator();
    ivp_soft_mesh_t **arr = (ivp_soft_mesh_t **)ivp_realloc(
        host, world->retained_soft_meshes,
        world->retained_soft_mesh_cap * sizeof(*arr),
        new_cap * sizeof(*arr));
    if (!arr) return false;
    world->retained_soft_meshes = arr;
    world->retained_soft_mesh_cap = new_cap;
    return true;
}
#endif

ivp_world_snapshot_t *ivp_world_capture_with_parent(ivp_world_t *world,
                                                    const ivp_world_snapshot_t *parent,
                                                    ivp_result_t *result)
{
    if (!world) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return NULL;
    }

    world_state_t *ws = world_state_of(world);
    if (ws->clear_scratch_arenas && ws->env && ws->env->pl) {
        world_clear_idle_arena(&ws->env->pl->sim_unit_mem);
        world_clear_idle_arena(&ws->env->pl->short_term_mem);
#if IVP_ENABLE_SOFTBODY
        ivp_soft_system_clear_idle_arenas(ws->env);
#endif
    }

    ivp_world_snapshot_t *snap =
        (ivp_world_snapshot_t *)ivp_host_aligned64_alloc(sizeof(*snap));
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
            ivp_host_aligned64_free(snap, sizeof(*snap));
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
                ivp_host_aligned64_free(snap, sizeof(*snap));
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

#if IVP_ENABLE_TERRAIN
    if (ws->terrain_count > 0u && ws->terrains) {
        size_t max_tiles = 0u;
        for (uint32_t i = 0u; i < ws->terrain_cap; ++i) {
            const world_terrain_record_t *rec = ws->terrains[i].rec;
            if (rec && rec->alive) max_tiles += rec->surman.populated_tiles;
        }
        if (max_tiles > 0u) {
            ivp_terrain_tile_asset_t **tmp = (ivp_terrain_tile_asset_t **)ivp_alloc(
                host, max_tiles * sizeof(*tmp));
            if (!tmp) {
                ivp_world_snapshot_release(snap);
                ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
                return NULL;
            }
            size_t unique_tiles = 0u;
            for (uint32_t i = 0u; i < ws->terrain_cap; ++i) {
                const world_terrain_record_t *rec = ws->terrains[i].rec;
                if (!rec || !rec->alive || !rec->surman.tiles) continue;
                for (uint32_t t = 0u; t < rec->surman.tile_count; ++t) {
                    ivp_terrain_tile_asset_t *ta = rec->surman.tiles[t];
                    if (!ta) continue;
                    bool seen = false;
                    for (size_t k = 0u; k < unique_tiles; ++k) {
                        if (tmp[k] == ta) { seen = true; break; }
                    }
                    if (!seen && unique_tiles < max_tiles) tmp[unique_tiles++] = ta;
                }
            }
            if (unique_tiles > 0u) {
                snap->tile_assets = (ivp_terrain_tile_asset_t **)ivp_alloc(
                    host, unique_tiles * sizeof(*snap->tile_assets));
                if (!snap->tile_assets) {
                    ivp_free(host, tmp, max_tiles * sizeof(*tmp));
                    ivp_world_snapshot_release(snap);
                    ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
                    return NULL;
                }
                for (size_t k = 0u; k < unique_tiles; ++k) {
                    snap->tile_assets[k] = ivp_terrain_tile_retain(tmp[k]);
                }
                snap->tile_asset_count = unique_tiles;
            }
            ivp_free(host, tmp, max_tiles * sizeof(*tmp));
        }
    }
#endif

#if IVP_ENABLE_SOFTBODY
    if (ws->soft_count > 0u) {
        ivp_soft_mesh_t **tmp = (ivp_soft_mesh_t **)ivp_alloc(
            host, (size_t)ws->soft_count * sizeof(*tmp));
        if (!tmp) {
            ivp_world_snapshot_release(snap);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return NULL;
        }
        size_t unique_meshes = 0u;
        for (uint32_t i = 0u; i < ws->soft_cap; ++i) {
            ivp_soft_mesh_t *m = ws->softs[i].alive ? ws->softs[i].mesh : NULL;
            if (!m) continue;
            bool seen = false;
            for (size_t k = 0u; k < unique_meshes; ++k) {
                if (tmp[k] == m) { seen = true; break; }
            }
            if (!seen) tmp[unique_meshes++] = m;
        }
        if (unique_meshes > 0u) {
            snap->soft_meshes = (ivp_soft_mesh_t **)ivp_alloc(
                host, unique_meshes * sizeof(*snap->soft_meshes));
            if (!snap->soft_meshes) {
                ivp_free(host, tmp, (size_t)ws->soft_count * sizeof(*tmp));
                ivp_world_snapshot_release(snap);
                ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
                return NULL;
            }
            for (size_t k = 0u; k < unique_meshes; ++k) {
                snap->soft_meshes[k] = ivp_soft_mesh_retain(tmp[k]);
            }
            snap->soft_mesh_count = unique_meshes;
        }
        ivp_free(host, tmp, (size_t)ws->soft_count * sizeof(*tmp));
    }
#endif

    world_no_reloc_list_t nrl;
    world_no_reloc_init(&nrl);
    if (!world_collect_no_reloc_spans(world, ws, &nrl, true)) {
        world_no_reloc_destroy(&nrl);
        ivp_world_snapshot_release(snap);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }
    snap->no_reloc_span_count = nrl.count;
    if (!world_reserve_no_reloc_scratch(world, nrl.count + 8u)) {
        world_no_reloc_destroy(&nrl);
        ivp_world_snapshot_release(snap);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return NULL;
    }

    const ivp_world_image_t *parent_img =
        parent ? &parent->image
               : (world->last_snap ? &world->last_snap->image : NULL);
    /* Keep implicit roots flat so an empty or stale last capture cannot
       become the delta basis for an entire sector of explicit children. */
    const ivp_world_image_t *previous = parent && world->last_snap && parent != world->last_snap
        ? &world->last_snap->image : NULL;
    ivp_result_t cap_res = ivp_world_arena_capture_reusing(
        world->arena, parent != NULL, parent_img, previous, nrl.spans, nrl.count, &snap->image);
    world_no_reloc_destroy(&nrl);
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

ivp_world_snapshot_t *ivp_world_capture(ivp_world_t *world, ivp_result_t *result)
{
    return ivp_world_capture_with_parent(world, NULL, result);
}

ivp_result_t ivp_world_validate_snapshot(const ivp_world_t *world,
                                         const ivp_world_snapshot_t *snap)
{
    if (!world || !snap) return IVP_ERR_INVALID_ARG;
    return ivp_world_arena_validate_image(world->arena, &snap->image);
}

void ivp_world_discard_prepared(ivp_world_t *world)
{
    if (!world) return;
    ivp_world_snapshot_release(world->prepared);
    world->prepared = NULL;
}

size_t ivp_world_restore_workspace_bytes(const ivp_world_t *world)
{
    return world ? ivp_world_arena_scratch_bytes(world->arena) : 0u;
}

ivp_result_t ivp_world_prepare_restore(ivp_world_t *world,
                                       const ivp_world_snapshot_t *snap)
{
    if (!world || !snap) return IVP_ERR_INVALID_ARG;
    if (world->prepared == snap) return IVP_OK;
    ivp_world_discard_prepared(world);
    ivp_result_t prep = ivp_world_arena_prepare_snapshot(world->arena, &snap->image);
    if (prep != IVP_OK) return prep;
    if (!world_reserve_shapes(world, snap->shape_count)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }
#if IVP_ENABLE_TERRAIN
    if (!world_reserve_tile_assets(world, snap->tile_asset_count)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }
#endif
    if (!world_reserve_no_reloc_scratch(world, snap->no_reloc_span_count + 8u)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }
#if IVP_ENABLE_SOFTBODY
    if (!world_reserve_soft_meshes(world, snap->soft_mesh_count)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }
#endif
    world->prepared = ivp_world_snapshot_retain((ivp_world_snapshot_t *)(uintptr_t)snap);
    return IVP_OK;
}

bool ivp_world_matches_snapshot(const ivp_world_t *world,
                                const ivp_world_snapshot_t *snap)
{
    if (!world || !snap) return false;
    const world_state_t *ws = world_state_of(world);
    world_no_reloc_list_t nrl;
    world_no_reloc_init(&nrl);
    if (world->no_reloc_scratch && world->no_reloc_scratch_cap > nrl.cap) {
        nrl.spans = world->no_reloc_scratch;
        nrl.cap = world->no_reloc_scratch_cap;
    }
    /* Allocation-free guarantee (docs/WORLD_API.md): never heap-allocates here. */
    if (!world_collect_no_reloc_spans(world, ws, &nrl, false)) {
        return false;
    }
    return ivp_world_arena_matches(world->arena, &snap->image, nrl.spans, nrl.count);
}

ivp_result_t ivp_world_restore(ivp_world_t *world,
                               const ivp_world_snapshot_t *snap)
{
#if IVP_ENABLE_TERRAIN
    if (world && world->tile_build) return IVP_ERR_INVALID_STATE;
#endif
    ivp_result_t prep = ivp_world_prepare_restore(world, snap);
    if (prep != IVP_OK) return prep;

    ivp_world_arena_commit_snapshot(world->arena, &snap->image);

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

#if IVP_ENABLE_TERRAIN
    for (size_t i = 0; i < snap->tile_asset_count; ++i) {
        ivp_terrain_tile_retain(snap->tile_assets[i]);
    }
    for (size_t i = 0; i < world->retained_tile_asset_count; ++i) {
        ivp_terrain_tile_release(world->retained_tile_assets[i]);
    }
    for (size_t i = 0; i < snap->tile_asset_count; ++i) {
        world->retained_tile_assets[i] = snap->tile_assets[i];
    }
    world->retained_tile_asset_count = snap->tile_asset_count;
#endif

#if IVP_ENABLE_SOFTBODY
    for (size_t i = 0; i < snap->soft_mesh_count; ++i) {
        ivp_soft_mesh_retain(snap->soft_meshes[i]);
    }
    for (size_t i = 0; i < world->retained_soft_mesh_count; ++i) {
        ivp_soft_mesh_release(world->retained_soft_meshes[i]);
    }
    for (size_t i = 0; i < snap->soft_mesh_count; ++i) {
        world->retained_soft_meshes[i] = snap->soft_meshes[i];
    }
    world->retained_soft_mesh_count = snap->soft_mesh_count;
#endif

    ivp_world_snapshot_t *old_last = world->last_snap;
    world->last_snap = world->prepared;
    world->prepared = NULL;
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
#if IVP_ENABLE_TERRAIN
        if (snap->tile_assets) {
            for (size_t i = 0; i < snap->tile_asset_count; ++i) {
                ivp_terrain_tile_release(snap->tile_assets[i]);
            }
            ivp_free(ivp_default_allocator(), snap->tile_assets,
                     snap->tile_asset_count * sizeof(*snap->tile_assets));
        }
#endif
#if IVP_ENABLE_SOFTBODY
        if (snap->soft_meshes) {
            for (size_t i = 0; i < snap->soft_mesh_count; ++i) {
                ivp_soft_mesh_release(snap->soft_meshes[i]);
            }
            ivp_free(ivp_default_allocator(), snap->soft_meshes,
                     snap->soft_mesh_count * sizeof(*snap->soft_meshes));
        }
#endif
        ivp_host_aligned64_free(snap, sizeof(*snap));
    }
}

void ivp_world_snapshot_get_stats(const ivp_world_snapshot_t *snap,
                                  ivp_world_snapshot_stats_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!snap) return;
    const size_t unique_pages = snap->image.page_count - snap->image.shared_pages;
    out->used_bytes = snap->image.used_bytes;
    out->page_size = IVP_COW_PAGE_SIZE;
    out->total_pages = snap->image.page_count;
    out->shared_pages = snap->image.shared_pages;
    out->unique_bytes = snap->image.unique_bytes;
    out->snapshot_own_bytes = sizeof(struct ivp_world_snapshot) +
                              snap->image.page_count * sizeof(ivp_cow_page_t *) +
                              snap->shape_count * sizeof(ivp_shape_t *) +
#if IVP_ENABLE_TERRAIN
                              snap->tile_asset_count * sizeof(ivp_terrain_tile_asset_t *) +
#endif
#if IVP_ENABLE_SOFTBODY
                              snap->soft_mesh_count * sizeof(ivp_soft_mesh_t *) +
#endif
                              unique_pages * ivp_cow_page_bytes(0u) + snap->image.unique_bytes;
    out->retained_shapes = snap->shape_count
#if IVP_ENABLE_SOFTBODY
                           + snap->soft_mesh_count
#endif
                           ;
#if IVP_ENABLE_TERRAIN
    out->retained_tile_assets = snap->tile_asset_count;
#endif
    out->psi_count = snap->psi_count;
    out->time = snap->time;
}

#if IVP_ENABLE_SOFTBODY
/* ── Zero-raw-pointer Soft Bodies on ivp_world_t ────────────────────────── */

static void world_free_soft_anchor_slot(world_state_t *ws, uint32_t a)
{
    world_soft_anchor_slot_t *as = &ws->soft_anchors[a];
    as->alive = 0u;
    as->rigid_body = ivp_body_invalid();
    as->gen++;
    if (as->gen == 0u) as->gen = 1u;
    as->next_free = ws->soft_anchor_free_head;
    ws->soft_anchor_free_head = a;
    if (ws->soft_anchor_count > 0u) ws->soft_anchor_count--;
}

static void world_on_soft_event(ivp_environment_t *env, const ivp_soft_event_t *sev)
{
    (void)env;
    ivp_world_t *world = (ivp_world_t *)ivp_world_arena_tls_world();
    if (!world || !sev) return;
    world_state_t *ws = world_state_of(world);
    if (!ws || !ws->softs) return;

    /* Always recycle broken anchor slots with gen++ even when listen_events is false! */
    ivp_soft_anchor_h_t broken_anc_h = ivp_soft_anchor_invalid();
    if (sev->kind == IVP_SOFT_EV_ANCHOR_BROKEN) {
        for (uint32_t a = 0u; a < ws->soft_anchor_cap; ++a) {
            if (ws->soft_anchors[a].alive &&
                ws->soft_anchors[a].env_handle.slot == sev->anchor_handle.slot &&
                ws->soft_anchors[a].env_handle.generation == sev->anchor_handle.generation) {
                broken_anc_h.slot = a;
                broken_anc_h.gen = ws->soft_anchors[a].gen;
                world_free_soft_anchor_slot(ws, a);
                break;
            }
        }
    }

    /* Map internal softbody handle to world soft_h_t */
    uint32_t w_slot = UINT32_MAX;
    for (uint32_t i = 0u; i < ws->soft_cap; ++i) {
        if (ws->softs[i].alive &&
            ws->softs[i].env_handle.slot == sev->soft_handle.slot &&
            ws->softs[i].env_handle.generation == sev->soft_handle.generation) {
            w_slot = i;
            break;
        }
    }
    if (w_slot == UINT32_MAX || !ws->softs[w_slot].listen_events) return;

    ivp_world_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.soft.slot = w_slot;
    ev.soft.gen = ws->softs[w_slot].gen;
    ev.body_b = ivp_body_invalid();
    ev.soft_anchor = broken_anc_h;
    ev.client_id_a = ws->soft_client_ids[w_slot];
    ev.flags = IVP_WORLD_EVENT_FLAG_LISTEN_A;
    ev.soft_element_index = sev->element_index;
    ev.contact_point_ws = sev->point_ws;
    ev.contact_normal_ws = sev->normal_ws;
    ev.speed_or_force = sev->stress_or_force;

    if (sev->kind == IVP_SOFT_EV_TORN) {
        ev.kind = IVP_WORLD_EVENT_SOFT_TORN;
        world_push_event(ws, &ev);
    } else if (sev->kind == IVP_SOFT_EV_ANCHOR_BROKEN) {
        ev.kind = IVP_WORLD_EVENT_SOFT_ANCHOR_BROKEN;
        if (sev->rigid_obj) {
            uint32_t bslot = 0u;
            if (world_slot_from_obj(ws, sev->rigid_obj, &bslot)) {
                ev.body_b.slot = bslot;
                ev.body_b.gen = ws->bodies[bslot].gen;
                ev.client_id_b = ws->body_client_ids[bslot];
            }
        }
        world_push_event(ws, &ev);
    }
}

static bool world_grow_softs(world_state_t *ws, uint32_t new_cap)
{
    if (new_cap <= ws->soft_cap ||
        !world_mul_fits((size_t)new_cap, sizeof(world_soft_slot_t)) ||
        !world_mul_fits((size_t)new_cap, sizeof(uint64_t))) {
        return false;
    }
    const ivp_allocator_t *ra = ivp_world_global_allocator();
    world_soft_slot_t *next_slots = (world_soft_slot_t *)ivp_alloc(
        ra, (size_t)new_cap * sizeof(*next_slots));
    if (!next_slots) return false;
    uint64_t *next_cids = (uint64_t *)ivp_alloc(
        ra, (size_t)new_cap * sizeof(*next_cids));
    if (!next_cids) {
        ivp_free(ra, next_slots, (size_t)new_cap * sizeof(*next_slots));
        return false;
    }
    memset(next_slots, 0, (size_t)new_cap * sizeof(*next_slots));
    memset(next_cids, 0, (size_t)new_cap * sizeof(*next_cids));
    if (ws->softs && ws->soft_cap > 0u) {
        memcpy(next_slots, ws->softs, (size_t)ws->soft_cap * sizeof(*next_slots));
        memcpy(next_cids, ws->soft_client_ids, (size_t)ws->soft_cap * sizeof(*next_cids));
        ivp_free(ra, ws->softs, (size_t)ws->soft_cap * sizeof(*ws->softs));
        ivp_free(ra, ws->soft_client_ids, (size_t)ws->soft_cap * sizeof(*ws->soft_client_ids));
    }
    for (uint32_t i = ws->soft_cap; i < new_cap; ++i) {
        next_slots[i].gen = 1u;
        next_slots[i].next_free = (i + 1u < new_cap) ? (i + 1u) : ws->soft_free_head;
    }
    ws->soft_free_head = ws->soft_cap;
    ws->softs = next_slots;
    ws->soft_client_ids = next_cids;
    ws->soft_cap = new_cap;
    return true;
}

static bool world_grow_soft_anchors(world_state_t *ws, uint32_t new_cap)
{
    if (new_cap <= ws->soft_anchor_cap ||
        !world_mul_fits((size_t)new_cap, sizeof(world_soft_anchor_slot_t))) {
        return false;
    }
    const ivp_allocator_t *ra = ivp_world_global_allocator();
    world_soft_anchor_slot_t *next_slots = (world_soft_anchor_slot_t *)ivp_alloc(
        ra, (size_t)new_cap * sizeof(*next_slots));
    if (!next_slots) return false;
    memset(next_slots, 0, (size_t)new_cap * sizeof(*next_slots));
    if (ws->soft_anchors && ws->soft_anchor_cap > 0u) {
        memcpy(next_slots, ws->soft_anchors, (size_t)ws->soft_anchor_cap * sizeof(*next_slots));
        ivp_free(ra, ws->soft_anchors, (size_t)ws->soft_anchor_cap * sizeof(*ws->soft_anchors));
    }
    for (uint32_t i = ws->soft_anchor_cap; i < new_cap; ++i) {
        next_slots[i].gen = 1u;
        next_slots[i].next_free = (i + 1u < new_cap) ? (i + 1u) : ws->soft_anchor_free_head;
    }
    ws->soft_anchor_free_head = ws->soft_anchor_cap;
    ws->soft_anchors = next_slots;
    ws->soft_anchor_cap = new_cap;
    return true;
}

static world_soft_slot_t *world_get_soft_slot(const world_state_t *ws, ivp_soft_h_t h)
{
    if (!ws || !ws->softs || !ivp_soft_h_is_valid(h) || h.slot >= ws->soft_cap) return NULL;
    world_soft_slot_t *s = &ws->softs[h.slot];
    if (!s->alive || s->gen != h.gen) return NULL;
    return s;
}

void ivp_world_soft_desc_init(ivp_world_soft_desc_t *desc)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    ivp_transform_identity(&desc->world_from_mesh);
    ivp_soft_material_init(&desc->material);
    desc->layer_mask = 0xFFFFFFFFu;
    desc->substeps_per_psi = IVP_SOFT_DEFAULT_SUBSTEPS;
    desc->self_collision = true;
    desc->two_way_rigid = true;
    desc->listen_events = true;
}

ivp_soft_h_t ivp_world_create_softbody(ivp_world_t *world,
                                       const ivp_world_soft_desc_t *desc,
                                       ivp_result_t *result)
{
    if (!world || !desc || !desc->mesh) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_soft_invalid();
    }
    if (!world_pin_soft_mesh(world, desc->mesh)) {
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_soft_invalid();
    }

    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);

    if (ws->soft_free_head == UINT32_MAX) {
        uint32_t next_cap = ws->soft_cap ? ws->soft_cap * 2u : 8u;
        if (!world_grow_softs(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_soft_invalid();
        }
    }

    ivp_softbody_desc_t sdesc;
    ivp_softbody_desc_init(&sdesc);
    sdesc.mesh = desc->mesh;
    sdesc.world_from_mesh = desc->world_from_mesh;
    sdesc.material = desc->material;
    sdesc.collision_group = desc->collision_group;
    sdesc.layer_mask = desc->layer_mask;
    sdesc.substeps_per_psi = desc->substeps_per_psi;
    sdesc.self_collision = desc->self_collision;
    sdesc.two_way_rigid = desc->two_way_rigid;

    ivp_soft_system_set_external_mesh_pinning(ws->env, true);
    ivp_softbody_handle_t env_h = ivp_softbody_handle_invalid();
    ivp_result_t res = ivp_softbody_create(ws->env, &sdesc, &env_h);
    if (res != IVP_OK) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, res);
        return ivp_soft_invalid();
    }
    ivp_soft_system_set_event_sink(ws->env, world_on_soft_event);
    if (!world_reserve_no_reloc_scratch(world, world_count_no_reloc_spans(world, ws) + 64u)) {
        (void)ivp_softbody_destroy(ws->env, env_h);
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_soft_invalid();
    }

    uint32_t slot = ws->soft_free_head;
    ws->soft_free_head = ws->softs[slot].next_free;
    world_soft_slot_t *ss = &ws->softs[slot];
    ss->env_handle = env_h;
    ss->mesh = desc->mesh;
    ss->alive = 1u;
    ss->listen_events = desc->listen_events ? 1u : 0u;
    ws->soft_client_ids[slot] = desc->client_id;
    ws->soft_count++;

    ivp_soft_h_t out;
    out.slot = slot;
    out.gen = ss->gen;
    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return out;
}

ivp_result_t ivp_world_destroy_softbody(ivp_world_t *world, ivp_soft_h_t soft)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_soft_slot_t *ss = world_get_soft_slot(ws, soft);
    if (!ss) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }

    (void)ivp_softbody_destroy(ws->env, ss->env_handle);
    for (uint32_t a = 0u; a < ws->soft_anchor_cap; ++a) {
        if (ws->soft_anchors[a].alive &&
            ws->soft_anchors[a].soft_slot == soft.slot &&
            ws->soft_anchors[a].soft_gen == soft.gen) {
            world_free_soft_anchor_slot(ws, a);
        }
    }

    ss->alive = 0u;
    ss->mesh = NULL;
    ss->gen++;
    if (ss->gen == 0u) ss->gen = 1u;
    ss->next_free = ws->soft_free_head;
    ws->soft_free_head = soft.slot;
    ws->soft_client_ids[soft.slot] = 0u;
    if (ws->soft_count > 0u) ws->soft_count--;

    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

bool ivp_world_softbody_is_alive(const ivp_world_t *world, ivp_soft_h_t soft)
{
    if (!world) return false;
    return world_get_soft_slot(world_state_of(world), soft) != NULL;
}

size_t ivp_world_softbody_count(const ivp_world_t *world)
{
    return world ? (size_t)world_state_of(world)->soft_count : 0u;
}

ivp_soft_anchor_h_t ivp_world_attach_soft_node(ivp_world_t *world,
                                               ivp_soft_h_t soft,
                                               uint32_t node_index,
                                               ivp_body_h_t rigid_body,
                                               const ivp_vec3r_t *anchor_ws,
                                               ivp_real_t compliance,
                                               ivp_real_t break_force,
                                               ivp_result_t *result)
{
    if (!world) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_soft_anchor_invalid();
    }
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_soft_slot_t *ss = world_get_soft_slot(ws, soft);
    if (!ss) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_NOT_FOUND);
        return ivp_soft_anchor_invalid();
    }

    ivp_object_t *rigid_obj = NULL;
    if (ivp_body_h_is_valid(rigid_body)) {
        world_body_slot_t *bs = world_get_body_slot(ws, rigid_body);
        if (!bs) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_NOT_FOUND);
            return ivp_soft_anchor_invalid();
        }
        rigid_obj = bs->obj;
    }

    if (ws->soft_anchor_free_head == UINT32_MAX) {
        uint32_t next_cap = ws->soft_anchor_cap ? ws->soft_anchor_cap * 2u : 16u;
        if (!world_grow_soft_anchors(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_soft_anchor_invalid();
        }
    }

    ivp_soft_anchor_handle_t env_anc = ivp_soft_anchor_handle_invalid();
    ivp_result_t res = ivp_softbody_attach_node_to_object(
        ws->env, ss->env_handle, node_index, rigid_obj, anchor_ws,
        compliance, break_force, &env_anc);
    if (res != IVP_OK) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, res);
        return ivp_soft_anchor_invalid();
    }

    uint32_t slot = ws->soft_anchor_free_head;
    ws->soft_anchor_free_head = ws->soft_anchors[slot].next_free;
    world_soft_anchor_slot_t *as = &ws->soft_anchors[slot];
    as->env_handle = env_anc;
    as->soft_slot = soft.slot;
    as->soft_gen = soft.gen;
    as->rigid_body = rigid_body;
    as->alive = 1u;
    ws->soft_anchor_count++;

    ivp_soft_anchor_h_t out;
    out.slot = slot;
    out.gen = as->gen;
    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return out;
}

ivp_result_t ivp_world_detach_soft_anchor(ivp_world_t *world,
                                          ivp_soft_anchor_h_t anchor)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    if (!ivp_soft_anchor_h_is_valid(anchor)) return IVP_NOT_FOUND;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    if (!ws->soft_anchors || anchor.slot >= ws->soft_anchor_cap) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    world_soft_anchor_slot_t *as = &ws->soft_anchors[anchor.slot];
    if (!as->alive || as->gen != anchor.gen) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }
    (void)ivp_softbody_detach_anchor(ws->env, as->env_handle);
    world_free_soft_anchor_slot(ws, anchor.slot);
    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

bool ivp_world_soft_anchor_is_alive(const ivp_world_t *world,
                                    ivp_soft_anchor_h_t anchor)
{
    if (!world || !ivp_soft_anchor_h_is_valid(anchor)) return false;
    const world_state_t *ws = world_state_of(world);
    if (!ws->soft_anchors || anchor.slot >= ws->soft_anchor_cap) return false;
    const world_soft_anchor_slot_t *as = &ws->soft_anchors[anchor.slot];
    if (!as->alive || as->gen != anchor.gen) return false;
    return ivp_softbody_anchor_is_alive(ws->env, as->env_handle);
}

ivp_result_t ivp_world_softbody_set_wind(ivp_world_t *world,
                                         ivp_soft_h_t soft,
                                         const ivp_vec3r_t *wind_velocity_ws,
                                         ivp_real_t drag_coeff,
                                         ivp_real_t lift_coeff)
{
    if (!world || !wind_velocity_ws) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_soft_slot_t *ss = world_get_soft_slot(ws, soft);
    ivp_result_t res = ss ? ivp_softbody_set_wind(ws->env, ss->env_handle,
                                                  wind_velocity_ws, drag_coeff, lift_coeff)
                          : IVP_NOT_FOUND;
    ivp_world_arena_tls_leave(scope);
    return res;
}

void ivp_world_softbody_apply_explosion(ivp_world_t *world,
                                        const ivp_vec3r_t *center_ws,
                                        ivp_real_t radius,
                                        ivp_real_t peak_pressure_pa)
{
    if (!world) return;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    ivp_softbody_apply_explosion(world_state_of(world)->env, center_ws, radius, peak_pressure_pa);
    ivp_world_arena_tls_leave(scope);
}

ivp_result_t ivp_world_softbody_add_node_impulse(ivp_world_t *world,
                                                 ivp_soft_h_t soft,
                                                 uint32_t node_index,
                                                 const ivp_vec3r_t *impulse_ws)
{
    if (!world || !impulse_ws) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_soft_slot_t *ss = world_get_soft_slot(ws, soft);
    ivp_result_t res = ss ? ivp_softbody_add_node_impulse(ws->env, ss->env_handle,
                                                          node_index, impulse_ws)
                          : IVP_NOT_FOUND;
    ivp_world_arena_tls_leave(scope);
    return res;
}

ivp_result_t ivp_world_softbody_get_stats(const ivp_world_t *world,
                                          ivp_soft_h_t soft,
                                          ivp_softbody_stats_t *out_stats)
{
    if (!world || !out_stats) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    const world_soft_slot_t *ss = world_get_soft_slot(ws, soft);
    if (!ss) return IVP_NOT_FOUND;
    return ivp_softbody_get_stats(ws->env, ss->env_handle, out_stats);
}

ivp_result_t ivp_world_softbody_get_render_view_at(ivp_world_t *world,
                                                   ivp_soft_h_t soft,
                                                   ivp_time_t at_time,
                                                   ivp_softbody_render_view_t *out_view)
{
    if (!world || !out_view) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_soft_slot_t *ss = world_get_soft_slot(ws, soft);
    ivp_result_t res = ss ? ivp_softbody_get_render_view_at(ws->env, ss->env_handle,
                                                            at_time, out_view)
                          : IVP_NOT_FOUND;
    ivp_world_arena_tls_leave(scope);
    return res;
}

bool ivp_world_softbody_raycast_at(ivp_world_t *world,
                                   ivp_time_t at_time,
                                   const ivp_vec3r_t *start_ws,
                                   const ivp_vec3r_t *dir_unit_ws,
                                   ivp_real_t max_length,
                                   uint32_t layer_mask,
                                   ivp_soft_h_t *out_soft,
                                   ivp_soft_ray_hit_t *out_hit)
{
    if (out_soft) *out_soft = ivp_soft_invalid();
    if (!world) return false;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    ivp_soft_ray_hit_t hit;
    bool ok = ivp_softbody_raycast_at(ws->env, at_time, start_ws, dir_unit_ws,
                                      max_length, layer_mask, &hit);
    if (ok) {
        if (out_hit) *out_hit = hit;
        if (out_soft) {
            for (uint32_t i = 0u; i < ws->soft_cap; ++i) {
                if (ws->softs[i].alive &&
                    ws->softs[i].env_handle.slot == hit.handle.slot &&
                    ws->softs[i].env_handle.generation == hit.handle.generation) {
                    out_soft->slot = i;
                    out_soft->gen = ws->softs[i].gen;
                    break;
                }
            }
        }
    }
    ivp_world_arena_tls_leave(scope);
    return ok;
}
#endif

static void *world_scratch_acquire(void *stack_buf,
                                   size_t stack_cap,
                                   size_t count,
                                   size_t elem_size,
                                   bool *out_heap)
{
    *out_heap = false;
    if (count <= stack_cap) return stack_buf;
    if (elem_size == 0u || count > SIZE_MAX / elem_size) return NULL;
    void *ptr = ivp_alloc(ivp_default_allocator(), count * elem_size);
    if (ptr) *out_heap = true;
    return ptr;
}

static void world_scratch_release(void *ptr, size_t count, size_t elem_size, bool heap)
{
    if (heap && ptr) {
        ivp_free(ivp_default_allocator(), ptr, count * elem_size);
    }
}

#if IVP_ENABLE_TERRAIN
/* ── Mutable tiled terrain on ivp_world_t ───────────────────────────────── */

static bool world_grow_terrains(world_state_t *ws, uint32_t new_cap)
{
    if (new_cap <= ws->terrain_cap ||
        !world_mul_fits((size_t)new_cap, sizeof(world_terrain_slot_t))) {
        return false;
    }
    const ivp_allocator_t *ra = ivp_world_global_allocator();
    world_terrain_slot_t *next = (world_terrain_slot_t *)ivp_alloc(
        ra, (size_t)new_cap * sizeof(*next));
    if (!next) return false;
    memset(next, 0, (size_t)new_cap * sizeof(*next));
    if (ws->terrains && ws->terrain_cap > 0u) {
        memcpy(next, ws->terrains, (size_t)ws->terrain_cap * sizeof(*next));
        ivp_free(ra, ws->terrains, (size_t)ws->terrain_cap * sizeof(*ws->terrains));
    }
    for (uint32_t i = ws->terrain_cap; i < new_cap; ++i) {
        next[i].gen = 1u;
        next[i].next_free = (i + 1u < new_cap) ? (i + 1u) : ws->terrain_free_head;
    }
    ws->terrain_free_head = ws->terrain_cap;
    ws->terrains = next;
    ws->terrain_cap = new_cap;
    return true;
}

static void world_aabb_ws_to_os(const ivp_transform_r_t *pose,
                                const double min_ws[3],
                                const double max_ws[3],
                                double out_min_os[3],
                                double out_max_os[3])
{
    out_min_os[0] = out_min_os[1] = out_min_os[2] = DBL_MAX;
    out_max_os[0] = out_max_os[1] = out_max_os[2] = -DBL_MAX;
    for (int mask = 0; mask < 8; ++mask) {
        ivp_vec3r_t p_ws = ivp_vec3r(
            (ivp_real_t)((mask & 1) ? max_ws[0] : min_ws[0]),
            (ivp_real_t)((mask & 2) ? max_ws[1] : min_ws[1]),
            (ivp_real_t)((mask & 4) ? max_ws[2] : min_ws[2]));
        ivp_vec3r_t p_os;
        ivp_transform_inv_point(&p_os, pose, &p_ws);
        for (int k = 0; k < 3; ++k) {
            const double v = (double)p_os.k[k];
            if (v < out_min_os[k]) out_min_os[k] = v;
            if (v > out_max_os[k]) out_max_os[k] = v;
        }
    }
}

/* Test each oriented tile after inverse-transforming the query for broadphase. */
static bool world_tile_intersects_region(const ivp_transform_r_t *pose,
                                         const float lo[3], const float hi[3],
                                         const double min_ws[3], const double max_ws[3])
{
    const ivp_dirty_tile_box_t box = {
        { (double)lo[0], (double)lo[1], (double)lo[2] },
        { (double)hi[0], (double)hi[1], (double)hi[2] }
    };
    return ivp_region_tile_overlaps_aabb(pose, &box, min_ws, max_ws);
}

static bool world_terrain_is_building(const ivp_world_t *world, ivp_terrain_h_t terrain)
{
    const world_terrain_record_t *rec = world_get_terrain_rec(world_state_of(world), terrain);
    for (const world_tile_build_t *b = world->tile_build; b; b = b->parent) {
        if (b->terrain == rec) return true;
    }
    return false;
}

typedef struct world_dirty_tiles_ctx {
    ivp_terrain_tile_asset_t *const *tiles;
    size_t                           count;
} world_dirty_tiles_ctx_t;

static bool world_terrain_edge_in_old_tiles(const ivp_compact_edge_t *edge, void *opaque)
{
    const world_dirty_tiles_ctx_t *ctx = (const world_dirty_tiles_ctx_t *)opaque;
    if (!ctx || !edge) return false;
    for (size_t i = 0u; i < ctx->count; ++i) {
        if (ctx->tiles[i] && ivp_terrain_tile_owns_edge(ctx->tiles[i], edge)) {
            return true;
        }
    }
    return false;
}

static void world_prune_unreferenced_tile_assets(ivp_world_t *world, const world_state_t *ws)
{
    size_t i = 0u;
    while (i < world->retained_tile_asset_count) {
        ivp_terrain_tile_asset_t *ta = world->retained_tile_assets[i];
        bool used = false;
        for (uint32_t ti = 0u; ti < ws->terrain_cap && !used; ++ti) {
            const world_terrain_record_t *rec = ws->terrains[ti].rec;
            if (!rec || !rec->alive || !rec->surman.tiles) continue;
            for (uint32_t k = 0u; k < rec->surman.tile_count; ++k) {
                if (rec->surman.tiles[k] == ta) {
                    used = true;
                    break;
                }
            }
        }
        if (!used) {
            world->retained_tile_assets[i] =
                world->retained_tile_assets[world->retained_tile_asset_count - 1u];
            world->retained_tile_asset_count--;
            ivp_terrain_tile_release(ta);
        } else {
            ++i;
        }
    }
}

void ivp_terrain_desc_init(ivp_terrain_desc_t *desc)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    desc->tiles_x = 1u;
    desc->tiles_y = 1u;
    desc->tiles_z = 1u;
    desc->tile_size[0] = 16.0f;
    desc->tile_size[1] = 16.0f;
    desc->tile_size[2] = 16.0f;
    desc->orientation = ivp_quatr_identity();
    desc->material = ivp_material_default();
    desc->layer_mask = 0xFFFFFFFFu;
    desc->listen_collisions = true;
}

ivp_terrain_h_t ivp_world_create_terrain(ivp_world_t *world,
                                         const ivp_terrain_desc_t *desc,
                                         ivp_result_t *result)
{
    if (!world || !desc || desc->tiles_x == 0u || desc->tiles_y == 0u || desc->tiles_z == 0u ||
        !(desc->tile_size[0] > 0.0f) || !(desc->tile_size[1] > 0.0f) || !(desc->tile_size[2] > 0.0f)) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_terrain_invalid();
    }

    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    const ivp_allocator_t *ra = ivp_world_global_allocator();

    if (ws->terrain_free_head == UINT32_MAX) {
        uint32_t next_cap = ws->terrain_cap ? ws->terrain_cap * 2u : 4u;
        if (!world_grow_terrains(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_terrain_invalid();
        }
    }
    if (ws->body_free_head == UINT32_MAX) {
        uint32_t next_cap = ws->body_cap ? ws->body_cap * 2u : 64u;
        if (!world_grow_bodies(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_terrain_invalid();
        }
    }

    world_terrain_record_t *rec = (world_terrain_record_t *)ivp_alloc(ra, sizeof(*rec));
    if (!rec) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_terrain_invalid();
    }
    memset(rec, 0, sizeof(*rec));

    ivp_surman_mutable_tiles_desc_t sdesc;
    ivp_surman_mutable_tiles_desc_init(&sdesc);
    sdesc.tiles_x = desc->tiles_x;
    sdesc.tiles_y = desc->tiles_y;
    sdesc.tiles_z = desc->tiles_z;
    for (int k = 0; k < 3; ++k) {
        sdesc.origin_os[k] = desc->origin_os[k];
        sdesc.tile_size[k] = desc->tile_size[k];
    }

    ivp_result_t sres = ivp_surman_mutable_tiles_init(&rec->surman, &sdesc, ra);
    if (sres != IVP_OK) {
        ivp_free(ra, rec, sizeof(*rec));
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, sres);
        return ivp_terrain_invalid();
    }
    ivp_surman_mutable_tiles_set_external_pinning(&rec->surman, true);

    uint32_t bslot = ws->body_free_head;
    ws->body_free_head = ws->bodies[bslot].next_free;

    ivp_object_template_t tmpl;
    ivp_object_template_init(&tmpl);
    tmpl.type = IVP_OBJECT_POLYGON;
    tmpl.mass = IVP_REAL(1.0);
    tmpl.position = desc->position;
    tmpl.orientation = desc->orientation;
    tmpl.material = desc->material;
    tmpl.physical_unmoveable = true;
    tmpl.enable_collision_detection = true;
    tmpl.start_in_simulation = false;
    tmpl.name = NULL;
    tmpl.client_data = (void *)(uintptr_t)(bslot + 1u);

    ws->body_client_ids[bslot] = desc->client_id;
    world_body_slot_t *bs = &ws->bodies[bslot];
    bs->shape = NULL;
    bs->alive = 1u;
    bs->unmovable = 1u;
    bs->terrain_owned = 1u;
    bs->awake = 0u;
    bs->prev_awake = UINT32_MAX;
    bs->next_awake = UINT32_MAX;
    bs->listen_collisions = desc->listen_collisions ? 1u : 0u;

    const size_t failures_before = ivp_world_arena_failures(world->arena);
    ivp_object_t *obj = ivp_environment_create_object(ws->env, &tmpl, &rec->surman.base);
    if (!obj || ivp_world_arena_failures(world->arena) != failures_before) {
        const ivp_result_t cause =
            ivp_world_arena_failures(world->arena) != failures_before
                ? IVP_ERR_OUT_OF_MEMORY
                : IVP_ERR_INVALID_ARG;
        if (obj) {
            /* Link slot before destroying so world_on_object_deleted reclaims it cleanly. */
            const bool saved_rec = ws->record_events;
            ws->record_events = false;
            bs->obj = obj;
            ws->body_count++;
            ivp_environment_destroy_object(ws->env, obj);
            ws->record_events = saved_rec;
        } else {
            bs->alive = 0u;
            bs->terrain_owned = 0u;
            bs->next_free = ws->body_free_head;
            ws->body_free_head = bslot;
            ws->body_client_ids[bslot] = 0u;
        }
        ivp_surman_mutable_tiles_destroy(&rec->surman);
        ivp_free(ra, rec, sizeof(*rec));
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, cause);
        return ivp_terrain_invalid();
    }

    bs->obj = obj;
    ws->body_count++;
    if (desc->collision_group != 0) {
        ivp_object_set_collision_group(obj, desc->collision_group);
    }
    if (desc->layer_mask != 0xFFFFFFFFu) {
        ivp_object_set_layer_mask(obj, desc->layer_mask);
    }

    uint32_t tslot = ws->terrain_free_head;
    ws->terrain_free_head = ws->terrains[tslot].next_free;
    rec->slot = tslot;
    rec->gen = ws->terrains[tslot].gen;
    rec->alive = true;
    rec->body.slot = bslot;
    rec->body.gen = bs->gen;
    ws->terrains[tslot].rec = rec;
    ws->terrain_count++;

    if (!world_reserve_no_reloc_scratch(world, world_count_no_reloc_spans(world, ws) + 64u)) {
        const bool saved_rec = ws->record_events;
        ws->record_events = false;
        ws->terrains[tslot].rec = NULL;
        ws->terrains[tslot].next_free = ws->terrain_free_head;
        ws->terrain_free_head = tslot;
        ws->terrain_count--;
        ivp_environment_destroy_object(ws->env, obj);
        ws->record_events = saved_rec;
        ivp_surman_mutable_tiles_destroy(&rec->surman);
        ivp_free(ra, rec, sizeof(*rec));
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_terrain_invalid();
    }

    ivp_terrain_h_t h;
    h.slot = tslot;
    h.gen = rec->gen;
    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return h;
}

ivp_result_t ivp_world_destroy_terrain(ivp_world_t *world, ivp_terrain_h_t terrain)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    if (world_terrain_is_building(world, terrain)) return IVP_ERR_INVALID_STATE;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_terrain_record_t *rec = world_get_terrain_rec(ws, terrain);
    if (!rec) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }

    world_body_slot_t *bs = world_get_body_slot(ws, rec->body);
    if (bs && bs->obj) {
        ivp_environment_destroy_object(ws->env, bs->obj);
    }

    rec->alive = false;
    ivp_surman_mutable_tiles_destroy(&rec->surman);
    ivp_free(ivp_world_global_allocator(), rec, sizeof(*rec));

    ws->terrains[terrain.slot].rec = NULL;
    ws->terrains[terrain.slot].gen++;
    if (ws->terrains[terrain.slot].gen == 0u) ws->terrains[terrain.slot].gen = 1u;
    ws->terrains[terrain.slot].next_free = ws->terrain_free_head;
    ws->terrain_free_head = terrain.slot;
    if (ws->terrain_count > 0u) ws->terrain_count--;

    ivp_world_arena_tls_leave(scope);
    world_prune_unreferenced_tile_assets(world, ws);
    return IVP_OK;
}

bool ivp_world_terrain_is_alive(const ivp_world_t *world, ivp_terrain_h_t terrain)
{
    return world && world_get_terrain_rec(world_state_of(world), terrain) != NULL;
}

size_t ivp_world_terrain_count(const ivp_world_t *world)
{
    return world ? (size_t)world_state_of(world)->terrain_count : 0u;
}

ivp_body_h_t ivp_world_terrain_get_body(const ivp_world_t *world, ivp_terrain_h_t terrain)
{
    if (!world) return ivp_body_invalid();
    const world_terrain_record_t *rec = world_get_terrain_rec(world_state_of(world), terrain);
    return rec ? rec->body : ivp_body_invalid();
}

ivp_terrain_tile_asset_t *ivp_world_terrain_get_tile(const ivp_world_t *world,
                                                     ivp_terrain_h_t terrain,
                                                     uint32_t tx,
                                                     uint32_t ty,
                                                     uint32_t tz)
{
    if (!world) return NULL;
    const world_terrain_record_t *rec = world_get_terrain_rec(world_state_of(world), terrain);
    if (!rec) return NULL;
    return ivp_surman_mutable_tiles_get_tile(&rec->surman, tx, ty, tz);
}

ivp_result_t ivp_world_terrain_set_tile(ivp_world_t *world,
                                        ivp_terrain_h_t terrain,
                                        uint32_t tx,
                                        uint32_t ty,
                                        uint32_t tz,
                                        ivp_terrain_tile_asset_t *tile,
                                        ivp_terrain_update_stats_t *out_stats)
{
    if (out_stats) memset(out_stats, 0, sizeof(*out_stats));
    if (!world) return IVP_ERR_INVALID_ARG;

    if (world_terrain_is_building(world, terrain)) return IVP_ERR_INVALID_STATE;
    world_state_t *ws = world_state_of(world);
    world_terrain_record_t *rec = world_get_terrain_rec(ws, terrain);
    if (!rec) return IVP_NOT_FOUND;
    if (tx >= rec->surman.tiles_x || ty >= rec->surman.tiles_y || tz >= rec->surman.tiles_z) {
        return IVP_ERR_INVALID_ARG;
    }

    world_body_slot_t *bs = world_get_body_slot(ws, rec->body);
    if (!bs || !bs->obj) return IVP_ERR_INVALID_STATE;

    ivp_terrain_tile_asset_t *old_tile =
        ivp_surman_mutable_tiles_get_tile(&rec->surman, tx, ty, tz);
    if (old_tile == tile) {
        memset(&rec->last_update, 0, sizeof(rec->last_update));
        return IVP_OK;
    }

    /* Pre-reserve enough no_reloc scratch for the swapped tile + 6 neighbors' seam welds */
    if (!world_reserve_no_reloc_scratch(world, world_count_no_reloc_spans(world, ws) + 32u)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }
    if (tile && !world_pin_tile_asset(world, tile)) {
        return IVP_ERR_OUT_OF_MEMORY;
    }

    const size_t failures_before = ivp_world_arena_failures(world->arena);
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);

    ivp_dirty_tile_box_t box;
    (void)ivp_surman_mutable_tiles_tile_dirty_bounds_os(
        &rec->surman, tx, ty, tz, old_tile, tile, box.min_os, box.max_os);
    ivp_transform_r_t pose;
    ivp_object_get_m_world_f_object_AT(bs->obj, &pose);
    const ivp_dirty_region_t region = { &pose, &box, 1u };

    const uint32_t id = ivp_mutable_tile_index(&rec->surman, tx, ty, tz);
    ivp_seam_patch_t patch[7];
    size_t npatch;
    const ivp_result_t rc = ivp_mutable_prepare_seams(&rec->surman, &id, &tile, 1u, patch, &npatch);
    if (rc != IVP_OK) {
        ivp_world_arena_tls_leave(scope);
        world_maybe_unpin_tile_asset(world, ws, tile);
        return rc;
    }

    ivp_terrain_tile_asset_t *old_arr[1] = { old_tile };
    world_dirty_tiles_ctx_t old_ctx = { old_arr, old_tile ? 1u : 0u };

    ivp_region_invalidation_t inv;
    ivp_mindist_region_begin_invalidation(&inv, bs->obj, &region,
                                          world_terrain_edge_in_old_tiles, &old_ctx);
    (void)ivp_surman_mutable_tiles_swap_tile_raw(&rec->surman, id, tile);
    ivp_mutable_commit_seams(&rec->surman, patch, npatch);
    ivp_mindist_region_end_invalidation(&inv);

#if IVP_ENABLE_CHARACTER
    if (old_tile && old_tile != tile) ivp_char_system_on_tile_replaced(bs->obj, old_tile);
#endif
#if IVP_ENABLE_SOFTBODY
    ivp_soft_system_wake_region(ws->env, &region);
#endif

    rec->last_update.tiles_updated = 1u;
    rec->last_update.invalidated_contacts = inv.invalidated_contacts;
    rec->last_update.invalidated_mindists = inv.invalidated_mindists;
    rec->last_update.woken_bodies = inv.woken_bodies;
    if (out_stats) *out_stats = rec->last_update;

    ivp_world_arena_tls_leave(scope);
    if (old_tile) world_maybe_unpin_tile_asset(world, ws, old_tile);
    return world_step_result(world, failures_before);
}

ivp_result_t ivp_world_terrain_update_region(ivp_world_t *world,
                                             ivp_terrain_h_t terrain,
                                             const ivp_vec3r_t *dirty_min_ws,
                                             const ivp_vec3r_t *dirty_max_ws,
                                             ivp_terrain_tile_builder_fn builder_cb,
                                             void *user_ctx,
                                             ivp_terrain_update_stats_t *out_stats)
{
    if (out_stats) memset(out_stats, 0, sizeof(*out_stats));
    if (!world || !dirty_min_ws || !dirty_max_ws || !builder_cb) {
        return IVP_ERR_INVALID_ARG;
    }

    if (world_terrain_is_building(world, terrain)) return IVP_ERR_INVALID_STATE;
    world_state_t *ws = world_state_of(world);
    world_terrain_record_t *rec = world_get_terrain_rec(ws, terrain);
    if (!rec) return IVP_NOT_FOUND;
    world_body_slot_t *bs = world_get_body_slot(ws, rec->body);
    if (!bs || !bs->obj) return IVP_ERR_INVALID_STATE;

    double dmin_ws[3], dmax_ws[3];
    for (int k = 0; k < 3; ++k) {
        const double a = (double)dirty_min_ws->k[k];
        const double b = (double)dirty_max_ws->k[k];
        dmin_ws[k] = a < b ? a : b;
        dmax_ws[k] = a > b ? a : b;
    }

    ivp_transform_r_t pose;
    ivp_object_get_m_world_f_object_AT(bs->obj, &pose);
    double dmin_os[3], dmax_os[3];
    world_aabb_ws_to_os(&pose, dmin_ws, dmax_ws, dmin_os, dmax_os);

    for (int k = 0; k < 3; ++k) {
        if (!ivp_is_finite_double(dmin_os[k]) || !ivp_is_finite_double(dmax_os[k])) {
            return IVP_ERR_INVALID_ARG;
        }
    }
    const size_t capacity = ivp_mutable_dirty_ids(&rec->surman, dmin_os, dmax_os, NULL);
    if (!capacity) {
        memset(&rec->last_update, 0, sizeof(rec->last_update));
        return IVP_OK;
    }

    ivp_result_t rc = IVP_ERR_OUT_OF_MEMORY;
    uint32_t stack_ids[64];
    ivp_seam_patch_t stack_patch[64];
    ivp_dirty_tile_box_t stack_boxes[64];
    bool heap_ids, heap_patch, heap_boxes;
    ivp_dirty_tile_box_t *boxes = world_scratch_acquire(
        stack_boxes, 64u, capacity, sizeof(*boxes), &heap_boxes);
    uint32_t *ids = world_scratch_acquire(stack_ids, 64u, capacity, sizeof(*ids), &heap_ids);
    const size_t halo_tiles = capacity * 7u;
    ivp_seam_patch_t *patch = world_scratch_acquire(
        stack_patch, 64u, halo_tiles, sizeof(*patch), &heap_patch);
    ivp_terrain_tile_asset_t *stack_new[64];
    ivp_terrain_tile_asset_t *stack_old[64];
    bool heap_new = false, heap_old = false;
    ivp_terrain_tile_asset_t **new_tiles = (ivp_terrain_tile_asset_t **)world_scratch_acquire(
        stack_new, 64u, capacity, sizeof(*new_tiles), &heap_new);
    ivp_terrain_tile_asset_t **old_tiles = (ivp_terrain_tile_asset_t **)world_scratch_acquire(
        stack_old, 64u, capacity, sizeof(*old_tiles), &heap_old);
    if (!ids || !patch || !boxes || !new_tiles || !old_tiles) goto free_scratch;
    (void)ivp_mutable_dirty_ids(&rec->surman, dmin_os, dmax_os, ids);

    /* Phase A: filter in ID order. Geometry can extend beyond its grid cell. */
    size_t num_dirty = 0;
    size_t failures_before = 0;
    const world_tile_build_t build = { rec, world->tile_build };
    for (size_t idx = 0; idx < capacity; ++idx) {
        const uint32_t tx = ids[idx] % rec->surman.tiles_x;
        const uint32_t ty = (ids[idx] / rec->surman.tiles_x) % rec->surman.tiles_y;
        const uint32_t tz = ids[idx] / (rec->surman.tiles_x * rec->surman.tiles_y);
        float bmin_f[3], bmax_f[3];
        (void)ivp_surman_mutable_tiles_tile_bounds_os(&rec->surman, tx, ty, tz, bmin_f, bmax_f);
        ivp_terrain_tile_asset_t *old = ivp_surman_mutable_tiles_get_tile(&rec->surman, tx, ty, tz);
        if (!world_tile_intersects_region(&pose, bmin_f, bmax_f, dmin_ws, dmax_ws)) {
            if (!old) continue;
            float lo[3], hi[3];
            ivp_terrain_tile_get_aabb(old, lo, hi);
            if (!world_tile_intersects_region(&pose, lo, hi, dmin_ws, dmax_ws)) continue;
        }
        ids[num_dirty] = ids[idx];
        old_tiles[num_dirty] = old;
        world->tile_build = &build;
        new_tiles[num_dirty] = builder_cb(tx, ty, tz, bmin_f, bmax_f, user_ctx);
        world->tile_build = build.parent;
        (void)ivp_surman_mutable_tiles_tile_dirty_bounds_os(
            &rec->surman, tx, ty, tz, old, new_tiles[num_dirty],
            boxes[num_dirty].min_os, boxes[num_dirty].max_os);
        ++num_dirty;
    }

    if (!num_dirty) {
        memset(&rec->last_update, 0, sizeof(rec->last_update));
        rc = IVP_OK;
        goto free_scratch;
    }
    /* Adding a body in the callback can relocate the entire slot table. */
    bs = world_get_body_slot(ws, rec->body);
    if (!bs || !bs->obj) {
        rc = IVP_ERR_INVALID_STATE;
        goto release_tiles;
    }
    if (!world_reserve_no_reloc_scratch(
            world, world_count_no_reloc_spans(world, ws) + halo_tiles * 3u + 32u)) {
        goto release_tiles;
    }
    for (size_t i = 0; i < num_dirty; ++i) {
        if (!world_pin_tile_asset(world, new_tiles[i])) goto release_tiles;
    }

    const ivp_dirty_region_t region = { &pose, boxes, num_dirty };

    failures_before = ivp_world_arena_failures(world->arena);

    /* Phase B: Atomic surgical invalidation -> batch swap & QBVH refit -> batch seam weld -> selective wake */
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    size_t npatch;
    rc = ivp_mutable_prepare_seams(&rec->surman, ids, new_tiles, num_dirty, patch, &npatch);
    if (rc != IVP_OK) {
        ivp_world_arena_tls_leave(scope);
        goto release_tiles;
    }
    world_dirty_tiles_ctx_t old_ctx = { old_tiles, num_dirty };
    ivp_region_invalidation_t inv;
    ivp_mindist_region_begin_invalidation(&inv, bs->obj, &region,
                                          world_terrain_edge_in_old_tiles, &old_ctx);

    for (size_t j = 0; j < num_dirty; ++j) {
        (void)ivp_surman_mutable_tiles_swap_tile_raw(&rec->surman, ids[j], new_tiles[j]);
    }
    ivp_mutable_commit_seams(&rec->surman, patch, npatch);
    ivp_mindist_region_end_invalidation(&inv);

#if IVP_ENABLE_CHARACTER
    for (size_t j = 0; j < num_dirty; ++j) {
        if (old_tiles[j] && old_tiles[j] != new_tiles[j]) {
            ivp_char_system_on_tile_replaced(bs->obj, old_tiles[j]);
        }
    }
#endif
#if IVP_ENABLE_SOFTBODY
    ivp_soft_system_wake_region(ws->env, &region);
#endif

    rec->last_update.tiles_updated = (uint32_t)num_dirty;
    rec->last_update.invalidated_contacts = inv.invalidated_contacts;
    rec->last_update.invalidated_mindists = inv.invalidated_mindists;
    rec->last_update.woken_bodies = inv.woken_bodies;
    if (out_stats) *out_stats = rec->last_update;

    ivp_world_arena_tls_leave(scope);

release_tiles:
    for (size_t i = 0; i < num_dirty; ++i) {
        if (new_tiles[i]) ivp_terrain_tile_release(new_tiles[i]);
    }
    if (rc != IVP_OK) {
        world_prune_unreferenced_tile_assets(world, ws);
    } else {
        for (size_t i = 0; i < num_dirty; ++i) {
            if (old_tiles[i]) world_maybe_unpin_tile_asset(world, ws, old_tiles[i]);
        }
        rc = world_step_result(world, failures_before);
    }
free_scratch:
    world_scratch_release(boxes, capacity, sizeof(*boxes), heap_boxes);
    world_scratch_release(ids, capacity, sizeof(*ids), heap_ids);
    world_scratch_release(patch, halo_tiles, sizeof(*patch), heap_patch);
    world_scratch_release(new_tiles, capacity, sizeof(*new_tiles), heap_new);
    world_scratch_release(old_tiles, capacity, sizeof(*old_tiles), heap_old);
    return rc;
}

ivp_result_t ivp_world_terrain_get_stats(const ivp_world_t *world,
                                         ivp_terrain_h_t terrain,
                                         ivp_terrain_stats_t *out_stats)
{
    if (!world || !out_stats) return IVP_ERR_INVALID_ARG;
    const world_terrain_record_t *rec = world_get_terrain_rec(world_state_of(world), terrain);
    if (!rec) return IVP_NOT_FOUND;
    memset(out_stats, 0, sizeof(*out_stats));
    out_stats->tiles_x = rec->surman.tiles_x;
    out_stats->tiles_y = rec->surman.tiles_y;
    out_stats->tiles_z = rec->surman.tiles_z;
    out_stats->populated_tiles = rec->surman.populated_tiles;
    out_stats->total_ledges = rec->surman.total_ledges;
    out_stats->last_update = rec->last_update;
    return IVP_OK;
}
#endif /* IVP_ENABLE_TERRAIN */

/* ── World-level AT-synchronized spatial queries (generational handles) ─── */

#if IVP_ENABLE_CHARACTER
static world_char_slot_t *world_get_char_slot(const world_state_t *ws, ivp_char_h_t h);

static void world_resolve_char_handle(const world_state_t *ws,
                                      ivp_character_handle_t env_h,
                                      ivp_char_h_t *out_char,
                                      uint64_t *out_cid)
{
    *out_char = ivp_char_invalid();
    *out_cid = 0u;
    if (!ws || !ws->chars || !ivp_character_handle_is_valid(env_h)) return;
    for (uint32_t i = 0u; i < ws->char_cap; ++i) {
        if (ws->chars[i].alive &&
            ws->chars[i].env_handle.slot == env_h.slot &&
            ws->chars[i].env_handle.generation == env_h.generation) {
            out_char->slot = i;
            out_char->gen = ws->chars[i].gen;
            *out_cid = ws->char_client_ids[i];
            return;
        }
    }
}
#endif

static void world_translate_spatial_filter(const world_state_t *ws,
                                           const ivp_world_spatial_filter_t *wf,
                                           ivp_spatial_filter_t *out)
{
    ivp_spatial_filter_init(out);
    if (!wf) return;
    out->flags = wf->flags;
    out->layer_mask = wf->layer_mask;
    out->collision_group = wf->collision_group;
    if (ivp_body_h_is_valid(wf->ignore_body)) {
        const world_body_slot_t *bs = world_get_body_slot(ws, wf->ignore_body);
        if (bs) out->ignore_object = bs->obj;
    }
#if IVP_ENABLE_SOFTBODY
    if (ivp_soft_h_is_valid(wf->ignore_soft)) {
        const world_soft_slot_t *ss = world_get_soft_slot(ws, wf->ignore_soft);
        if (ss) out->ignore_softbody = ss->env_handle;
    }
#endif
#if IVP_ENABLE_CHARACTER
    if (ivp_char_h_is_valid(wf->ignore_char)) {
        const world_char_slot_t *cs = world_get_char_slot(ws, wf->ignore_char);
        if (cs) out->ignore_character = cs->env_handle;
    }
#endif
}

static void world_resolve_rigid_handle(const world_state_t *ws,
                                       const ivp_object_t *obj,
                                       ivp_body_h_t *out_body,
                                       uint64_t *out_cid)
{
    *out_body = ivp_body_invalid();
    *out_cid = 0u;
    uint32_t slot = 0u;
    if (world_slot_from_obj(ws, obj, &slot)) {
        out_body->slot = slot;
        out_body->gen = ws->bodies[slot].gen;
        *out_cid = ws->body_client_ids[slot];
    }
}

#if IVP_ENABLE_SOFTBODY
static void world_resolve_soft_handle(const world_state_t *ws,
                                      ivp_softbody_handle_t env_h,
                                      ivp_soft_h_t *out_soft,
                                      uint64_t *out_cid)
{
    *out_soft = ivp_soft_invalid();
    *out_cid = 0u;
    if (!ws || !ws->softs || !ivp_softbody_handle_is_valid(env_h)) return;
    for (uint32_t i = 0u; i < ws->soft_cap; ++i) {
        if (ws->softs[i].alive &&
            ws->softs[i].env_handle.slot == env_h.slot &&
            ws->softs[i].env_handle.generation == env_h.generation) {
            out_soft->slot = i;
            out_soft->gen = ws->softs[i].gen;
            *out_cid = ws->soft_client_ids[i];
            return;
        }
    }
}
#endif

static void world_resolve_hit_target(const world_state_t *ws,
                                     ivp_spatial_hit_target_t target,
                                     const ivp_object_t *rigid_object,
#if IVP_ENABLE_SOFTBODY
                                     ivp_softbody_handle_t soft_handle,
                                     ivp_soft_h_t *out_soft,
#endif
#if IVP_ENABLE_CHARACTER
                                     ivp_character_handle_t char_handle,
                                     ivp_char_h_t *out_char,
#endif
                                     ivp_body_h_t *out_body,
                                     uint64_t *out_cid)
{
    *out_body = ivp_body_invalid();
#if IVP_ENABLE_SOFTBODY
    *out_soft = ivp_soft_invalid();
#endif
#if IVP_ENABLE_CHARACTER
    *out_char = ivp_char_invalid();
#endif
    *out_cid = 0u;
    if (target == IVP_SPATIAL_HIT_RIGID && rigid_object) {
        world_resolve_rigid_handle(ws, rigid_object, out_body, out_cid);
    }
#if IVP_ENABLE_SOFTBODY
    else if (target == IVP_SPATIAL_HIT_SOFTBODY) {
        world_resolve_soft_handle(ws, soft_handle, out_soft, out_cid);
    }
#endif
#if IVP_ENABLE_CHARACTER
    else if (target == IVP_SPATIAL_HIT_CHARACTER) {
        world_resolve_char_handle(ws, char_handle, out_char, out_cid);
    }
#endif
}

static void world_convert_shapecast_hit(const world_state_t *ws,
                                        const ivp_shapecast_hit_t *in,
                                        ivp_world_shapecast_hit_t *out)
{
    memset(out, 0, sizeof(*out));
    out->target = in->target;
    out->toi = in->toi;
    out->distance = in->distance;
    out->hit_point_ws = in->hit_point_ws;
    out->hit_normal_ws = in->hit_normal_ws;
    out->initially_overlapping = in->initially_overlapping;
    out->penetration_depth = in->penetration_depth;
    out->element_index = in->element_index;
    world_resolve_hit_target(ws, in->target, in->rigid_object,
#if IVP_ENABLE_SOFTBODY
                             in->soft_handle, &out->soft,
#endif
#if IVP_ENABLE_CHARACTER
                             in->char_handle, &out->ch,
#endif
                             &out->body, &out->client_id);
}

bool ivp_world_raycast_at(const ivp_world_t *world,
                          ivp_time_t at_time,
                          const ivp_vec3r_t *start_ws,
                          const ivp_vec3r_t *dir_unit_ws,
                          ivp_real_t max_distance,
                          const ivp_world_spatial_filter_t *filter,
                          ivp_world_shapecast_hit_t *out_hit)
{
    if (!world || !start_ws || !dir_unit_ws) return false;
    const world_state_t *ws = world_state_of(world);
    ivp_spatial_filter_t ef;
    world_translate_spatial_filter(ws, filter, &ef);
    ivp_shapecast_hit_t hit;
    bool ok = ivp_environment_raycast_at(ws->env, at_time, start_ws, dir_unit_ws,
                                         max_distance, &ef, &hit);
    if (ok && out_hit) {
        world_convert_shapecast_hit(ws, &hit, out_hit);
    }
    return ok;
}

bool ivp_world_shapecast_at(const ivp_world_t *world,
                            ivp_time_t at_time,
                            const ivp_query_shape_t *shape,
                            const ivp_transform_r_t *start_pose_ws,
                            const ivp_vec3r_t *dir_unit_ws,
                            ivp_real_t max_distance,
                            const ivp_world_spatial_filter_t *filter,
                            ivp_world_shapecast_hit_t *out_hit)
{
    if (!world || !shape || !start_pose_ws || !dir_unit_ws) return false;
    const world_state_t *ws = world_state_of(world);
    ivp_spatial_filter_t ef;
    world_translate_spatial_filter(ws, filter, &ef);
    ivp_shapecast_hit_t hit;
    bool ok = ivp_environment_shapecast_at(ws->env, at_time, shape, start_pose_ws,
                                           dir_unit_ws, max_distance, &ef, &hit);
    if (ok && out_hit) {
        world_convert_shapecast_hit(ws, &hit, out_hit);
    }
    return ok;
}

size_t ivp_world_collide_shape_at(const ivp_world_t *world,
                                  ivp_time_t at_time,
                                  const ivp_query_shape_t *shape,
                                  const ivp_transform_r_t *pose_ws,
                                  const ivp_world_spatial_filter_t *filter,
                                  ivp_world_collide_shape_hit_t *out_hits,
                                  size_t max_hits)
{
    if (!world || !shape || !pose_ws) return 0u;
    const world_state_t *ws = world_state_of(world);
    ivp_spatial_filter_t ef;
    world_translate_spatial_filter(ws, filter, &ef);

    if (!out_hits || max_hits == 0u) {
        return ivp_environment_collide_shape_at(ws->env, at_time, shape, pose_ws, &ef, NULL, 0u);
    }

    ivp_collide_shape_hit_t stack_buf[64];
    bool heap_alloc = false;
    ivp_collide_shape_hit_t *tmp = (ivp_collide_shape_hit_t *)world_scratch_acquire(
        stack_buf, 64u, max_hits, sizeof(*tmp), &heap_alloc);
    if (!tmp) return 0u;

    const size_t total = ivp_environment_collide_shape_at(
        ws->env, at_time, shape, pose_ws, &ef, tmp, max_hits);
    const size_t count = total < max_hits ? total : max_hits;
    for (size_t i = 0u; i < count; ++i) {
        memset(&out_hits[i], 0, sizeof(out_hits[i]));
        out_hits[i].target = tmp[i].target;
        out_hits[i].penetration_depth = tmp[i].penetration_depth;
        out_hits[i].point_on_query_ws = tmp[i].point_on_query_ws;
        out_hits[i].point_on_target_ws = tmp[i].point_on_target_ws;
        out_hits[i].normal_ws = tmp[i].normal_ws;
        out_hits[i].element_index = tmp[i].element_index;
        world_resolve_hit_target(ws, tmp[i].target, tmp[i].rigid_object,
#if IVP_ENABLE_SOFTBODY
                                 tmp[i].soft_handle, &out_hits[i].soft,
#endif
#if IVP_ENABLE_CHARACTER
                                 tmp[i].char_handle, &out_hits[i].ch,
#endif
                                 &out_hits[i].body, &out_hits[i].client_id);
    }

    world_scratch_release(tmp, max_hits, sizeof(*tmp), heap_alloc);
    return total;
}

size_t ivp_world_overlap_aabb_at(const ivp_world_t *world,
                                 ivp_time_t at_time,
                                 const ivp_vec3r_t *aabb_min_ws,
                                 const ivp_vec3r_t *aabb_max_ws,
                                 const ivp_world_spatial_filter_t *filter,
                                 ivp_world_overlap_entry_t *out_entries,
                                 size_t max_entries)
{
    if (!world || !aabb_min_ws || !aabb_max_ws) return 0u;
    const world_state_t *ws = world_state_of(world);
    ivp_spatial_filter_t ef;
    world_translate_spatial_filter(ws, filter, &ef);

    if (!out_entries || max_entries == 0u) {
        return ivp_environment_overlap_aabb_at(ws->env, at_time, aabb_min_ws, aabb_max_ws,
                                             &ef, NULL, 0u);
    }

    ivp_overlap_entry_t stack_buf[64];
    bool heap_alloc = false;
    ivp_overlap_entry_t *tmp = (ivp_overlap_entry_t *)world_scratch_acquire(
        stack_buf, 64u, max_entries, sizeof(*tmp), &heap_alloc);
    if (!tmp) return 0u;

    const size_t total = ivp_environment_overlap_aabb_at(
        ws->env, at_time, aabb_min_ws, aabb_max_ws, &ef, tmp, max_entries);
    const size_t count = total < max_entries ? total : max_entries;
    for (size_t i = 0u; i < count; ++i) {
        memset(&out_entries[i], 0, sizeof(out_entries[i]));
        out_entries[i].target = tmp[i].target;
        world_resolve_hit_target(ws, tmp[i].target, tmp[i].rigid_object,
#if IVP_ENABLE_SOFTBODY
                                 tmp[i].soft_handle, &out_entries[i].soft,
#endif
#if IVP_ENABLE_CHARACTER
                                 tmp[i].char_handle, &out_entries[i].ch,
#endif
                                 &out_entries[i].body, &out_entries[i].client_id);
    }

    world_scratch_release(tmp, max_entries, sizeof(*tmp), heap_alloc);
    return total;
}

#if IVP_ENABLE_CHARACTER
/* ── Zero-raw-pointer Character Controller (KCC) on ivp_world_t ─────────── */

static bool world_grow_chars(world_state_t *ws, uint32_t new_cap)
{
    if (new_cap <= ws->char_cap ||
        !world_mul_fits((size_t)new_cap, sizeof(world_char_slot_t)) ||
        !world_mul_fits((size_t)new_cap, sizeof(uint64_t))) {
        return false;
    }
    const ivp_allocator_t *ra = ivp_world_global_allocator();
    world_char_slot_t *next_slots = (world_char_slot_t *)ivp_alloc(
        ra, (size_t)new_cap * sizeof(*next_slots));
    if (!next_slots) return false;
    uint64_t *next_cids = (uint64_t *)ivp_alloc(
        ra, (size_t)new_cap * sizeof(*next_cids));
    if (!next_cids) {
        ivp_free(ra, next_slots, (size_t)new_cap * sizeof(*next_slots));
        return false;
    }
    memset(next_slots, 0, (size_t)new_cap * sizeof(*next_slots));
    memset(next_cids, 0, (size_t)new_cap * sizeof(*next_cids));
    if (ws->chars && ws->char_cap > 0u) {
        memcpy(next_slots, ws->chars, (size_t)ws->char_cap * sizeof(*next_slots));
        memcpy(next_cids, ws->char_client_ids, (size_t)ws->char_cap * sizeof(*next_cids));
        ivp_free(ra, ws->chars, (size_t)ws->char_cap * sizeof(*ws->chars));
        ivp_free(ra, ws->char_client_ids, (size_t)ws->char_cap * sizeof(*ws->char_client_ids));
    }
    for (uint32_t i = ws->char_cap; i < new_cap; ++i) {
        next_slots[i].gen = 1u;
        next_slots[i].next_free = (i + 1u < new_cap) ? (i + 1u) : ws->char_free_head;
    }
    ws->char_free_head = ws->char_cap;
    ws->chars = next_slots;
    ws->char_client_ids = next_cids;
    ws->char_cap = new_cap;
    return true;
}

static world_char_slot_t *world_get_char_slot(const world_state_t *ws, ivp_char_h_t h)
{
    if (!ws || !ws->chars || !ivp_char_h_is_valid(h) || h.slot >= ws->char_cap) return NULL;
    world_char_slot_t *s = &ws->chars[h.slot];
    if (!s->alive || s->gen != h.gen) return NULL;
    return s;
}

static void world_convert_char_state(const world_state_t *ws,
                                     uint64_t cid,
                                     const ivp_character_state_t *in,
                                     ivp_world_char_state_t *out)
{
    memset(out, 0, sizeof(*out));
    out->client_id = cid;
    out->position_ws = in->position_ws;
    out->linear_velocity_ws = in->linear_velocity_ws;
    out->up_dir_ws = in->up_dir_ws;
    out->orientation_ws = in->orientation_ws;
    out->yaw = in->yaw;
    out->ground_state = in->ground_state;
    out->ground_normal_ws = in->ground_normal_ws;
    out->ground_point_ws = in->ground_point_ws;
    out->ground_velocity_ws = in->ground_velocity_ws;
    out->support_target = in->support_target;
    out->support_body = ivp_body_invalid();
#if IVP_ENABLE_SOFTBODY
    out->support_soft = ivp_soft_invalid();
    out->support_soft_element = in->support_soft_element;
#endif
    if (in->support_target == IVP_SPATIAL_HIT_RIGID && in->support_rigid_object) {
        world_resolve_rigid_handle(ws, in->support_rigid_object,
                                   &out->support_body, &out->support_client_id);
    }
#if IVP_ENABLE_SOFTBODY
    else if (in->support_target == IVP_SPATIAL_HIT_SOFTBODY) {
        world_resolve_soft_handle(ws, in->support_softbody,
                                  &out->support_soft, &out->support_client_id);
    }
#endif
    out->active = in->active;
    out->is_grounded = in->is_grounded;
    out->is_crushed = in->is_crushed;
    out->ragdoll_recommended = in->ragdoll_recommended;
    out->peak_impact_speed = in->peak_impact_speed;
    out->last_impact_impulse_ws = in->last_impact_impulse_ws;
    out->last_impact_point_ws = in->last_impact_point_ws;
}

void ivp_world_char_desc_init(ivp_world_char_desc_t *desc)
{
    if (!desc) return;
    ivp_character_desc_t base;
    ivp_character_desc_init(&base);
    memset(desc, 0, sizeof(*desc));
    desc->radius = base.radius;
    desc->half_height = base.half_height;
    desc->mass = base.mass;
    desc->max_slope_rad = base.max_slope_rad;
    desc->step_height = base.step_height;
    desc->step_down_height = base.step_down_height;
    desc->skin_width = base.skin_width;
    desc->max_push_force = base.max_push_force;
    desc->gravity_scale = base.gravity_scale;
    desc->ragdoll_impact_speed = base.ragdoll_impact_speed;
    desc->position_ws = base.position_ws;
    desc->yaw = base.yaw;
    desc->use_explicit_up = base.use_explicit_up;
    desc->up_dir_ws = base.up_dir_ws;
    desc->collision_group = base.collision_group;
    desc->layer_mask = base.layer_mask;
    desc->enable_softbody_coupling = base.enable_softbody_coupling;
    desc->enable_rigid_push = base.enable_rigid_push;
}

ivp_char_h_t ivp_world_create_character(ivp_world_t *world,
                                        const ivp_world_char_desc_t *desc,
                                        ivp_result_t *result)
{
    if (!world || !desc) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_char_invalid();
    }

    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);

    if (ws->char_free_head == UINT32_MAX) {
        uint32_t next_cap = ws->char_cap ? ws->char_cap * 2u : 8u;
        if (!world_grow_chars(ws, next_cap)) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
            return ivp_char_invalid();
        }
    }

    ivp_character_desc_t cdesc;
    ivp_character_desc_init(&cdesc);
    cdesc.radius = desc->radius;
    cdesc.half_height = desc->half_height;
    cdesc.mass = desc->mass;
    cdesc.max_slope_rad = desc->max_slope_rad;
    cdesc.step_height = desc->step_height;
    cdesc.step_down_height = desc->step_down_height;
    cdesc.skin_width = desc->skin_width;
    cdesc.max_push_force = desc->max_push_force;
    cdesc.gravity_scale = desc->gravity_scale;
    cdesc.ragdoll_impact_speed = desc->ragdoll_impact_speed;
    cdesc.position_ws = desc->position_ws;
    cdesc.yaw = desc->yaw;
    cdesc.use_explicit_up = desc->use_explicit_up;
    cdesc.up_dir_ws = desc->up_dir_ws;
    cdesc.collision_group = desc->collision_group;
    cdesc.layer_mask = desc->layer_mask;
    cdesc.enable_softbody_coupling = desc->enable_softbody_coupling;
    cdesc.enable_rigid_push = desc->enable_rigid_push;
    cdesc.client_data = NULL;

    ivp_character_handle_t env_h = ivp_character_handle_invalid();
    ivp_result_t res = ivp_character_create(ws->env, &cdesc, &env_h);
    if (res != IVP_OK) {
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, res);
        return ivp_char_invalid();
    }

    if (!world_reserve_no_reloc_scratch(world, world_count_no_reloc_spans(world, ws) + 64u)) {
        (void)ivp_character_destroy(ws->env, env_h);
        ivp_world_arena_tls_leave(scope);
        ivp_result_set(result, IVP_ERR_OUT_OF_MEMORY);
        return ivp_char_invalid();
    }

    uint32_t slot = ws->char_free_head;
    ws->char_free_head = ws->chars[slot].next_free;
    world_char_slot_t *cs = &ws->chars[slot];
    cs->env_handle = env_h;
    cs->alive = 1u;
    ws->char_client_ids[slot] = desc->client_id;
    ws->char_count++;

    ivp_char_h_t out;
    out.slot = slot;
    out.gen = cs->gen;
    ivp_world_arena_tls_leave(scope);
    ivp_result_set(result, IVP_OK);
    return out;
}

ivp_result_t ivp_world_destroy_character(ivp_world_t *world, ivp_char_h_t ch)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_char_slot_t *cs = world_get_char_slot(ws, ch);
    if (!cs) {
        ivp_world_arena_tls_leave(scope);
        return IVP_NOT_FOUND;
    }

    (void)ivp_character_destroy(ws->env, cs->env_handle);
    cs->alive = 0u;
    cs->gen++;
    if (cs->gen == 0u) cs->gen = 1u;
    cs->next_free = ws->char_free_head;
    ws->char_free_head = ch.slot;
    ws->char_client_ids[ch.slot] = 0u;
    if (ws->char_count > 0u) ws->char_count--;

    ivp_world_arena_tls_leave(scope);
    return IVP_OK;
}

bool ivp_world_character_is_alive(const ivp_world_t *world, ivp_char_h_t ch)
{
    return world && world_get_char_slot(world_state_of(world), ch) != NULL;
}

size_t ivp_world_character_count(const ivp_world_t *world)
{
    return world ? (size_t)world_state_of(world)->char_count : 0u;
}

ivp_result_t ivp_world_character_set_input(ivp_world_t *world,
                                           ivp_char_h_t ch,
                                           const ivp_character_input_t *input)
{
    if (!world || !input) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_char_slot_t *cs = world_get_char_slot(ws, ch);
    ivp_result_t res = cs ? ivp_character_set_input(ws->env, cs->env_handle, input)
                          : IVP_NOT_FOUND;
    ivp_world_arena_tls_leave(scope);
    return res;
}

ivp_result_t ivp_world_character_set_up_dir(ivp_world_t *world,
                                            ivp_char_h_t ch,
                                            const ivp_vec3r_t *up_dir_ws,
                                            bool use_explicit_up)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_char_slot_t *cs = world_get_char_slot(ws, ch);
    ivp_result_t res = cs ? ivp_character_set_up_dir(ws->env, cs->env_handle,
                                                     up_dir_ws, use_explicit_up)
                          : IVP_NOT_FOUND;
    ivp_world_arena_tls_leave(scope);
    return res;
}

ivp_result_t ivp_world_character_teleport(ivp_world_t *world,
                                          ivp_char_h_t ch,
                                          const ivp_vec3r_t *position_ws,
                                          ivp_real_t yaw,
                                          bool reset_velocity)
{
    if (!world || !position_ws) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_char_slot_t *cs = world_get_char_slot(ws, ch);
    ivp_result_t res = cs ? ivp_character_teleport(ws->env, cs->env_handle,
                                                   position_ws, yaw, reset_velocity)
                          : IVP_NOT_FOUND;
    ivp_world_arena_tls_leave(scope);
    return res;
}

ivp_result_t ivp_world_character_set_active(ivp_world_t *world,
                                            ivp_char_h_t ch,
                                            bool active)
{
    if (!world) return IVP_ERR_INVALID_ARG;
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_state_t *ws = world_state_of(world);
    world_char_slot_t *cs = world_get_char_slot(ws, ch);
    ivp_result_t res = cs ? ivp_character_set_active(ws->env, cs->env_handle, active)
                          : IVP_NOT_FOUND;
    ivp_world_arena_tls_leave(scope);
    return res;
}

ivp_result_t ivp_world_character_get_state(const ivp_world_t *world,
                                           ivp_char_h_t ch,
                                           ivp_world_char_state_t *out_state)
{
    if (!world || !out_state) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    const world_char_slot_t *cs = world_get_char_slot(ws, ch);
    if (!cs) return IVP_NOT_FOUND;
    ivp_character_state_t st;
    ivp_result_t res = ivp_character_get_state(ws->env, cs->env_handle, &st);
    if (res != IVP_OK) return res;
    world_convert_char_state(ws, ws->char_client_ids[ch.slot], &st, out_state);
    return IVP_OK;
}

ivp_result_t ivp_world_character_get_state_at(const ivp_world_t *world,
                                              ivp_char_h_t ch,
                                              ivp_time_t at_time,
                                              ivp_world_char_state_t *out_state)
{
    if (!world || !out_state) return IVP_ERR_INVALID_ARG;
    const world_state_t *ws = world_state_of(world);
    const world_char_slot_t *cs = world_get_char_slot(ws, ch);
    if (!cs) return IVP_NOT_FOUND;
    ivp_character_state_t st;
    ivp_result_t res = ivp_character_get_state_at(ws->env, cs->env_handle, at_time, &st);
    if (res != IVP_OK) return res;
    world_convert_char_state(ws, ws->char_client_ids[ch.slot], &st, out_state);
    return IVP_OK;
}

ivp_body_h_t ivp_world_character_handoff_to_body(ivp_world_t *world,
                                                 ivp_char_h_t ch,
                                                 ivp_shape_t *override_shape,
                                                 uint64_t ragdoll_client_id,
                                                 bool destroy_character,
                                                 ivp_result_t *result)
{
    if (!world) {
        ivp_result_set(result, IVP_ERR_INVALID_ARG);
        return ivp_body_invalid();
    }

    ivp_character_ragdoll_handoff_t ho;
    int cgroup = 0;
    uint32_t lmask = 0xFFFFFFFFu;
    {
        ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
        world_state_t *ws = world_state_of(world);
        world_char_slot_t *cs = world_get_char_slot(ws, ch);
        if (!cs) {
            ivp_world_arena_tls_leave(scope);
            ivp_result_set(result, IVP_NOT_FOUND);
            return ivp_body_invalid();
        }
        /* Keep character active until the ragdoll body is created so OOM/error is atomic. */
        ivp_result_t hres = ivp_character_extract_ragdoll_handoff(
            ws->env, cs->env_handle, false, &ho);
        if (hres == IVP_OK) {
            (void)ivp_char_get_collision_filter(ws->env, cs->env_handle, &cgroup, &lmask);
        }
        ivp_world_arena_tls_leave(scope);
        if (hres != IVP_OK) {
            ivp_result_set(result, hres);
            return ivp_body_invalid();
        }
    }

    ivp_shape_t *created_shape = NULL;
    ivp_shape_t *use_shape = override_shape;
    if (!use_shape) {
        ivp_result_t sres = IVP_OK;
        created_shape = ivp_shape_create_capsule(ho.radius, ho.half_height, &sres);
        if (!created_shape) {
            ivp_result_set(result, sres != IVP_OK ? sres : IVP_ERR_OUT_OF_MEMORY);
            return ivp_body_invalid();
        }
        use_shape = created_shape;
    }

    ivp_body_desc_t bdesc;
    ivp_body_desc_init(&bdesc);
    bdesc.client_id = ragdoll_client_id;
    bdesc.shape = use_shape;
    bdesc.mass = ho.mass;
    bdesc.position = ho.position_ws;
    bdesc.orientation = ho.orientation_ws;
    bdesc.collision_group = cgroup;
    bdesc.layer_mask = lmask;
    bdesc.unmovable = false;
    bdesc.start_in_simulation = true;

    ivp_result_t bres = IVP_OK;
    ivp_body_h_t body = ivp_world_create_body(world, &bdesc, &bres);
    if (created_shape) ivp_shape_release(created_shape);
    if (!ivp_body_h_is_valid(body)) {
        ivp_result_set(result, bres != IVP_OK ? bres : IVP_ERR_OUT_OF_MEMORY);
        return ivp_body_invalid();
    }

    /* An override shape can have different principal axes and inertia. */
    ivp_world_arena_scope_t scope = ivp_world_arena_tls_enter(world->arena, world);
    world_body_slot_t *bs = world_get_body_slot(world_state_of(world), body);
    ivp_core_t *core = ivp_object_get_core(bs->obj);
    ivp_vec3r_t ang_cs;
    ivp_mat3r_vimult(&ang_cs, &core->m_world_f_core_last_psi.rot, &ho.angular_velocity_ws);
    core->speed = ho.linear_velocity_ws;
    core->rot_speed = ivp_vec3f_from_r(&ang_cs);
    if (ho.impact_impulse_ws.k[0] != 0 || ho.impact_impulse_ws.k[1] != 0 ||
        ho.impact_impulse_ws.k[2] != 0)
        ivp_core_push_ws(core, &ho.impact_point_ws, &ho.impact_impulse_ws);
    ivp_world_arena_tls_leave(scope);

    if (destroy_character) {
        (void)ivp_world_destroy_character(world, ch);
    } else {
        (void)ivp_world_character_set_active(world, ch, false);
    }

    ivp_result_set(result, IVP_OK);
    return body;
}
#endif /* IVP_ENABLE_CHARACTER */
