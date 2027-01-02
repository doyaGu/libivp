/* ivp_world.h -- Handle-based physics world API with cross-thread zero-replay
 * block-level atomic CoW snapshots.
 *
 * Design principles:
 *   1. Zero raw engine pointers (ivp_object_t*, void* client_data, borrowed
 *      char* names, or raw listener callbacks) enter mutable world state.
 *      Bodies, joints, and liquids are referenced solely through generational
 *      integer handles (slot + gen) and 64-bit client_id.
 *   2. Geometry is packaged in immutable, atomically refcounted ivp_shape_t
 *      objects (64-byte cache-line-aligned refcount) shared read-only across
 *      all worlds and worker threads.  Compound polygon shapes automatically
 *      build a 4-way conservative QBVH for SIMD narrowphase traversal.
 *   3. Events (collisions, friction, awake/sleep, deletion, joint breaks) are
 *      recorded into an owned ring buffer inside the world and polled by the
 *      caller (ivp_world_poll_events).
 *   4. ivp_world_capture() produces an immutable, read-only, atomically
 *      refcounted ivp_world_snapshot_t composed of relocatable 4 KiB CoW pages.
 *      Unchanged pages are shared atomically across snapshots (even across
 *      different worker threads).  Any worker thread may restore a portable
 *      snapshot into its own ivp_world_t via ivp_world_restore() with zero
 *      replay and bit-exact simulation parity (see ivp_world_restore for
 *      the limits of cross-world restores).
 */
#ifndef IVP_WORLD_H
#define IVP_WORLD_H

#ifndef IVP_ENABLE_SOFTBODY
#define IVP_ENABLE_SOFTBODY 1
#endif

#ifndef IVP_ENABLE_TERRAIN
#define IVP_ENABLE_TERRAIN 1
#endif

#ifndef IVP_ENABLE_CHARACTER
#define IVP_ENABLE_CHARACTER 1
#endif

#include <ivp/base/ivp_result.h>
#include <ivp/base/ivp_time.h>
#include <ivp/base/ivp_types.h>
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/controllers/ivp_constraint_types.h>
#include <ivp/dynamics/ivp_anomaly_manager.h>
#include <ivp/dynamics/ivp_core.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_edge_weld.h>
#include <ivp/geometry/ivp_surman.h>
#if IVP_ENABLE_TERRAIN
#include <ivp/geometry/ivp_surman_mutable_tiles.h>
#endif
#include <ivp/math/ivp_quat.h>
#include <ivp/math/ivp_transform.h>
#include <ivp/math/ivp_vec3.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if IVP_ENABLE_SOFTBODY
#include <ivp/softbody/ivp_softbody.h>
#endif

#if IVP_ENABLE_CHARACTER
#include <ivp/controllers/ivp_character.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ── Opaque objects ─────────────────────────────────────────────────────── */

typedef struct ivp_shape          ivp_shape_t;
typedef struct ivp_world          ivp_world_t;
typedef struct ivp_world_snapshot ivp_world_snapshot_t;

/* ── Generational integer handles ───────────────────────────────────────── */

typedef struct ivp_body_h {
    uint32_t slot;
    uint32_t gen;
} ivp_body_h_t;

typedef struct ivp_joint_h {
    uint32_t slot;
    uint32_t gen;
} ivp_joint_h_t;

typedef struct ivp_liquid_h {
    uint32_t slot;
    uint32_t gen;
} ivp_liquid_h_t;

#if IVP_ENABLE_TERRAIN
typedef struct ivp_terrain_h {
    uint32_t slot;
    uint32_t gen;
} ivp_terrain_h_t;
#endif

#if IVP_ENABLE_SOFTBODY
typedef struct ivp_soft_h {
    uint32_t slot;
    uint32_t gen;
} ivp_soft_h_t;

typedef struct ivp_soft_anchor_h {
    uint32_t slot;
    uint32_t gen;
} ivp_soft_anchor_h_t;
#endif

#if IVP_ENABLE_CHARACTER
typedef struct ivp_char_h {
    uint32_t slot;
    uint32_t gen;
} ivp_char_h_t;
#endif

static inline ivp_body_h_t ivp_body_invalid(void)
{
    ivp_body_h_t h;
    h.slot = UINT32_MAX;
    h.gen = 0u;
    return h;
}

static inline bool ivp_body_h_is_valid(ivp_body_h_t h)
{
    return h.slot != UINT32_MAX && h.gen != 0u;
}

static inline bool ivp_body_h_eq(ivp_body_h_t a, ivp_body_h_t b)
{
    return a.slot == b.slot && a.gen == b.gen;
}

static inline ivp_joint_h_t ivp_joint_invalid(void)
{
    ivp_joint_h_t h;
    h.slot = UINT32_MAX;
    h.gen = 0u;
    return h;
}

static inline bool ivp_joint_h_is_valid(ivp_joint_h_t h)
{
    return h.slot != UINT32_MAX && h.gen != 0u;
}

static inline bool ivp_joint_h_eq(ivp_joint_h_t a, ivp_joint_h_t b)
{
    return a.slot == b.slot && a.gen == b.gen;
}

static inline ivp_liquid_h_t ivp_liquid_invalid(void)
{
    ivp_liquid_h_t h;
    h.slot = UINT32_MAX;
    h.gen = 0u;
    return h;
}

static inline bool ivp_liquid_h_is_valid(ivp_liquid_h_t h)
{
    return h.slot != UINT32_MAX && h.gen != 0u;
}

static inline bool ivp_liquid_h_eq(ivp_liquid_h_t a, ivp_liquid_h_t b)
{
    return a.slot == b.slot && a.gen == b.gen;
}

#if IVP_ENABLE_TERRAIN
static inline ivp_terrain_h_t ivp_terrain_invalid(void)
{
    ivp_terrain_h_t h;
    h.slot = UINT32_MAX;
    h.gen = 0u;
    return h;
}

static inline bool ivp_terrain_h_is_valid(ivp_terrain_h_t h)
{
    return h.slot != UINT32_MAX && h.gen != 0u;
}

static inline bool ivp_terrain_h_eq(ivp_terrain_h_t a, ivp_terrain_h_t b)
{
    return a.slot == b.slot && a.gen == b.gen;
}
#endif

#if IVP_ENABLE_SOFTBODY
static inline ivp_soft_h_t ivp_soft_invalid(void)
{
    ivp_soft_h_t h;
    h.slot = UINT32_MAX;
    h.gen = 0u;
    return h;
}

static inline bool ivp_soft_h_is_valid(ivp_soft_h_t h)
{
    return h.slot != UINT32_MAX && h.gen != 0u;
}

static inline bool ivp_soft_h_eq(ivp_soft_h_t a, ivp_soft_h_t b)
{
    return a.slot == b.slot && a.gen == b.gen;
}

static inline ivp_soft_anchor_h_t ivp_soft_anchor_invalid(void)
{
    ivp_soft_anchor_h_t h;
    h.slot = UINT32_MAX;
    h.gen = 0u;
    return h;
}

static inline bool ivp_soft_anchor_h_is_valid(ivp_soft_anchor_h_t h)
{
    return h.slot != UINT32_MAX && h.gen != 0u;
}

static inline bool ivp_soft_anchor_h_eq(ivp_soft_anchor_h_t a, ivp_soft_anchor_h_t b)
{
    return a.slot == b.slot && a.gen == b.gen;
}
#endif

#if IVP_ENABLE_CHARACTER
static inline ivp_char_h_t ivp_char_invalid(void)
{
    ivp_char_h_t h;
    h.slot = UINT32_MAX;
    h.gen = 0u;
    return h;
}

static inline bool ivp_char_h_is_valid(ivp_char_h_t h)
{
    return h.slot != UINT32_MAX && h.gen != 0u;
}

static inline bool ivp_char_h_eq(ivp_char_h_t a, ivp_char_h_t b)
{
    return a.slot == b.slot && a.gen == b.gen;
}
#endif

/* ── Immutable refcounted shapes (shared across threads & snapshots) ────── */

typedef enum ivp_shape_kind {
    IVP_SHAPE_BALL     = 1,
    IVP_SHAPE_POLYGON  = 2,
    IVP_SHAPE_CAPSULE  = 3,
    IVP_SHAPE_CYLINDER = 4,
    IVP_SHAPE_TRIMESH  = 5
} ivp_shape_kind_t;

/* Create an immutable ball shape with radius > 0 (refcount starts at 1). */
ivp_shape_t *ivp_shape_create_ball(ivp_real_t radius, ivp_result_t *result);

/* Create an immutable polygon shape wrapping a compact surface (refcount 1).
 * Automatically builds the 4-way QBVH on multi-ledge surfaces.
 * If take_ownership is true, ivp_compact_surface_free() is called with
 * ivp_default_allocator() when the shape's last reference is released;
 * otherwise surface must outlive all worlds and snapshots referencing this
 * shape. */
ivp_shape_t *ivp_shape_create_polygon(ivp_compact_surface_t *surface,
                                      bool take_ownership,
                                      ivp_result_t *result);

/* Variant allowing explicit control over 4-way QBVH construction. */
ivp_shape_t *ivp_shape_create_polygon_ex(ivp_compact_surface_t *surface,
                                         bool take_ownership,
                                         bool build_qbvh,
                                         ivp_result_t *result);

/* Variant supporting Minkowski spherical rounding (convex_radius >= 0) and
 * optional pre-baked internal-edge Voronoi welding for ghost-free sliding. */
ivp_shape_t *ivp_shape_create_polygon_rounded(ivp_compact_surface_t *surface,
                                              ivp_real_t convex_radius,
                                              bool take_ownership,
                                              bool build_qbvh,
                                              bool weld_internal_edges,
                                              ivp_result_t *result);

/* Create an immutable analytic Capsule along local Y ([-half_height, +half_height]
 * expanded spherically by radius > 0) with exact analytic mass inertia. */
ivp_shape_t *ivp_shape_create_capsule(ivp_real_t radius,
                                      ivp_real_t half_height,
                                      ivp_result_t *result);

/* Create an immutable analytic Cylinder along local Y (radius > 0, half_height > 0)
 * with smooth rim rounding convex_radius >= 0 and exact analytic inertia. */
ivp_shape_t *ivp_shape_create_cylinder(ivp_real_t radius,
                                       ivp_real_t half_height,
                                       ivp_real_t convex_radius,
                                       ivp_result_t *result);

/* Create an immutable static triangle mesh from CCW vertices [vertex_count*3]
 * and triangle indices [tri_count*3], with automatic 4-way QBVH and optional
 * pre-baked internal-edge Voronoi welding. */
ivp_shape_t *ivp_shape_create_trimesh(const ivp_real_t *vertices,
                                      uint32_t vertex_count,
                                      const uint32_t *tri_indices,
                                      uint32_t tri_count,
                                      bool weld_internal_edges,
                                      ivp_result_t *result);

ivp_shape_t *ivp_shape_retain(ivp_shape_t *shape);
void         ivp_shape_release(ivp_shape_t *shape);

ivp_shape_kind_t             ivp_shape_kind(const ivp_shape_t *shape);
ivp_real_t                   ivp_shape_ball_radius(const ivp_shape_t *shape);
ivp_real_t                   ivp_shape_capsule_radius(const ivp_shape_t *shape);
ivp_real_t                   ivp_shape_capsule_half_height(const ivp_shape_t *shape);
ivp_real_t                   ivp_shape_cylinder_radius(const ivp_shape_t *shape);
ivp_real_t                   ivp_shape_cylinder_half_height(const ivp_shape_t *shape);
ivp_real_t                   ivp_shape_convex_radius(const ivp_shape_t *shape);
bool                         ivp_shape_has_edge_welding(const ivp_shape_t *shape);
const ivp_edge_weld_t       *ivp_shape_edge_weld(const ivp_shape_t *shape);
const ivp_surman_t          *ivp_shape_surman(const ivp_shape_t *shape);
const ivp_compact_surface_t *ivp_shape_compact_surface(const ivp_shape_t *shape);
size_t                       ivp_shape_surface_bytes(const ivp_shape_t *shape);
size_t                       ivp_shape_memory_bytes(const ivp_shape_t *shape);

/* Convert a single-convex ivp_shape_t (Ball, Capsule, Cylinder, or single-convex
 * Polygon) into a stack ivp_query_shape_t for shapecast/collide_shape queries.
 * Returns false for compound polygons or trimeshes. */
bool ivp_query_shape_from_shape(const ivp_shape_t *shape,
                                ivp_query_shape_t *out_query);

/* ── World configuration & lifecycle ────────────────────────────────────── */

typedef enum ivp_world_collision_filter {
    IVP_WORLD_FILTER_GROUP_AND_LAYER = 0, /* skip same non-zero collision_group or disjoint layer_mask */
    IVP_WORLD_FILTER_NONE            = 1  /* nocoll_group_ident only (matches IVP default allow_all) */
} ivp_world_collision_filter_t;

typedef struct ivp_world_config {
    ivp_vec3r_t                  gravity;                /* default: (0, 9.83, 0) */
    ivp_real_t                   delta_psi_time;         /* default: 1/66 s */
    ivp_freeze_params_t          freeze_params;
    ivp_anomaly_config_t         anomaly_config;
    ivp_world_collision_filter_t collision_filter;       /* default: GROUP_AND_LAYER */
    size_t                       arena_capacity;         /* 0 => default (16 MiB 64-bit / 4 MiB 32-bit) */
    uint32_t                     initial_body_capacity;  /* default: 64 */
    uint32_t                     initial_joint_capacity; /* default: 32 */
    uint32_t                     event_ring_capacity;    /* 0 => default (256 events) */
    bool                         clear_scratch_arenas;   /* default: true (clears short_term_mem/sim_unit_mem) */
    bool                         record_events;          /* default: true */
    bool                         grow_event_ring;        /* default: false (a full ring drops its oldest event);
                                                          * true: a full ring doubles in the arena instead, and
                                                          * drops only when the arena has no room left */
} ivp_world_config_t;

void         ivp_world_config_init(ivp_world_config_t *cfg);
ivp_world_t *ivp_world_create(const ivp_world_config_t *cfg, ivp_result_t *result);
void         ivp_world_destroy(ivp_world_t *world);

/* Simulation stepping */
/* Both return IVP_ERR_OUT_OF_MEMORY when the arena ran out during the step.
 * The step still finished, but without whatever the failed allocations were
 * for (contacts, events, ...): restore a snapshot taken before it, or
 * recreate the world with a larger arena_capacity.  With IVP_ENABLE_ASSERTS
 * (Debug builds), IVP may stop on a failed assertion instead. */
ivp_result_t ivp_world_step_psi(ivp_world_t *world);
ivp_result_t ivp_world_step_dtime(ivp_world_t *world, ivp_real_t elapsed_time);

/* World queries / settings */
ivp_time_t ivp_world_time(const ivp_world_t *world);
ivp_time_t ivp_world_next_psi_time(const ivp_world_t *world);
uint64_t   ivp_world_psi_count(const ivp_world_t *world);
int16_t    ivp_world_movement_check_countdown(const ivp_world_t *world);
void       ivp_world_set_movement_check_countdown(ivp_world_t *world, int16_t countdown);
void       ivp_world_reset_replay_clock(ivp_world_t *world, ivp_time_t next_psi_time);
void       ivp_world_set_gravity(ivp_world_t *world, const ivp_vec3r_t *gravity);
void       ivp_world_get_gravity(const ivp_world_t *world, ivp_vec3r_t *out_gravity);
void       ivp_world_set_collision_tolerance(ivp_world_t *world, ivp_real_t tolerance);
size_t     ivp_world_memory_used(const ivp_world_t *world);
size_t     ivp_world_allocation_failures(const ivp_world_t *world);
size_t     ivp_world_joint_count(const ivp_world_t *world);
size_t     ivp_world_liquid_count(const ivp_world_t *world);

/* Deterministic 64-bit FNV-1a hash of time, psi_count, and all live bodies'
 * client_id, poses, velocities, and movement states (address-independent). */
uint64_t   ivp_world_state_hash(const ivp_world_t *world);

/* ── Bodies ─────────────────────────────────────────────────────────────── */

typedef struct ivp_body_desc {
    uint64_t       client_id;                  /* deterministic entity id */
    ivp_shape_t   *shape;                      /* required (retained by world) */
    ivp_real_t     mass;                       /* > 0 for movable bodies */
    ivp_vec3r_t    rot_inertia;                /* diagonal inertia or factor */
    bool           rot_inertia_is_factor;      /* default: true */
    ivp_real_t     auto_check_rot_inertia;     /* default: 0.03 */
    ivp_vec3r_t    position;                   /* world position */
    ivp_quatr_t    orientation;                /* world orientation */
    ivp_real_t     speed_damp_factor;          /* default: 0.01 */
    ivp_vec3r_t    rot_speed_damp_factor;      /* default: (0.01, 0.01, 0.01) */
    ivp_material_t material;
    int            collision_group;            /* 0 = none */
    uint32_t       layer_mask;                 /* default: 0xFFFFFFFF */
    char           nocoll_group_ident[8];      /* empty = none */
    ivp_real_t     extra_radius;               /* default: 0 */
    bool           unmovable;                  /* default: false */
    bool           pinned;                     /* default: false */
    bool           enable_collision;           /* default: true */
    bool           start_in_simulation;        /* default: true */
    bool           enable_piling_optimization; /* default: false */
    bool           use_mass_center_override;   /* default: false */
    ivp_vec3r_t    mass_center_override;
    bool           listen_collisions;          /* default: true */
} ivp_body_desc_t;

void         ivp_body_desc_init(ivp_body_desc_t *desc);
ivp_body_h_t ivp_world_create_body(ivp_world_t *world,
                                   const ivp_body_desc_t *desc,
                                   ivp_result_t *result);
ivp_result_t ivp_world_destroy_body(ivp_world_t *world, ivp_body_h_t body);
bool         ivp_world_body_is_alive(const ivp_world_t *world, ivp_body_h_t body);
size_t       ivp_world_body_count(const ivp_world_t *world);
ivp_body_h_t ivp_world_body_find_by_client_id(const ivp_world_t *world,
                                              uint64_t client_id);

ivp_result_t ivp_world_body_client_id(const ivp_world_t *world,
                                      ivp_body_h_t body,
                                      uint64_t *out_client_id);

/* Last-PSI snapshot of one body's state (address-independent). */
typedef struct ivp_world_body_state {
    uint64_t            client_id;
    ivp_vec3r_t         position;         /* last-PSI core position */
    ivp_quatr_t         orientation;      /* last-PSI core orientation (x,y,z,w) */
    ivp_vec3r_t         linear_velocity;  /* world space [m/s] */
    ivp_vec3f_t         angular_velocity; /* core space [rad/s] */
    ivp_movement_type_t movement_state;   /* IVP_MT_* */
    bool                unmovable;
    bool                pinned;
    bool                phantom;
} ivp_world_body_state_t;

ivp_result_t ivp_world_body_get_state(const ivp_world_t *world,
                                      ivp_body_h_t body,
                                      ivp_world_body_state_t *out_state);

/* Interpolated AT object pose (object frame in world space). */
ivp_result_t ivp_world_body_get_pose(const ivp_world_t *world,
                                     ivp_body_h_t body,
                                     ivp_vec3r_t *out_pos,
                                     ivp_quatr_t *out_quat);

/* Direct AT object transform matrix (m_world_f_object_AT, without quat round-trip). */
ivp_result_t ivp_world_body_get_transform_at(const ivp_world_t *world,
                                             ivp_body_h_t body,
                                             ivp_transform_r_t *out_world_f_object);

/* Last-PSI core (mass center) pose. */
ivp_result_t ivp_world_body_get_core_pose(const ivp_world_t *world,
                                          ivp_body_h_t body,
                                          ivp_vec3r_t *out_pos,
                                          ivp_quatr_t *out_quat);

/* Direct AT core transform matrix at current world time (ivp_core_calc_at_matrix). */
ivp_result_t ivp_world_body_get_core_transform_at(const ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  ivp_transform_r_t *out_world_f_core);

ivp_result_t ivp_world_body_get_velocity(const ivp_world_t *world,
                                         ivp_body_h_t body,
                                         ivp_vec3r_t *out_linear_ws,
                                         ivp_vec3f_t *out_angular_cs);

ivp_result_t ivp_world_body_set_velocity(ivp_world_t *world,
                                         ivp_body_h_t body,
                                         const ivp_vec3r_t *linear_ws,
                                         const ivp_vec3f_t *angular_cs);

ivp_result_t ivp_world_body_add_velocity(ivp_world_t *world,
                                         ivp_body_h_t body,
                                         const ivp_vec3r_t *delta_linear_ws);

ivp_result_t ivp_world_body_add_rot_velocity(ivp_world_t *world,
                                             ivp_body_h_t body,
                                             const ivp_vec3r_t *delta_angular_cs);

ivp_result_t ivp_world_body_apply_impulse_ws(ivp_world_t *world,
                                             ivp_body_h_t body,
                                             const ivp_vec3r_t *point_ws,
                                             const ivp_vec3r_t *impulse_ws);

/* Queue an async push with precomputed core-space point and both impulse frames
 * (exact wrapper around ivp_core_async_push_core). */
ivp_result_t ivp_world_body_apply_impulse_core(ivp_world_t *world,
                                               ivp_body_h_t body,
                                               const ivp_vec3f_t *point_cs,
                                               const ivp_vec3f_t *impulse_cs,
                                               const ivp_vec3f_t *impulse_ws);

/* Queue an async core-space push from a core-space lever arm and world-space
 * impulse vector, projecting through the body's AT object-to-world rotation
 * before rounding to binary32 (matches physics_RT / NeMo2). */
ivp_result_t ivp_world_body_apply_impulse_core_ws(ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  const ivp_vec3f_t *point_cs,
                                                  const ivp_vec3r_t *impulse_ws);

ivp_result_t ivp_world_body_beam(ivp_world_t *world,
                                 ivp_body_h_t body,
                                 const ivp_vec3r_t *pos_ws,
                                 const ivp_quatr_t *quat_ws,
                                 bool optimize_repeated);

ivp_result_t ivp_world_body_set_pinned(ivp_world_t *world,
                                       ivp_body_h_t body,
                                       bool pinned);
ivp_result_t ivp_world_body_set_unmovable(ivp_world_t *world,
                                          ivp_body_h_t body,
                                          bool unmovable);
ivp_result_t ivp_world_body_set_collision_enabled(ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  bool enable);
ivp_result_t ivp_world_body_set_collision_group(ivp_world_t *world,
                                                ivp_body_h_t body,
                                                int group);
ivp_result_t ivp_world_body_set_layer_mask(ivp_world_t *world,
                                           ivp_body_h_t body,
                                           uint32_t mask);
ivp_result_t ivp_world_body_set_listen_collisions(ivp_world_t *world,
                                                  ivp_body_h_t body,
                                                  bool enable);
bool         ivp_world_body_get_listen_collisions(const ivp_world_t *world,
                                                  ivp_body_h_t body);
/* Immediately revive the body into simulation (ivp_object_ensure_in_simulation_now). */
ivp_result_t ivp_world_body_wake(ivp_world_t *world, ivp_body_h_t body);
/* Queue revival for the next PSI (ivp_object_ensure_in_simulation). */
ivp_result_t ivp_world_body_ensure_in_simulation(ivp_world_t *world, ivp_body_h_t body);
bool         ivp_world_body_is_awake(const ivp_world_t *world, ivp_body_h_t body);
bool         ivp_world_body_is_phantom(const ivp_world_t *world, ivp_body_h_t body);

/* O(1) count of currently awake movable bodies. */
size_t ivp_world_awake_body_count(const ivp_world_t *world);

/* Deterministic slot-ordered list of currently awake movable bodies.
 * Returns total awake count (writes up to max_handles entries). */
size_t ivp_world_list_awake_bodies(const ivp_world_t *world,
                                   ivp_body_h_t *out_handles,
                                   size_t max_handles);

/* O(awake) reverse-revival-ordered list of currently awake movable bodies
 * (most recently revived first; matches CKIpionManager pose publication order). */
size_t ivp_world_list_awake_bodies_revival_order(const ivp_world_t *world,
                                                 ivp_body_h_t *out_handles,
                                                 size_t max_handles);

/* ── Joints (constraints, springs, constant point forces) ───────────────── */

typedef enum ivp_joint_kind {
    IVP_JOINT_BALL_SOCKET        = 1,
    IVP_JOINT_HINGE              = 2,
    IVP_JOINT_FIXED              = 3,
    IVP_JOINT_CARDAN             = 4,
    IVP_JOINT_SPRING             = 5,
    IVP_JOINT_POINT_FORCE        = 6, /* continuous force (force_ws * dt) at IVP_CP_FORCEFIELDS */
    IVP_JOINT_SLIDER             = 7, /* 2 trans + 3 rot fixed, optional linear limit along axis */
    IVP_JOINT_BALL_SOCKET_TENSE  = 8, /* two-anchor pre-tensioned ball socket */
    IVP_JOINT_CORE_IMPULSE_FORCE = 9  /* per-PSI core-space impulse at IVP_CP_ACTUATOR (no auto-wake) */
} ivp_joint_kind_t;

typedef struct ivp_joint_desc {
    ivp_joint_kind_t kind;
    ivp_body_h_t     body_a; /* reference body (may be invalid = world) */
    ivp_body_h_t     body_b; /* attached body (for force kinds, falls back to body_a if invalid) */

    /* Constraint / spring / force anchors and axis.
     * ivp_joint_desc_init() defaults use_world_anchor to true for constraints
     * and false for SPRING / POINT_FORCE / CORE_IMPULSE_FORCE. */
    bool        use_world_anchor;   /* true: anchor_ws (+ anchor_b_ws / axis_ws); false: object/core space */
    ivp_vec3r_t anchor_ws;          /* world anchor (or anchor on body_a for SPRING / BALL_SOCKET_TENSE) */
    ivp_vec3r_t anchor_b_ws;        /* world anchor on body_b (SPRING / BALL_SOCKET_TENSE with use_world_anchor) */
    ivp_vec3r_t axis_ws;            /* hinge free axis, slider slide axis, or cardan fixed axis (world space) */
    ivp_vec3r_t anchor_a_os;        /* anchor on body_a in body_a's object space */
    ivp_vec3r_t anchor_b_os;        /* anchor on body_b (or distanceAR_Ros for BALL_SOCKET_TENSE) */
    ivp_real_t  tau;                /* default: 1.0 */
    ivp_real_t  damping;            /* default: 1.0 */
    bool        axis_limited;       /* enable hinge rotation (rad) or slider translation limit */
    ivp_real_t  axis_lower;         /* lower limit bound (border_left) */
    ivp_real_t  axis_upper;         /* upper limit bound (border_right) */
    ivp_real_t  limit_stiffness;    /* 0 => IVP default (0.3) */
    ivp_real_t  break_force_threshold;
    ivp_real_t  break_torque_threshold;
    ivp_constraint_force_exceed_t force_exceed_action;

    /* Spring parameters */
    ivp_real_t  stiffness;
    ivp_real_t  spring_damping;
    ivp_real_t  rest_length;
    ivp_real_t  rel_pos_damp;
    ivp_real_t  break_max_len;      /* 0 => unbreakable */
    bool        spring_values_relative;
    bool        spring_force_only_on_stretch;

    /* Constant point / core-impulse force (use_world_anchor=false => force_pos_cs;
     * for CORE_IMPULSE_FORCE with use_world_anchor=true, anchor_ws is converted
     * to core space at creation). */
    ivp_vec3r_t force_pos_cs;
    ivp_vec3r_t force_ws;
} ivp_joint_desc_t;

void          ivp_joint_desc_init(ivp_joint_desc_t *desc, ivp_joint_kind_t kind);
ivp_joint_h_t ivp_world_create_joint(ivp_world_t *world,
                                     const ivp_joint_desc_t *desc,
                                     ivp_result_t *result);
ivp_result_t  ivp_world_destroy_joint(ivp_world_t *world, ivp_joint_h_t joint);
bool          ivp_world_joint_is_alive(const ivp_world_t *world, ivp_joint_h_t joint);
bool          ivp_world_joint_is_broken(const ivp_world_t *world, ivp_joint_h_t joint);
ivp_result_t  ivp_world_joint_set_force(ivp_world_t *world,
                                        ivp_joint_h_t joint,
                                        const ivp_vec3r_t *force_pos_cs,
                                        const ivp_vec3r_t *force_ws);

/* ── Liquids (buoyancy) ─────────────────────────────────────────────────── */

typedef struct ivp_liquid_desc {
    ivp_body_h_t phantom_body;          /* invalid => manual add/remove; valid => convert body to phantom */
    ivp_vec3r_t  surface_normal;        /* unit normal pointing OUT of liquid */
    ivp_real_t   surface_height;        /* normal . p = surface_height */
    ivp_vec3r_t  flow_velocity;         /* constant world-space current */
    ivp_real_t   fluid_density;         /* default: 0.3 */
    ivp_real_t   linear_drag;           /* default: 0.1 (pressure_damp_factor) */
    ivp_real_t   friction_damp_factor;  /* default: 0.05 */
    ivp_real_t   angular_drag;          /* default: 0.01 (ball_rot_dampening_factor) */
    ivp_real_t   torque_factor;         /* default: 1.0 */
    ivp_real_t   viscosity_factor;      /* default: 0.01 */
    ivp_real_t   viscosity_input_factor;/* default: 2.0 (suction_factor) */
    ivp_real_t   buoyancy_eps;          /* default: 1e-10 */
    bool         simulate_wing_behavior;/* default: false */
} ivp_liquid_desc_t;

void           ivp_liquid_desc_init(ivp_liquid_desc_t *desc,
                                    ivp_real_t surface_y,
                                    ivp_real_t fluid_density);
ivp_liquid_h_t ivp_world_create_liquid(ivp_world_t *world,
                                       const ivp_liquid_desc_t *desc,
                                       ivp_result_t *result);
ivp_result_t   ivp_world_destroy_liquid(ivp_world_t *world, ivp_liquid_h_t liquid);
bool           ivp_world_liquid_is_alive(const ivp_world_t *world, ivp_liquid_h_t liquid);
ivp_result_t   ivp_world_liquid_add_body(ivp_world_t *world,
                                         ivp_liquid_h_t liquid,
                                         ivp_body_h_t body);
ivp_result_t   ivp_world_liquid_remove_body(ivp_world_t *world,
                                            ivp_liquid_h_t liquid,
                                            ivp_body_h_t body);

#if IVP_ENABLE_TERRAIN
/* ── Mutable tiled terrain (voxel / heightfield, CoW snapshot compatible) ─ */

typedef struct ivp_terrain_desc {
    uint64_t       client_id;
    uint32_t       tiles_x;
    uint32_t       tiles_y;
    uint32_t       tiles_z;
    float          origin_os[3];
    float          tile_size[3];
    ivp_vec3r_t    position;
    ivp_quatr_t    orientation;
    ivp_material_t material;
    int            collision_group;
    uint32_t       layer_mask;
    bool           listen_collisions;
} ivp_terrain_desc_t;

/* Builder callback invoked by ivp_world_terrain_update_region for each dirty
 * tile (tx, ty, tz). Returns a newly created or retained immutable tile asset
 * (ownership of 1 ref is consumed by the update call — caller does not release
 * it after returning it), or NULL if the tile is now empty.
 * The world must remain alive. Creating bodies and editing unrelated bodies
 * is allowed. Stepping or restoring this world, or modifying or destroying
 * any terrain being built (including through its backing body), returns
 * IVP_ERR_INVALID_STATE until the corresponding callback returns. */
typedef ivp_terrain_tile_asset_t *(*ivp_terrain_tile_builder_fn)(
    uint32_t tx,
    uint32_t ty,
    uint32_t tz,
    const float tile_min_os[3],
    const float tile_max_os[3],
    void *user_ctx);

typedef struct ivp_terrain_update_stats {
    uint32_t tiles_updated;
    uint32_t invalidated_contacts;
    uint32_t invalidated_mindists;
    uint32_t woken_bodies;
} ivp_terrain_update_stats_t;

typedef struct ivp_terrain_stats {
    uint32_t                   tiles_x;
    uint32_t                   tiles_y;
    uint32_t                   tiles_z;
    uint32_t                   populated_tiles;
    uint32_t                   total_ledges;
    ivp_terrain_update_stats_t last_update;
} ivp_terrain_stats_t;

void            ivp_terrain_desc_init(ivp_terrain_desc_t *desc);
ivp_terrain_h_t ivp_world_create_terrain(ivp_world_t *world,
                                         const ivp_terrain_desc_t *desc,
                                         ivp_result_t *result);
ivp_result_t    ivp_world_destroy_terrain(ivp_world_t *world,
                                          ivp_terrain_h_t terrain);
bool            ivp_world_terrain_is_alive(const ivp_world_t *world,
                                           ivp_terrain_h_t terrain);
size_t          ivp_world_terrain_count(const ivp_world_t *world);
ivp_body_h_t    ivp_world_terrain_get_body(const ivp_world_t *world,
                                           ivp_terrain_h_t terrain);

/* Replace one tile (retained by the world; NULL clears the tile), surgically
 * invalidating only contacts/mindists touching the old tile and waking only
 * overlapping bodies. A body whose step under way leads into the new tile stays
 * where the last PSI put it, with its velocity, and collides in the next step.
 * The engine does not push out a body that already overlaps the tile there.
 * IVP_ERR_OUT_OF_MEMORY with the new tile in place (ivp_world_terrain_get_tile)
 * means that the arena ran out during the edit, as for ivp_world_step_psi:
 * contacts with the tile may be missing. Restore an earlier snapshot. */
ivp_result_t ivp_world_terrain_set_tile(ivp_world_t *world,
                                        ivp_terrain_h_t terrain,
                                        uint32_t tx,
                                        uint32_t ty,
                                        uint32_t tz,
                                        ivp_terrain_tile_asset_t *tile,
                                        ivp_terrain_update_stats_t *out_stats);

/* Borrowed pointer to the current immutable tile asset at (tx, ty, tz), or NULL. */
ivp_terrain_tile_asset_t *ivp_world_terrain_get_tile(const ivp_world_t *world,
                                                     ivp_terrain_h_t terrain,
                                                     uint32_t tx,
                                                     uint32_t ty,
                                                     uint32_t tz);

/* Batch-update all tiles overlapping world-space AABB [dirty_min_ws, dirty_max_ws].
 * Invokes builder_cb(tx, ty, tz, tile_min_os, tile_max_os, user_ctx) for each
 * dirty tile (outside the arena lock), then atomically invalidates dirty local
 * contacts/mindists, swaps all updated tiles, refits the 4-way Tile QBVH, and
 * wakes ONLY bodies (and softbodies) overlapping the modified region. An arena
 * that runs out is reported as by ivp_world_terrain_set_tile. */
ivp_result_t ivp_world_terrain_update_region(ivp_world_t *world,
                                             ivp_terrain_h_t terrain,
                                             const ivp_vec3r_t *dirty_min_ws,
                                             const ivp_vec3r_t *dirty_max_ws,
                                             ivp_terrain_tile_builder_fn builder_cb,
                                             void *user_ctx,
                                             ivp_terrain_update_stats_t *out_stats);

ivp_result_t ivp_world_terrain_get_stats(const ivp_world_t *world,
                                         ivp_terrain_h_t terrain,
                                         ivp_terrain_stats_t *out_stats);
#endif /* IVP_ENABLE_TERRAIN */

/* ── Owned event ring buffer (zero raw callbacks) ───────────────────────── */

#define IVP_WORLD_EVENT_FLAG_LISTEN_A 0x01u /* body_a had listen_collisions enabled */
#define IVP_WORLD_EVENT_FLAG_LISTEN_B 0x02u /* body_b had listen_collisions enabled */

typedef enum ivp_world_event_kind {
    IVP_WORLD_EVENT_NONE               = 0,
    IVP_WORLD_EVENT_COLLISION          = 1,
    IVP_WORLD_EVENT_FRICTION_CREATED   = 2,
    IVP_WORLD_EVENT_FRICTION_DELETED   = 3,
    IVP_WORLD_EVENT_BODY_AWAKE         = 4,
    IVP_WORLD_EVENT_BODY_ASLEEP        = 5,
    IVP_WORLD_EVENT_BODY_DELETED       = 6,
    IVP_WORLD_EVENT_JOINT_BROKEN       = 7
#if IVP_ENABLE_SOFTBODY
    ,
    IVP_WORLD_EVENT_SOFT_TORN          = 8,
    IVP_WORLD_EVENT_SOFT_ANCHOR_BROKEN = 9
#endif
} ivp_world_event_kind_t;

typedef struct ivp_world_event {
    ivp_world_event_kind_t kind;
    uint32_t               flags;             /* IVP_WORLD_EVENT_FLAG_* */
    uint64_t               sequence;
    ivp_time_t             time;
#if IVP_ENABLE_SOFTBODY
    union {
        ivp_body_h_t       body_a;
        ivp_soft_h_t       soft;
    };
    ivp_body_h_t           body_b;
    union {
        ivp_joint_h_t       joint;
        ivp_soft_anchor_h_t soft_anchor;
    };
    uint32_t               soft_element_index; /* torn tet/tri/edge or anchor node index */
#else
    ivp_body_h_t           body_a;
    ivp_body_h_t           body_b;
    ivp_joint_h_t          joint;
#endif
    uint64_t               client_id_a;
    uint64_t               client_id_b;
    ivp_vec3r_t            contact_point_ws;
    ivp_vec3r_t            contact_normal_ws;
    ivp_vec3r_t            contact_speed_ws;  /* surface velocity of body_b relative to body_a */
    ivp_real_t             speed_or_force;
} ivp_world_event_t;

/* Drain up to max_events from the world's event ring buffer in FIFO order. */
size_t   ivp_world_poll_events(ivp_world_t *world,
                               ivp_world_event_t *out_events,
                               size_t max_events);
size_t   ivp_world_pending_event_count(const ivp_world_t *world);
uint64_t ivp_world_dropped_event_count(const ivp_world_t *world);
void     ivp_world_clear_events(ivp_world_t *world);

/* ── Cross-thread zero-replay atomic CoW snapshots ──────────────────────── */

typedef struct ivp_world_snapshot_stats {
    size_t     used_bytes;         /* live arena bytes captured */
    size_t     page_size;          /* CoW block size (4096 B) */
    size_t     total_pages;        /* total 4 KiB pages in this snapshot */
    size_t     shared_pages;       /* pages inherited atomically from parent without copy */
    size_t     unique_bytes;       /* freshly allocated page payload bytes */
    size_t     snapshot_own_bytes; /* host bytes owned uniquely by this snapshot */
    size_t     retained_shapes;    /* immutable shapes + soft meshes pinned by this snapshot */
#if IVP_ENABLE_TERRAIN
    size_t     retained_tile_assets; /* immutable terrain tile assets pinned by this snapshot */
#endif
    uint64_t   psi_count;
    ivp_time_t time;
} ivp_world_snapshot_stats_t;

/* Capture an immutable, read-only, thread-safe CoW snapshot of world.
 * Deduplicates pages against world's last captured/restored snapshot.
 * Returned snapshot has refcount 1; release with ivp_world_snapshot_release(). */
ivp_world_snapshot_t *ivp_world_capture(ivp_world_t *world, ivp_result_t *result);

/* Capture an immutable CoW snapshot deduplicating pages against an explicit
 * parent snapshot (if parent is NULL, falls back to world's last snapshot). */
ivp_world_snapshot_t *ivp_world_capture_with_parent(ivp_world_t *world,
                                                    const ivp_world_snapshot_t *parent,
                                                    ivp_result_t *result);

/* Read-only compatibility check: returns IVP_OK when snap can be restored into
 * world, without mutating live bytes or committing memory. */
ivp_result_t ivp_world_validate_snapshot(const ivp_world_t *world,
                                         const ivp_world_snapshot_t *snap);

/* Two-phase restore preparation: validates snap, commits backing arena pages,
 * and reserves host shape slots without modifying live world bytes.  Once this
 * returns IVP_OK, ivp_world_restore(world, snap) is guaranteed not to fail. */
ivp_result_t ivp_world_prepare_restore(ivp_world_t *world,
                                       const ivp_world_snapshot_t *snap);

/* The prepared snapshot is pinned until restore, another preparation,
 * explicit discard, or world destruction. No live arena bytes are changed. */
#define IVP_WORLD_PREPARED_CACHE 1
void ivp_world_discard_prepared(ivp_world_t *world);
size_t ivp_world_restore_workspace_bytes(const ivp_world_t *world);

/* Zero-allocation canonical full-byte equality check between world's live state
 * and snap (succeeds even across different virtual addresses when portable). */
bool ivp_world_matches_snapshot(const ivp_world_t *world,
                                const ivp_world_snapshot_t *snap);

/* Restore world to snap with zero replay.  A portable snap (see below) may
 * have been captured from any ivp_world_t on any thread at any virtual
 * address; any snap may be restored into the world it was captured from.
 * Multiple threads may restore the same snap into their own worlds
 * concurrently.
 * If snap is invalid or exceeds world's arena capacity, world is left
 * completely unchanged and an error result is returned:
 * IVP_ERR_CAPACITY_EXCEEDED when snap does not fit, IVP_ERR_INVALID_STATE
 * when snap is not portable and world is not the one it was captured from.
 *
 * Restoring into another world moves the world's internal pointers.  They
 * are found conservatively: every aligned word whose value lies inside the
 * source world's arena is treated as a pointer.  Portable snapshots come from
 * arenas placed so that only an implausible value collides (a subnormal
 * double, or an int32 near INT_MIN followed by one specific integer); such a
 * value stored in body state would still be corrupted by a cross-world
 * restore.  Client ids and events are excluded and never collide. */
ivp_result_t ivp_world_restore(ivp_world_t *world,
                               const ivp_world_snapshot_t *snap);

/* True when snap may be restored into any world of this process.  False on
 * 32-bit targets (including WebAssembly), for worlds whose arena_capacity
 * exceeds 2 GiB, and when the OS did not grant the arena an address in the
 * relocation window (e.g. a reduced 64-bit address space): such a snapshot
 * restores only into the world it was captured from. */
bool ivp_world_snapshot_is_portable(const ivp_world_snapshot_t *snap);

ivp_world_snapshot_t *ivp_world_snapshot_retain(ivp_world_snapshot_t *snap);
void                  ivp_world_snapshot_release(ivp_world_snapshot_t *snap);
void                  ivp_world_snapshot_get_stats(const ivp_world_snapshot_t *snap,
                                                   ivp_world_snapshot_stats_t *out);

#if IVP_ENABLE_SOFTBODY
/* ── Zero-raw-pointer Soft Bodies (CoW snapshot compatible) ─────────────── */

typedef struct ivp_world_soft_desc {
    uint64_t            client_id;
    ivp_soft_mesh_t    *mesh;             /* required (retained by world & snapshots) */
    ivp_transform_r_t   world_from_mesh;
    ivp_soft_material_t material;
    int                 collision_group;
    uint32_t            layer_mask;
    int                 substeps_per_psi;
    bool                self_collision;
    bool                two_way_rigid;
    bool                listen_events;    /* emit SOFT_TORN / SOFT_ANCHOR_BROKEN events */
} ivp_world_soft_desc_t;

void                ivp_world_soft_desc_init(ivp_world_soft_desc_t *desc);
ivp_soft_h_t        ivp_world_create_softbody(ivp_world_t *world,
                                              const ivp_world_soft_desc_t *desc,
                                              ivp_result_t *result);
ivp_result_t        ivp_world_destroy_softbody(ivp_world_t *world,
                                               ivp_soft_h_t soft);
bool                ivp_world_softbody_is_alive(const ivp_world_t *world,
                                                ivp_soft_h_t soft);
size_t              ivp_world_softbody_count(const ivp_world_t *world);

ivp_soft_anchor_h_t ivp_world_attach_soft_node(ivp_world_t *world,
                                               ivp_soft_h_t soft,
                                               uint32_t node_index,
                                               ivp_body_h_t rigid_body,
                                               const ivp_vec3r_t *anchor_ws,
                                               ivp_real_t compliance,
                                               ivp_real_t break_force,
                                               ivp_result_t *result);
ivp_result_t        ivp_world_detach_soft_anchor(ivp_world_t *world,
                                                 ivp_soft_anchor_h_t anchor);
bool                ivp_world_soft_anchor_is_alive(const ivp_world_t *world,
                                                   ivp_soft_anchor_h_t anchor);

ivp_result_t        ivp_world_softbody_set_wind(ivp_world_t *world,
                                                ivp_soft_h_t soft,
                                                const ivp_vec3r_t *wind_velocity_ws,
                                                ivp_real_t drag_coeff,
                                                ivp_real_t lift_coeff);
void                ivp_world_softbody_apply_explosion(ivp_world_t *world,
                                                       const ivp_vec3r_t *center_ws,
                                                       ivp_real_t radius,
                                                       ivp_real_t peak_pressure_pa);
ivp_result_t        ivp_world_softbody_add_node_impulse(ivp_world_t *world,
                                                        ivp_soft_h_t soft,
                                                        uint32_t node_index,
                                                        const ivp_vec3r_t *impulse_ws);
ivp_result_t        ivp_world_softbody_get_stats(const ivp_world_t *world,
                                                 ivp_soft_h_t soft,
                                                 ivp_softbody_stats_t *out_stats);
ivp_result_t        ivp_world_softbody_get_render_view_at(ivp_world_t *world,
                                                          ivp_soft_h_t soft,
                                                          ivp_time_t at_time,
                                                          ivp_softbody_render_view_t *out_view);
bool                ivp_world_softbody_raycast_at(ivp_world_t *world,
                                                  ivp_time_t at_time,
                                                  const ivp_vec3r_t *start_ws,
                                                  const ivp_vec3r_t *dir_unit_ws,
                                                  ivp_real_t max_length,
                                                  uint32_t layer_mask,
                                                  ivp_soft_h_t *out_soft,
                                                  ivp_soft_ray_hit_t *out_hit);
#endif

#if IVP_ENABLE_CHARACTER
/* ── Zero-raw-pointer Up-Vector-Agnostic Character Controller (KCC) ─────── */

typedef struct ivp_world_char_desc {
    uint64_t    client_id;
    ivp_real_t  radius;
    ivp_real_t  half_height;
    ivp_real_t  mass;
    ivp_real_t  max_slope_rad;
    ivp_real_t  step_height;
    ivp_real_t  step_down_height;
    ivp_real_t  skin_width;
    ivp_real_t  max_push_force;
    ivp_real_t  gravity_scale;
    ivp_real_t  ragdoll_impact_speed;
    ivp_vec3r_t position_ws;
    ivp_real_t  yaw;
    bool        use_explicit_up;
    ivp_vec3r_t up_dir_ws;
    int         collision_group;
    uint32_t    layer_mask;
    bool        enable_softbody_coupling;
    bool        enable_rigid_push;
} ivp_world_char_desc_t;

typedef struct ivp_world_char_state {
    uint64_t                     client_id;
    ivp_vec3r_t                  position_ws;
    ivp_vec3r_t                  linear_velocity_ws;
    ivp_vec3r_t                  up_dir_ws;
    ivp_quatr_t                  orientation_ws;
    ivp_real_t                   yaw;
    ivp_character_ground_state_t ground_state;
    ivp_vec3r_t                  ground_normal_ws;
    ivp_vec3r_t                  ground_point_ws;
    ivp_vec3r_t                  ground_velocity_ws;
    ivp_spatial_hit_target_t     support_target;
    ivp_body_h_t                 support_body;
    uint64_t                     support_client_id;
#if IVP_ENABLE_SOFTBODY
    ivp_soft_h_t                 support_soft;
    uint32_t                     support_soft_element;
#endif
    bool                         active;
    bool                         is_grounded;
    bool                         is_crushed;
    bool                         ragdoll_recommended;
    ivp_real_t                   peak_impact_speed;
    ivp_vec3r_t                  last_impact_impulse_ws;
    ivp_vec3r_t                  last_impact_point_ws;
} ivp_world_char_state_t;

void         ivp_world_char_desc_init(ivp_world_char_desc_t *desc);
ivp_char_h_t ivp_world_create_character(ivp_world_t *world,
                                        const ivp_world_char_desc_t *desc,
                                        ivp_result_t *result);
ivp_result_t ivp_world_destroy_character(ivp_world_t *world, ivp_char_h_t ch);
bool         ivp_world_character_is_alive(const ivp_world_t *world, ivp_char_h_t ch);
size_t       ivp_world_character_count(const ivp_world_t *world);

ivp_result_t ivp_world_character_set_input(ivp_world_t *world,
                                           ivp_char_h_t ch,
                                           const ivp_character_input_t *input);
ivp_result_t ivp_world_character_set_up_dir(ivp_world_t *world,
                                            ivp_char_h_t ch,
                                            const ivp_vec3r_t *up_dir_ws,
                                            bool use_explicit_up);
ivp_result_t ivp_world_character_teleport(ivp_world_t *world,
                                          ivp_char_h_t ch,
                                          const ivp_vec3r_t *position_ws,
                                          ivp_real_t yaw,
                                          bool reset_velocity);
ivp_result_t ivp_world_character_set_active(ivp_world_t *world,
                                            ivp_char_h_t ch,
                                            bool active);
ivp_result_t ivp_world_character_get_state(const ivp_world_t *world,
                                           ivp_char_h_t ch,
                                           ivp_world_char_state_t *out_state);
ivp_result_t ivp_world_character_get_state_at(const ivp_world_t *world,
                                              ivp_char_h_t ch,
                                              ivp_time_t at_time,
                                              ivp_world_char_state_t *out_state);

/* One-call Active Ragdoll handoff: spawns a dynamic capsule body (or uses
 * optional override_shape) with the character's pose, velocity, and last
 * external impact impulse/torque, while deactivating or destroying the KCC. */
ivp_body_h_t ivp_world_character_handoff_to_body(ivp_world_t *world,
                                                 ivp_char_h_t ch,
                                                 ivp_shape_t *override_shape,
                                                 uint64_t ragdoll_client_id,
                                                 bool destroy_character,
                                                 ivp_result_t *result);
#endif /* IVP_ENABLE_CHARACTER */

/* ── AT-synchronized spatial queries (zero raw pointers) ────────────────── */

typedef struct ivp_world_spatial_filter {
    uint32_t     flags;           /* ivp_spatial_query_flags_t bitmask */
    uint32_t     layer_mask;      /* 0xFFFFFFFF = all layers */
    int          collision_group; /* non-zero skips same group */
    ivp_body_h_t ignore_body;     /* optional rigid body to skip */
#if IVP_ENABLE_SOFTBODY
    ivp_soft_h_t ignore_soft;     /* optional soft body to skip */
#endif
#if IVP_ENABLE_CHARACTER
    ivp_char_h_t ignore_char;     /* optional character controller to skip */
#endif
} ivp_world_spatial_filter_t;

static inline void ivp_world_spatial_filter_init(ivp_world_spatial_filter_t *f)
{
    if (!f) return;
    f->flags = IVP_SPATIAL_DEFAULT_ALL;
    f->layer_mask = 0xFFFFFFFFu;
    f->collision_group = 0;
    f->ignore_body = ivp_body_invalid();
#if IVP_ENABLE_SOFTBODY
    f->ignore_soft = ivp_soft_invalid();
#endif
#if IVP_ENABLE_CHARACTER
    f->ignore_char = ivp_char_invalid();
#endif
}

typedef struct ivp_world_shapecast_hit {
    ivp_spatial_hit_target_t target;
    ivp_real_t               toi;
    ivp_real_t               distance;
    ivp_vec3r_t              hit_point_ws;
    ivp_vec3r_t              hit_normal_ws;
    bool                     initially_overlapping;
    ivp_real_t               penetration_depth;
    ivp_body_h_t             body;
    uint64_t                 client_id;
#if IVP_ENABLE_SOFTBODY
    ivp_soft_h_t             soft;
#endif
#if IVP_ENABLE_CHARACTER
    ivp_char_h_t             ch;
#endif
    uint32_t                 element_index;
} ivp_world_shapecast_hit_t;

typedef struct ivp_world_collide_shape_hit {
    ivp_spatial_hit_target_t target;
    ivp_real_t               penetration_depth;
    ivp_vec3r_t              point_on_query_ws;
    ivp_vec3r_t              point_on_target_ws;
    ivp_vec3r_t              normal_ws;
    ivp_body_h_t             body;
    uint64_t                 client_id;
#if IVP_ENABLE_SOFTBODY
    ivp_soft_h_t             soft;
#endif
#if IVP_ENABLE_CHARACTER
    ivp_char_h_t             ch;
#endif
    uint32_t                 element_index;
} ivp_world_collide_shape_hit_t;

typedef struct ivp_world_overlap_entry {
    ivp_spatial_hit_target_t target;
    ivp_body_h_t             body;
    uint64_t                 client_id;
#if IVP_ENABLE_SOFTBODY
    ivp_soft_h_t             soft;
#endif
#if IVP_ENABLE_CHARACTER
    ivp_char_h_t             ch;
#endif
} ivp_world_overlap_entry_t;

bool ivp_world_raycast_at(const ivp_world_t *world,
                          ivp_time_t at_time,
                          const ivp_vec3r_t *start_ws,
                          const ivp_vec3r_t *dir_unit_ws,
                          ivp_real_t max_distance,
                          const ivp_world_spatial_filter_t *filter,
                          ivp_world_shapecast_hit_t *out_hit);

bool ivp_world_shapecast_at(const ivp_world_t *world,
                            ivp_time_t at_time,
                            const ivp_query_shape_t *shape,
                            const ivp_transform_r_t *start_pose_ws,
                            const ivp_vec3r_t *dir_unit_ws,
                            ivp_real_t max_distance,
                            const ivp_world_spatial_filter_t *filter,
                            ivp_world_shapecast_hit_t *out_hit);

size_t ivp_world_collide_shape_at(const ivp_world_t *world,
                                  ivp_time_t at_time,
                                  const ivp_query_shape_t *shape,
                                  const ivp_transform_r_t *pose_ws,
                                  const ivp_world_spatial_filter_t *filter,
                                  ivp_world_collide_shape_hit_t *out_hits,
                                  size_t max_hits);

size_t ivp_world_overlap_aabb_at(const ivp_world_t *world,
                                 ivp_time_t at_time,
                                 const ivp_vec3r_t *aabb_min_ws,
                                 const ivp_vec3r_t *aabb_max_ws,
                                 const ivp_world_spatial_filter_t *filter,
                                 ivp_world_overlap_entry_t *out_entries,
                                 size_t max_entries);

#ifdef __cplusplus
}
#endif

#endif /* IVP_WORLD_H */
