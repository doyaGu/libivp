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
 *      refcounted ivp_world_snapshot_t composed of canonical 4 KiB CoW pages.
 *      Unchanged pages are shared atomically across snapshots (even across
 *      different worker threads).  Any worker thread may restore a portable
 *      snapshot into its own ivp_world_t via ivp_world_restore() with zero
 *      replay and bit-exact simulation parity (see ivp_world_restore for
 *      the limits of cross-world restores).
 */
#ifndef IVP_WORLD_H
#define IVP_WORLD_H

#include <ivp/base/ivp_result.h>
#include <ivp/base/ivp_time.h>
#include <ivp/base/ivp_types.h>
#include <ivp/controllers/ivp_constraint_types.h>
#include <ivp/dynamics/ivp_anomaly_manager.h>
#include <ivp/dynamics/ivp_core.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/geometry/ivp_compact_surface.h>
#include <ivp/geometry/ivp_surman.h>
#include <ivp/math/ivp_quat.h>
#include <ivp/math/ivp_vec3.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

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

/* ── Immutable refcounted shapes (shared across threads & snapshots) ────── */

typedef enum ivp_shape_kind {
    IVP_SHAPE_BALL    = 1,
    IVP_SHAPE_POLYGON = 2
} ivp_shape_kind_t;

/* Create an immutable ball shape with radius > 0 (refcount starts at 1). */
ivp_shape_t *ivp_shape_create_ball(ivp_real_t radius, ivp_result_t *result);

/* Create an immutable polygon shape wrapping a compact surface (refcount 1).
 * Automatically builds the 4-way QBVH on multi-ledge surfaces.
 * If take_ownership is true, ivp_compact_surface_free() is called when the
 * shape's last reference is released; otherwise surface must outlive all
 * worlds and snapshots referencing this shape. */
ivp_shape_t *ivp_shape_create_polygon(ivp_compact_surface_t *surface,
                                      bool take_ownership,
                                      ivp_result_t *result);

ivp_shape_t *ivp_shape_retain(ivp_shape_t *shape);
void         ivp_shape_release(ivp_shape_t *shape);

ivp_shape_kind_t    ivp_shape_kind(const ivp_shape_t *shape);
ivp_real_t          ivp_shape_ball_radius(const ivp_shape_t *shape);
const ivp_surman_t *ivp_shape_surman(const ivp_shape_t *shape);

/* ── World configuration & lifecycle ────────────────────────────────────── */

typedef struct ivp_world_config {
    ivp_vec3r_t          gravity;                /* default: (0, 9.83, 0) */
    ivp_real_t           delta_psi_time;         /* default: 1/66 s */
    ivp_freeze_params_t  freeze_params;
    ivp_anomaly_config_t anomaly_config;
    size_t               arena_capacity;         /* 0 => default (16 MiB 64-bit / 4 MiB 32-bit) */
    uint32_t             initial_body_capacity;  /* default: 64 */
    uint32_t             initial_joint_capacity; /* default: 32 */
    bool                 clear_scratch_arenas;   /* default: true (clears short_term_mem/sim_unit_mem) */
    bool                 record_events;          /* default: true */
} ivp_world_config_t;

void         ivp_world_config_init(ivp_world_config_t *cfg);
ivp_world_t *ivp_world_create(const ivp_world_config_t *cfg, ivp_result_t *result);
void         ivp_world_destroy(ivp_world_t *world);

/* Simulation stepping */
ivp_result_t ivp_world_step_psi(ivp_world_t *world);
ivp_result_t ivp_world_step_dtime(ivp_world_t *world, ivp_real_t elapsed_time);

/* World queries / settings */
ivp_time_t ivp_world_time(const ivp_world_t *world);
uint64_t   ivp_world_psi_count(const ivp_world_t *world);
void       ivp_world_set_gravity(ivp_world_t *world, const ivp_vec3r_t *gravity);
void       ivp_world_get_gravity(const ivp_world_t *world, ivp_vec3r_t *out_gravity);
void       ivp_world_set_collision_tolerance(ivp_world_t *world, ivp_real_t tolerance);
size_t     ivp_world_memory_used(const ivp_world_t *world);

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

/* Interpolated AT object pose (object frame in world space). */
ivp_result_t ivp_world_body_get_pose(const ivp_world_t *world,
                                     ivp_body_h_t body,
                                     ivp_vec3r_t *out_pos,
                                     ivp_quatr_t *out_quat);

/* Last-PSI core (mass center) pose. */
ivp_result_t ivp_world_body_get_core_pose(const ivp_world_t *world,
                                          ivp_body_h_t body,
                                          ivp_vec3r_t *out_pos,
                                          ivp_quatr_t *out_quat);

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
ivp_result_t ivp_world_body_wake(ivp_world_t *world, ivp_body_h_t body);
bool         ivp_world_body_is_awake(const ivp_world_t *world, ivp_body_h_t body);

/* Deterministic slot-ordered list of currently awake movable bodies.
 * Returns total awake count (writes up to max_handles entries). */
size_t ivp_world_list_awake_bodies(const ivp_world_t *world,
                                   ivp_body_h_t *out_handles,
                                   size_t max_handles);

/* ── Joints (constraints, springs, constant point forces) ───────────────── */

typedef enum ivp_joint_kind {
    IVP_JOINT_BALL_SOCKET = 1,
    IVP_JOINT_HINGE       = 2,
    IVP_JOINT_FIXED       = 3,
    IVP_JOINT_CARDAN      = 4,
    IVP_JOINT_SPRING      = 5,
    IVP_JOINT_POINT_FORCE = 6
} ivp_joint_kind_t;

typedef struct ivp_joint_desc {
    ivp_joint_kind_t kind;
    ivp_body_h_t     body_a; /* reference body (may be invalid = world) */
    ivp_body_h_t     body_b; /* attached body */

    /* Constraint anchors/axis */
    bool        use_world_anchor;   /* true: anchor_ws/axis_ws; false: anchor_a_os/anchor_b_os */
    ivp_vec3r_t anchor_ws;
    ivp_vec3r_t axis_ws;            /* hinge free axis or cardan fixed axis (world space) */
    ivp_vec3r_t anchor_a_os;
    ivp_vec3r_t anchor_b_os;
    ivp_real_t  tau;                /* default: 1.0 */
    ivp_real_t  damping;            /* default: 1.0 */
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

    /* Constant point force (applied to body_b at force_pos_cs with force_ws) */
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
    ivp_vec3r_t surface_normal;       /* unit normal pointing OUT of liquid */
    ivp_real_t  surface_height;       /* normal . p = surface_height */
    ivp_vec3r_t flow_velocity;        /* constant world-space current */
    ivp_real_t  fluid_density;        /* default: 0.3 */
    ivp_real_t  linear_drag;          /* default: 0.1 */
    ivp_real_t  friction_damp_factor; /* default: 0.05 */
    ivp_real_t  angular_drag;         /* default: 0.01 */
    ivp_real_t  torque_factor;        /* default: 1.0 */
    ivp_real_t  viscosity_factor;     /* default: 0.01 */
} ivp_liquid_desc_t;

void           ivp_liquid_desc_init(ivp_liquid_desc_t *desc,
                                    ivp_real_t surface_y,
                                    ivp_real_t fluid_density);
ivp_liquid_h_t ivp_world_create_liquid(ivp_world_t *world,
                                       const ivp_liquid_desc_t *desc,
                                       ivp_result_t *result);
ivp_result_t   ivp_world_destroy_liquid(ivp_world_t *world, ivp_liquid_h_t liquid);
ivp_result_t   ivp_world_liquid_add_body(ivp_world_t *world,
                                         ivp_liquid_h_t liquid,
                                         ivp_body_h_t body);
ivp_result_t   ivp_world_liquid_remove_body(ivp_world_t *world,
                                            ivp_liquid_h_t liquid,
                                            ivp_body_h_t body);

/* ── Owned event ring buffer (zero raw callbacks) ───────────────────────── */

typedef enum ivp_world_event_kind {
    IVP_WORLD_EVENT_NONE             = 0,
    IVP_WORLD_EVENT_COLLISION        = 1,
    IVP_WORLD_EVENT_FRICTION_CREATED = 2,
    IVP_WORLD_EVENT_FRICTION_DELETED = 3,
    IVP_WORLD_EVENT_BODY_AWAKE       = 4,
    IVP_WORLD_EVENT_BODY_ASLEEP      = 5,
    IVP_WORLD_EVENT_BODY_DELETED     = 6,
    IVP_WORLD_EVENT_JOINT_BROKEN     = 7
} ivp_world_event_kind_t;

typedef struct ivp_world_event {
    ivp_world_event_kind_t kind;
    uint32_t               reserved;
    uint64_t               sequence;
    ivp_time_t             time;
    ivp_body_h_t           body_a;
    ivp_body_h_t           body_b;
    ivp_joint_h_t          joint;
    uint64_t               client_id_a;
    uint64_t               client_id_b;
    ivp_vec3r_t            contact_point_ws;
    ivp_vec3r_t            contact_normal_ws;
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
    size_t     used_bytes;      /* live arena bytes captured */
    size_t     page_size;       /* CoW block size (4096 B) */
    size_t     total_pages;     /* total 4 KiB pages in this snapshot */
    size_t     shared_pages;    /* pages inherited atomically from parent without copy */
    size_t     unique_bytes;    /* freshly allocated page bytes for this capture */
    size_t     retained_shapes; /* immutable shapes pinned by this snapshot */
    uint64_t   psi_count;
    ivp_time_t time;
} ivp_world_snapshot_stats_t;

/* Capture an immutable, read-only, thread-safe CoW snapshot of world.
 * Returned snapshot has refcount 1; release with ivp_world_snapshot_release(). */
ivp_world_snapshot_t *ivp_world_capture(ivp_world_t *world, ivp_result_t *result);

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

#ifdef __cplusplus
}
#endif

#endif /* IVP_WORLD_H */
