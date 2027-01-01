/* ivp_character_internal.h -- Private runtime structures and Priority-460
 * multiphysics bus hooks for the lazy KCC Character System.
 */
#ifndef IVP_CHARACTER_INTERNAL_H
#define IVP_CHARACTER_INTERNAL_H

#include <ivp/controllers/ivp_character.h>
#include <ivp/controllers/ivp_controller.h>
#include <ivp/containers/ivp_pvec.h>
#if IVP_ENABLE_TERRAIN
#include <ivp/geometry/ivp_surman_mutable_tiles.h>
#endif
#include "base/ivp_reloc_internal.h"
#include "dynamics/ivp_sim_internal.h"

#if IVP_ENABLE_CHARACTER

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct ivp_core;

#define IVP_CHAR_MAX_OVERLAP_CORES 16u
#define IVP_CHAR_MAX_OVERLAP_SOFTS  8u

/* Pure-numeric character state block (exempted via no_reloc_spans in CoW worlds
 * so float/double/uint64 bit patterns never trigger conservative relocation). */
typedef struct ivp_char_numeric {
    uint32_t                     slot;
    uint32_t                     generation;
    uint32_t                     prev_live, next_live; /* creation order across slot reuse */
    uint64_t                     create_seq;
    uint8_t                      alive;
    uint8_t                      active;
    uint8_t                      use_explicit_up;
    uint8_t                      enable_softbody_coupling;
    uint8_t                      enable_rigid_push;
    uint8_t                      is_grounded;
    uint8_t                      is_crushed;
    uint8_t                      ragdoll_recommended;
    uint8_t                      has_support_pose;
    uint8_t                      step_up_cooldown;
    uint8_t                      stepped_in_bus;
    uint8_t                      assigned_to_bus;
    uint8_t                      was_grounded_psi;
    uint8_t                      pad0[3];

    int                          collision_group;
    uint32_t                     layer_mask;

    double                       radius;
    double                       half_height;
    double                       mass;
    double                       max_slope_rad;
    double                       cos_max_slope;
    double                       step_height;
    double                       step_down_height;
    double                       snap_remaining; /* remaining descent from last supported pose */
    double                       skin_width;
    double                       max_push_force;
    double                       gravity_scale;
    double                       ragdoll_impact_speed;

    /* Current PSI end pose & velocity + parallel-transported heading reference */
    double                       pos_ws[3];
    double                       vel_ws[3];        /* relative to the ground while grounded */
    double                       launch_vel_ws[3]; /* airborne: tangential velocity of the ground left */
    double                       up_dir_ws[3];
    double                       basis_fwd_ws[3];
    double                       yaw;

    /* Previous PSI start pose (for read-only AT sub-PSI interpolation) */
    double                       prev_pos_ws[3];
    double                       prev_up_ws[3];
    double                       prev_basis_fwd_ws[3];
    double                       prev_yaw;
    uint8_t                      has_prev_psi;
    uint8_t                      pad1[7];

    /* Caller input */
    double                       desired_vel_ws[3];
    double                       jump_speed;
    double                       yaw_rate;
    uint8_t                      jump_requested;
    uint8_t                      pad2[7];

    /* Ground / support tracking */
    ivp_character_ground_state_t ground_state;
    ivp_spatial_hit_target_t     support_target;
    double                       ground_normal_ws[3];
    double                       ground_point_ws[3];
    double                       ground_velocity_ws[3];
    double                       ground_grip; /* 0..1: share of that velocity kept on leaving */
    double                       support_yaw_rate;
    double                       support_local_pos[3]; /* the contact point on it */
    double                       support_arm_ws[3];    /* from there to the character */
    double                       support_prev_rot[9];
    double                       support_prev_pos[3];
    double                       support_carried_yaw; /* turned with the support since that pose */
    double                       psi_elapsed;         /* substeps of this PSI so far */
    double                       leave_ride_ws[3];    /* left it in this PSI: motion with it before */
    double                       step_ahead;          /* moved ahead of the walk onto steps */
    double                       step_dir_ws[3];      /* in this direction */
#if IVP_ENABLE_SOFTBODY
    ivp_softbody_handle_t        support_softbody;
    uint32_t                     support_soft_element;
    uint32_t                     support_tear_count;
    uint32_t                     support_face_nodes[3];
    uint32_t                     overlap_soft_count;
    uint32_t                     overlap_soft_slots[IVP_CHAR_MAX_OVERLAP_SOFTS];
    double                       support_soft_bary[3];
    double                       support_soft_prev_pt[3];
#endif

    /* Impact & ragdoll diagnostics (cleared at start of every PSI) */
    double                       peak_impact_speed;
    double                       incoming_velocity_ws[3];
    double                       last_impact_impulse_ws[3];
    double                       last_impact_point_ws[3];
} ivp_char_numeric_t;

typedef struct ivp_char_inst {
    /* Arena pointers relocated automatically across CoW worlds; scrubbed on delete
     * (overlap_cores is transient per-PSI and zeroed at end of PSI). */
    struct ivp_object  *support_obj;
#if IVP_ENABLE_TERRAIN
    /* Borrowed from the immutable tile while it is pinned by the world. */
    const ivp_compact_edge_t *support_edge;
#endif
    void               *client_data;
    struct ivp_core    *overlap_cores[IVP_CHAR_MAX_OVERLAP_CORES];
    uint32_t            overlap_core_count;
    ivp_char_numeric_t  num;
} ivp_char_inst_t;

/* Priority-460 bus controller for rigid-coupled characters not sharing a
 * softbody multiphysics island. */
typedef struct ivp_char_bus_ctrl {
    ivp_sim_ctrl_t          base; /* MUST be first */
    struct ivp_environment *env;
    ivp_pvec_t              controlled_cores;
    uint32_t               *char_slots;
    uint32_t                char_count;
    uint32_t                char_cap;
    bool                    attached;
} ivp_char_bus_ctrl_t;

typedef struct ivp_char_system {
    ivp_char_inst_t      *chars;
    uint32_t              cap;
    uint32_t              first_live, last_live;
    uint32_t              count;
    uint64_t              next_create_seq;
    ivp_char_bus_ctrl_t **bus_ctrls;
    uint32_t              bus_ctrl_count;
    uint32_t              bus_ctrl_cap;
} ivp_char_system_t;

/* Synchronous rigid-impulse sink used by the Priority-460 multiphysics bus so
 * KCC impulses accumulate directly into shadow rigid proxies / synchronous
 * core->speed & core->rot_speed without touching async speed_change. */
typedef struct ivp_char_rigid_access {
    void  *ctx;
    void   (*impulse)(void *ctx, struct ivp_object *obj,
                      const double pt_ws[3], const double imp_ws[3]);
    /* Velocity of the body along `dir_ws` at a point, earlier impulses included */
    double (*speed_along)(void *ctx, const struct ivp_object *obj,
                          const double pt_ws[3], const double dir_ws[3]);
} ivp_char_rigid_access_t;

double ivp_char_core_speed_along(void *ctx, const struct ivp_object *obj,
                                 const double pt_ws[3], const double dir_ws[3]);

/* Step one character for one substep `sub_dt` inside the Priority-460 bus
 * (or post_sim_units for pure static/airborne characters). `rigid` is NULL to
 * act on the cores directly. */
void ivp_char_step_substep(struct ivp_environment *env,
                           uint32_t char_slot,
                           double sub_dt,
                           bool is_first_substep,
                           const ivp_char_rigid_access_t *rigid);

/* PSI lifecycle hooks orchestrated by ivp_environment.c:
 *   1. ivp_char_system_begin_psi      : snapshot prev pose, clear stale impact, probe overlaps
 *   2. ivp_soft_system_pre_psi        : merges overlapping chars into Priority-460 mp_bus islands
 *   3. ivp_char_system_attach_buses   : attaches Priority-460 char buses for rigid-only chars
 *   4. sim_units_mgr_simulate         : runs Priority-460 unified interleaved substep loops
 *   5. ivp_soft_system_post_sim_units : runs free soft+char interleaved substep loops
 *   6. ivp_char_system_post_sim_units : steps remaining static-only chars & clears transient refs
 *   7. ivp_char_system_follow_supports: after integration, moves riders with their bodies to the
 *                                       end of the PSI */
void ivp_char_system_begin_psi(struct ivp_environment *env);
void ivp_char_system_attach_buses(struct ivp_environment *env);
void ivp_char_system_post_sim_units(struct ivp_environment *env);
void ivp_char_system_follow_supports(struct ivp_environment *env);
void ivp_char_system_reset_time(struct ivp_environment *env, ivp_time_t offset);
void ivp_char_system_destroy(struct ivp_environment *env);
void ivp_char_system_on_object_deleted(struct ivp_environment *env,
                                       struct ivp_object *obj);
#if IVP_ENABLE_TERRAIN
void ivp_char_system_on_tile_replaced(struct ivp_object *terrain_obj,
                                      const ivp_terrain_tile_asset_t *old_tile);
#endif
#if IVP_ENABLE_SOFTBODY
void ivp_char_system_on_softbody_deleted(struct ivp_environment *env,
                                         ivp_softbody_handle_t handle);
#endif

/* Strictly read-only AT capsule pose & AABB evaluation for spatial queries. */
bool ivp_char_eval_capsule_at(const struct ivp_environment *env,
                              uint32_t slot,
                              ivp_time_t at_time,
                              bool live_substep,
                              ivp_transform_r_t *out_pose,
                              double *out_radius,
                              double *out_half_height,
                              double out_aabb_min[3],
                              double out_aabb_max[3]);

/* Read-only helper returning character filter attributes for handoff/queries. */
bool ivp_char_get_collision_filter(const struct ivp_environment *env,
                                   ivp_character_handle_t handle,
                                   int *out_collision_group,
                                   uint32_t *out_layer_mask);

/* Collect pure-numeric spans for CoW cross-world snapshot relocation safety. */
size_t ivp_char_system_collect_no_reloc_spans(const struct ivp_environment *env,
                                              uintptr_t arena_base,
                                              size_t arena_used,
                                              ivp_no_reloc_span_t *out,
                                              size_t cap);

/* Deterministic FNV-1a folding of one character for ivp_world_state_hash. */
uint64_t ivp_char_system_hash_char(const struct ivp_environment *env,
                                   ivp_character_handle_t handle,
                                   uint64_t seed);

#endif /* IVP_ENABLE_CHARACTER */

#endif /* IVP_CHARACTER_INTERNAL_H */
