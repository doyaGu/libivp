/* ivp_character.h -- Up-vector-agnostic Kinematic/Dynamic Hybrid Character
 * Controller (KCC).
 *
 * Features:
 *   - Multi-iteration Capsule Shapecast Collide-and-Slide via AT spatial queries
 *   - Arbitrary up_dir_ws (defaults to -normalize(gravity), works in Y-up, Y-down,
 *     sideways, or planetary spherical gravity)
 *   - EPA depenetration, opposing-normal crush detection, and fast-impact tracking
 *   - Walkable slope angle limit (max_slope_rad) with steep-slope tangential slide
 *   - Auto-Step Up (step_height) and Downhill Snap-Down (step_down_height); it walks slower
 *     after a step until the distance that the step added is made up for
 *   - Moving and rotating rigid platform + deforming softbody reference-frame following
 *   - Two-way impulse coupling onto dynamic rigid bodies (seesaws, crates) and
 *     softbodies (rope bridges, cloth) in the same PSI step; a rigid body also takes its share
 *     of the momentum of a character that lands on it
 *   - Zero-mutation AT sub-PSI pose interpolation (const & CoW snapshot safe)
 *   - One-call Active Ragdoll handoff snapshot extraction
 *
 * Lazy zero-overhead guarantee:
 *   env->pl->char_system remains NULL until the first ivp_character_create() call,
 *   introducing 0 bytes and 0 perturbation on pure rigid worlds.
 */
#ifndef IVP_CHARACTER_H
#define IVP_CHARACTER_H

#ifndef IVP_ENABLE_CHARACTER
#define IVP_ENABLE_CHARACTER 1
#endif

#ifndef IVP_ENABLE_SOFTBODY
#define IVP_ENABLE_SOFTBODY 1
#endif

#include <ivp/base/ivp_result.h>
#include <ivp/base/ivp_time.h>
#include <ivp/base/ivp_types.h>
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/math/ivp_quat.h>
#include <ivp/math/ivp_vec3.h>

#if IVP_ENABLE_SOFTBODY
#include <ivp/softbody/ivp_softbody.h>
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct ivp_environment;
struct ivp_object;

#if IVP_ENABLE_CHARACTER

/* ── Enums & configuration descriptors ──────────────────────────────────── */

typedef enum ivp_character_ground_state {
    IVP_CHAR_GROUND_AIRBORNE       = 0,
    IVP_CHAR_GROUND_ON_GROUND      = 1,
    IVP_CHAR_GROUND_ON_STEEP_SLOPE = 2,
    IVP_CHAR_GROUND_CRUSHED        = 3
} ivp_character_ground_state_t;

typedef struct ivp_character_desc {
    ivp_real_t  radius;                   /* capsule radius [m], default 0.35 */
    ivp_real_t  half_height;              /* cylinder half-height [m], default 0.55 */
    ivp_real_t  mass;                     /* character mass [kg], default 75.0 */
    ivp_real_t  max_slope_rad;            /* max walkable slope [rad], default 45 deg */
    ivp_real_t  step_height;              /* auto-step up height [m], default 0.35 */
    ivp_real_t  step_down_height;         /* downhill snap-down height [m], default 0.40 */
    ivp_real_t  skin_width;               /* sweep separation margin [m], default 0.02 */
    ivp_real_t  max_push_force;           /* max lateral rigid push force [N], default 600 */
    ivp_real_t  gravity_scale;            /* gravity multiplier, default 1.0 */
    ivp_real_t  ragdoll_impact_speed;     /* external impact speed threshold [m/s], default 8.0 */
    ivp_vec3r_t position_ws;              /* initial capsule center in world space */
    ivp_real_t  yaw;                      /* initial right-handed yaw around up_dir [rad] */
    bool        use_explicit_up;          /* false => derive up_dir = -normalize(gravity) */
    ivp_vec3r_t up_dir_ws;                /* explicit unit up vector (when use_explicit_up) */
    int         collision_group;          /* 0 = none */
    uint32_t    layer_mask;               /* default 0xFFFFFFFF */
    bool        enable_softbody_coupling; /* default true */
    bool        enable_rigid_push;        /* default true */
    void       *client_data;
} ivp_character_desc_t;

typedef struct ivp_character_input {
    /* Desired locomotion velocity (projected orthogonal to up_dir), relative
     * to the ground. In the air it adds to the velocity of the ground left. */
    ivp_vec3r_t desired_velocity_ws;
    ivp_real_t  jump_speed;          /* upward jump speed along +up_dir_ws [m/s] */
    bool        jump_requested;      /* consumed once grounded jump fires */
    ivp_real_t  yaw_rate;            /* heading angular velocity around +up_dir_ws [rad/s] */
} ivp_character_input_t;

typedef struct ivp_character_state {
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
    struct ivp_object           *support_rigid_object;
#if IVP_ENABLE_SOFTBODY
    ivp_softbody_handle_t        support_softbody;
    uint32_t                     support_soft_element;
#endif
    bool                         active;
    bool                         is_grounded;
    bool                         is_crushed;
    bool                         ragdoll_recommended;
    ivp_real_t                   peak_impact_speed;
    ivp_vec3r_t                  last_impact_impulse_ws;
    ivp_vec3r_t                  last_impact_point_ws;
} ivp_character_state_t;

typedef struct ivp_character_ragdoll_handoff {
    ivp_vec3r_t position_ws;
    ivp_quatr_t orientation_ws;
    /* Incoming velocities. Apply impact_impulse_ws once at impact_point_ws
     * using the destination body's mass and inertia. */
    ivp_vec3r_t linear_velocity_ws;
    ivp_vec3r_t angular_velocity_ws;
    ivp_vec3r_t impact_impulse_ws;
    ivp_vec3r_t impact_point_ws;
    ivp_real_t  radius;
    ivp_real_t  half_height;
    ivp_real_t  mass;
} ivp_character_ragdoll_handoff_t;

/* ── Environment-level API ──────────────────────────────────────────────── */

void ivp_character_desc_init(ivp_character_desc_t *desc);
void ivp_character_input_init(ivp_character_input_t *input);

ivp_result_t ivp_character_create(struct ivp_environment *env,
                                  const ivp_character_desc_t *desc,
                                  ivp_character_handle_t *out_handle);

ivp_result_t ivp_character_destroy(struct ivp_environment *env,
                                   ivp_character_handle_t handle);

bool   ivp_character_is_alive(const struct ivp_environment *env,
                              ivp_character_handle_t handle);

size_t ivp_character_count(const struct ivp_environment *env);

ivp_result_t ivp_character_set_input(struct ivp_environment *env,
                                     ivp_character_handle_t handle,
                                     const ivp_character_input_t *input);

ivp_result_t ivp_character_set_up_dir(struct ivp_environment *env,
                                      ivp_character_handle_t handle,
                                      const ivp_vec3r_t *up_dir_ws,
                                      bool use_explicit_up);

ivp_result_t ivp_character_teleport(struct ivp_environment *env,
                                    ivp_character_handle_t handle,
                                    const ivp_vec3r_t *position_ws,
                                    ivp_real_t yaw,
                                    bool reset_velocity);

ivp_result_t ivp_character_set_active(struct ivp_environment *env,
                                      ivp_character_handle_t handle,
                                      bool active);

ivp_result_t ivp_character_get_state(const struct ivp_environment *env,
                                     ivp_character_handle_t handle,
                                     ivp_character_state_t *out_state);

/* Read-only AT sub-PSI pose interpolation (never mutates arena memory). */
ivp_result_t ivp_character_get_state_at(const struct ivp_environment *env,
                                        ivp_character_handle_t handle,
                                        ivp_time_t at_time,
                                        ivp_character_state_t *out_state);

/* Extract kinematic + impact handoff data for Active Ragdoll transition and
 * optionally deactivate the KCC in the same call. */
ivp_result_t ivp_character_extract_ragdoll_handoff(
    struct ivp_environment *env,
    ivp_character_handle_t handle,
    bool deactivate_character,
    ivp_character_ragdoll_handoff_t *out_handoff);

#endif /* IVP_ENABLE_CHARACTER */

#ifdef __cplusplus
}
#endif

#endif /* IVP_CHARACTER_H */
