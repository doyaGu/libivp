/* ivp_character.c -- Up-vector-agnostic Kinematic/Dynamic Hybrid Character
 * Controller (KCC) integrated with the Priority-460 Single Interleaved Substep
 * Bus: multi-iteration Capsule Shapecast Collide-and-Slide, EPA depenetration,
 * crush/impact detection, auto-step up/down, moving & rotating rigid/softbody
 * platform following, synchronous two-way rigid & softbody impulse coupling,
 * parallel-transported planetary up-vector frames, AT sub-PSI pose & query
 * interpolation, and Active Ragdoll handoff.
 */
#include <ivp/controllers/ivp_character.h>

#if IVP_ENABLE_CHARACTER

#include <ivp/base/ivp_allocator.h>
#include <ivp/collision/ivp_spatial_query.h>
#include <ivp/dynamics/ivp_core.h>
#include <ivp/dynamics/ivp_environment.h>
#include <ivp/dynamics/ivp_object.h>
#include <ivp/math/ivp_fast_math.h>
#include <ivp/math/ivp_transform.h>

#include "collision/ivp_ov_query.h"
#include "collision/ivp_spatial_query_internal.h"
#include "controllers/ivp_character_internal.h"
#include "dynamics/ivp_env_hot.h"
#include "dynamics/ivp_env_pipeline.h"
#if IVP_ENABLE_TERRAIN
#include "geometry/ivp_surman_mutable_tiles_internal.h"
#endif
#include "math/ivp_finite.h"
#if IVP_ENABLE_SOFTBODY
#include "softbody/ivp_soft_internal.h"
#endif

#include <float.h>
#include <math.h>
#include <string.h>

#define KCC_MAX_SLIDE_ITERS   6
#define KCC_MAX_DEPEN_ITERS   8
#define KCC_MAX_DEPEN_HITS    32u
#define KCC_CONTACT_EPSILON   1.0e-5
#define KCC_MAX_RIDE_PASSES   4
#define KCC_EDGE_PROBE        0.01
/* rad/s: the feet slip on a ground that rolls faster */
#define KCC_MAX_TILT_SPEED    4.0
#define KCC_PI                3.14159265358979323846

/* ── Small deterministic double vector helpers ──────────────────────────── */

static inline double kcc_canon(double v)
{
    if (v > -1.0e-30 && v < 1.0e-30) return 0.0;
    return v;
}

static inline double kcc_dot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void kcc_cross(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static inline double kcc_len(const double v[3])
{
    return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static inline bool kcc_norm(double v[3])
{
    if (!ivp_is_finite_double(v[0]) || !ivp_is_finite_double(v[1]) || !ivp_is_finite_double(v[2])) {
        return false;
    }
    const double l = kcc_len(v);
    if (!(l > 1.0e-12) || !ivp_is_finite_double(l)) return false;
    const double inv = 1.0 / l;
    v[0] = kcc_canon(v[0] * inv);
    v[1] = kcc_canon(v[1] * inv);
    v[2] = kcc_canon(v[2] * inv);
    return true;
}

static inline bool kcc_vec3r_is_finite(const ivp_vec3r_t *v)
{
    return v &&
           ivp_is_finite_double((double)v->k[0]) &&
           ivp_is_finite_double((double)v->k[1]) &&
           ivp_is_finite_double((double)v->k[2]);
}

/* O(1) bounded angle wrap into [-pi, +pi]; safe for huge magnitudes or NaN/Inf. */
static inline double kcc_wrap_angle(double a)
{
    if (!ivp_is_finite_double(a)) return 0.0;
    const double two_pi = 2.0 * KCC_PI;
    a = fmod(a, two_pi);
    if (a > KCC_PI) a -= two_pi;
    else if (a < -KCC_PI) a += two_pi;
    return kcc_canon(a);
}

/* Initial deterministic unit forward tangent orthogonal to unit up vector `u`. */
static void kcc_init_basis_fwd(const double u_in[3], double out_fwd[3])
{
    double u[3] = { u_in[0], u_in[1], u_in[2] };
    if (!kcc_norm(u)) {
        u[0] = 0.0; u[1] = 1.0; u[2] = 0.0;
    }
    const double ref[3] = {
        fabs(u[1]) < 0.9 ? 0.0 : 1.0,
        fabs(u[1]) < 0.9 ? 1.0 : 0.0,
        0.0
    };
    kcc_cross(ref, u, out_fwd);
    if (!kcc_norm(out_fwd)) {
        out_fwd[0] = 0.0; out_fwd[1] = 0.0; out_fwd[2] = 1.0;
    }
}

/* Parallel-transport `basis_fwd` smoothly across arbitrary changes in `up_dir`
 * (including crossing planetary poles) using shortest-arc Rodrigues rotation so
 * heading never snaps discontinuously by 90 degrees. */
static void kcc_parallel_transport_basis(const double old_up[3],
                                         const double new_up[3],
                                         double basis_fwd[3])
{
    double u0[3] = { old_up[0], old_up[1], old_up[2] };
    double u1[3] = { new_up[0], new_up[1], new_up[2] };
    if (!kcc_norm(u1)) {
        u1[0] = 0.0; u1[1] = 1.0; u1[2] = 0.0;
    }
    if (!kcc_norm(u0)) {
        kcc_init_basis_fwd(u1, basis_fwd);
        return;
    }

    double f[3] = { basis_fwd[0], basis_fwd[1], basis_fwd[2] };
    if (!kcc_norm(f)) {
        kcc_init_basis_fwd(u1, basis_fwd);
        return;
    }

    const double cos_t = kcc_dot(u0, u1);
    if (cos_t < 1.0 - 1.0e-12) {
        if (cos_t > -1.0 + 1.0e-12) {
            double axis[3];
            kcc_cross(u0, u1, axis);
            const double sin_t = kcc_len(axis);
            if (sin_t > 1.0e-12) {
                axis[0] /= sin_t; axis[1] /= sin_t; axis[2] /= sin_t;
                double axf[3];
                kcc_cross(axis, f, axf);
                const double af = kcc_dot(axis, f);
                const double omc = 1.0 - cos_t;
                for (int k = 0; k < 3; ++k) {
                    f[k] = f[k] * cos_t + axf[k] * sin_t + axis[k] * (af * omc);
                }
            }
        } else {
            /* Exact 180-deg flip: rotate 180 deg around f (keeps f invariant) */
        }
    }

    /* Re-orthogonalize strictly onto tangent plane perpendicular to u1 */
    const double proj = kcc_dot(f, u1);
    f[0] -= proj * u1[0];
    f[1] -= proj * u1[1];
    f[2] -= proj * u1[2];
    if (!kcc_norm(f)) {
        kcc_init_basis_fwd(u1, f);
    }
    basis_fwd[0] = f[0];
    basis_fwd[1] = f[1];
    basis_fwd[2] = f[2];
}

/* Build deterministic right-handed orthonormal frame (right, up, fwd) where
 * local +Y == up_dir_ws and +yaw is a right-handed rotation around +up_dir_ws. */
static void kcc_build_basis(const double up_in[3],
                            const double basis_fwd_in[3],
                            double yaw,
                            double out_right[3],
                            double out_up[3],
                            double out_fwd[3])
{
    double u[3] = { up_in[0], up_in[1], up_in[2] };
    if (!kcc_norm(u)) {
        u[0] = 0.0; u[1] = 1.0; u[2] = 0.0;
    }

    double f0[3];
    if (basis_fwd_in) {
        const double proj = kcc_dot(basis_fwd_in, u);
        f0[0] = basis_fwd_in[0] - proj * u[0];
        f0[1] = basis_fwd_in[1] - proj * u[1];
        f0[2] = basis_fwd_in[2] - proj * u[2];
        if (!kcc_norm(f0)) {
            kcc_init_basis_fwd(u, f0);
        }
    } else {
        kcc_init_basis_fwd(u, f0);
    }

    double r0[3];
    kcc_cross(u, f0, r0);
    (void)kcc_norm(r0);

    const double c = ivp_cosd(yaw);
    const double s = ivp_sind(yaw);
    for (int k = 0; k < 3; ++k) {
        out_right[k] = kcc_canon(c * r0[k] - s * f0[k]);
        out_up[k]    = u[k];
        out_fwd[k]   = kcc_canon(s * r0[k] + c * f0[k]);
    }
}

static void kcc_build_pose(const double pos[3],
                           const double up[3],
                           const double basis_fwd[3],
                           double yaw,
                           ivp_transform_r_t *out_pose)
{
    double r[3], u[3], f[3];
    kcc_build_basis(up, basis_fwd, yaw, r, u, f);
    for (int row = 0; row < 3; ++row) {
        out_pose->rot.rows[row].k[0] = (ivp_real_t)r[row];
        out_pose->rot.rows[row].k[1] = (ivp_real_t)u[row];
        out_pose->rot.rows[row].k[2] = (ivp_real_t)f[row];
        out_pose->pos.k[row] = (ivp_real_t)pos[row];
    }
}

static void kcc_pose_to_quat(const double up[3],
                             const double basis_fwd[3],
                             double yaw,
                             ivp_quatr_t *out_q)
{
    ivp_transform_r_t xf;
    const double zero[3] = { 0.0, 0.0, 0.0 };
    kcc_build_pose(zero, up, basis_fwd, yaw, &xf);
    ivp_quat_from_mat3(out_q, &xf.rot);
    (void)ivp_quat_normalize(out_q);
}

static void kcc_derive_up_from_gravity(const ivp_environment_t *env,
                                       const double fallback_up[3],
                                       double out_up[3],
                                       double out_grav[3],
                                       double *out_g_mag)
{
    ivp_vec3r_t g;
    ivp_environment_get_gravity(env, &g);
    out_grav[0] = (double)g.k[0];
    out_grav[1] = (double)g.k[1];
    out_grav[2] = (double)g.k[2];
    const double gmag = kcc_len(out_grav);
    *out_g_mag = gmag;
    if (gmag > 1.0e-6) {
        out_up[0] = -out_grav[0] / gmag;
        out_up[1] = -out_grav[1] / gmag;
        out_up[2] = -out_grav[2] / gmag;
    } else {
        out_up[0] = fallback_up[0];
        out_up[1] = fallback_up[1];
        out_up[2] = fallback_up[2];
        if (!kcc_norm(out_up)) {
            out_up[0] = 0.0; out_up[1] = 1.0; out_up[2] = 0.0;
        }
    }
}

static void kcc_build_filter(const ivp_char_numeric_t *n,
                             bool live_substep,
                             ivp_spatial_filter_t *out_f)
{
    ivp_spatial_filter_init(out_f);
    out_f->flags = IVP_SPATIAL_INCLUDE_RIGID_DYNAMIC |
                   IVP_SPATIAL_INCLUDE_RIGID_STATIC |
                   IVP_SPATIAL_INCLUDE_CHARACTERS;
#if IVP_ENABLE_SOFTBODY
    if (n->enable_softbody_coupling) {
        out_f->flags |= IVP_SPATIAL_INCLUDE_SOFTBODIES;
    }
#endif
    if (live_substep) {
        out_f->flags |= IVP_SPATIAL_INTERNAL_LIVE_SUBSTEP;
    }
    out_f->layer_mask = n->layer_mask;
    out_f->collision_group = n->collision_group;
    out_f->ignore_character.slot = n->slot;
    out_f->ignore_character.generation = n->generation;
}

static void kcc_rigid_point_velocity(const ivp_object_t *obj,
                                     const double pt_ws[3],
                                     double out_v[3])
{
    out_v[0] = out_v[1] = out_v[2] = 0.0;
    if (!obj || !obj->physical_core) return;
    const ivp_core_t *c = obj->physical_core;
    if (c->physical_unmoveable) return;

    const double v_lin[3] = { (double)c->speed.k[0], (double)c->speed.k[1], (double)c->speed.k[2] };
    ivp_vec3r_t w_cs = ivp_vec3r((ivp_real_t)c->rot_speed.k[0],
                                 (ivp_real_t)c->rot_speed.k[1],
                                 (ivp_real_t)c->rot_speed.k[2]);
    ivp_vec3r_t w_ws;
    ivp_transform_dir(&w_ws, &c->m_world_f_core_last_psi, &w_cs);
    const double om[3] = { (double)w_ws.k[0], (double)w_ws.k[1], (double)w_ws.k[2] };
    /* Inside Priority-460 / post_sim_units, m_world_f_core_last_psi.pos is exact t_k. */
    const double r[3] = {
        pt_ws[0] - (double)c->m_world_f_core_last_psi.pos.k[0],
        pt_ws[1] - (double)c->m_world_f_core_last_psi.pos.k[1],
        pt_ws[2] - (double)c->m_world_f_core_last_psi.pos.k[2]
    };
    double wxr[3];
    kcc_cross(om, r, wxr);
    out_v[0] = v_lin[0] + wxr[0];
    out_v[1] = v_lin[1] + wxr[1];
    out_v[2] = v_lin[2] + wxr[2];
}

/* Strictly synchronous rigid impulse injection (modifies core->speed / rot_speed
 * or Priority-460 shadow rigid proxy; NEVER touches async speed_change). */
static void kcc_sync_push_rigid(ivp_object_t *obj,
                                const double pt_ws[3],
                                const double imp_ws[3])
{
    if (!obj || !obj->physical_core) return;
    ivp_core_t *core = obj->physical_core;
    if (core->physical_unmoveable || core->pinned) return;

    ivp_object_ensure_in_simulation_now(obj);
    ivp_core_reset_freeze_check_values(core);
    ivp_vec3r_t p = ivp_vec3r((ivp_real_t)pt_ws[0], (ivp_real_t)pt_ws[1], (ivp_real_t)pt_ws[2]);
    ivp_vec3r_t j = ivp_vec3r((ivp_real_t)imp_ws[0], (ivp_real_t)imp_ws[1], (ivp_real_t)imp_ws[2]);
    ivp_core_push_ws(core, &p, &j);
    ivp_vec3f_t sp = ivp_core_speed_f(core);
    ivp_vec3f_t rot_sp = core->rot_speed;
    ivp_core_clip_velocity(core, &sp, &rot_sp);
    ivp_core_set_speed_f(core, &sp);
    core->rot_speed = rot_sp;
}

double ivp_char_core_speed_along(void *ctx, const ivp_object_t *obj,
                                 const double pt_ws[3], const double dir_ws[3])
{
    (void)ctx;
    double v[3];
    kcc_rigid_point_velocity(obj, pt_ws, v);
    return kcc_dot(v, dir_ws);
}

static void kcc_apply_rigid_impulse(ivp_object_t *obj,
                                    const double pt_ws[3],
                                    const double imp_ws[3],
                                    const ivp_char_rigid_access_t *rigid)
{
    if (!obj || !obj->physical_core) return;
    ivp_core_t *core = obj->physical_core;
    if (core->physical_unmoveable || core->pinned) return;
    if (!ivp_is_finite_double(imp_ws[0]) || !ivp_is_finite_double(imp_ws[1]) ||
        !ivp_is_finite_double(imp_ws[2])) {
        return;
    }
    const double mag2 = kcc_dot(imp_ws, imp_ws);
    if (!(mag2 > 1.0e-12)) return;

    if (rigid) {
        rigid->impulse(rigid->ctx, obj, pt_ws, imp_ws);
    } else {
        kcc_sync_push_rigid(obj, pt_ws, imp_ws);
    }
}

/* Platform carry already moves the pose separately from the slide solver.
 * Include that motion in world velocities without integrating it twice. */
static void kcc_world_velocity(const ivp_char_numeric_t *n, double v[3])
{
    for (int k = 0; k < 3; ++k)
        v[k] = n->vel_ws[k] + (n->is_grounded ? n->ground_velocity_ws[k] : 0.0);
}

/* How much an impulse along `dir` at the point changes the velocity there; 0 if
 * nothing moves the body. */
static double kcc_inv_mass_at(const ivp_object_t *obj, const double pt_ws[3],
                              const double dir[3])
{
    const ivp_core_t *core = obj ? obj->physical_core : NULL;
    if (!core || core->physical_unmoveable || core->pinned) return 0.0;
    double r[3], rxd[3];
    for (int k = 0; k < 3; ++k) r[k] = pt_ws[k] - (double)core->m_world_f_core_last_psi.pos.k[k];
    kcc_cross(r, dir, rxd);
    double inv_mass = (double)core->inv_mass;
    for (int c = 0; c < 3; ++c) {
        double a = 0.0;
        for (int k = 0; k < 3; ++k) {
            a += (double)core->m_world_f_core_last_psi.rot.rows[k].k[c] * rxd[k];
        }
        inv_mass += a * a * (double)core->inv_rot_inertia.k[c];
    }
    return inv_mass;
}

static double kcc_body_speed_along(const ivp_object_t *obj, const double pt_ws[3],
                                   const double dir[3], const ivp_char_rigid_access_t *rigid)
{
    return rigid ? rigid->speed_along(rigid->ctx, obj, pt_ws, dir)
                 : ivp_char_core_speed_along(NULL, obj, pt_ws, dir);
}

/* The impulse along `dir` that brings the body to `speed` at the point; 0 if it
 * is that fast already, DBL_MAX if nothing moves it. */
static double kcc_impulse_to_speed(const ivp_object_t *obj, const double pt_ws[3],
                                   const double dir[3], double speed,
                                   const ivp_char_rigid_access_t *rigid)
{
    const double inv_mass = kcc_inv_mass_at(obj, pt_ws, dir);
    if (!(inv_mass > 1.0e-12)) return DBL_MAX;
    const double now = kcc_body_speed_along(obj, pt_ws, dir, rigid);
    return now >= speed ? 0.0 : (speed - now) / inv_mass;
}

static void kcc_record_impact_if_stronger(ivp_char_numeric_t *n,
                                          const ivp_object_t *obj,
                                          const double hit_normal_ws[3],
                                          const double pt_ws[3])
{
    if (!obj || !obj->physical_core) return;
    const ivp_core_t *core = obj->physical_core;
    double v_obj[3], v_char[3];
    kcc_rigid_point_velocity(obj, pt_ws, v_obj);
    kcc_world_velocity(n, v_char);
    const double rel[3] = {
        v_obj[0] - v_char[0],
        v_obj[1] - v_char[1],
        v_obj[2] - v_char[2]
    };
    const double closing = kcc_dot(rel, hit_normal_ws);
    if (closing > n->peak_impact_speed) {
        n->peak_impact_speed = closing;
        if (closing >= n->ragdoll_impact_speed) {
            n->ragdoll_recommended = 1u;
            const double m_obj = core->physical_unmoveable ? 1.0e9 : (double)core->mass;
            const double mu = (m_obj * n->mass) / (m_obj + n->mass);
            memcpy(n->incoming_velocity_ws, v_char, sizeof(v_char));
            const double jmag = 1.2 * mu * closing;
            n->last_impact_impulse_ws[0] = kcc_canon(hit_normal_ws[0] * jmag);
            n->last_impact_impulse_ws[1] = kcc_canon(hit_normal_ws[1] * jmag);
            n->last_impact_impulse_ws[2] = kcc_canon(hit_normal_ws[2] * jmag);
            n->last_impact_point_ws[0] = pt_ws[0];
            n->last_impact_point_ws[1] = pt_ws[1];
            n->last_impact_point_ws[2] = pt_ws[2];
        }
    }
}

/* ── Lazy system management & lookup ────────────────────────────────────── */

static ivp_char_system_t *kcc_ensure_system(ivp_environment_t *env)
{
    if (!env || !env->pl) return NULL;
    if (env->pl->char_system) return env->pl->char_system;
    ivp_char_system_t *sys = (ivp_char_system_t *)ivp_alloc(env->allocator, sizeof(*sys));
    if (!sys) return NULL;
    memset(sys, 0, sizeof(*sys));
    sys->first_live = sys->last_live = UINT32_MAX;
    env->pl->char_system = sys;
    return sys;
}

static bool kcc_grow_slots(ivp_environment_t *env, ivp_char_system_t *sys, uint32_t new_cap)
{
    ivp_char_inst_t *next = (ivp_char_inst_t *)ivp_alloc(
        env->allocator, (size_t)new_cap * sizeof(*next));
    if (!next) return false;
    memset(next, 0, (size_t)new_cap * sizeof(*next));
    if (sys->chars && sys->cap > 0u) {
        memcpy(next, sys->chars, (size_t)sys->cap * sizeof(*next));
        ivp_free(env->allocator, sys->chars, (size_t)sys->cap * sizeof(*sys->chars));
    }
    for (uint32_t i = sys->cap; i < new_cap; ++i) {
        next[i].num.slot = i;
        next[i].num.generation = 1u;
        next[i].num.alive = 0u;
    }
    sys->chars = next;
    sys->cap = new_cap;
    return true;
}

static ivp_char_inst_t *kcc_lookup(const ivp_environment_t *env, ivp_character_handle_t h)
{
    if (!env || !env->pl || !env->pl->char_system || !ivp_character_handle_is_valid(h)) {
        return NULL;
    }
    ivp_char_system_t *sys = env->pl->char_system;
    if (h.slot >= sys->cap) return NULL;
    ivp_char_inst_t *inst = &sys->chars[h.slot];
    if (!inst->num.alive || inst->num.generation != h.generation) return NULL;
    return inst;
}

/* ── Support pose capture & moving platform carry ───────────────────────── */

static void kcc_clear_support(ivp_char_inst_t *inst)
{
    inst->support_obj = NULL;
#if IVP_ENABLE_TERRAIN
    inst->support_edge = NULL;
#endif
    inst->num.support_target = IVP_SPATIAL_HIT_NONE;
    inst->num.has_support_pose = 0u;
    inst->num.support_yaw_rate = 0.0;
    inst->num.ground_velocity_ws[0] = 0.0;
    inst->num.ground_velocity_ws[1] = 0.0;
    inst->num.ground_velocity_ws[2] = 0.0;
#if IVP_ENABLE_SOFTBODY
    inst->num.support_softbody = ivp_softbody_handle_invalid();
    inst->num.support_soft_element = 0u;
#endif
}

/* The body keeps the velocity of a ground which it leaves, or which is taken
 * away. While airborne the locomotion velocity adds to that motion. A ground
 * lighter than the body slips from under it instead of taking it along. */
static void kcc_inherit_ground_velocity(ivp_char_numeric_t *n)
{
    if (!n->is_grounded || !n->active) return;
    const double up = kcc_dot(n->ground_velocity_ws, n->up_dir_ws);
    for (int k = 0; k < 3; ++k) {
        n->vel_ws[k] += n->ground_grip * n->ground_velocity_ws[k];
        n->launch_vel_ws[k] = n->ground_grip * (n->ground_velocity_ws[k] - up * n->up_dir_ws[k]);
    }
}

static double kcc_ground_grip(const ivp_char_numeric_t *n, double ground_mass)
{
    return ground_mass < n->mass ? ground_mass / n->mass : 1.0;
}

static void kcc_reset_ground(ivp_char_inst_t *inst)
{
    ivp_char_numeric_t *n = &inst->num;
    n->snap_remaining = 0.0;
    n->is_grounded = n->was_grounded_psi = 0u;
    n->ground_state = IVP_CHAR_GROUND_AIRBORNE;
    n->step_up_cooldown = 0u;
    n->step_ahead = 0.0;
    for (int k = 0; k < 3; ++k) {
        n->ground_normal_ws[k] = n->up_dir_ws[k];
        n->ground_point_ws[k] = n->pos_ws[k];
    }
    kcc_clear_support(inst);
}

static void kcc_lose_ground(ivp_char_inst_t *inst)
{
    kcc_inherit_ground_velocity(&inst->num);
    kcc_reset_ground(inst);
}

static bool kcc_rigid_matches_filter(const ivp_char_numeric_t *n, const ivp_object_t *obj)
{
    return obj && obj->physical_core && obj->collision_detection_enabled &&
           !obj->controller_phantom && (obj->layer_mask & n->layer_mask) != 0u &&
           (n->collision_group == 0 || obj->collision_group != n->collision_group);
}

/* A cached contact can become ineligible between PSIs, before the next
 * ground probe. Discard it before coupling, platform carry or jump recoil. */
static void kcc_revalidate_ground(ivp_char_inst_t *inst)
{
    const ivp_char_numeric_t *n = &inst->num;
    if (!n->is_grounded) return;
    if (kcc_dot(n->ground_normal_ws, n->up_dir_ws) < n->cos_max_slope ||
        (n->support_target == IVP_SPATIAL_HIT_RIGID &&
         !kcc_rigid_matches_filter(n, inst->support_obj))) {
        kcc_lose_ground(inst);
    }
}

static void kcc_store_ground_contact(ivp_char_numeric_t *n, const ivp_shapecast_hit_t *hit)
{
    for (int k = 0; k < 3; ++k) {
        n->ground_normal_ws[k] = (double)hit->hit_normal_ws.k[k];
        n->ground_point_ws[k] = (double)hit->hit_point_ws.k[k];
    }
}

static bool kcc_probe_ground(const ivp_environment_t *env,
                              const ivp_char_numeric_t *n,
                              ivp_time_t at_time,
                              const ivp_query_shape_t *capsule,
                              const ivp_spatial_filter_t *filter,
                              double distance,
                              ivp_shapecast_hit_t *hit)
{
    ivp_transform_r_t pose;
    const double *u = n->up_dir_ws;
    kcc_build_pose(n->pos_ws, u, n->basis_fwd_ws, n->yaw, &pose);
    const ivp_vec3r_t down = ivp_vec3r((ivp_real_t)-u[0], (ivp_real_t)-u[1], (ivp_real_t)-u[2]);
    return ivp_environment_shapecast_at(env, at_time, capsule, &pose, &down,
                                         (ivp_real_t)distance, filter, hit) &&
           !hit->initially_overlapping;
}

/* How fast a body tips or rolls, in rad/s. Turning about the up direction does not count. */
static double kcc_tilt_speed(const ivp_core_t *core, const double up[3])
{
    if (core->physical_unmoveable) return 0.0;
    double w2 = 0.0, w_up = 0.0;
    for (int k = 0; k < 3; ++k) {
        double w = 0.0;
        for (int c = 0; c < 3; ++c) {
            w += (double)core->m_world_f_core_last_psi.rot.rows[k].k[c] * (double)core->rot_speed.k[c];
        }
        w2 += w * w;
        w_up += w * up[k];
    }
    return sqrt(fmax(0.0, w2 - w_up * w_up));
}

static void kcc_capture_rigid_support(ivp_char_inst_t *inst,
                                      const ivp_shapecast_hit_t *hit,
                                      ivp_time_t at_time)
{
    ivp_object_t *obj = hit->rigid_object;
    const bool same_support = inst->support_obj == obj && inst->num.has_support_pose;
    if (!same_support) inst->num.support_yaw_rate = 0.0;
    const ivp_core_t *core = obj->physical_core;
    inst->num.ground_grip = core->physical_unmoveable || core->pinned
                                ? 1.0 : kcc_ground_grip(&inst->num, (double)core->mass);
    inst->support_obj = obj;
#if IVP_ENABLE_TERRAIN
    inst->support_edge = hit->rigid_ledge && ivp_surman_is_mutable_tiles(obj->surman)
        ? ivp_tri_get_first_edge(ivp_ledge_get_first_triangle(hit->rigid_ledge)) : NULL;
#endif
    inst->num.support_target = IVP_SPATIAL_HIT_RIGID;
    inst->num.has_support_pose = 1u;
#if IVP_ENABLE_SOFTBODY
    inst->num.support_softbody = ivp_softbody_handle_invalid();
    inst->num.support_soft_element = 0u;
#endif

    inst->num.support_carried_yaw = 0.0;
    memset(inst->num.leave_ride_ws, 0, sizeof(inst->num.leave_ride_ws));
    ivp_transform_r_t pose;
    ivp_object_calc_at_matrix(obj, at_time, &pose);
    ivp_vec3r_t p_ws = ivp_vec3r((ivp_real_t)inst->num.ground_point_ws[0],
                                 (ivp_real_t)inst->num.ground_point_ws[1],
                                 (ivp_real_t)inst->num.ground_point_ws[2]);
    for (int k = 0; k < 3; ++k) {
        inst->num.support_arm_ws[k] = inst->num.pos_ws[k] - inst->num.ground_point_ws[k];
    }
    ivp_vec3r_t p_os;
    ivp_transform_inv_point(&p_os, &pose, &p_ws);
    inst->num.support_local_pos[0] = (double)p_os.k[0];
    inst->num.support_local_pos[1] = (double)p_os.k[1];
    inst->num.support_local_pos[2] = (double)p_os.k[2];
    for (int r = 0; r < 3; ++r) {
        inst->num.support_prev_pos[r] = (double)pose.pos.k[r];
        for (int c = 0; c < 3; ++c) {
            inst->num.support_prev_rot[r * 3 + c] = (double)pose.rot.rows[r].k[c];
        }
    }
    /* The only velocity available for a beamed static platform comes from
     * the pose delta measured on the first substep. */
    if (!same_support || !obj->physical_core->physical_unmoveable)
        kcc_rigid_point_velocity(obj, inst->num.ground_point_ws, inst->num.ground_velocity_ws);
    if (kcc_tilt_speed(core, inst->num.up_dir_ws) > KCC_MAX_TILT_SPEED) {
        inst->num.has_support_pose = 0u;
        memset(inst->num.ground_velocity_ws, 0, sizeof(inst->num.ground_velocity_ws));
    }
}

#if IVP_ENABLE_SOFTBODY
static void kcc_capture_soft_support(const ivp_environment_t *env,
                                     ivp_char_inst_t *inst,
                                     ivp_softbody_handle_t soft_h,
                                     uint32_t elem_idx,
                                     const double hit_pt_ws[3])
{
    if (inst->num.support_target != IVP_SPATIAL_HIT_SOFTBODY ||
        inst->num.support_softbody.slot != soft_h.slot ||
        inst->num.support_softbody.generation != soft_h.generation) {
        const ivp_soft_nodes_soa_t *nodes = &env->pl->soft_system->bodies[soft_h.slot].nodes;
        double mass = 0.0;
        for (uint32_t i = 0u; i < nodes->count; ++i) {
            if (nodes->rest_inv_mass[i] > 0.0f) mass += 1.0 / (double)nodes->rest_inv_mass[i];
        }
        inst->num.ground_grip = kcc_ground_grip(&inst->num, mass);
    }
    kcc_clear_support(inst);
    inst->num.support_target = IVP_SPATIAL_HIT_SOFTBODY;
    inst->num.support_softbody = soft_h;
    inst->num.support_soft_element = elem_idx;
    double bary[3] = { 1.0, 0.0, 0.0 };
    double pt[3] = { hit_pt_ws[0], hit_pt_ws[1], hit_pt_ws[2] };
    double vel[3] = { 0.0, 0.0, 0.0 };
    if (ivp_soft_system_query_element_support(env, soft_h, elem_idx, hit_pt_ws, bary, pt, vel)) {
        const ivp_softbody_inst_t *sb = &env->pl->soft_system->bodies[soft_h.slot];
        inst->num.support_tear_count = sb->tear_count;
        if (sb->mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
            memcpy(inst->num.support_face_nodes, sb->tri_nodes + (size_t)elem_idx * 3u,
                   sizeof(inst->num.support_face_nodes));
        }
        inst->num.has_support_pose = 1u;
        for (int k = 0; k < 3; ++k) {
            inst->num.support_soft_bary[k] = bary[k];
            inst->num.support_soft_prev_pt[k] = pt[k];
            inst->num.ground_velocity_ws[k] = vel[k];
        }
    } else {
        inst->num.has_support_pose = 0u;
    }
}

/* Fracture runs after the last character substep. A rebuilt tet boundary
 * packs surviving faces into new slots, preserving their vertex order.
 * Rebind before exposing the index or using its barycentric weights again. */
static void kcc_refresh_soft_support(const ivp_environment_t *env, ivp_char_inst_t *inst)
{
    ivp_char_numeric_t *n = &inst->num;
    if (n->support_target != IVP_SPATIAL_HIT_SOFTBODY || !n->has_support_pose) return;
    if (!ivp_softbody_is_alive(env, n->support_softbody)) {
        kcc_lose_ground(inst);
        return;
    }
    const ivp_softbody_inst_t *sb = &env->pl->soft_system->bodies[n->support_softbody.slot];
    if (sb->tear_count == n->support_tear_count) return;
    n->support_tear_count = sb->tear_count;
    if (sb->mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
        for (uint32_t t = 0; t < sb->active_tri_count; ++t) {
            if (memcmp(n->support_face_nodes, sb->tri_nodes + (size_t)t * 3u,
                       sizeof(n->support_face_nodes)) == 0) {
                n->support_soft_element = t;
                return;
            }
        }
        kcc_lose_ground(inst);
    } else if (!ivp_soft_system_eval_element_bary(env, n->support_softbody,
                                                 n->support_soft_element, n->support_soft_bary,
                                                 NULL, NULL)) {
        kcc_lose_ground(inst);
    }
}
#endif

static void kcc_push_out(const ivp_environment_t *env, ivp_char_numeric_t *n, ivp_time_t at_time,
                         const double push[3], const ivp_spatial_filter_t *filter);

/* Sweep the capsule by `delta` along with its support, which does not block it.
 * Returns false if something else does. */
static bool kcc_ride(const ivp_environment_t *env,
                     const ivp_object_t *support,
                     ivp_char_numeric_t *n,
                     ivp_time_t at_time,
                     const double delta[3],
                     const ivp_query_shape_t *capsule,
                     const ivp_spatial_filter_t *filter)
{
    const double dist = kcc_len(delta);
    if (!(dist > 1.0e-7)) return true;

    ivp_spatial_filter_t carry_filter = *filter;
    if (support) carry_filter.ignore_object = support;
#if IVP_ENABLE_SOFTBODY
    else if (n->support_target == IVP_SPATIAL_HIT_SOFTBODY) {
        carry_filter.ignore_softbody = n->support_softbody;
    }
#endif

    ivp_transform_r_t pose;
    kcc_build_pose(n->pos_ws, n->up_dir_ws, n->basis_fwd_ws, n->yaw, &pose);
    const ivp_vec3r_t dir = ivp_vec3r((ivp_real_t)(delta[0] / dist),
                                      (ivp_real_t)(delta[1] / dist),
                                      (ivp_real_t)(delta[2] / dist));
    ivp_shapecast_hit_t hit;
    if (ivp_environment_shapecast_at(env, at_time, capsule, &pose, &dir,
                                     (ivp_real_t)dist, &carry_filter, &hit)) {
        /* What rides along behind the character may have come into its old place. */
        if (hit.initially_overlapping && ivp_vec3r_dot(&hit.hit_normal_ws, &dir) > IVP_REAL(0.0)) {
            kcc_push_out(env, n, at_time, delta, &carry_filter);
            return true;
        }
        double safe = (double)hit.distance - n->skin_width;
        if (safe < 0.0) safe = 0.0;
        n->pos_ws[0] += (double)dir.k[0] * safe;
        n->pos_ws[1] += (double)dir.k[1] * safe;
        n->pos_ws[2] += (double)dir.k[2] * safe;
        return false;
    }
    n->pos_ws[0] += delta[0];
    n->pos_ws[1] += delta[1];
    n->pos_ws[2] += delta[2];
    return true;
}

/* Take the character to its place on the rigid support at `at_time`, and measure
 * how the support moved since the pose recorded with the contact, one PSI ago.
 * The character goes with the point under its feet and turns with the support, but
 * stays upright: it must not swing around a ball that rolls. */
static bool kcc_follow_rigid_support(const ivp_environment_t *env,
                                     ivp_char_inst_t *inst,
                                     ivp_time_t at_time,
                                     const ivp_query_shape_t *capsule,
                                     const ivp_spatial_filter_t *filter)
{
    ivp_char_numeric_t *n = &inst->num;
    ivp_transform_r_t cur_pose;
    ivp_object_calc_at_matrix(inst->support_obj, at_time, &cur_pose);

    ivp_vec3r_t lp = ivp_vec3r((ivp_real_t)n->support_local_pos[0],
                               (ivp_real_t)n->support_local_pos[1],
                               (ivp_real_t)n->support_local_pos[2]);
    ivp_vec3r_t carried_ws;
    ivp_transform_point(&carried_ws, &cur_pose, &lp);

    double moved[3];
    for (int k = 0; k < 3; ++k) {
        moved[k] = (double)carried_ws.k[k] - n->support_prev_pos[k];
        for (int c = 0; c < 3; ++c) {
            moved[k] -= n->support_prev_rot[k * 3 + c] * n->support_local_pos[c];
        }
    }

    /* The heading turns with the support from the one it had at the recorded pose. */
    const double yaw = n->yaw - n->support_carried_yaw;
    double r_cur[3], u_cur[3], f_cur[3];
    kcc_build_basis(n->up_dir_ws, n->basis_fwd_ws, yaw, r_cur, u_cur, f_cur);

    double f_loc[3] = { 0.0, 0.0, 0.0 };
    for (int c = 0; c < 3; ++c) {
        f_loc[c] = n->support_prev_rot[0 * 3 + c] * f_cur[0] +
                   n->support_prev_rot[1 * 3 + c] * f_cur[1] +
                   n->support_prev_rot[2 * 3 + c] * f_cur[2];
    }
    double f_rot[3] = { 0.0, 0.0, 0.0 };
    for (int r = 0; r < 3; ++r) {
        f_rot[r] = (double)cur_pose.rot.rows[r].k[0] * f_loc[0] +
                   (double)cur_pose.rot.rows[r].k[1] * f_loc[1] +
                   (double)cur_pose.rot.rows[r].k[2] * f_loc[2];
    }
    const double f_up = kcc_dot(f_rot, u_cur);
    f_rot[0] -= f_up * u_cur[0];
    f_rot[1] -= f_up * u_cur[1];
    f_rot[2] -= f_up * u_cur[2];
    double delta_yaw = 0.0;
    if (kcc_norm(f_rot)) {
        double cr[3];
        kcc_cross(f_cur, f_rot, cr);
        const double sin_dy = kcc_dot(cr, u_cur);
        const double cos_dy = kcc_dot(f_cur, f_rot);
        delta_yaw = ivp_atan2d(sin_dy, cos_dy);
    }
    const double psi_dt = ivp_env_get_delta_psi_time(env);
    if (psi_dt > 1.0e-9) {
        n->support_yaw_rate = delta_yaw / psi_dt;
        for (int k = 0; k < 3; ++k) n->ground_velocity_ws[k] = moved[k] / psi_dt;
    }
    n->yaw = kcc_wrap_angle(yaw + delta_yaw);
    n->support_carried_yaw = delta_yaw;

    const double *arm = n->support_arm_ws;
    const double rise = kcc_dot(arm, u_cur), cos_dy = ivp_cosd(delta_yaw), sin_dy = ivp_sind(delta_yaw);
    double side[3], delta_pos[3];
    kcc_cross(u_cur, arm, side);
    for (int k = 0; k < 3; ++k) {
        const double flat = arm[k] - rise * u_cur[k];
        delta_pos[k] = (double)carried_ws.k[k] + rise * u_cur[k] + cos_dy * flat + sin_dy * side[k] - n->pos_ws[k];
    }
    return kcc_ride(env, inst->support_obj, n, at_time, delta_pos, capsule, filter);
}

static void kcc_carry_with_support(const ivp_environment_t *env,
                                   ivp_char_inst_t *inst,
                                   ivp_time_t at_time,
                                   bool is_first_substep,
                                   const ivp_query_shape_t *capsule,
                                   const ivp_spatial_filter_t *filter)
{
    ivp_char_numeric_t *n = &inst->num;
    if (!n->is_grounded || !n->has_support_pose) return;

    if (n->support_target == IVP_SPATIAL_HIT_RIGID && inst->support_obj) {
        /* Riders of moving bodies are there since the end of the last PSI, see
         * ivp_char_system_follow_supports. This follows bodies that were beamed or hit
         * something in the meantime. */
        if (is_first_substep) (void)kcc_follow_rigid_support(env, inst, at_time, capsule, filter);
        return;
    }
#if IVP_ENABLE_SOFTBODY
    if (n->support_target == IVP_SPATIAL_HIT_SOFTBODY &&
        ivp_softbody_handle_is_valid(n->support_softbody)) {
        double new_pt[3], new_vel[3], delta_pos[3];
        if (!ivp_soft_system_eval_element_bary(env, n->support_softbody,
                                               n->support_soft_element,
                                               n->support_soft_bary,
                                               new_pt, new_vel)) {
            kcc_lose_ground(inst);
            return;
        }
        for (int k = 0; k < 3; ++k) {
            delta_pos[k] = new_pt[k] - n->support_soft_prev_pt[k];
            n->support_soft_prev_pt[k] = new_pt[k];
            n->ground_velocity_ws[k] = new_vel[k];
        }
        (void)kcc_ride(env, NULL, n, at_time, delta_pos, capsule, filter);
    }
#endif
}

/* A character that leaves a moving body in this PSI still moves with it until then,
 * see ivp_char_system_follow_supports. The inherited velocity covers the rest. */
static void kcc_leave_ground(ivp_char_inst_t *inst)
{
    ivp_char_numeric_t *n = &inst->num;
    kcc_inherit_ground_velocity(n);
    if (n->is_grounded && n->support_target == IVP_SPATIAL_HIT_RIGID && inst->support_obj &&
        !inst->support_obj->physical_core->physical_unmoveable) {
        for (int k = 0; k < 3; ++k) {
            n->leave_ride_ws[k] = n->ground_grip * n->ground_velocity_ws[k] * n->psi_elapsed;
        }
    }
}

/* ── EPA depenetration + crush & external impact detection ──────────────── */

/* Move out of an overlap by `push`, but never across something else: what
 * pushes the capsule may be deeper than a wall behind it is thick. A thin
 * core around the axis is swept, which only what already covers the axis
 * overlaps at the start. */
static void kcc_push_out(const ivp_environment_t *env,
                         ivp_char_numeric_t *n,
                         ivp_time_t at_time,
                         const double push[3],
                         const ivp_spatial_filter_t *filter)
{
    const double len = kcc_len(push);
    if (!(len > 1.0e-7)) return;
    double allowed = len;
    const ivp_query_shape_t core =
        ivp_query_shape_capsule((ivp_real_t)(n->radius * 0.25), (ivp_real_t)n->half_height);
    const ivp_vec3r_t dir = ivp_vec3r((ivp_real_t)(push[0] / len),
                                      (ivp_real_t)(push[1] / len),
                                      (ivp_real_t)(push[2] / len));
    ivp_transform_r_t pose;
    kcc_build_pose(n->pos_ws, n->up_dir_ws, n->basis_fwd_ws, n->yaw, &pose);
    ivp_spatial_filter_t f = *filter;
    for (int attempt = 0; attempt < 2; ++attempt) {
        ivp_shapecast_hit_t hit;
        if (!ivp_environment_shapecast_at(env, at_time, &core, &pose, &dir,
                                          (ivp_real_t)len, &f, &hit)) break;
        if (!hit.initially_overlapping) {
            allowed = (double)hit.distance - KCC_CONTACT_EPSILON;
            if (allowed < 0.0) allowed = 0.0;
            break;
        }
        /* Something covers the axis: leave it, and look at the rest. */
        if (hit.target == IVP_SPATIAL_HIT_RIGID && !f.ignore_object) {
            f.ignore_object = hit.rigid_object;
        }
#if IVP_ENABLE_SOFTBODY
        else if (hit.target == IVP_SPATIAL_HIT_SOFTBODY) {
            f.ignore_softbody = hit.soft_handle;
        }
#endif
        else {
            break;
        }
    }
    for (int k = 0; k < 3; ++k) n->pos_ws[k] += push[k] / len * allowed;
}

/* A body light enough for the character to stop within the substep is shoved
 * away and does not crush it. Returns false for all others. */
static bool kcc_shove_light_body(ivp_char_numeric_t *n,
                                 const ivp_collide_shape_hit_t *hit,
                                 double dt,
                                 bool apply,
                                 const ivp_char_rigid_access_t *rigid)
{
    if (!n->enable_rigid_push || hit->target != IVP_SPATIAL_HIT_RIGID || !hit->rigid_object) {
        return false;
    }
    double away[3], pt[3], v_char[3];
    for (int k = 0; k < 3; ++k) {
        away[k] = -(double)hit->normal_ws.k[k];
        pt[k] = (double)hit->point_on_target_ws.k[k];
    }
    kcc_world_velocity(n, v_char);
    double speed = kcc_dot(v_char, away);
    if (speed < 0.0) speed = 0.0;
    const double j = kcc_impulse_to_speed(hit->rigid_object, pt, away, speed, rigid);
    if (j > n->max_push_force * dt) return false;
    if (apply) {
        /* Resolve the overlap within a few PSIs, not with a bang. */
        speed += fmin(0.1 * (double)hit->penetration_depth / dt, 1.0);
        const double jout = fmin(kcc_impulse_to_speed(hit->rigid_object, pt, away, speed, rigid),
                                 n->max_push_force * dt);
        const double imp[3] = { away[0] * jout, away[1] * jout, away[2] * jout };
        kcc_apply_rigid_impulse(hit->rigid_object, pt, imp, rigid);
    }
    return true;
}

static const ivp_object_t *kcc_unmovable_target(const ivp_collide_shape_hit_t *hit)
{
    return hit->target == IVP_SPATIAL_HIT_RIGID && hit->rigid_object &&
           hit->rigid_object->physical_core->physical_unmoveable ? hit->rigid_object : NULL;
}

static bool kcc_step_out(const ivp_environment_t *env, ivp_char_numeric_t *n, ivp_time_t at_time,
                         const double from[3], const ivp_query_shape_t *capsule,
                         const ivp_spatial_filter_t *filter);

static void kcc_depenetrate(const ivp_environment_t *env,
                            ivp_char_inst_t *inst,
                            ivp_time_t at_time,
                            double dt,
                            const ivp_query_shape_t *capsule,
                            const ivp_spatial_filter_t *filter,
                            const ivp_char_rigid_access_t *rigid)
{
    ivp_char_numeric_t *n = &inst->num;
    n->is_crushed = 0u;

    double seen_normals[KCC_MAX_DEPEN_HITS][3];
    const ivp_object_t *seen_unmovable[KCC_MAX_DEPEN_HITS]; /* NULL if it may move */
    uint32_t seen_count = 0u;
    const double from[3] = { n->pos_ws[0], n->pos_ws[1], n->pos_ws[2] };

    for (int iter = 0; iter < KCC_MAX_DEPEN_ITERS; ++iter) {
        ivp_transform_r_t pose;
        kcc_build_pose(n->pos_ws, n->up_dir_ws, n->basis_fwd_ws, n->yaw, &pose);

        ivp_collide_shape_hit_t hits[KCC_MAX_DEPEN_HITS];
        const size_t total = ivp_environment_collide_shape_at(
            env, at_time, capsule, &pose, filter, hits, KCC_MAX_DEPEN_HITS);
        const size_t cnt = total < KCC_MAX_DEPEN_HITS ? total : KCC_MAX_DEPEN_HITS;
        if (cnt == 0u) break;

        double max_depth = 0.0;
        double push[3] = { 0.0, 0.0, 0.0 };
        bool squeezed = false;

        for (size_t i = 0u; i < cnt; ++i) {
            const double d = (double)hits[i].penetration_depth;
            if (!(d > KCC_CONTACT_EPSILON)) continue;
            const double hn[3] = {
                (double)hits[i].normal_ws.k[0],
                (double)hits[i].normal_ws.k[1],
                (double)hits[i].normal_ws.k[2]
            };
            const double pt[3] = {
                (double)hits[i].point_on_target_ws.k[0],
                (double)hits[i].point_on_target_ws.k[1],
                (double)hits[i].point_on_target_ws.k[2]
            };
            if (hits[i].target == IVP_SPATIAL_HIT_RIGID && hits[i].rigid_object) {
                kcc_record_impact_if_stronger(n, hits[i].rigid_object, hn, pt);
            }
            const bool light = kcc_shove_light_body(n, &hits[i], dt, iter == 0, rigid);
            /* What lies on the head of a standing character gives way itself. */
            if (light && n->is_grounded && kcc_dot(hn, n->up_dir_ws) < -0.5) continue;
            for (uint32_t s = 0u; s < seen_count && !squeezed; ++s) {
                squeezed = kcc_dot(seen_normals[s], hn) < -0.7;
            }
            if (!light && seen_count < KCC_MAX_DEPEN_HITS) {
                seen_normals[seen_count][0] = hn[0];
                seen_normals[seen_count][1] = hn[1];
                seen_normals[seen_count][2] = hn[2];
                seen_unmovable[seen_count] = kcc_unmovable_target(&hits[i]);
                seen_count++;
            }
            if (d > max_depth) max_depth = d;
            const double corr = d + n->skin_width * 0.25;
            /* Clamp already >= 0 so opposing walls (+X and -X) cancel to 0 instead
             * of amplifying and flipping the capsule deeper into the first wall,
             * while duplicate same-direction contacts still deduplicate cleanly! */
            double already = kcc_dot(push, hn);
            if (already < 0.0) already = 0.0;
            if (already < corr) {
                const double add = corr - already;
                push[0] += hn[0] * add;
                push[1] += hn[1] * add;
                push[2] += hn[2] * add;
            }
        }

        if (max_depth <= KCC_CONTACT_EPSILON) break;
        /* Between two sides a full push ends in the other one: settle midway. */
        if (squeezed) {
            for (int k = 0; k < 3; ++k) push[k] *= 0.5;
        }
        if (kcc_len(push) <= 1.0e-7) break;

        kcc_push_out(env, n, at_time, push, filter);
    }

    /* Check for residual squeeze between opposing normals -> CRUSHED */
    ivp_transform_r_t final_pose;
    kcc_build_pose(n->pos_ws, n->up_dir_ws, n->basis_fwd_ws, n->yaw, &final_pose);
    ivp_collide_shape_hit_t rem_hits[KCC_MAX_DEPEN_HITS];
    const size_t rem_total = ivp_environment_collide_shape_at(
        env, at_time, capsule, &final_pose, filter, rem_hits, KCC_MAX_DEPEN_HITS);
    const size_t rem_cnt = rem_total < KCC_MAX_DEPEN_HITS ? rem_total : KCC_MAX_DEPEN_HITS;

    double residual_depth = 0.0;
    for (size_t i = 0u; i < rem_cnt; ++i) {
        const double d = (double)rem_hits[i].penetration_depth;
        if (kcc_shove_light_body(n, &rem_hits[i], dt, false, rigid)) continue;
        if (d > residual_depth) residual_depth = d;
        if (seen_count < KCC_MAX_DEPEN_HITS) {
            seen_normals[seen_count][0] = (double)rem_hits[i].normal_ws.k[0];
            seen_normals[seen_count][1] = (double)rem_hits[i].normal_ws.k[1];
            seen_normals[seen_count][2] = (double)rem_hits[i].normal_ws.k[2];
            seen_unmovable[seen_count] = kcc_unmovable_target(&rem_hits[i]);
            seen_count++;
        }
    }

    if (residual_depth > n->radius * 0.02) {
        bool same_body = true;
        for (uint32_t i = 0u; i < seen_count; ++i) {
            for (uint32_t j = i + 1u; j < seen_count; ++j) {
                if (kcc_dot(seen_normals[i], seen_normals[j]) < -0.7) {
                    n->is_crushed = 1u;
                    same_body &= seen_unmovable[i] && seen_unmovable[i] == seen_unmovable[j];
                }
            }
        }
        if (n->is_crushed && same_body && kcc_step_out(env, n, at_time, from, capsule, filter)) n->is_crushed = 0u;
        if (n->is_crushed) {
            n->ground_state = IVP_CHAR_GROUND_CRUSHED;
            n->ragdoll_recommended = 1u;
        }
    }
}

/* The pieces of one unmovable body cannot crush anything between them: its surface
 * came up around the character, as where terrain is raised. Step onto it if the head
 * is free and has room above. Returns false if there is no such way out. */
static bool kcc_step_out(const ivp_environment_t *env, ivp_char_numeric_t *n, ivp_time_t at_time,
                         const double from[3], const ivp_query_shape_t *capsule,
                         const ivp_spatial_filter_t *filter)
{
    const double *u = n->up_dir_ws;
    const double height = 2.0 * (n->half_height + n->radius);
    const ivp_query_shape_t head = ivp_query_shape_sphere((ivp_real_t)(0.9 * n->radius));
    const double head_pos[3] = { from[0] + n->half_height * u[0], from[1] + n->half_height * u[1], from[2] + n->half_height * u[2] };
    const ivp_vec3r_t up = ivp_vec3r((ivp_real_t)u[0], (ivp_real_t)u[1], (ivp_real_t)u[2]);
    const ivp_vec3r_t down = ivp_vec3r((ivp_real_t)-u[0], (ivp_real_t)-u[1], (ivp_real_t)-u[2]);
    ivp_transform_r_t pose;
    ivp_shapecast_hit_t hit;
    kcc_build_pose(head_pos, u, n->basis_fwd_ws, n->yaw, &pose);
    double room = height;
    if (ivp_environment_shapecast_at(env, at_time, &head, &pose, &up, (ivp_real_t)height, filter, &hit)) {
        if (hit.initially_overlapping) return false;
        room = (double)hit.distance;
    }
    /* Down again from the highest place that is free, in steps */
    for (double lift = room - n->skin_width; lift > 0.0; lift -= 0.25 * n->radius) {
        const double at[3] = { from[0] + lift * u[0], from[1] + lift * u[1], from[2] + lift * u[2] };
        kcc_build_pose(at, u, n->basis_fwd_ws, n->yaw, &pose);
        if (ivp_environment_collide_shape_at(env, at_time, capsule, &pose, filter, NULL, 0u) != 0u) continue;
        double drop = lift;
        if (ivp_environment_shapecast_at(env, at_time, capsule, &pose, &down, (ivp_real_t)lift, filter, &hit)) {
            drop = fmax(0.0, (double)hit.distance - n->skin_width);
        }
        for (int k = 0; k < 3; ++k) n->pos_ws[k] = at[k] - drop * u[k];
        return true;
    }
    return false;
}

/* ── Auto-Step Up helper ────────────────────────────────────────────────── */

/* How far the capsule must reach over the lip of a step to stand on it: its round
 * bottom touches the lip with a walkable normal only then. */
static double kcc_sin_max_slope(const ivp_char_numeric_t *n)
{
    const double sin2_max = 1.0 - n->cos_max_slope * n->cos_max_slope;
    return sin2_max > 0.0 ? sqrt(sin2_max) : 0.0;
}

static double kcc_step_reach(const ivp_char_numeric_t *n)
{
    return n->skin_width + n->radius * (1.0 - kcc_sin_max_slope(n)) + 0.02;
}

/* Climbing a step moves the capsule farther than it walks. It walks slower
 * afterwards, until its pace is right again. Returns how far it was to walk. */
static double kcc_make_up_for_step(ivp_char_numeric_t *n, const double walk_dir[3], double rem[3])
{
    const double walk = kcc_dot(rem, walk_dir);
    if (n->step_ahead > 0.0) {
        double wait = n->step_ahead > 1.5 * kcc_step_reach(n) ? walk : 0.5 * walk;
        if (wait > n->step_ahead) wait = n->step_ahead;
        for (int k = 0; k < 3; ++k) rem[k] -= wait * walk_dir[k];
    }
    return walk;
}

/* Does the capsule roll over an edge with flatter ground behind it, such as the lip of
 * a low step? On a ramp the ground just ahead is as steep as the contact. */
static bool kcc_is_low_edge(const ivp_environment_t *env,
                            const ivp_char_numeric_t *n,
                            ivp_time_t at_time,
                            const ivp_spatial_filter_t *filter,
                            const double normal[3],
                            const double point[3])
{
    const double *u = n->up_dir_ws;
    const double cos_slope = kcc_dot(normal, u);
    double ahead[3];
    for (int k = 0; k < 3; ++k) ahead[k] = cos_slope * u[k] - normal[k];
    if (!kcc_norm(ahead)) return false;
    ivp_vec3r_t from, down;
    for (int k = 0; k < 3; ++k) {
        from.k[k] = (ivp_real_t)(point[k] + KCC_EDGE_PROBE * (ahead[k] + 2.0 * u[k]));
        down.k[k] = (ivp_real_t)-u[k];
    }
    ivp_shapecast_hit_t hit;
    if (!ivp_environment_raycast_at(env, at_time, &from, &down, (ivp_real_t)(4.0 * KCC_EDGE_PROBE),
                                    filter, &hit)) {
        return false;
    }
    const double face[3] = { (double)hit.hit_normal_ws.k[0], (double)hit.hit_normal_ws.k[1],
                             (double)hit.hit_normal_ws.k[2] };
    return kcc_dot(face, u) > 0.5 * (1.0 + cos_slope);
}

/* Lowers the lifted capsule after `fwd`. Does it land on walkable ground? Returns by
 * how much it is higher than before, or a negative value. */
static double kcc_step_landing(const ivp_environment_t *env,
                               const ivp_char_numeric_t *n,
                               ivp_time_t at_time,
                               const ivp_query_shape_t *capsule,
                               const ivp_spatial_filter_t *filter,
                               const double lifted[3], double up_d,
                               const double hdir[3], double fwd,
                               ivp_shapecast_hit_t *hit)
{
    const double *const u = n->up_dir_ws;
    double top[3];
    ivp_vec3r_t down;
    ivp_transform_r_t pose;
    for (int k = 0; k < 3; ++k) {
        top[k] = lifted[k] + hdir[k] * fwd;
        down.k[k] = (ivp_real_t)-u[k];
    }
    kcc_build_pose(top, u, n->basis_fwd_ws, n->yaw, &pose);
    if (!ivp_environment_shapecast_at(env, at_time, capsule, &pose, &down,
                                      (ivp_real_t)(up_d + n->skin_width * 2.0), filter, hit) ||
        hit->initially_overlapping) {
        return -1.0;
    }
    const double normal[3] = { (double)hit->hit_normal_ws.k[0], (double)hit->hit_normal_ws.k[1],
                               (double)hit->hit_normal_ws.k[2] };
    if (kcc_dot(normal, u) < n->cos_max_slope) return -1.0;
    const double drop = (double)hit->distance - n->skin_width;
    return up_d - (drop > 0.0 ? drop : 0.0);
}

/* Finds how far the lifted capsule walks to stand on the tread. */
static bool kcc_step_onto_tread(const ivp_environment_t *env,
                                const ivp_char_numeric_t *n,
                                ivp_time_t at_time,
                                const ivp_query_shape_t *capsule,
                                const ivp_spatial_filter_t *filter,
                                const double lifted[3], double up_d,
                                const double hdir[3], double hlen, double fwd_d,
                                double *out_fwd, double *out_climb,
                                ivp_shapecast_hit_t *out_land_hit)
{
    /* 3. Sweep straight down from probe position to verify a walkable flat top. That
     *    far ahead the capsule may already meet the edge of the next step, above all
     *    when it climbs stairs at an angle: look closer by then. */
    const double down_max = up_d + n->skin_width * 2.0;
    const ivp_vec3r_t dn_v = ivp_vec3r((ivp_real_t)(-n->up_dir_ws[0]),
                                       (ivp_real_t)(-n->up_dir_ws[1]),
                                       (ivp_real_t)(-n->up_dir_ws[2]));
    ivp_transform_r_t pose;
    ivp_shapecast_hit_t dn_hit = {0};
    bool walkable = false;
    for (int probe = 0; probe < 3 && !walkable; ++probe) {
        const double d = fwd_d * (1.0 - 0.25 * probe);
        const double over_lip[3] = {
            lifted[0] + hdir[0] * d,
            lifted[1] + hdir[1] * d,
            lifted[2] + hdir[2] * d
        };
        kcc_build_pose(over_lip, n->up_dir_ws, n->basis_fwd_ws, n->yaw, &pose);
        if (!ivp_environment_shapecast_at(env, at_time, capsule, &pose, &dn_v,
                                          (ivp_real_t)down_max, filter, &dn_hit) ||
            dn_hit.initially_overlapping) {
            return false;
        }
        const double dn_n[3] = {
            (double)dn_hit.hit_normal_ws.k[0],
            (double)dn_hit.hit_normal_ws.k[1],
            (double)dn_hit.hit_normal_ws.k[2]
        };
        walkable = kcc_dot(dn_n, n->up_dir_ws) >= n->cos_max_slope;
    }
    if (!walkable) return false;

    double drop_d = (double)dn_hit.distance - n->skin_width;
    if (drop_d < 0.0) drop_d = 0.0;
    const double verified_climb = up_d - drop_d;
    if (!(verified_climb > 1.0e-4) || verified_climb > n->step_height + n->skin_width) {
        return false;
    }

    /* 4. Settle at this substep's actual horizontal advance. If the settle sweep
     *    misses (thin air / gap) or hits a non-walkable rounded corner on the
     *    step lip, advance just far enough for the capsule's bottom hemisphere
     *    to reach a genuinely walkable normal (clamped to fwd_d). */
    const double lip_fwd = kcc_step_reach(n);
    double actual_fwd = fwd_d < hlen ? fwd_d : hlen;
    for (int attempt = 0; attempt < 3; ++attempt) {
        const double climb = kcc_step_landing(env, n, at_time, capsule, filter, lifted, up_d,
                                              hdir, actual_fwd, out_land_hit);
        if (climb > 1.0e-4) {
            *out_fwd = actual_fwd;
            *out_climb = climb > verified_climb ? verified_climb : climb;
            return true;
        }
        /* Tiny substep did not clear the rounded step lip yet: nudge over lip */
        if (attempt == 0 && actual_fwd < lip_fwd && lip_fwd <= fwd_d) {
            actual_fwd = lip_fwd;
            continue;
        }
        if (attempt <= 1 && actual_fwd < fwd_d) {
            const double step_fwd = lip_fwd + n->radius * 0.35;
            const double next_fwd = step_fwd < fwd_d ? step_fwd : fwd_d;
            if (next_fwd > actual_fwd + 1.0e-4) {
                actual_fwd = next_fwd;
                continue;
            }
        }
        return false;
    }
    return false;
}

/* On stairs with shallow treads the capsule never stands on a tread, only on the edges,
 * and what is as far ahead as on a wide tread is the edge of the next step. It goes just
 * far enough for the edge that it touches to carry it. `to_edge` leads from its axis to
 * the edge, at a right angle to both. A ramp is no flatter there than where it stopped
 * the capsule, at a slope with the cosine `barrier_cos`. */
static bool kcc_step_onto_edge(const ivp_environment_t *env,
                               const ivp_char_numeric_t *n,
                               ivp_time_t at_time,
                               const ivp_query_shape_t *capsule,
                               const ivp_spatial_filter_t *filter,
                               const double lifted[3], double up_d,
                               const double hdir[3], double fwd_d, const double to_edge[3],
                               double barrier_cos,
                               double *out_fwd, double *out_climb,
                               ivp_shapecast_hit_t *out_land_hit)
{
    const double dist = kcc_len(to_edge);
    const double toward = kcc_dot(to_edge, hdir);
    if (!(toward > 0.1 * dist)) return false;
    const double carried = dist - n->radius * kcc_sin_max_slope(n);
    for (int attempt = 0; attempt < 3; ++attempt) {
        const double fwd = (carried + 0.005 * (double)(1 << attempt)) * dist / toward;
        if (fwd <= 0.0) continue;
        if (fwd > fwd_d) return false;
        const double climb = kcc_step_landing(env, n, at_time, capsule, filter, lifted, up_d,
                                              hdir, fwd, out_land_hit);
        const double landing_cos = (double)out_land_hit->hit_normal_ws.k[0] * n->up_dir_ws[0] +
                                   (double)out_land_hit->hit_normal_ws.k[1] * n->up_dir_ws[1] +
                                   (double)out_land_hit->hit_normal_ws.k[2] * n->up_dir_ws[2];
        if (climb > 1.0e-4 && climb <= n->step_height + n->skin_width &&
            landing_cos > barrier_cos + 0.005) {
            *out_fwd = fwd;
            *out_climb = climb;
            return true;
        }
    }
    return false;
}

/* `barrier` is the point where the capsule touches what is in its way, and `barrier_cos`
 * the cosine of the slope there. */
static bool kcc_try_step_up(const ivp_environment_t *env,
                            const ivp_char_numeric_t *n,
                            ivp_time_t at_time,
                            const ivp_query_shape_t *capsule,
                            const ivp_spatial_filter_t *filter,
                            const double horiz_rem[3],
                            const double barrier[3], double barrier_cos,
                            double cur_pos[3],
                            double out_new_pos[3],
                            double *out_horiz_consumed,
                            ivp_shapecast_hit_t *out_land_hit)
{
    if (!(n->step_height > 1.0e-3)) return false;
    const double hlen = kcc_len(horiz_rem);
    if (!(hlen > 1.0e-5)) return false;
    const double hdir[3] = { horiz_rem[0] / hlen, horiz_rem[1] / hlen, horiz_rem[2] / hlen };

    /* 1. Sweep straight up along +up_dir_ws by step_height */
    ivp_transform_r_t pose;
    kcc_build_pose(cur_pos, n->up_dir_ws, n->basis_fwd_ws, n->yaw, &pose);
    const ivp_vec3r_t up_v = ivp_vec3r((ivp_real_t)n->up_dir_ws[0],
                                       (ivp_real_t)n->up_dir_ws[1],
                                       (ivp_real_t)n->up_dir_ws[2]);
    ivp_shapecast_hit_t up_hit;
    double up_d = n->step_height;
    if (ivp_environment_shapecast_at(env, at_time, capsule, &pose, &up_v,
                                     (ivp_real_t)n->step_height, filter, &up_hit)) {
        if (up_hit.initially_overlapping) return false;
        up_d = (double)up_hit.distance - n->skin_width;
        if (!(up_d > 1.0e-3)) return false;
    }

    double lifted[3] = {
        cur_pos[0] + n->up_dir_ws[0] * up_d,
        cur_pos[1] + n->up_dir_ws[1] * up_d,
        cur_pos[2] + n->up_dir_ws[2] * up_d
    };

    /* 2. Sweep horizontally across the step lip */
    const double min_probe = n->radius + 0.08;
    const double probe_d = hlen > min_probe ? hlen : min_probe;
    kcc_build_pose(lifted, n->up_dir_ws, n->basis_fwd_ws, n->yaw, &pose);
    const ivp_vec3r_t h_v = ivp_vec3r((ivp_real_t)hdir[0], (ivp_real_t)hdir[1], (ivp_real_t)hdir[2]);
    ivp_shapecast_hit_t fwd_hit;
    double fwd_d = probe_d;
    if (ivp_environment_shapecast_at(env, at_time, capsule, &pose, &h_v,
                                     (ivp_real_t)probe_d, filter, &fwd_hit)) {
        if (fwd_hit.initially_overlapping) return false;
        fwd_d = (double)fwd_hit.distance - n->skin_width;
        if (!(fwd_d > 1.0e-3)) return false;
    }

    double actual_fwd = 0.0, actual_climb = 0.0;
    double to_edge[3];
    for (int k = 0; k < 3; ++k) to_edge[k] = barrier[k] - cur_pos[k];
    const double above = kcc_dot(to_edge, n->up_dir_ws);
    for (int k = 0; k < 3; ++k) to_edge[k] -= above * n->up_dir_ws[k];
    if (!kcc_step_onto_tread(env, n, at_time, capsule, filter, lifted, up_d, hdir, hlen, fwd_d,
                             &actual_fwd, &actual_climb, out_land_hit) &&
        !kcc_step_onto_edge(env, n, at_time, capsule, filter, lifted, up_d, hdir, fwd_d, to_edge,
                            barrier_cos, &actual_fwd, &actual_climb, out_land_hit)) {
        return false;
    }

    out_new_pos[0] = cur_pos[0] + hdir[0] * actual_fwd + n->up_dir_ws[0] * actual_climb;
    out_new_pos[1] = cur_pos[1] + hdir[1] * actual_fwd + n->up_dir_ws[1] * actual_climb;
    out_new_pos[2] = cur_pos[2] + hdir[2] * actual_fwd + n->up_dir_ws[2] * actual_climb;
    *out_horiz_consumed = actual_fwd < hlen ? actual_fwd : hlen;
    return true;
}

/* ── Main per-character substep (invoked inside Priority-460 bus / post_sim) */

void ivp_char_step_substep(ivp_environment_t *env,
                           uint32_t char_slot,
                           double dt,
                           bool is_first_substep,
                           const ivp_char_rigid_access_t *rigid)
{
    if (!env || !env->pl || !env->pl->char_system || !(dt > 0.0)) return;
    ivp_char_system_t *sys = env->pl->char_system;
    if (char_slot >= sys->cap) return;
    ivp_char_inst_t *inst = &sys->chars[char_slot];
    ivp_char_numeric_t *n = &inst->num;
    if (!n->alive || !n->active) return;

    n->stepped_in_bus = 1u;

    const ivp_time_t at_time = env->pl->time_of_last_psi;
    const bool live_substep = env->pl->in_psi;

    /* Resolve gravity (up_dir_ws was already parallel-transported in begin_psi) */
    double grav[3], derived_up[3], g_mag = 0.0;
    kcc_derive_up_from_gravity(env, n->up_dir_ws, derived_up, grav, &g_mag);

    const ivp_query_shape_t capsule =
        ivp_query_shape_capsule((ivp_real_t)n->radius, (ivp_real_t)n->half_height);
    ivp_spatial_filter_t filter;
    kcc_build_filter(n, live_substep, &filter);

    const double start_height = kcc_dot(n->pos_ws, n->up_dir_ws);

    /* 1. Carry with moving/rotating rigid platform or deforming softbody support */
    n->psi_elapsed = is_first_substep ? dt : n->psi_elapsed + dt;
    if (is_first_substep) memset(n->leave_ride_ws, 0, sizeof(n->leave_ride_ws));
    kcc_carry_with_support(env, inst, at_time, is_first_substep, &capsule, &filter);
    const bool was_grounded = is_first_substep ? (n->was_grounded_psi != 0u)
                                               : (n->is_grounded != 0u);

    /* Apply caller yaw rate */
    if (fabs(n->yaw_rate) > 1.0e-9) {
        n->yaw = kcc_wrap_angle(n->yaw + n->yaw_rate * dt);
    }

    /* 2. EPA depenetration, crush detection, and fast-impact tracking */
    kcc_depenetrate(env, inst, at_time, dt, &capsule, &filter, rigid);
    if (n->is_crushed) {
        memset(n->vel_ws, 0, sizeof(n->vel_ws));
        memset(n->launch_vel_ws, 0, sizeof(n->launch_vel_ws));
        kcc_reset_ground(inst);
        n->ground_state = IVP_CHAR_GROUND_CRUSHED;
        return;
    }

    /* 3. Compose velocity: horizontal desired velocity (orthogonal to up_dir) +
     *    vertical velocity (gravity + optional grounded jump with recoil). */
    const double u[3] = { n->up_dir_ws[0], n->up_dir_ws[1], n->up_dir_ws[2] };
    double v_up = kcc_dot(n->vel_ws, u);
    bool jumped = false;

    if (n->jump_requested && was_grounded) {
        v_up = n->jump_speed;
        n->jump_requested = 0u;
        jumped = true;

        /* Equal-and-opposite jump recoil impulse onto dynamic rigid / softbody support */
        const double recoil_imp[3] = {
            -u[0] * (n->mass * n->jump_speed),
            -u[1] * (n->mass * n->jump_speed),
            -u[2] * (n->mass * n->jump_speed)
        };
        if (n->support_target == IVP_SPATIAL_HIT_RIGID && inst->support_obj && n->enable_rigid_push) {
            kcc_apply_rigid_impulse(inst->support_obj, n->ground_point_ws, recoil_imp, rigid);
        }
#if IVP_ENABLE_SOFTBODY
        else if (n->support_target == IVP_SPATIAL_HIT_SOFTBODY &&
                 n->enable_softbody_coupling && n->has_support_pose) {
            ivp_soft_system_apply_element_impulse(env, n->support_softbody,
                                                  n->support_soft_element,
                                                  n->support_soft_bary, recoil_imp);
        }
#endif
    } else if (was_grounded) {
        /* A grounded character that did not jump has no ballistic vertical velocity;
         * climbing walkable slopes and steps is driven purely by slide/step-up. */
        v_up = 0.0;
    }

    /* Integrate gravity along -up_dir_ws (or true gravity vector scaled by gravity_scale) */
    const double g_proj_up = n->use_explicit_up
                                 ? (-g_mag * n->gravity_scale)
                                 : (kcc_dot(grav, u) * n->gravity_scale);
    v_up += g_proj_up * dt;

    /* Desired horizontal velocity in tangent plane orthogonal to up_dir_ws */
    const double des_up = kcc_dot(n->desired_vel_ws, u);
    double v_horiz[3] = {
        n->desired_vel_ws[0] - des_up * u[0],
        n->desired_vel_ws[1] - des_up * u[1],
        n->desired_vel_ws[2] - des_up * u[2]
    };
    const bool adds_to_launch = !was_grounded && kcc_len(v_horiz) >= 1.0e-6 &&
                                kcc_len(n->launch_vel_ws) > 1.0e-6;
    if (adds_to_launch) {
        for (int k = 0; k < 3; ++k) v_horiz[k] += n->launch_vel_ws[k];
    }

    /* Steep slope: strip uphill command and preserve downhill gravity slide momentum */
    if (!was_grounded && n->ground_state == IVP_CHAR_GROUND_ON_STEEP_SLOPE) {
        double wall_n[3] = {
            n->ground_normal_ws[0] - kcc_dot(n->ground_normal_ws, u) * u[0],
            n->ground_normal_ws[1] - kcc_dot(n->ground_normal_ws, u) * u[1],
            n->ground_normal_ws[2] - kcc_dot(n->ground_normal_ws, u) * u[2]
        };
        if (kcc_norm(wall_n)) {
            const double into = kcc_dot(v_horiz, wall_n);
            if (into < 0.0) {
                v_horiz[0] -= into * wall_n[0];
                v_horiz[1] -= into * wall_n[1];
                v_horiz[2] -= into * wall_n[2];
            }
            const double cur_up = kcc_dot(n->vel_ws, u);
            const double cur_h[3] = {
                n->vel_ws[0] - cur_up * u[0],
                n->vel_ws[1] - cur_up * u[1],
                n->vel_ws[2] - cur_up * u[2]
            };
            const double slide_down = kcc_dot(cur_h, wall_n);
            if (slide_down > 0.0 && kcc_dot(v_horiz, wall_n) < slide_down) {
                const double add = slide_down - kcc_dot(v_horiz, wall_n);
                v_horiz[0] += add * wall_n[0];
                v_horiz[1] += add * wall_n[1];
                v_horiz[2] += add * wall_n[2];
            }
        }
    }

    /* When airborne with no horizontal command, retain existing horizontal momentum */
    if (!was_grounded && !adds_to_launch && kcc_len(v_horiz) < 1.0e-6) {
        const double cur_up = kcc_dot(n->vel_ws, u);
        v_horiz[0] = n->vel_ws[0] - cur_up * u[0];
        v_horiz[1] = n->vel_ws[1] - cur_up * u[1];
        v_horiz[2] = n->vel_ws[2] - cur_up * u[2];
    }

    n->vel_ws[0] = v_horiz[0] + v_up * u[0];
    n->vel_ws[1] = v_horiz[1] + v_up * u[1];
    n->vel_ws[2] = v_horiz[2] + v_up * u[2];
    double arrival[3];
    kcc_world_velocity(n, arrival);

    /* 4. Multi-iteration Capsule Shapecast Collide-and-Slide */
    double rem[3] = { n->vel_ws[0] * dt, n->vel_ws[1] * dt, n->vel_ws[2] * dt };
    double walk_dir[3] = { v_horiz[0], v_horiz[1], v_horiz[2] };
    /* It stopped, turned aside or left the ground: nothing to make up for. */
    if (jumped || !was_grounded || !kcc_norm(walk_dir) ||
        kcc_dot(walk_dir, n->step_dir_ws) < 0.7) {
        n->step_ahead = 0.0;
    }
    const double walk = kcc_make_up_for_step(n, walk_dir, rem);
    const double walk_from = kcc_dot(n->pos_ws, walk_dir);
    bool climbed = false;
    bool grounded_now = false;
    bool hit_steep = false;
    ivp_shapecast_hit_t best_ground_hit;
    memset(&best_ground_hit, 0, sizeof(best_ground_hit));
    double best_ground_cos = -2.0;

    ivp_shapecast_hit_t steep_hit;
    memset(&steep_hit, 0, sizeof(steep_hit));
    double best_steep_cos = -2.0;

    double plane_normals[KCC_MAX_SLIDE_ITERS][3];
    int plane_count = 0;

    for (int iter = 0; iter < KCC_MAX_SLIDE_ITERS; ++iter) {
        const double rem_len = kcc_len(rem);
        if (!(rem_len > 1.0e-6)) break;

        const double dir[3] = { rem[0] / rem_len, rem[1] / rem_len, rem[2] / rem_len };
        ivp_transform_r_t pose;
        kcc_build_pose(n->pos_ws, u, n->basis_fwd_ws, n->yaw, &pose);
        const ivp_vec3r_t dir_v = ivp_vec3r((ivp_real_t)dir[0], (ivp_real_t)dir[1], (ivp_real_t)dir[2]);

        ivp_shapecast_hit_t hit;
        if (!ivp_environment_shapecast_at(env, at_time, &capsule, &pose, &dir_v,
                                          (ivp_real_t)(rem_len + n->skin_width), &filter, &hit)) {
            n->pos_ws[0] += rem[0];
            n->pos_ws[1] += rem[1];
            n->pos_ws[2] += rem[2];
            rem[0] = rem[1] = rem[2] = 0.0;
            break;
        }

        const double hn[3] = {
            (double)hit.hit_normal_ws.k[0],
            (double)hit.hit_normal_ws.k[1],
            (double)hit.hit_normal_ws.k[2]
        };
        const double hpt[3] = {
            (double)hit.hit_point_ws.k[0],
            (double)hit.hit_point_ws.k[1],
            (double)hit.hit_point_ws.k[2]
        };

        if (hit.target == IVP_SPATIAL_HIT_RIGID && hit.rigid_object) {
            kcc_record_impact_if_stronger(n, hit.rigid_object, hn, hpt);
        }

        if (hit.initially_overlapping) {
            const double depth = (double)hit.penetration_depth + n->skin_width * 0.5;
            const double push[3] = { hn[0] * depth, hn[1] * depth, hn[2] * depth };
            kcc_push_out(env, n, at_time, push, &filter);
        } else {
            double advance = (double)hit.distance - n->skin_width;
            if (advance < 0.0) advance = 0.0;
            if (advance > rem_len) advance = rem_len;
            n->pos_ws[0] += dir[0] * advance;
            n->pos_ws[1] += dir[1] * advance;
            n->pos_ws[2] += dir[2] * advance;
            rem[0] -= dir[0] * advance;
            rem[1] -= dir[1] * advance;
            rem[2] -= dir[2] * advance;
        }

        const double cos_slope = kcc_dot(hn, u);
        const bool is_walkable = (cos_slope >= n->cos_max_slope);

        if (is_walkable) {
            grounded_now = true;
            /* The ground carries the weight: none of it slides downhill. */
            const double sink = kcc_dot(rem, u), vsink = kcc_dot(n->vel_ws, u);
            for (int k = 0; k < 3; ++k) {
                if (sink < 0.0) rem[k] -= sink * u[k];
                if (vsink < 0.0) n->vel_ws[k] -= vsink * u[k];
            }
            if (cos_slope > best_ground_cos) {
                best_ground_cos = cos_slope;
                best_ground_hit = hit;
            }
        } else if (cos_slope > 0.05) {
            hit_steep = true;
            if (cos_slope > best_steep_cos) {
                best_steep_cos = cos_slope;
                steep_hit = hit;
            }
        }

        /* Try Auto-Step Up when hitting a non-walkable barrier while grounded */
        if (!is_walkable && cos_slope > -0.35 && (was_grounded || grounded_now) && !jumped) {
            const double rem_up = kcc_dot(rem, u);
            const double horiz_rem[3] = {
                rem[0] - rem_up * u[0],
                rem[1] - rem_up * u[1],
                rem[2] - rem_up * u[2]
            };
            double stepped_pos[3], consumed = 0.0;
            ivp_shapecast_hit_t step_land;
            if (kcc_try_step_up(env, n, at_time, &capsule, &filter, horiz_rem, hpt, cos_slope,
                                n->pos_ws, stepped_pos, &consumed, &step_land)) {
                n->pos_ws[0] = stepped_pos[0];
                n->pos_ws[1] = stepped_pos[1];
                n->pos_ws[2] = stepped_pos[2];
                const double hlen = kcc_len(horiz_rem);
                const double frac = hlen > 1.0e-9 ? (1.0 - consumed / hlen) : 0.0;
                const double keep = frac > 0.0 ? frac : 0.0;
                climbed = true;
                rem[0] = horiz_rem[0] * keep;
                rem[1] = horiz_rem[1] * keep;
                rem[2] = horiz_rem[2] * keep;
                const double vn_step = kcc_dot(n->vel_ws, u);
                if (vn_step < 0.0) {
                    n->vel_ws[0] -= vn_step * u[0];
                    n->vel_ws[1] -= vn_step * u[1];
                    n->vel_ws[2] -= vn_step * u[2];
                }
                grounded_now = true;
                n->step_up_cooldown = 3u;
                const double sn[3] = {
                    (double)step_land.hit_normal_ws.k[0],
                    (double)step_land.hit_normal_ws.k[1],
                    (double)step_land.hit_normal_ws.k[2]
                };
                const double scos = kcc_dot(sn, u);
                if (scos > best_ground_cos) {
                    best_ground_cos = scos;
                    best_ground_hit = step_land;
                }
                continue;
            }
        }

        /* Two-way lateral push impulse against dynamic rigid bodies or softbodies */
        if (!is_walkable && cos_slope > -0.5) {
            const double push_speed = -kcc_dot(n->vel_ws, hn);
            if (push_speed > 0.05) {
                const double max_j = n->max_push_force * dt;
                double jmag = n->mass * push_speed * 0.35;
                if (jmag > max_j) jmag = max_j;
                if (hit.target == IVP_SPATIAL_HIT_RIGID) {
                    /* Never faster than the character walks */
                    double v_char[3];
                    kcc_world_velocity(n, v_char);
                    const double into[3] = { -hn[0], -hn[1], -hn[2] };
                    const double need = kcc_impulse_to_speed(hit.rigid_object, hpt, into,
                                                             kcc_dot(v_char, into), rigid);
                    if (jmag > need) jmag = need;
                }
                const double push_imp[3] = { -hn[0] * jmag, -hn[1] * jmag, -hn[2] * jmag };
                if (hit.target == IVP_SPATIAL_HIT_RIGID && hit.rigid_object && n->enable_rigid_push) {
                    kcc_apply_rigid_impulse(hit.rigid_object, hpt, push_imp, rigid);
                }
#if IVP_ENABLE_SOFTBODY
                else if (hit.target == IVP_SPATIAL_HIT_SOFTBODY && n->enable_softbody_coupling) {
                    double sbary[3], spt[3], svel[3];
                    if (ivp_soft_system_query_element_support(env, hit.soft_handle,
                                                              hit.element_index, hpt,
                                                              sbary, spt, svel)) {
                        ivp_soft_system_apply_element_impulse(env, hit.soft_handle,
                                                              hit.element_index, sbary, push_imp);
                    }
                }
#endif
            }
        }

        /* Steep slope: strip uphill horizontal motion before plane projection */
        double slide_n[3] = { hn[0], hn[1], hn[2] };
        if (!is_walkable && cos_slope > 1.0e-4) {
            double wall_n[3] = {
                hn[0] - cos_slope * u[0],
                hn[1] - cos_slope * u[1],
                hn[2] - cos_slope * u[2]
            };
            if (kcc_norm(wall_n)) {
                const double rem_up = kcc_dot(rem, u);
                const double rem_h[3] = {
                    rem[0] - rem_up * u[0],
                    rem[1] - rem_up * u[1],
                    rem[2] - rem_up * u[2]
                };
                const double into_rem = kcc_dot(rem_h, wall_n);
                if (into_rem < 0.0) {
                    rem[0] -= into_rem * wall_n[0];
                    rem[1] -= into_rem * wall_n[1];
                    rem[2] -= into_rem * wall_n[2];
                }
                const double vel_up_cur = kcc_dot(n->vel_ws, u);
                const double vel_h[3] = {
                    n->vel_ws[0] - vel_up_cur * u[0],
                    n->vel_ws[1] - vel_up_cur * u[1],
                    n->vel_ws[2] - vel_up_cur * u[2]
                };
                const double into_vel = kcc_dot(vel_h, wall_n);
                if (into_vel < 0.0) {
                    n->vel_ws[0] -= into_vel * wall_n[0];
                    n->vel_ws[1] -= into_vel * wall_n[1];
                    n->vel_ws[2] -= into_vel * wall_n[2];
                }
            }
        }

        /* The lip of a low step lifts a walking character without slowing it down. */
        const bool over_edge = is_walkable && was_grounded && !jumped &&
                               kcc_dot(rem, hn) < 0.0 && cos_slope < 0.9999 &&
                               kcc_is_low_edge(env, n, at_time, &filter, hn, hpt);
        if (over_edge) {
            const double rise = -kcc_dot(rem, hn) / cos_slope;
            for (int k = 0; k < 3; ++k) rem[k] += rise * u[k];
        }

        /* Clip rem and vel_ws against contact plane */
        const double rem_dot = kcc_dot(rem, slide_n);
        if (rem_dot < 0.0) {
            rem[0] -= rem_dot * slide_n[0];
            rem[1] -= rem_dot * slide_n[1];
            rem[2] -= rem_dot * slide_n[2];
        }
        const double launch_dot = kcc_dot(n->launch_vel_ws, slide_n);
        if (launch_dot < 0.0) {
            const double slide_up = kcc_dot(slide_n, u);
            for (int k = 0; k < 3; ++k)
                n->launch_vel_ws[k] -= launch_dot * (slide_n[k] - slide_up * u[k]);
        }
        const double pre_vel_up = kcc_dot(n->vel_ws, u);
        const double vel_dot = kcc_dot(n->vel_ws, slide_n);
        if (vel_dot < 0.0 && !over_edge) {
            n->vel_ws[0] -= vel_dot * slide_n[0];
            n->vel_ws[1] -= vel_dot * slide_n[1];
            n->vel_ws[2] -= vel_dot * slide_n[2];
            /* Prevent horizontal walking into a stair edge, ramp crest, or curved
             * obstacle from injecting phantom upward launch velocity when not jumping. */
            if (!jumped && cos_slope > 0.0) {
                const double post_vel_up = kcc_dot(n->vel_ws, u);
                const double max_vel_up = (was_grounded || is_walkable)
                                              ? 0.0
                                              : (pre_vel_up > 0.0 ? pre_vel_up : 0.0);
                if (post_vel_up > max_vel_up) {
                    const double cut = post_vel_up - max_vel_up;
                    n->vel_ws[0] -= cut * u[0];
                    n->vel_ws[1] -= cut * u[1];
                    n->vel_ws[2] -= cut * u[2];
                }
            }
        }

        /* Multi-plane crease & 3-plane corner resolution: verify rem satisfies
         * ALL earlier contact planes instead of checking only plane_count - 1. */
        if (plane_count > 0) {
            bool corner_blocked = false;
            for (int p = 0; p < plane_count; ++p) {
                if (kcc_dot(rem, plane_normals[p]) < -1.0e-6) {
                    if (kcc_dot(plane_normals[p], slide_n) < 0.999) {
                        double crease[3];
                        kcc_cross(plane_normals[p], slide_n, crease);
                        if (kcc_norm(crease)) {
                            const double d_cr = kcc_dot(rem, crease);
                            rem[0] = crease[0] * d_cr;
                            rem[1] = crease[1] * d_cr;
                            rem[2] = crease[2] * d_cr;
                        } else {
                            corner_blocked = true;
                            break;
                        }
                    } else {
                        corner_blocked = true;
                        break;
                    }
                    /* Check if crease still violates any third plane -> 3-plane corner */
                    for (int q = 0; q < plane_count; ++q) {
                        if (q != p && kcc_dot(rem, plane_normals[q]) < -1.0e-6) {
                            corner_blocked = true;
                            break;
                        }
                    }
                    if (corner_blocked) break;
                }
            }
            if (corner_blocked) {
                rem[0] = rem[1] = rem[2] = 0.0;
                break;
            }
        }

        if (plane_count < KCC_MAX_SLIDE_ITERS) {
            plane_normals[plane_count][0] = slide_n[0];
            plane_normals[plane_count][1] = slide_n[1];
            plane_normals[plane_count][2] = slide_n[2];
            plane_count++;
        }
    }

    if (climbed || n->step_ahead > 0.0) {
        n->step_ahead += kcc_dot(n->pos_ws, walk_dir) - walk_from - walk;
        if (n->step_ahead < 0.0) n->step_ahead = 0.0;
        memcpy(n->step_dir_ws, walk_dir, sizeof(walk_dir));
    }

    /* 5. Ground-Contact & Downhill Snap-Down (decrement cooldown once per PSI).
     *    During step_up_cooldown, limit snap distance to a short skin-contact
     *    probe so the capsule keeps solid grounding on the newly climbed tread
     *    without snapping back down onto the lower stair. */
    const bool in_step_cooldown = (n->step_up_cooldown > 0u);
    if (in_step_cooldown && is_first_substep) {
        n->step_up_cooldown--;
    }
    /* A tread edge may hide the walkable face for several frames. Retry
     * only within the original drop budget, without granting an air jump. */
    if (was_grounded) n->snap_remaining = n->step_down_height;
    n->snap_remaining -= fmax(0.0, start_height - kcc_dot(n->pos_ws, u));
    if (jumped || kcc_dot(n->vel_ws, u) > 0.1 || n->snap_remaining < 0.0) {
        n->snap_remaining = 0.0;
    }
    if (!grounded_now && (was_grounded || n->snap_remaining > 0.0) &&
        !jumped && kcc_dot(n->vel_ws, u) <= 0.1) {
        ivp_shapecast_hit_t snap_hit;
        const double contact_snap = n->skin_width * 3.0;
        const double max_snap = (!in_step_cooldown && n->snap_remaining > 1.0e-3)
                                    ? (n->snap_remaining + n->skin_width * 2.0)
                                    : contact_snap;
        if (kcc_probe_ground(env, n, at_time, &capsule, &filter, max_snap, &snap_hit)) {
            const double sn[3] = {
                (double)snap_hit.hit_normal_ws.k[0],
                (double)snap_hit.hit_normal_ws.k[1],
                (double)snap_hit.hit_normal_ws.k[2]
            };
            if (kcc_dot(sn, u) >= n->cos_max_slope) {
                double drop = (double)snap_hit.distance - n->skin_width;
                if (drop < 0.0) drop = 0.0;
                n->pos_ws[0] -= u[0] * drop;
                n->pos_ws[1] -= u[1] * drop;
                n->pos_ws[2] -= u[2] * drop;
                const double vn = kcc_dot(n->vel_ws, u);
                if (vn < 0.0) {
                    n->vel_ws[0] -= vn * u[0];
                    n->vel_ws[1] -= vn * u[1];
                    n->vel_ws[2] -= vn * u[2];
                }
                grounded_now = true;
                best_ground_hit = snap_hit;
                best_ground_cos = kcc_dot(sn, u);
            }
        }
    }

    /* 6. Ground state classification & two-way standing weight coupling */
    if (grounded_now && best_ground_cos >= n->cos_max_slope) {
        const bool landed = !n->is_grounded;
        n->is_grounded = 1u;
        memset(n->launch_vel_ws, 0, sizeof(n->launch_vel_ws));
        n->ground_state = IVP_CHAR_GROUND_ON_GROUND;
        kcc_store_ground_contact(n, &best_ground_hit);

        /* Zero-gravity worlds apply zero downward phantom weight impulse! */
        const double weight_g = g_mag * n->gravity_scale;
        const bool has_weight = (weight_g > 1.0e-9);

        if (best_ground_hit.target == IVP_SPATIAL_HIT_RIGID && best_ground_hit.rigid_object) {
            ivp_object_t *ground = best_ground_hit.rigid_object;
            const bool arrived = landed || inst->support_obj != ground;
            kcc_capture_rigid_support(inst, &best_ground_hit, at_time);
            if (n->enable_rigid_push) {
                double jmag = has_weight ? n->mass * weight_g * dt : 0.0;
                const double inv_mass = kcc_inv_mass_at(ground, n->ground_point_ws, u);
                if (arrived && inv_mass > 1.0e-12) {
                    /* From here on both move together: the body takes its share of the
                     * momentum that the character arrives with. */
                    const double closing =
                        kcc_body_speed_along(ground, n->ground_point_ws, u, rigid) -
                        kcc_dot(arrival, u);
                    jmag = fmax(jmag, closing / (1.0 / n->mass + inv_mass));
                }
                const double imp[3] = { -u[0] * jmag, -u[1] * jmag, -u[2] * jmag };
                kcc_apply_rigid_impulse(ground, n->ground_point_ws, imp, rigid);
            }
        }
#if IVP_ENABLE_SOFTBODY
        else if (best_ground_hit.target == IVP_SPATIAL_HIT_SOFTBODY) {
            kcc_capture_soft_support(env, inst, best_ground_hit.soft_handle,
                                     best_ground_hit.element_index, n->ground_point_ws);
            if (n->enable_softbody_coupling && n->has_support_pose && has_weight) {
                const double weight = n->mass * weight_g * dt;
                const double weight_imp[3] = { -u[0] * weight, -u[1] * weight, -u[2] * weight };
                ivp_soft_system_apply_element_impulse(env, n->support_softbody,
                                                      n->support_soft_element,
                                                      n->support_soft_bary, weight_imp);
            }
        }
#endif
        else {
            kcc_clear_support(inst);
        }
        if (landed) {
            const double up = kcc_dot(n->ground_velocity_ws, u);
            for (int k = 0; k < 3; ++k) n->vel_ws[k] -= n->ground_velocity_ws[k] - up * u[k];
        }
    } else if (hit_steep) {
        kcc_leave_ground(inst);
        n->is_grounded = 0u;
        n->ground_state = IVP_CHAR_GROUND_ON_STEEP_SLOPE;
        n->ground_normal_ws[0] = (double)steep_hit.hit_normal_ws.k[0];
        n->ground_normal_ws[1] = (double)steep_hit.hit_normal_ws.k[1];
        n->ground_normal_ws[2] = (double)steep_hit.hit_normal_ws.k[2];
        n->ground_point_ws[0]  = (double)steep_hit.hit_point_ws.k[0];
        n->ground_point_ws[1]  = (double)steep_hit.hit_point_ws.k[1];
        n->ground_point_ws[2]  = (double)steep_hit.hit_point_ws.k[2];
        kcc_clear_support(inst);
    } else {
        kcc_leave_ground(inst);
        n->is_grounded = 0u;
        n->ground_state = IVP_CHAR_GROUND_AIRBORNE;
        n->ground_normal_ws[0] = u[0];
        n->ground_normal_ws[1] = u[1];
        n->ground_normal_ws[2] = u[2];
        kcc_clear_support(inst);
    }

    for (int k = 0; k < 3; ++k) {
        n->pos_ws[k] = kcc_canon(n->pos_ws[k]);
        n->vel_ws[k] = kcc_canon(n->vel_ws[k]);
        n->launch_vel_ws[k] = kcc_canon(n->launch_vel_ws[k]);
    }
}

/* ── Priority-460 bus controller for rigid-coupled characters ─────────────── */

static int kcc_bus_get_priority(ivp_sim_ctrl_t *c)
{
    (void)c;
    return IVP_CP_STIFF_SPRINGS; /* 460 */
}

static ivp_pvec_t *kcc_bus_get_associated_cores(ivp_sim_ctrl_t *c)
{
    ivp_char_bus_ctrl_t *ctrl = (ivp_char_bus_ctrl_t *)c;
    return &ctrl->controlled_cores;
}

static void kcc_bus_core_deleted(ivp_sim_ctrl_t *c, ivp_core_t *core)
{
    ivp_char_bus_ctrl_t *ctrl = (ivp_char_bus_ctrl_t *)c;
    (void)ivp_pvec_remove_if_present(&ctrl->controlled_cores, core);
}

static void kcc_bus_do_simulation(ivp_sim_ctrl_t *c, ivp_sim_es_t *es, ivp_pvec_t *core_list)
{
    (void)core_list;
    ivp_char_bus_ctrl_t *ctrl = (ivp_char_bus_ctrl_t *)c;
    if (!ctrl || !ctrl->env || ctrl->char_count == 0u) return;
    for (uint32_t i = 0u; i < ctrl->char_count; ++i) {
        ivp_char_step_substep(ctrl->env, ctrl->char_slots[i], es->delta_time, true, NULL);
    }
}

static const ivp_sim_ctrl_vt_t g_kcc_bus_vt = {
    kcc_bus_get_priority,
    kcc_bus_do_simulation,
    kcc_bus_get_associated_cores,
    kcc_bus_core_deleted,
    NULL
};

static ivp_char_bus_ctrl_t *kcc_bus_ctrl_create(ivp_environment_t *env)
{
    ivp_char_bus_ctrl_t *ctrl = (ivp_char_bus_ctrl_t *)ivp_alloc(
        env->allocator, sizeof(ivp_char_bus_ctrl_t));
    if (!ctrl) return NULL;
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->base.vt = &g_kcc_bus_vt;
    ctrl->base.registration_sequence = (UINT64_C(1) << 63) | (UINT64_C(1) << 62);
    ctrl->env = env;
    ivp_pvec_init_with_allocator(&ctrl->controlled_cores, env->allocator);
    return ctrl;
}

static void kcc_bus_ctrl_detach(ivp_char_bus_ctrl_t *ctrl, bool silently)
{
    if (!ctrl) return;
    if (ctrl->attached && ivp_pvec_len(&ctrl->controlled_cores) > 0) {
        ivp_ctrl_mgr_remove_controller_from_environment(ctrl->env, &ctrl->base, silently);
    }
    ivp_pvec_remove_all(&ctrl->controlled_cores);
    ctrl->char_count = 0u;
    ctrl->attached = false;
}

static void kcc_bus_ctrl_destroy(ivp_char_bus_ctrl_t *ctrl)
{
    if (!ctrl) return;
    const ivp_allocator_t *alloc = ctrl->env->allocator;
    kcc_bus_ctrl_detach(ctrl, true);
    ivp_pvec_clear(&ctrl->controlled_cores);
    if (ctrl->char_slots) {
        ivp_free(alloc, ctrl->char_slots, (size_t)ctrl->char_cap * sizeof(uint32_t));
    }
    ivp_free(alloc, ctrl, sizeof(*ctrl));
}

static ivp_char_bus_ctrl_t *kcc_acquire_bus_ctrl(ivp_environment_t *env,
                                                 ivp_char_system_t *sys,
                                                 uint32_t idx)
{
    while (idx >= sys->bus_ctrl_count) {
        if (sys->bus_ctrl_count == sys->bus_ctrl_cap) {
            const uint32_t new_cap = sys->bus_ctrl_cap ? sys->bus_ctrl_cap * 2u : 4u;
            ivp_char_bus_ctrl_t **arr = (ivp_char_bus_ctrl_t **)ivp_realloc(
                env->allocator, sys->bus_ctrls,
                (size_t)sys->bus_ctrl_cap * sizeof(*arr),
                (size_t)new_cap * sizeof(*arr));
            if (!arr) return NULL;
            sys->bus_ctrls = arr;
            sys->bus_ctrl_cap = new_cap;
        }
        ivp_char_bus_ctrl_t *bc = kcc_bus_ctrl_create(env);
        if (!bc) return NULL;
        sys->bus_ctrls[sys->bus_ctrl_count++] = bc;
    }
    return sys->bus_ctrls[idx];
}

static bool kcc_bus_ctrl_assign(ivp_char_bus_ctrl_t *ctrl,
                                ivp_core_t *const *cores, uint32_t core_count,
                                const uint32_t *char_slots, uint32_t char_count,
                                uint64_t group_seq)
{
    if (!ctrl || core_count == 0u || char_count == 0u) return false;
    ivp_environment_t *env = ctrl->env;
    ctrl->base.registration_sequence =
        (UINT64_C(1) << 63) | (UINT64_C(1) << 62) | (group_seq & ((UINT64_C(1) << 62) - 1u));

    if (char_count > ctrl->char_cap) {
        uint32_t new_cap = ctrl->char_cap ? ctrl->char_cap * 2u : 4u;
        while (new_cap < char_count) new_cap *= 2u;
        uint32_t *arr = (uint32_t *)ivp_realloc(
            env->allocator, ctrl->char_slots,
            (size_t)ctrl->char_cap * sizeof(uint32_t),
            (size_t)new_cap * sizeof(uint32_t));
        if (!arr) return false;
        ctrl->char_slots = arr;
        ctrl->char_cap = new_cap;
    }
    memcpy(ctrl->char_slots, char_slots, (size_t)char_count * sizeof(uint32_t));
    ctrl->char_count = char_count;

    bool same = ctrl->attached && (uint32_t)ivp_pvec_len(&ctrl->controlled_cores) == core_count;
    for (uint32_t i = 0u; same && i < core_count; ++i) {
        if (ivp_pvec_at(&ctrl->controlled_cores, (int)i) != cores[i]) same = false;
    }
    if (!same) {
        ivp_pvec_t prev_cores;
        ivp_pvec_init_with_allocator(&prev_cores, env->allocator);
        if (ctrl->attached) {
            for (int i = 0; i < ivp_pvec_len(&ctrl->controlled_cores); ++i) {
                (void)ivp_pvec_add(&prev_cores, ivp_pvec_at(&ctrl->controlled_cores, i));
            }
        }
        ivp_pvec_remove_all(&ctrl->controlled_cores);
        for (uint32_t i = 0u; i < core_count; ++i) {
            if (cores[i] && !cores[i]->physical_unmoveable && cores[i]->sim_unit) {
                (void)ivp_pvec_install(&ctrl->controlled_cores, cores[i]);
            }
        }
        if (ivp_pvec_len(&ctrl->controlled_cores) == 0) {
            if (ctrl->attached) {
                ivp_ctrl_mgr_remove_controller_from_environment(env, &ctrl->base, true);
                ctrl->attached = false;
            }
            ivp_pvec_clear(&prev_cores);
            return false;
        }
        const bool ok = ctrl->attached
                            ? ivp_ctrl_mgr_replace_controller_cores(env, &ctrl->base, &prev_cores)
                            : ivp_ctrl_mgr_announce_controller_to_environment(env, &ctrl->base);
        ivp_pvec_clear(&prev_cores);
        if (!ok) return false;
        ctrl->attached = true;
    }

    if (ivp_pvec_len(&ctrl->controlled_cores) > 0) {
        ivp_ctrl_mgr_ensure_controller_in_simulation(env, &ctrl->base);
    }
    return true;
}

/* ── PSI lifecycle hooks ────────────────────────────────────────────────── */

static void kcc_push_overlap_core(ivp_char_inst_t *inst, ivp_core_t *core)
{
    if (!core || core->physical_unmoveable || !core->sim_unit) return;
    for (uint32_t i = 0u; i < inst->overlap_core_count; ++i) {
        if (inst->overlap_cores[i] == core) return;
    }
    if (inst->overlap_core_count < IVP_CHAR_MAX_OVERLAP_CORES) {
        inst->overlap_cores[inst->overlap_core_count++] = core;
    }
}

#if IVP_ENABLE_SOFTBODY
static void kcc_push_overlap_soft(ivp_char_numeric_t *n, uint32_t soft_slot)
{
    for (uint32_t i = 0u; i < n->overlap_soft_count; ++i) {
        if (n->overlap_soft_slots[i] == soft_slot) return;
    }
    if (n->overlap_soft_count < IVP_CHAR_MAX_OVERLAP_SOFTS) {
        n->overlap_soft_slots[n->overlap_soft_count++] = soft_slot;
    }
}
#endif

typedef struct kcc_ov_probe_ctx {
    const ivp_ov_tree_t *tree;
    ivp_char_inst_t     *inst;
    double               bmin[3];
    double               bmax[3];
} kcc_ov_probe_ctx_t;

static bool kcc_ov_node_overlap(void *opaque, const ivp_ov_node_t *node)
{
    const kcc_ov_probe_ctx_t *ctx = (const kcc_ov_probe_ctx_t *)opaque;
    float luf[3], sz = 0.0f;
    ivp_ov_tree_get_luf_coordinates_ws(ctx->tree, node, luf, &sz);
    const double s = (double)sz;
    return (double)luf[0] <= ctx->bmax[0] && (double)luf[0] + s >= ctx->bmin[0] &&
           (double)luf[1] <= ctx->bmax[1] && (double)luf[1] + s >= ctx->bmin[1] &&
           (double)luf[2] <= ctx->bmax[2] && (double)luf[2] + s >= ctx->bmin[2];
}

static bool kcc_ov_obj_filter(void *opaque, ivp_object_t *obj)
{
    const kcc_ov_probe_ctx_t *ctx = (const kcc_ov_probe_ctx_t *)opaque;
    return kcc_rigid_matches_filter(&ctx->inst->num, obj) && !obj->physical_core->physical_unmoveable;
}

static void kcc_ov_obj_visit(void *opaque, ivp_object_t *obj)
{
    kcc_ov_probe_ctx_t *ctx = (kcc_ov_probe_ctx_t *)opaque;
    ivp_core_t *c = obj->physical_core;
    const double pos[3] = {
        (double)c->m_world_f_core_last_psi.pos.k[0],
        (double)c->m_world_f_core_last_psi.pos.k[1],
        (double)c->m_world_f_core_last_psi.pos.k[2]
    };
    const double rad = (double)c->upper_limit_radius + (double)obj->extra_radius;
    double d2 = 0.0;
    for (int k = 0; k < 3; ++k) {
        double v = 0.0;
        if (pos[k] < ctx->bmin[k]) v = ctx->bmin[k] - pos[k];
        else if (pos[k] > ctx->bmax[k]) v = pos[k] - ctx->bmax[k];
        d2 += v * v;
    }
    if (d2 <= rad * rad) {
        kcc_push_overlap_core(ctx->inst, c);
    }
}

void ivp_char_system_begin_psi(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->char_system) return;
    ivp_char_system_t *sys = env->pl->char_system;
    if (sys->count == 0u) return;
    const double dt = (double)ivp_env_get_delta_psi_time(env);
    if (!(dt > 0.0)) return;

    for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->chars[i].num.next_live) {
        ivp_char_inst_t *inst = &sys->chars[i];
        ivp_char_numeric_t *n = &inst->num;
        inst->overlap_core_count = 0u;
#if IVP_ENABLE_SOFTBODY
        n->overlap_soft_count = 0u;
#endif
        n->stepped_in_bus = 0u;
        n->assigned_to_bus = 0u;
        if (!n->alive || !n->active) continue;

        /* Snapshot PSI-start pose for read-only AT interpolation */
        for (int k = 0; k < 3; ++k) {
            n->prev_pos_ws[k] = n->pos_ws[k];
            n->prev_up_ws[k] = n->up_dir_ws[k];
            n->prev_basis_fwd_ws[k] = n->basis_fwd_ws[k];
        }
        n->prev_yaw = n->yaw;
        n->has_prev_psi = 1u;

        /* Clear per-PSI transient impact/crush state so ragdoll handoff never uses stale points */
        n->is_crushed = 0u;
        n->ragdoll_recommended = 0u;
        n->peak_impact_speed = 0.0;
        memset(n->incoming_velocity_ws, 0, sizeof(n->incoming_velocity_ws));
        n->last_impact_impulse_ws[0] = 0.0;
        n->last_impact_impulse_ws[1] = 0.0;
        n->last_impact_impulse_ws[2] = 0.0;
        n->last_impact_point_ws[0] = 0.0;
        n->last_impact_point_ws[1] = 0.0;
        n->last_impact_point_ws[2] = 0.0;

        /* Resolve gravity & parallel-transport heading frame if up_dir changes */
        if (!n->use_explicit_up) {
            double grav[3], new_up[3], g_mag = 0.0;
            kcc_derive_up_from_gravity(env, n->up_dir_ws, new_up, grav, &g_mag);
            kcc_parallel_transport_basis(n->up_dir_ws, new_up, n->basis_fwd_ws);
            n->up_dir_ws[0] = new_up[0];
            n->up_dir_ws[1] = new_up[1];
            n->up_dir_ws[2] = new_up[2];
        }

        kcc_revalidate_ground(inst);
        n->was_grounded_psi = n->is_grounded;

        /* Compute conservative swept PSI AABB for broadphase coupling discovery */
        const double max_v = kcc_len(n->vel_ws) + kcc_len(n->desired_vel_ws) + fabs(n->jump_speed);
        const double reach = n->radius + n->half_height + n->step_height + n->step_down_height +
                             max_v * dt + 0.35;
        const double bmin[3] = { n->pos_ws[0] - reach, n->pos_ws[1] - reach, n->pos_ws[2] - reach };
        const double bmax[3] = { n->pos_ws[0] + reach, n->pos_ws[1] + reach, n->pos_ws[2] + reach };

        if (inst->support_obj && inst->support_obj->physical_core) {
            kcc_push_overlap_core(inst, inst->support_obj->physical_core);
        }
        if (env->pl->ov_tree.root) {
            kcc_ov_probe_ctx_t pctx;
            pctx.tree = &env->pl->ov_tree;
            pctx.inst = inst;
            for (int k = 0; k < 3; ++k) {
                pctx.bmin[k] = bmin[k];
                pctx.bmax[k] = bmax[k];
            }
            ivp_ov_query_visit_objects(&env->pl->ov_tree, env->pl->ov_tree.root,
                                       IVP_OV_QUERY_FORWARD,
                                       kcc_ov_node_overlap, kcc_ov_obj_filter,
                                       kcc_ov_obj_visit, &pctx);
        }

#if IVP_ENABLE_SOFTBODY
        if (n->enable_softbody_coupling && env->pl->soft_system &&
            env->pl->soft_system->body_count > 0u) {
            ivp_soft_system_t *ssys = env->pl->soft_system;
            if (n->support_target == IVP_SPATIAL_HIT_SOFTBODY &&
                ivp_softbody_handle_is_valid(n->support_softbody) &&
                n->support_softbody.slot < ssys->body_cap &&
                ssys->bodies[n->support_softbody.slot].alive &&
                ssys->bodies[n->support_softbody.slot].generation == n->support_softbody.generation) {
                kcc_push_overlap_soft(n, n->support_softbody.slot);
                ssys->bodies[n->support_softbody.slot].is_sleeping = false;
                ssys->bodies[n->support_softbody.slot].calm_time = 0.0f;
            }
            for (uint32_t s = ssys->first_live; s != UINT32_MAX; s = ssys->bodies[s].next_live) {
                ivp_softbody_inst_t *sb = &ssys->bodies[s];
                if (!sb->alive) continue;
                if ((sb->layer_mask & n->layer_mask) == 0u) continue;
                if (n->collision_group != 0 && sb->collision_group == n->collision_group) continue;
                if ((double)sb->aabb_max.k[0] + 0.25 < bmin[0] ||
                    (double)sb->aabb_min.k[0] - 0.25 > bmax[0] ||
                    (double)sb->aabb_max.k[1] + 0.25 < bmin[1] ||
                    (double)sb->aabb_min.k[1] - 0.25 > bmax[1] ||
                    (double)sb->aabb_max.k[2] + 0.25 < bmin[2] ||
                    (double)sb->aabb_min.k[2] - 0.25 > bmax[2]) {
                    continue;
                }
                kcc_push_overlap_soft(n, s);
                if (sb->is_sleeping) {
                    sb->is_sleeping = false;
                    sb->calm_time = 0.0f;
                }
            }
        }
#endif
    }
}

void ivp_char_system_attach_buses(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->char_system) return;
    ivp_char_system_t *sys = env->pl->char_system;

    uint32_t used_buses = 0u;
    if (sys->count > 0u) {
        const ivp_allocator_t *host = ivp_default_allocator();
        uint32_t inline_chars[32];
        ivp_core_t *inline_cores[64];
        uint32_t *comp_chars = inline_chars;
        uint32_t comp_char_cap = 32u;
        ivp_core_t **comp_cores = inline_cores;
        uint32_t comp_core_cap = 64u;
        bool island_oom = false;

        /* Collect remaining rigid-coupled characters not already merged into a softbody bus */
        for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->chars[i].num.next_live) {
            ivp_char_inst_t *seed = &sys->chars[i];
            if (!seed->num.alive || !seed->num.active || seed->num.assigned_to_bus ||
                seed->overlap_core_count == 0u) {
                continue;
            }
            /* Skip if this character overlaps a free softbody — it will run in
             * the free softbody's interleaved substep loop in post_sim_units. */
#if IVP_ENABLE_SOFTBODY
            if (seed->num.overlap_soft_count > 0u) continue;
#endif
            uint32_t comp_char_count = 0u;
            uint32_t comp_core_count = 0u;
            island_oom = false;

            comp_chars[comp_char_count++] = i;
            seed->num.assigned_to_bus = 1u;
            for (uint32_t k = 0u; k < seed->overlap_core_count; ++k) {
                if (comp_core_count == comp_core_cap) {
                    const uint32_t new_cap = comp_core_cap * 2u;
                    ivp_core_t **grown = (comp_cores == inline_cores)
                        ? (ivp_core_t **)ivp_alloc(host, (size_t)new_cap * sizeof(*grown))
                        : (ivp_core_t **)ivp_realloc(host, comp_cores,
                                                     (size_t)comp_core_cap * sizeof(*grown),
                                                     (size_t)new_cap * sizeof(*grown));
                    if (!grown) { island_oom = true; break; }
                    if (comp_cores == inline_cores) {
                        memcpy(grown, inline_cores, (size_t)comp_core_count * sizeof(*grown));
                    }
                    comp_cores = grown;
                    comp_core_cap = new_cap;
                }
                comp_cores[comp_core_count++] = seed->overlap_cores[k];
            }

            /* Merge any other rigid-only character sharing a rigid sim_unit */
            bool grew = !island_oom;
            while (grew) {
                grew = false;
                for (uint32_t j = sys->first_live; j != UINT32_MAX;
                     j = sys->chars[j].num.next_live) {
                    ivp_char_inst_t *other = &sys->chars[j];
                    if (!other->num.alive || !other->num.active || other->num.assigned_to_bus ||
                        other->overlap_core_count == 0u) {
                        continue;
                    }
#if IVP_ENABLE_SOFTBODY
                    if (other->num.overlap_soft_count > 0u) continue;
#endif
                    bool shares = false;
                    for (uint32_t oc = 0u; oc < other->overlap_core_count && !shares; ++oc) {
                        ivp_core_t *c = other->overlap_cores[oc];
                        for (uint32_t k = 0u; k < comp_core_count; ++k) {
                            if (comp_cores[k] == c ||
                                (comp_cores[k]->sim_unit && comp_cores[k]->sim_unit == c->sim_unit)) {
                                shares = true;
                                break;
                            }
                        }
                    }
                    if (!shares) continue;

                    if (comp_char_count == comp_char_cap) {
                        const uint32_t new_cap = comp_char_cap * 2u;
                        uint32_t *grown = (comp_chars == inline_chars)
                            ? (uint32_t *)ivp_alloc(host, (size_t)new_cap * sizeof(*grown))
                            : (uint32_t *)ivp_realloc(host, comp_chars,
                                                      (size_t)comp_char_cap * sizeof(*grown),
                                                      (size_t)new_cap * sizeof(*grown));
                        if (!grown) { island_oom = true; grew = false; break; }
                        if (comp_chars == inline_chars) {
                            memcpy(grown, inline_chars, (size_t)comp_char_count * sizeof(*grown));
                        }
                        comp_chars = grown;
                        comp_char_cap = new_cap;
                    }

                    other->num.assigned_to_bus = 1u;
                    comp_chars[comp_char_count++] = j;
                    for (uint32_t oc = 0u; oc < other->overlap_core_count; ++oc) {
                        ivp_core_t *c = other->overlap_cores[oc];
                        bool dup = false;
                        for (uint32_t k = 0u; k < comp_core_count; ++k) {
                            if (comp_cores[k] == c) { dup = true; break; }
                        }
                        if (!dup) {
                            if (comp_core_count == comp_core_cap) {
                                const uint32_t new_cap = comp_core_cap * 2u;
                                ivp_core_t **grown = (comp_cores == inline_cores)
                                    ? (ivp_core_t **)ivp_alloc(host, (size_t)new_cap * sizeof(*grown))
                                    : (ivp_core_t **)ivp_realloc(host, comp_cores,
                                                                 (size_t)comp_core_cap * sizeof(*grown),
                                                                 (size_t)new_cap * sizeof(*grown));
                                if (!grown) { island_oom = true; break; }
                                if (comp_cores == inline_cores) {
                                    memcpy(grown, inline_cores, (size_t)comp_core_count * sizeof(*grown));
                                }
                                comp_cores = grown;
                                comp_core_cap = new_cap;
                            }
                            comp_cores[comp_core_count++] = c;
                        }
                    }
                    if (island_oom) { grew = false; break; }
                    grew = true;
                }
            }

            if (!island_oom) {
                /* Sort deterministically by create_seq / core identity */
                for (uint32_t a = 1u; a < comp_char_count; ++a) {
                    const uint32_t s = comp_chars[a];
                    const uint64_t seq = sys->chars[s].num.create_seq;
                    uint32_t b = a;
                    while (b > 0u && sys->chars[comp_chars[b - 1u]].num.create_seq > seq) {
                        comp_chars[b] = comp_chars[b - 1u];
                        b--;
                    }
                    comp_chars[b] = s;
                }
                ivp_core_sort_by_identity(comp_cores, comp_core_count);
            }

            ivp_char_bus_ctrl_t *bc = !island_oom ? kcc_acquire_bus_ctrl(env, sys, used_buses) : NULL;
            if (bc && kcc_bus_ctrl_assign(bc, comp_cores, comp_core_count,
                                          comp_chars, comp_char_count,
                                          sys->chars[comp_chars[0]].num.create_seq)) {
                used_buses++;
            } else {
                for (uint32_t a = 0u; a < comp_char_count; ++a) {
                    sys->chars[comp_chars[a]].num.assigned_to_bus = 0u;
                }
            }
        }

        if (comp_chars != inline_chars) {
            ivp_free(host, comp_chars, (size_t)comp_char_cap * sizeof(*comp_chars));
        }
        if (comp_cores != inline_cores) {
            ivp_free(host, comp_cores, (size_t)comp_core_cap * sizeof(*comp_cores));
        }
    }

    for (uint32_t i = used_buses; i < sys->bus_ctrl_count; ++i) {
        if (sys->bus_ctrls[i] && sys->bus_ctrls[i]->attached) {
            kcc_bus_ctrl_detach(sys->bus_ctrls[i], true);
        }
    }
}

void ivp_char_system_post_sim_units(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->char_system) return;
    ivp_char_system_t *sys = env->pl->char_system;
    const double dt = (double)ivp_env_get_delta_psi_time(env);

    /* Step any remaining active characters not stepped inside a Priority-460 bus
     * (pure static terrain / free-air), in deterministic create_seq order. */
    if (sys->count > 0u && dt > 0.0) {
        for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->chars[i].num.next_live) {
            const ivp_char_numeric_t *n = &sys->chars[i].num;
            if (n->active && !n->stepped_in_bus)
                ivp_char_step_substep(env, i, dt, true, NULL);
        }
    }

    /* Scrub per-PSI transient core pointers so CoW snapshots never retain stale refs */
    for (uint32_t i = 0u; i < sys->cap; ++i) {
        ivp_char_inst_t *inst = &sys->chars[i];
        memset(inst->overlap_cores, 0, sizeof(inst->overlap_cores));
        inst->overlap_core_count = 0u;
#if IVP_ENABLE_SOFTBODY
        inst->num.overlap_soft_count = 0u;
        if (inst->num.alive) kcc_refresh_soft_support(env, inst);
#endif
    }
}

/* A fast body can be in front of a character at the start of the PSI and behind it at
 * the end. Sweep the character against it along their relative motion. */
static void kcc_note_passing_body(ivp_environment_t *env, ivp_char_numeric_t *n, ivp_object_t *obj)
{
    ivp_transform_r_t before, after, pose;
    ivp_object_calc_at_matrix(obj, env->pl->time_of_last_psi, &before);
    ivp_object_calc_at_matrix(obj, env->pl->time_of_next_psi, &after);
    double from[3], way[3];
    for (int k = 0; k < 3; ++k) {
        from[k] = n->prev_pos_ws[k] + (double)(after.pos.k[k] - before.pos.k[k]);
        way[k] = n->pos_ws[k] - from[k];
    }
    const double dist = kcc_len(way);
    if (!(dist > 0.5 * n->radius)) return;
    const ivp_query_shape_t capsule =
        ivp_query_shape_capsule((ivp_real_t)n->radius, (ivp_real_t)n->half_height);
    kcc_build_pose(from, n->up_dir_ws, n->basis_fwd_ws, n->yaw, &pose);
    const ivp_vec3r_t dir = ivp_vec3r((ivp_real_t)way[0], (ivp_real_t)way[1], (ivp_real_t)way[2]);
    ivp_shapecast_hit_t hit;
    if (!ivp_sq_shapecast_object_at(obj, env->pl->time_of_next_psi, &capsule, &pose, &dir,
                                    (ivp_real_t)dist, &hit) || hit.initially_overlapping) return;
    const double left = 1.0 - (double)hit.toi;
    double normal[3], pt[3];
    for (int k = 0; k < 3; ++k) {
        normal[k] = (double)hit.hit_normal_ws.k[k];
        pt[k] = (double)hit.hit_point_ws.k[k] - left * (double)(after.pos.k[k] - before.pos.k[k]);
    }
    kcc_record_impact_if_stronger(n, obj, normal, pt);
}

static void kcc_note_passing_bodies(ivp_environment_t *env, ivp_char_system_t *sys)
{
    const double dt = (double)ivp_env_get_delta_psi_time(env);
    for (const ivp_sim_unit_t *su = env->pl->sim_units_manager.sim_units_slot0; su; su = su->next_sim_unit) {
        for (int i = 0; i < ivp_pvec_len(&su->sim_unit_cores); ++i) {
            const ivp_core_t *core = (const ivp_core_t *)ivp_pvec_at(&su->sim_unit_cores, i);
            const double speed = (double)core->current_speed;
            if (core->physical_unmoveable || !(speed * dt > 0.0)) continue;
            const double size = (double)core->upper_limit_radius;
            for (uint32_t c = sys->first_live; c != UINT32_MAX; c = sys->chars[c].num.next_live) {
                ivp_char_numeric_t *n = &sys->chars[c].num;
                double v[3], away[3];
                kcc_world_velocity(n, v);
                for (int k = 0; k < 3; ++k) away[k] = (double)core->m_world_f_core_last_psi.pos.k[k] - n->prev_pos_ws[k];
                const double reach = (speed + kcc_len(v)) * dt;
                if (!n->active || !n->has_prev_psi || !(reach > 0.5 * n->radius) ||
                    kcc_len(away) > reach + size + n->radius + n->half_height) continue;
                for (int o = 0; o < ivp_pvec_len(&core->objects); ++o) {
                    ivp_object_t *obj = (ivp_object_t *)ivp_pvec_at(&core->objects, o);
                    if (kcc_rigid_matches_filter(n, obj)) kcc_note_passing_body(env, n, obj);
                }
            }
        }
    }
}

/* The characters were stepped among bodies at the start of the PSI, but their poses
 * are those at its end. Now that the bodies are integrated, take riders along. */
void ivp_char_system_follow_supports(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->char_system) return;
    ivp_char_system_t *sys = env->pl->char_system;
    if (sys->count == 0u) return;
    /* A rider can be in the way of the one behind until it has moved itself. */
    bool blocked = true;
    for (int pass = 0; pass < KCC_MAX_RIDE_PASSES && blocked; ++pass) {
        blocked = false;
        for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->chars[i].num.next_live) {
            ivp_char_inst_t *inst = &sys->chars[i];
            ivp_char_numeric_t *n = &inst->num;
            if (!n->active) continue;
            const bool rides = n->is_grounded && n->has_support_pose &&
                               n->support_target == IVP_SPATIAL_HIT_RIGID && inst->support_obj &&
                               !inst->support_obj->physical_core->physical_unmoveable;
            if (!rides && !(kcc_len(n->leave_ride_ws) > 0.0)) continue;
            const ivp_query_shape_t capsule =
                ivp_query_shape_capsule((ivp_real_t)n->radius, (ivp_real_t)n->half_height);
            ivp_spatial_filter_t filter;
            kcc_build_filter(n, env->pl->in_psi, &filter);
            const ivp_time_t end = env->pl->time_of_next_psi;
            const double from[3] = { n->pos_ws[0], n->pos_ws[1], n->pos_ws[2] };
            if (!(rides ? kcc_follow_rigid_support(env, inst, end, &capsule, &filter)
                        : kcc_ride(env, NULL, n, end, n->leave_ride_ws, &capsule, &filter))) {
                blocked = true;
            }
            for (int k = 0; k < 3; ++k) n->leave_ride_ws[k] -= rides ? 0.0 : n->pos_ws[k] - from[k];
            for (int k = 0; k < 3; ++k) n->pos_ws[k] = kcc_canon(n->pos_ws[k]);
        }
    }
    kcc_note_passing_bodies(env, sys);
}

void ivp_char_system_reset_time(ivp_environment_t *env, ivp_time_t offset)
{
    (void)env;
    (void)offset;
}

void ivp_char_system_destroy(ivp_environment_t *env)
{
    if (!env || !env->pl || !env->pl->char_system) return;
    ivp_char_system_t *sys = env->pl->char_system;
    if (sys->bus_ctrls) {
        for (uint32_t i = 0u; i < sys->bus_ctrl_count; ++i) {
            if (sys->bus_ctrls[i]) kcc_bus_ctrl_destroy(sys->bus_ctrls[i]);
        }
        ivp_free(env->allocator, sys->bus_ctrls,
                 (size_t)sys->bus_ctrl_cap * sizeof(*sys->bus_ctrls));
    }
    if (sys->chars && sys->cap > 0u) {
        ivp_free(env->allocator, sys->chars, (size_t)sys->cap * sizeof(*sys->chars));
    }
    ivp_free(env->allocator, sys, sizeof(*sys));
    env->pl->char_system = NULL;
}

#if IVP_ENABLE_TERRAIN
/* A rebuild elsewhere in this tile may leave the contact intact. Check
 * just the existing skin at the current pose, without moving the rider. */
static bool kcc_rebind_terrain_contact(ivp_environment_t *env, ivp_char_inst_t *inst)
{
    ivp_char_numeric_t *n = &inst->num;
    if (!n->is_grounded) return false;
    const ivp_query_shape_t capsule =
        ivp_query_shape_capsule((ivp_real_t)n->radius, (ivp_real_t)n->half_height);
    ivp_spatial_filter_t filter;
    kcc_build_filter(n, false, &filter);
    filter.flags = IVP_SPATIAL_INCLUDE_RIGID_STATIC;
    const ivp_time_t now = ivp_environment_get_time(env);
    ivp_shapecast_hit_t hit;
    if (!kcc_probe_ground(env, n, now, &capsule, &filter, n->skin_width + KCC_CONTACT_EPSILON, &hit) ||
        hit.rigid_object != inst->support_obj) return false;
    kcc_store_ground_contact(n, &hit);
    if (kcc_dot(n->ground_normal_ws, n->up_dir_ws) < n->cos_max_slope) return false;
    kcc_capture_rigid_support(inst, &hit, now);
    return true;
}

void ivp_char_system_on_tile_replaced(ivp_object_t *terrain_obj,
                                      const ivp_terrain_tile_asset_t *old_tile)
{
    ivp_environment_t *env = terrain_obj->owner;
    if (!env || !env->pl || !env->pl->char_system) return;
    ivp_char_system_t *sys = env->pl->char_system;
    for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->chars[i].num.next_live) {
        ivp_char_inst_t *inst = &sys->chars[i];
        if (inst->support_obj == terrain_obj && inst->support_edge &&
            ivp_terrain_tile_owns_edge(old_tile, inst->support_edge) &&
            !kcc_rebind_terrain_contact(env, inst)) {
            kcc_lose_ground(inst);
        }
    }
}
#endif

#if IVP_ENABLE_SOFTBODY
void ivp_char_system_on_softbody_deleted(ivp_environment_t *env, ivp_softbody_handle_t handle)
{
    ivp_char_system_t *sys = env->pl->char_system;
    if (!sys) return;
    for (uint32_t i = sys->first_live; i != UINT32_MAX; i = sys->chars[i].num.next_live) {
        ivp_char_inst_t *inst = &sys->chars[i];
        if (inst->num.support_target == IVP_SPATIAL_HIT_SOFTBODY &&
            inst->num.support_softbody.slot == handle.slot &&
            inst->num.support_softbody.generation == handle.generation) {
            kcc_lose_ground(inst);
        }
    }
}
#endif

void ivp_char_system_on_object_deleted(ivp_environment_t *env, ivp_object_t *obj)
{
    if (!env || !env->pl || !env->pl->char_system || !obj) return;
    ivp_char_system_t *sys = env->pl->char_system;
    ivp_core_t *core = obj->physical_core;
    for (uint32_t i = 0u; i < sys->cap; ++i) {
        ivp_char_inst_t *inst = &sys->chars[i];
        if (!inst->num.alive) continue;
        if (inst->support_obj == obj) {
            kcc_lose_ground(inst);
        }
        if (core) {
            for (uint32_t k = 0u; k < inst->overlap_core_count; ++k) {
                if (inst->overlap_cores[k] == core) {
                    inst->overlap_cores[k] = inst->overlap_cores[inst->overlap_core_count - 1u];
                    inst->overlap_cores[inst->overlap_core_count - 1u] = NULL;
                    inst->overlap_core_count--;
                    break;
                }
            }
        }
    }
    if (core) {
        for (uint32_t b = 0u; b < sys->bus_ctrl_count; ++b) {
            ivp_char_bus_ctrl_t *bc = sys->bus_ctrls[b];
            if (bc && bc->attached && ivp_pvec_index_of(&bc->controlled_cores, core) >= 0) {
                kcc_bus_ctrl_detach(bc, true);
            }
        }
    }
}

/* ── Read-only AT capsule pose evaluation for spatial queries ───────────── */

static void kcc_eval_interpolated_pose(const ivp_environment_t *env,
                                       const ivp_char_numeric_t *n,
                                       ivp_time_t at_time,
                                       bool live_substep,
                                       double out_pos[3],
                                       double out_up[3],
                                       double out_basis_fwd[3],
                                       double *out_yaw)
{
    if (live_substep || !n->has_prev_psi || !env || !env->pl) {
        for (int k = 0; k < 3; ++k) {
            out_pos[k] = n->pos_ws[k];
            out_up[k] = n->up_dir_ws[k];
            out_basis_fwd[k] = n->basis_fwd_ws[k];
        }
        *out_yaw = n->yaw;
        return;
    }

    const ivp_time_t t0 = env->pl->time_of_last_psi;
    const double dt = (double)ivp_env_get_delta_psi_time(env);
    double alpha = dt > 1.0e-12 ? (ivp_time_diff(at_time, t0) / dt) : 1.0;
    if (alpha < 0.0) alpha = 0.0;
    if (alpha > 1.0) alpha = 1.0;
    const double oma = 1.0 - alpha;

    for (int k = 0; k < 3; ++k) {
        out_pos[k] = oma * n->prev_pos_ws[k] + alpha * n->pos_ws[k];
        out_up[k] = oma * n->prev_up_ws[k] + alpha * n->up_dir_ws[k];
        out_basis_fwd[k] = oma * n->prev_basis_fwd_ws[k] + alpha * n->basis_fwd_ws[k];
    }
    if (!kcc_norm(out_up)) {
        out_up[0] = n->up_dir_ws[0];
        out_up[1] = n->up_dir_ws[1];
        out_up[2] = n->up_dir_ws[2];
    }
    const double proj = kcc_dot(out_basis_fwd, out_up);
    out_basis_fwd[0] -= proj * out_up[0];
    out_basis_fwd[1] -= proj * out_up[1];
    out_basis_fwd[2] -= proj * out_up[2];
    if (!kcc_norm(out_basis_fwd)) {
        kcc_init_basis_fwd(out_up, out_basis_fwd);
    }
    const double dy = kcc_wrap_angle(n->yaw - n->prev_yaw);
    *out_yaw = kcc_wrap_angle(n->prev_yaw + alpha * dy);
}

bool ivp_char_eval_capsule_at(const ivp_environment_t *env,
                              uint32_t slot,
                              ivp_time_t at_time,
                              bool live_substep,
                              ivp_transform_r_t *out_pose,
                              double *out_radius,
                              double *out_half_height,
                              double out_aabb_min[3],
                              double out_aabb_max[3])
{
    if (!env || !env->pl || !env->pl->char_system) return false;
    const ivp_char_system_t *sys = env->pl->char_system;
    if (slot >= sys->cap) return false;
    const ivp_char_numeric_t *n = &sys->chars[slot].num;
    if (!n->alive || !n->active) return false;

    double pos[3], up[3], bfwd[3], yaw = 0.0;
    kcc_eval_interpolated_pose(env, n, at_time, live_substep, pos, up, bfwd, &yaw);
    if (out_pose) {
        kcc_build_pose(pos, up, bfwd, yaw, out_pose);
    }
    if (out_radius) *out_radius = n->radius;
    if (out_half_height) *out_half_height = n->half_height;
    if (out_aabb_min && out_aabb_max) {
        for (int k = 0; k < 3; ++k) {
            const double ex = fabs(up[k]) * n->half_height + n->radius;
            out_aabb_min[k] = pos[k] - ex;
            out_aabb_max[k] = pos[k] + ex;
        }
    }
    return true;
}

bool ivp_char_get_collision_filter(const ivp_environment_t *env,
                                   ivp_character_handle_t handle,
                                   int *out_collision_group,
                                   uint32_t *out_layer_mask)
{
    const ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return false;
    if (out_collision_group) *out_collision_group = inst->num.collision_group;
    if (out_layer_mask) *out_layer_mask = inst->num.layer_mask;
    return true;
}

size_t ivp_char_system_collect_no_reloc_spans(const ivp_environment_t *env,
                                              uintptr_t arena_base,
                                              size_t arena_used,
                                              ivp_no_reloc_span_t *out,
                                              size_t cap)
{
    if (!env || !env->pl || !env->pl->char_system) return 0u;
    const ivp_char_system_t *sys = env->pl->char_system;
    if (!sys->chars || sys->cap == 0u) return 0u;

    size_t count = 0u;
    for (uint32_t i = 0u; i < sys->cap; ++i) {
        const uintptr_t p = (uintptr_t)&sys->chars[i].num;
        if (p < arena_base) continue;
        const size_t start = (size_t)(p - arena_base);
        if (start >= arena_used) continue;
        size_t end = start + sizeof(ivp_char_numeric_t);
        if (end > arena_used) end = arena_used;
        if (out && count < cap) {
            out[count].start = start;
            out[count].end = end;
        }
        count++;
    }
    return count;
}

static uint64_t kcc_fnv_bytes(uint64_t h, const void *data, size_t n)
{
    const unsigned char *p = (const unsigned char *)data;
    for (size_t i = 0u; i < n; ++i) {
        h ^= (uint64_t)p[i];
        h *= UINT64_C(0x100000001b3);
    }
    return h;
}

static uint64_t kcc_fnv_double(uint64_t h, double v)
{
    if (v == 0.0) v = 0.0;
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    return kcc_fnv_bytes(h, &bits, sizeof(bits));
}

uint64_t ivp_char_system_hash_char(const ivp_environment_t *env,
                                   ivp_character_handle_t handle,
                                   uint64_t seed)
{
    const ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return seed;
    const ivp_char_numeric_t *n = &inst->num;
    uint64_t h = seed;
    h = kcc_fnv_bytes(h, &n->active, sizeof(n->active));
    h = kcc_fnv_bytes(h, &n->is_grounded, sizeof(n->is_grounded));
    h = kcc_fnv_bytes(h, &n->is_crushed, sizeof(n->is_crushed));
    h = kcc_fnv_bytes(h, &n->ground_state, sizeof(n->ground_state));
    double velocity[3];
    kcc_world_velocity(n, velocity);
    for (int k = 0; k < 3; ++k) {
        h = kcc_fnv_double(h, n->pos_ws[k]);
        h = kcc_fnv_double(h, velocity[k]);
        h = kcc_fnv_double(h, n->up_dir_ws[k]);
        h = kcc_fnv_double(h, n->basis_fwd_ws[k]);
    }
    h = kcc_fnv_double(h, n->yaw);
    return h;
}

/* ── Public API ─────────────────────────────────────────────────────────── */

void ivp_character_desc_init(ivp_character_desc_t *desc)
{
    if (!desc) return;
    memset(desc, 0, sizeof(*desc));
    desc->radius = IVP_REAL(0.35);
    desc->half_height = IVP_REAL(0.55);
    desc->mass = IVP_REAL(75.0);
    desc->max_slope_rad = IVP_REAL(0.7853981633974483); /* 45 deg */
    desc->step_height = IVP_REAL(0.35);
    desc->step_down_height = IVP_REAL(0.40);
    desc->skin_width = IVP_REAL(0.02);
    desc->max_push_force = IVP_REAL(600.0);
    desc->gravity_scale = IVP_REAL(1.0);
    desc->ragdoll_impact_speed = IVP_REAL(8.0);
    desc->use_explicit_up = false;
    desc->up_dir_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
    desc->layer_mask = 0xFFFFFFFFu;
    desc->enable_softbody_coupling = true;
    desc->enable_rigid_push = true;
}

void ivp_character_input_init(ivp_character_input_t *input)
{
    if (!input) return;
    memset(input, 0, sizeof(*input));
    input->jump_speed = IVP_REAL(5.5);
}

ivp_result_t ivp_character_create(ivp_environment_t *env,
                                  const ivp_character_desc_t *desc,
                                  ivp_character_handle_t *out_handle)
{
    if (out_handle) *out_handle = ivp_character_handle_invalid();
    if (!env || !desc) return IVP_ERR_INVALID_ARG;
    if (!ivp_is_finite_double((double)desc->radius) || !(desc->radius > IVP_REAL(0.0)) ||
        !ivp_is_finite_double((double)desc->half_height) || !(desc->half_height >= IVP_REAL(0.0)) ||
        !ivp_is_finite_double((double)desc->mass) || !(desc->mass > IVP_REAL(0.0)) ||
        !ivp_is_finite_double((double)desc->max_slope_rad) ||
        !ivp_is_finite_double((double)desc->step_height) ||
        !ivp_is_finite_double((double)desc->step_down_height) ||
        !ivp_is_finite_double((double)desc->skin_width) ||
        !ivp_is_finite_double((double)desc->max_push_force) ||
        !ivp_is_finite_double((double)desc->gravity_scale) ||
        !ivp_is_finite_double((double)desc->ragdoll_impact_speed) ||
        !ivp_is_finite_double((double)desc->yaw) ||
        !kcc_vec3r_is_finite(&desc->position_ws)) {
        return IVP_ERR_INVALID_ARG;
    }
    double up[3] = { (double)desc->up_dir_ws.k[0], (double)desc->up_dir_ws.k[1], (double)desc->up_dir_ws.k[2] };
    if (desc->use_explicit_up && !kcc_norm(up)) return IVP_ERR_INVALID_ARG;

    ivp_char_system_t *sys = kcc_ensure_system(env);
    if (!sys) return IVP_ERR_OUT_OF_MEMORY;

    uint32_t slot = UINT32_MAX;
    for (uint32_t i = 0u; i < sys->cap; ++i) {
        if (!sys->chars[i].num.alive) {
            slot = i;
            break;
        }
    }
    if (slot == UINT32_MAX) {
        const uint32_t old_cap = sys->cap;
        const uint32_t new_cap = old_cap ? old_cap * 2u : 4u;
        if (!kcc_grow_slots(env, sys, new_cap)) return IVP_ERR_OUT_OF_MEMORY;
        slot = old_cap;
    }

    ivp_char_inst_t *inst = &sys->chars[slot];
    const uint32_t gen = inst->num.generation ? inst->num.generation : 1u;
    memset(inst, 0, sizeof(*inst));
    inst->client_data = desc->client_data;

    ivp_char_numeric_t *n = &inst->num;
    n->slot = slot;
    n->generation = gen;
    n->create_seq = ++sys->next_create_seq;
    n->alive = 1u;
    n->active = 1u;
    n->use_explicit_up = desc->use_explicit_up ? 1u : 0u;
    n->enable_softbody_coupling = desc->enable_softbody_coupling ? 1u : 0u;
    n->enable_rigid_push = desc->enable_rigid_push ? 1u : 0u;
    n->collision_group = desc->collision_group;
    n->layer_mask = desc->layer_mask;

    n->radius = (double)desc->radius;
    n->half_height = (double)desc->half_height;
    n->mass = (double)desc->mass;
    n->max_slope_rad = (double)desc->max_slope_rad;
    if (n->max_slope_rad < 0.0) n->max_slope_rad = 0.0;
    if (n->max_slope_rad > 1.55) n->max_slope_rad = 1.55;
    n->cos_max_slope = ivp_cosd(n->max_slope_rad);
    n->step_height = (double)desc->step_height > 0.0 ? (double)desc->step_height : 0.0;
    n->step_down_height = (double)desc->step_down_height > 0.0 ? (double)desc->step_down_height : 0.0;
    n->skin_width = (double)desc->skin_width;
    if (n->skin_width < 0.002) n->skin_width = 0.002;
    if (n->skin_width > n->radius * 0.25) n->skin_width = n->radius * 0.25;
    n->max_push_force = (double)desc->max_push_force > 0.0 ? (double)desc->max_push_force : 0.0;
    n->gravity_scale = (double)desc->gravity_scale;
    n->ragdoll_impact_speed = (double)desc->ragdoll_impact_speed > 0.0
                                  ? (double)desc->ragdoll_impact_speed
                                  : 8.0;

    n->pos_ws[0] = (double)desc->position_ws.k[0];
    n->pos_ws[1] = (double)desc->position_ws.k[1];
    n->pos_ws[2] = (double)desc->position_ws.k[2];
    n->yaw = kcc_wrap_angle((double)desc->yaw);

    if (desc->use_explicit_up) {
        memcpy(n->up_dir_ws, up, sizeof(up));
    } else {
        const double def_up[3] = { 0.0, 1.0, 0.0 };
        double grav[3], gmag = 0.0;
        kcc_derive_up_from_gravity(env, def_up, n->up_dir_ws, grav, &gmag);
    }
    kcc_init_basis_fwd(n->up_dir_ws, n->basis_fwd_ws);

    for (int k = 0; k < 3; ++k) {
        n->prev_pos_ws[k] = n->pos_ws[k];
        n->prev_up_ws[k] = n->up_dir_ws[k];
        n->prev_basis_fwd_ws[k] = n->basis_fwd_ws[k];
        n->ground_normal_ws[k] = n->up_dir_ws[k];
    }
    n->prev_yaw = n->yaw;
    n->has_prev_psi = 0u;
    kcc_clear_support(inst);

    n->prev_live = sys->last_live;
    n->next_live = UINT32_MAX;
    if (sys->last_live == UINT32_MAX) sys->first_live = slot;
    else sys->chars[sys->last_live].num.next_live = slot;
    sys->last_live = slot;
    sys->count++;
    if (out_handle) {
        out_handle->slot = slot;
        out_handle->generation = gen;
    }
    return IVP_OK;
}

ivp_result_t ivp_character_destroy(ivp_environment_t *env,
                                   ivp_character_handle_t handle)
{
    ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return IVP_NOT_FOUND;
    ivp_char_system_t *sys = env->pl->char_system;
    const uint32_t prev = inst->num.prev_live, next = inst->num.next_live;
    if (prev == UINT32_MAX) sys->first_live = next;
    else sys->chars[prev].num.next_live = next;
    if (next == UINT32_MAX) sys->last_live = prev;
    else sys->chars[next].num.prev_live = prev;
    const uint32_t next_gen = (inst->num.generation + 1u == 0u) ? 1u : (inst->num.generation + 1u);
    memset(inst, 0, sizeof(*inst));
    inst->num.slot = handle.slot;
    inst->num.generation = next_gen;
    inst->num.alive = 0u;
    if (sys->count > 0u) sys->count--;
    return IVP_OK;
}

bool ivp_character_is_alive(const ivp_environment_t *env,
                            ivp_character_handle_t handle)
{
    return kcc_lookup(env, handle) != NULL;
}

size_t ivp_character_count(const ivp_environment_t *env)
{
    return (env && env->pl && env->pl->char_system) ? (size_t)env->pl->char_system->count : 0u;
}

ivp_result_t ivp_character_set_input(ivp_environment_t *env,
                                     ivp_character_handle_t handle,
                                     const ivp_character_input_t *input)
{
    if (!input || !kcc_vec3r_is_finite(&input->desired_velocity_ws) ||
        !ivp_is_finite_double((double)input->jump_speed) ||
        !ivp_is_finite_double((double)input->yaw_rate)) {
        return IVP_ERR_INVALID_ARG;
    }
    ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return IVP_NOT_FOUND;
    ivp_char_numeric_t *n = &inst->num;
    n->desired_vel_ws[0] = (double)input->desired_velocity_ws.k[0];
    n->desired_vel_ws[1] = (double)input->desired_velocity_ws.k[1];
    n->desired_vel_ws[2] = (double)input->desired_velocity_ws.k[2];
    n->jump_speed = (double)input->jump_speed;
    n->jump_requested = input->jump_requested ? 1u : 0u;
    n->yaw_rate = (double)input->yaw_rate;
    return IVP_OK;
}

ivp_result_t ivp_character_set_up_dir(ivp_environment_t *env,
                                      ivp_character_handle_t handle,
                                      const ivp_vec3r_t *up_dir_ws,
                                      bool use_explicit_up)
{
    ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return IVP_NOT_FOUND;
    ivp_char_numeric_t *n = &inst->num;
    double new_up[3];
    if (use_explicit_up) {
        if (!up_dir_ws || !kcc_vec3r_is_finite(up_dir_ws)) return IVP_ERR_INVALID_ARG;
        new_up[0] = (double)up_dir_ws->k[0];
        new_up[1] = (double)up_dir_ws->k[1];
        new_up[2] = (double)up_dir_ws->k[2];
        if (!kcc_norm(new_up)) return IVP_ERR_INVALID_ARG;
    } else {
        double grav[3], gmag = 0.0;
        kcc_derive_up_from_gravity(env, n->up_dir_ws, new_up, grav, &gmag);
    }
    n->use_explicit_up = use_explicit_up ? 1u : 0u;
    kcc_parallel_transport_basis(n->up_dir_ws, new_up, n->basis_fwd_ws);
    n->up_dir_ws[0] = new_up[0];
    n->up_dir_ws[1] = new_up[1];
    n->up_dir_ws[2] = new_up[2];
    kcc_revalidate_ground(inst);
    return IVP_OK;
}

ivp_result_t ivp_character_teleport(ivp_environment_t *env,
                                    ivp_character_handle_t handle,
                                    const ivp_vec3r_t *position_ws,
                                    ivp_real_t yaw,
                                    bool reset_velocity)
{
    if (!position_ws || !kcc_vec3r_is_finite(position_ws) ||
        !ivp_is_finite_double((double)yaw)) {
        return IVP_ERR_INVALID_ARG;
    }
    ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return IVP_NOT_FOUND;
    ivp_char_numeric_t *n = &inst->num;
    for (int k = 0; k < 3; ++k) {
        n->pos_ws[k] = (double)position_ws->k[k];
        n->prev_pos_ws[k] = n->pos_ws[k];
        n->prev_up_ws[k] = n->up_dir_ws[k];
        n->prev_basis_fwd_ws[k] = n->basis_fwd_ws[k];
        if (reset_velocity) n->vel_ws[k] = n->launch_vel_ws[k] = 0.0;
        n->incoming_velocity_ws[k] = 0.0;
        n->last_impact_impulse_ws[k] = 0.0;
        n->last_impact_point_ws[k] = 0.0;
    }
    n->yaw = kcc_wrap_angle((double)yaw);
    n->prev_yaw = n->yaw;
    n->has_prev_psi = 0u;
    n->is_crushed = 0u;
    n->ragdoll_recommended = 0u;
    n->peak_impact_speed = 0.0;
    if (reset_velocity) kcc_reset_ground(inst);
    else kcc_lose_ground(inst);
    return IVP_OK;
}

ivp_result_t ivp_character_set_active(ivp_environment_t *env,
                                      ivp_character_handle_t handle,
                                      bool active)
{
    ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return IVP_NOT_FOUND;
    /* The ground may have moved in the meantime. Find it again instead of
     * following it all the way in one step. */
    if (active && !inst->num.active) kcc_reset_ground(inst);
    inst->num.active = active ? 1u : 0u;
    if (!active) inst->num.has_prev_psi = 0u;
    return IVP_OK;
}

static void kcc_fill_state(const ivp_char_inst_t *inst,
                           const double pos[3],
                           const double up[3],
                           const double basis_fwd[3],
                           double yaw,
                           ivp_character_state_t *out)
{
    const ivp_char_numeric_t *n = &inst->num;
    memset(out, 0, sizeof(*out));
    out->position_ws = ivp_vec3r((ivp_real_t)pos[0], (ivp_real_t)pos[1], (ivp_real_t)pos[2]);
    double velocity[3];
    kcc_world_velocity(n, velocity);
    out->linear_velocity_ws = ivp_vec3r((ivp_real_t)velocity[0],
                                        (ivp_real_t)velocity[1],
                                        (ivp_real_t)velocity[2]);
    out->up_dir_ws = ivp_vec3r((ivp_real_t)up[0], (ivp_real_t)up[1], (ivp_real_t)up[2]);
    out->yaw = (ivp_real_t)yaw;
    kcc_pose_to_quat(up, basis_fwd, yaw, &out->orientation_ws);

    out->ground_state = n->ground_state;
    out->ground_normal_ws = ivp_vec3r((ivp_real_t)n->ground_normal_ws[0],
                                      (ivp_real_t)n->ground_normal_ws[1],
                                      (ivp_real_t)n->ground_normal_ws[2]);
    out->ground_point_ws = ivp_vec3r((ivp_real_t)n->ground_point_ws[0],
                                     (ivp_real_t)n->ground_point_ws[1],
                                     (ivp_real_t)n->ground_point_ws[2]);
    out->ground_velocity_ws = ivp_vec3r((ivp_real_t)n->ground_velocity_ws[0],
                                        (ivp_real_t)n->ground_velocity_ws[1],
                                        (ivp_real_t)n->ground_velocity_ws[2]);
    out->support_target = n->support_target;
    out->support_rigid_object = inst->support_obj;
#if IVP_ENABLE_SOFTBODY
    out->support_softbody = n->support_softbody;
    out->support_soft_element = n->support_soft_element;
#endif
    out->active = n->active != 0u;
    out->is_grounded = n->is_grounded != 0u;
    out->is_crushed = n->is_crushed != 0u;
    out->ragdoll_recommended = n->ragdoll_recommended != 0u;
    out->peak_impact_speed = (ivp_real_t)n->peak_impact_speed;
    out->last_impact_impulse_ws = ivp_vec3r((ivp_real_t)n->last_impact_impulse_ws[0],
                                            (ivp_real_t)n->last_impact_impulse_ws[1],
                                            (ivp_real_t)n->last_impact_impulse_ws[2]);
    out->last_impact_point_ws = ivp_vec3r((ivp_real_t)n->last_impact_point_ws[0],
                                          (ivp_real_t)n->last_impact_point_ws[1],
                                          (ivp_real_t)n->last_impact_point_ws[2]);
}

ivp_result_t ivp_character_get_state(const ivp_environment_t *env,
                                     ivp_character_handle_t handle,
                                     ivp_character_state_t *out_state)
{
    if (!out_state) return IVP_ERR_INVALID_ARG;
    const ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return IVP_NOT_FOUND;
    kcc_fill_state(inst, inst->num.pos_ws, inst->num.up_dir_ws,
                   inst->num.basis_fwd_ws, inst->num.yaw, out_state);
    return IVP_OK;
}

ivp_result_t ivp_character_get_state_at(const ivp_environment_t *env,
                                        ivp_character_handle_t handle,
                                        ivp_time_t at_time,
                                        ivp_character_state_t *out_state)
{
    if (!out_state) return IVP_ERR_INVALID_ARG;
    const ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return IVP_NOT_FOUND;

    double pos[3], up[3], bfwd[3], yaw = 0.0;
    kcc_eval_interpolated_pose(env, &inst->num, at_time, false, pos, up, bfwd, &yaw);
    kcc_fill_state(inst, pos, up, bfwd, yaw, out_state);
    return IVP_OK;
}

ivp_result_t ivp_character_extract_ragdoll_handoff(
    ivp_environment_t *env,
    ivp_character_handle_t handle,
    bool deactivate_character,
    ivp_character_ragdoll_handoff_t *out_handoff)
{
    if (!out_handoff) return IVP_ERR_INVALID_ARG;
    ivp_char_inst_t *inst = kcc_lookup(env, handle);
    if (!inst) return IVP_NOT_FOUND;
    ivp_char_numeric_t *n = &inst->num;

    memset(out_handoff, 0, sizeof(*out_handoff));
    out_handoff->position_ws = ivp_vec3r((ivp_real_t)n->pos_ws[0],
                                         (ivp_real_t)n->pos_ws[1],
                                         (ivp_real_t)n->pos_ws[2]);
    kcc_pose_to_quat(n->up_dir_ws, n->basis_fwd_ws, n->yaw, &out_handoff->orientation_ws);

    /* The slide solver has already clipped the incoming normal velocity.
     * Transfer the pre-impact state and the impulse separately. */
    double velocity[3];
    kcc_world_velocity(n, velocity);
    const double *v = n->peak_impact_speed >= n->ragdoll_impact_speed
                          ? n->incoming_velocity_ws : velocity;
    const double yaw_rate = n->yaw_rate + (n->is_grounded ? n->support_yaw_rate : 0.0);
    for (int k = 0; k < 3; ++k) {
        out_handoff->linear_velocity_ws.k[k] = (ivp_real_t)v[k];
        out_handoff->angular_velocity_ws.k[k] = (ivp_real_t)(yaw_rate * n->up_dir_ws[k]);
    }
    out_handoff->impact_impulse_ws = ivp_vec3r((ivp_real_t)n->last_impact_impulse_ws[0],
                                               (ivp_real_t)n->last_impact_impulse_ws[1],
                                               (ivp_real_t)n->last_impact_impulse_ws[2]);
    out_handoff->impact_point_ws = ivp_vec3r((ivp_real_t)n->last_impact_point_ws[0],
                                             (ivp_real_t)n->last_impact_point_ws[1],
                                             (ivp_real_t)n->last_impact_point_ws[2]);
    out_handoff->radius = (ivp_real_t)n->radius;
    out_handoff->half_height = (ivp_real_t)n->half_height;
    out_handoff->mass = (ivp_real_t)n->mass;

    if (deactivate_character) {
        n->active = 0u;
        n->has_prev_psi = 0u;
    }
    return IVP_OK;
}

#endif /* IVP_ENABLE_CHARACTER */
