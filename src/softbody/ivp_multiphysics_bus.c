/* ivp_multiphysics_bus.c -- Priority-460 (IVP_CP_STIFF_SPRINGS) single
 * interleaved substep coupling coordinator between rigid cores and soft bodies.
 *
 * Key invariants:
 *   1. Uses high-bit internal controller sequence ((1ULL << 63) | seq) so
 *      pl->next_controller_sequence for rigid controllers is never shifted.
 *   2. Whitelisted in ivp_env_sim_ctrl_is_parallel_safe: operates purely on
 *      island-local stack buffers, disjoint softbodies, and disjoint cores.
 *   3. Shadow rigid proxies initialize from core->m_world_f_core_last_psi,
 *      core->speed, and core->rot_speed ONLY (never touches speed_change and
 *      never mutates core->m_world_f_core_last_psi mid-PSI).
 *   4. Extracts active rigid ground/wall support normals from
 *      core->core_friction_info and applies unilateral velocity support
 *      projection so rigid stacks remain jitter-free.
 *   5. Exact rigid-soft narrowphase (analytic balls + compact-ledge convexes
 *      via surman QBVH), Swept TOI CCD for fast-moving rigid bodies against
 *      thin cloth, bidirectional rigid-soft anchors, and Coulomb static/dynamic
 *      friction cones.
 */
#include "softbody/ivp_soft_internal.h"
#include "collision/ivp_spatial_query_internal.h"
#include "dynamics/ivp_env_pipeline.h"
#include "solver/ivp_friction_internal.h"
#if IVP_ENABLE_TERRAIN
#include "geometry/ivp_surman_mutable_tiles_internal.h"
#endif
#if IVP_ENABLE_CHARACTER
#include "controllers/ivp_character_internal.h"
#endif
#include <ivp/geometry/ivp_compact_ledge_geom.h>
#include <ivp/geometry/ivp_ledgetree.h>
#include <ivp/geometry/ivp_surman.h>

#include <float.h>
#include <math.h>
#include <string.h>

#define MP_BUS_INLINE_LEDGE_FACES 64u

/* ── Shadow rigid proxy (per-PSI scratch memory) ────────────────────────── */

/* Contacts among the rigid bodies of the bus, and with the ground. Nearest to
 * the soft bodies first; a pile beyond that acts as if it hung free. */
#define MP_BUS_MAX_RIGID_CONTACTS 64u
#define MP_BUS_EXTRA_PROXIES      32u
/* A solve stops once nothing changes by more than this share of the impulse.
 * What is left over stays in the speeds, for the next one to correct. */
#define MP_BUS_CONTACT_SWEEPS     8
#define MP_BUS_CONTACT_TOLERANCE  1.0e-2
#define MP_BUS_START_SWEEPS       128
/* Vertices this close to the other body [m] can come to rest on it soon. */
#define MP_BUS_CONTACT_MARGIN     0.05
#define MP_BUS_MAX_CANDIDATES     32u
#define MP_BUS_MAX_ADDED          4u
#define MP_BUS_MAX_PAIRS          16u

/* Velocity of a rigid core, scaled by the square root of its mass and
 * inertia: linear part in world space, angular part in core space. */
typedef struct mp_scaled_twist {
    double k[6];
} mp_scaled_twist_t;

struct mp_rigid_set;

typedef struct ivp_mp_shadow_rigid {
    ivp_core_t          *core;
    struct mp_rigid_set *set;
    double              pos[3];        /* current substep core CoM ws     */
    double              prev_pos[3];   /* start of current substep ws     */
    double              rot[9];        /* 3x3 row-major world_f_core      */
    double              prev_rot[9];
    double              quat[4];       /* (x, y, z, w)                    */
    double              vel[3];        /* world space m/s                 */
    double              omega_cs[3];   /* core space rad/s                */
    double              sqrt_inv[6];   /* roots of inv_mass (3x), inv_inertia */
    mp_scaled_twist_t   twist;         /* vel and omega_cs, scaled        */
    mp_scaled_twist_t   change;        /* of twist, by the impulse in work */
    int                 changed_in;    /* sweep of the last change        */
    uint32_t            contact_count;
    bool                movable;
    bool                loaded;        /* a soft body or character acted on it */
} mp_shadow_rigid_t;

typedef struct mp_rigid_contact {
    mp_shadow_rigid_t *body[2];        /* the second is NULL for the ground */
    mp_scaled_twist_t  row[3][2];      /* normal (into body[0]), 2 tangents */
    double             inv_w[3];
    double             point_ws[3];
    double             friction;
    double             start_gap;      /* at the start of the PSI         */
    double             gap;            /* at the start of this substep    */
    double             free_speed;     /* closing speed that the gap allows */
    double             rest[3];        /* impulse per substep without the soft bodies */
    double             push[3];        /* impulse in this substep         */
    double             push_change[3]; /* by the impulse in work          */
} mp_rigid_contact_t;

/* The rigid side of the bus. A soft body cannot push a light box into the
 * ground, so the box must not seem to give way: every impulse goes through
 * the contacts of the rigid bodies before the soft body sees the response. */
typedef struct mp_rigid_set {
    mp_rigid_contact_t contacts[MP_BUS_MAX_RIGID_CONTACTS];
    uint32_t           contact_count;
    mp_shadow_rigid_t *touched[2u * MP_BUS_MAX_RIGID_CONTACTS + 1u];
    uint32_t           touched_count;
    bool               loaded;
} mp_rigid_set_t;

/* ── Small double math helpers ──────────────────────────────────────────── */

static inline void mp_quat_to_mat3(const double q[4], double r[9])
{
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    const double xx = x * x, yy = y * y, zz = z * z;
    const double xy = x * y, xz = x * z, yz = y * z;
    const double wx = w * x, wy = w * y, wz = w * z;
    r[0] = 1.0 - 2.0 * (yy + zz);
    r[1] = 2.0 * (xy - wz);
    r[2] = 2.0 * (xz + wy);
    r[3] = 2.0 * (xy + wz);
    r[4] = 1.0 - 2.0 * (xx + zz);
    r[5] = 2.0 * (yz - wx);
    r[6] = 2.0 * (xz - wy);
    r[7] = 2.0 * (yz + wx);
    r[8] = 1.0 - 2.0 * (xx + yy);
}

static inline void mp_mat3_mul_vec(const double r[9], const double v[3], double out[3])
{
    out[0] = r[0] * v[0] + r[1] * v[1] + r[2] * v[2];
    out[1] = r[3] * v[0] + r[4] * v[1] + r[5] * v[2];
    out[2] = r[6] * v[0] + r[7] * v[1] + r[8] * v[2];
}

static inline void mp_mat3_tmul_vec(const double r[9], const double v[3], double out[3])
{
    out[0] = r[0] * v[0] + r[3] * v[1] + r[6] * v[2];
    out[1] = r[1] * v[0] + r[4] * v[1] + r[7] * v[2];
    out[2] = r[2] * v[0] + r[5] * v[1] + r[8] * v[2];
}

static inline void mp_cross3(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static inline double mp_dot3(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void mp_quat_integrate_body_omega(double q[4], const double omega_cs[3], double dt)
{
    /* dq/dt = 0.5 * q * (omega_cs, 0) (core-space angular velocity) */
    const double ox = omega_cs[0] * dt * 0.5;
    const double oy = omega_cs[1] * dt * 0.5;
    const double oz = omega_cs[2] * dt * 0.5;
    const double qx = q[0], qy = q[1], qz = q[2], qw = q[3];
    double nx = qx + (qw * ox + qy * oz - qz * oy);
    double ny = qy + (qw * oy - qx * oz + qz * ox);
    double nz = qz + (qw * oz + qx * oy - qy * ox);
    double nw = qw + (-qx * ox - qy * oy - qz * oz);
    const double len = sqrt(nx * nx + ny * ny + nz * nz + nw * nw);
    if (len > 1.0e-12) {
        const double inv = 1.0 / len;
        q[0] = nx * inv; q[1] = ny * inv; q[2] = nz * inv; q[3] = nw * inv;
    }
}

/* ── Shadow proxy helpers ───────────────────────────────────────────────── */

static mp_scaled_twist_t mp_shadow_free_response(const mp_shadow_rigid_t *p,
                                                 const double point_ws[3],
                                                 const double imp_ws[3])
{
    const double r[3] = {
        point_ws[0] - p->pos[0],
        point_ws[1] - p->pos[1],
        point_ws[2] - p->pos[2]
    };
    double tau_ws[3], tau_cs[3];
    mp_cross3(r, imp_ws, tau_ws);
    mp_mat3_tmul_vec(p->rot, tau_ws, tau_cs);
    mp_scaled_twist_t t;
    for (int k = 0; k < 3; ++k) {
        t.k[k] = p->sqrt_inv[k] * imp_ws[k];
        t.k[k + 3] = p->sqrt_inv[k + 3] * tau_cs[k];
    }
    return t;
}

static double mp_twist_dot(const mp_scaled_twist_t *a, const mp_scaled_twist_t *b)
{
    double d = 0.0;
    for (int k = 0; k < 6; ++k) d += a->k[k] * b->k[k];
    return d;
}

static void mp_shadow_init_from_core(mp_shadow_rigid_t *p, ivp_core_t *core)
{
    memset(p, 0, sizeof(*p));
    p->core = core;
    p->changed_in = -2;
    p->pos[0] = (double)core->m_world_f_core_last_psi.pos.k[0];
    p->pos[1] = (double)core->m_world_f_core_last_psi.pos.k[1];
    p->pos[2] = (double)core->m_world_f_core_last_psi.pos.k[2];
    p->prev_pos[0] = p->pos[0];
    p->prev_pos[1] = p->pos[1];
    p->prev_pos[2] = p->pos[2];

    /* At PSI start, su_init_moving_core_for_psi set m_world_f_core_last_psi.rot
     * from q_world_f_core_next_psi. */
    p->quat[0] = (double)core->q_world_f_core_next_psi.x;
    p->quat[1] = (double)core->q_world_f_core_next_psi.y;
    p->quat[2] = (double)core->q_world_f_core_next_psi.z;
    p->quat[3] = (double)core->q_world_f_core_next_psi.w;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            p->rot[r * 3 + c] = (double)core->m_world_f_core_last_psi.rot.rows[r].k[c];
            p->prev_rot[r * 3 + c] = p->rot[r * 3 + c];
        }
    }

    /* Strictly read synchronous core->speed and core->rot_speed ONLY. */
    for (int k = 0; k < 3; ++k) {
        p->vel[k] = (double)(float)core->speed.k[k];
        p->omega_cs[k] = (double)core->rot_speed.k[k];
    }

    if (core->physical_unmoveable || core->pinned || core->temporarily_unmovable) return;
    p->movable = true;
    for (int k = 0; k < 3; ++k) {
        p->sqrt_inv[k] = sqrt((double)core->inv_mass);
        p->sqrt_inv[k + 3] = sqrt((double)core->inv_rot_inertia.k[k]);
        if (p->sqrt_inv[k] > 0.0) p->twist.k[k] = p->vel[k] / p->sqrt_inv[k];
        if (p->sqrt_inv[k + 3] > 0.0) p->twist.k[k + 3] = p->omega_cs[k] / p->sqrt_inv[k + 3];
    }
}

/* ── Contacts among the rigid bodies ────────────────────────────────────── */

static void mp_set_touch(mp_rigid_set_t *set, mp_shadow_rigid_t *p, int sweep)
{
    if (p->changed_in < 0) set->touched[set->touched_count++] = p;
    p->changed_in = sweep;
}

static double mp_contact_speed(const mp_rigid_contact_t *c, int row)
{
    double v = 0.0;
    for (int b = 0; b < 2; ++b) {
        const mp_shadow_rigid_t *p = c->body[b];
        if (p) v += mp_twist_dot(&c->row[row][b], &p->twist) + mp_twist_dot(&c->row[row][b], &p->change);
    }
    return v;
}

static void mp_contact_push(mp_rigid_set_t *set, mp_rigid_contact_t *c, int row,
                            double imp, double tol, int sweep)
{
    if (imp == 0.0) return;
    c->push_change[row] += imp;
    const bool matters = imp * imp > tol * tol * c->inv_w[row];
    for (int b = 0; b < 2; ++b) {
        mp_shadow_rigid_t *p = c->body[b];
        if (!p) continue;
        for (int k = 0; k < 6; ++k) p->change.k[k] += imp * c->row[row][b].k[k];
        if (matters) {
            mp_set_touch(set, p, sweep);
        } else if (p->changed_in < 0) {
            mp_set_touch(set, p, 0);
        }
    }
}

/* Find the contact impulses which answer the changes made to the bodies: no
 * contact closes, each pushes only, friction stays within its cone. A contact
 * may take back what it pushed before in this substep; pushes that merely add
 * up lift a light body off the ground. */
static void mp_set_solve(mp_rigid_set_t *set, double tol, int max_sweeps)
{
    for (int sweep = 2; sweep < 2 + max_sweeps; ++sweep) {
        bool any = false;
        for (uint32_t i = 0u; i < set->contact_count; ++i) {
            mp_rigid_contact_t *c = &set->contacts[i];
            if (c->body[0]->changed_in < sweep - 1 &&
                (!c->body[1] || c->body[1]->changed_in < sweep - 1)) continue;
            any = true;
            const double old_n = c->push[0] + c->push_change[0];
            const double new_n = fmax(0.0, old_n - (mp_contact_speed(c, 0) + c->free_speed) * c->inv_w[0]);
            mp_contact_push(set, c, 0, new_n - old_n, tol, sweep);
            const double old_t[2] = { c->push[1] + c->push_change[1], c->push[2] + c->push_change[2] };
            double new_t[2] = {
                old_t[0] - mp_contact_speed(c, 1) * c->inv_w[1],
                old_t[1] - mp_contact_speed(c, 2) * c->inv_w[2]
            };
            const double len = sqrt(new_t[0] * new_t[0] + new_t[1] * new_t[1]);
            const double most = c->friction * new_n;
            if (len > most) {
                new_t[0] *= most / len;
                new_t[1] *= most / len;
            }
            mp_contact_push(set, c, 1, new_t[0] - old_t[0], tol, sweep);
            mp_contact_push(set, c, 2, new_t[1] - old_t[1], tol, sweep);
        }
        if (!any) break;
    }
}

/* End the impulse in work: keep `share` of the changes. */
static void mp_set_finish(mp_rigid_set_t *set, double share)
{
    for (uint32_t i = 0u; i < set->touched_count; ++i) {
        mp_shadow_rigid_t *p = set->touched[i];
        if (share > 0.0) {
            for (int k = 0; k < 6; ++k) p->twist.k[k] += share * p->change.k[k];
            for (int k = 0; k < 3; ++k) {
                p->vel[k] += share * p->sqrt_inv[k] * p->change.k[k];
                p->omega_cs[k] += share * p->sqrt_inv[k + 3] * p->change.k[k + 3];
            }
        }
        memset(&p->change, 0, sizeof(p->change));
        p->changed_in = -2;
    }
    set->touched_count = 0u;
    for (uint32_t i = 0u; i < set->contact_count; ++i) {
        mp_rigid_contact_t *c = &set->contacts[i];
        for (int k = 0; k < 3; ++k) {
            c->push[k] += share * c->push_change[k];
            c->push_change[k] = 0.0;
        }
    }
}

/* Leaves the response in the `change` of the touched bodies. */
static void mp_shadow_push(mp_shadow_rigid_t *p, const double point_ws[3], const double imp_ws[3])
{
    p->change = mp_shadow_free_response(p, point_ws, imp_ws);
    mp_set_touch(p->set, p, 1);
    if (p->contact_count > 0u) {
        mp_set_solve(p->set, MP_BUS_CONTACT_TOLERANCE * sqrt(mp_twist_dot(&p->change, &p->change)), MP_BUS_CONTACT_SWEEPS);
    }
}

/* Try an impulse on the core and return its inverse mass against it, with all
 * that the core rests on. mp_shadow_accept must follow, with a share of at
 * most one. A share of the response keeps the contacts closed and friction in
 * its cone, too, so nothing has to be solved again for the final impulse. */
static double mp_shadow_try(mp_shadow_rigid_t *p,
                            const double point_ws[3],
                            const double dir_ws[3],
                            double imp)
{
    if (!(fabs(imp) > 1.0e-150)) {
        p->set->touched_count = 0u;
        return 0.0;
    }
    const double imp_ws[3] = { imp * dir_ws[0], imp * dir_ws[1], imp * dir_ws[2] };
    const mp_scaled_twist_t response = mp_shadow_free_response(p, point_ws, imp_ws);
    mp_shadow_push(p, point_ws, imp_ws);
    return fmax(0.0, mp_twist_dot(&response, &p->change) / (imp * imp));
}

/* Inverse mass of the core alone */
static double mp_shadow_free_inv_mass(const mp_shadow_rigid_t *p,
                                      const double point_ws[3],
                                      const double dir_ws[3])
{
    const mp_scaled_twist_t unit = mp_shadow_free_response(p, point_ws, dir_ws);
    return mp_twist_dot(&unit, &unit);
}

/* Move the cores by `share` of the response over substep h. Only `vel_share`
 * of that motion counts as velocity. */
static void mp_shadow_accept(mp_shadow_rigid_t *p, double share, double inv_h, double vel_share)
{
    mp_rigid_set_t *set = p->set;
    const double step = share / inv_h;
    for (uint32_t i = 0u; share > 0.0 && i < set->touched_count; ++i) {
        mp_shadow_rigid_t *q = set->touched[i];
        q->loaded = set->loaded = true;
        double dtheta_cs[3];
        for (int k = 0; k < 3; ++k) {
            q->pos[k] += q->sqrt_inv[k] * q->change.k[k] * step;
            dtheta_cs[k] = q->sqrt_inv[k + 3] * q->change.k[k + 3] * step;
        }
        mp_quat_integrate_body_omega(q->quat, dtheta_cs, 1.0);
        mp_quat_to_mat3(q->quat, q->rot);
    }
    mp_set_finish(set, share * vel_share);
}

static mp_shadow_rigid_t *mp_find_proxy(mp_shadow_rigid_t *proxies,
                                        uint32_t proxy_count,
                                        const ivp_core_t *core)
{
    if (!core || core->physical_unmoveable) return NULL;
    for (uint32_t i = 0u; i < proxy_count; ++i) {
        if (proxies[i].core == core) return &proxies[i];
    }
    return NULL;
}

/* Compute object-to-world transform (rot[9], pos[3]) from shadow proxy or static core */
static void mp_object_transform(const ivp_object_t *obj,
                                const mp_shadow_rigid_t *proxy,
                                bool use_prev,
                                double out_rot[9],
                                double out_pos[3])
{
    double c_rot[9];
    double c_pos[3];
    if (proxy) {
        memcpy(c_rot, use_prev ? proxy->prev_rot : proxy->rot, sizeof(c_rot));
        memcpy(c_pos, use_prev ? proxy->prev_pos : proxy->pos, sizeof(c_pos));
    } else {
        const ivp_core_t *core = obj->physical_core;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                c_rot[r * 3 + c] = (double)core->m_world_f_core_last_psi.rot.rows[r].k[c];
            }
        }
        c_pos[0] = (double)core->m_world_f_core_last_psi.pos.k[0];
        c_pos[1] = (double)core->m_world_f_core_last_psi.pos.k[1];
        c_pos[2] = (double)core->m_world_f_core_last_psi.pos.k[2];
    }

    if (!obj->shift_core_f_object_is_zero) {
        const double s[3] = {
            (double)obj->shift_core_f_object.k[0],
            (double)obj->shift_core_f_object.k[1],
            (double)obj->shift_core_f_object.k[2]
        };
        double sw[3];
        mp_mat3_mul_vec(c_rot, s, sw);
        out_pos[0] = c_pos[0] + sw[0];
        out_pos[1] = c_pos[1] + sw[1];
        out_pos[2] = c_pos[2] + sw[2];
    } else {
        out_pos[0] = c_pos[0];
        out_pos[1] = c_pos[1];
        out_pos[2] = c_pos[2];
    }

    if (obj->q_core_f_object) {
        double q[4] = {
            (double)obj->q_core_f_object->x,
            (double)obj->q_core_f_object->y,
            (double)obj->q_core_f_object->z,
            (double)obj->q_core_f_object->w
        };
        double qr[9];
        mp_quat_to_mat3(q, qr);
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                out_rot[r * 3 + c] = c_rot[r * 3 + 0] * qr[0 * 3 + c] +
                                     c_rot[r * 3 + 1] * qr[1 * 3 + c] +
                                     c_rot[r * 3 + 2] * qr[2 * 3 + c];
            }
        }
    } else {
        memcpy(out_rot, c_rot, sizeof(c_rot));
    }
}

static inline void mp_ws_to_os(const double rot[9], const double pos[3],
                               const double p_ws[3], double out_os[3])
{
    const double d[3] = { p_ws[0] - pos[0], p_ws[1] - pos[1], p_ws[2] - pos[2] };
    mp_mat3_tmul_vec(rot, d, out_os);
}

static inline void mp_os_to_ws(const double rot[9], const double pos[3],
                               const double p_os[3], double out_ws[3])
{
    double v[3];
    mp_mat3_mul_vec(rot, p_os, v);
    out_ws[0] = pos[0] + v[0];
    out_ws[1] = pos[1] + v[1];
    out_ws[2] = pos[2] + v[2];
}

/* Combined friction via env->material_manager or default IVP product rule */
static double mp_combined_friction(ivp_environment_t *env,
                                   const ivp_softbody_inst_t *sb,
                                   ivp_object_t *rigid_obj,
                                   const double pt_ws[3],
                                   const double n_ws[3])
{
    ivp_real_t f = sb->material.surface.friction * rigid_obj->material.friction;
    if (env && env->material_manager) {
        ivp_contact_situation_t sit;
        sit.obj_a = rigid_obj;
        sit.obj_b = rigid_obj;
        sit.contact_point_ws = ivp_vec3r((ivp_real_t)pt_ws[0], (ivp_real_t)pt_ws[1], (ivp_real_t)pt_ws[2]);
        sit.contact_normal_ws = ivp_vec3r((ivp_real_t)n_ws[0], (ivp_real_t)n_ws[1], (ivp_real_t)n_ws[2]);
        ivp_real_t e = sb->material.surface.elasticity * rigid_obj->material.elasticity;
        ivp_real_t a = sb->material.surface.adhesion + rigid_obj->material.adhesion;
        env->material_manager(env->material_manager_ctx, &sit, &f, &e, &a);
    }
    return f > IVP_REAL(0.0) ? (double)f : 0.0;
}

/* ── Symmetric contact resolution + Coulomb static/dynamic friction cone ── */

typedef struct mp_contact_frame {
    ivp_object_t      *rigid_obj;
    mp_shadow_rigid_t *proxy;
    const double      *obj_rot;
    const double      *obj_pos;
    const double      *prev_rot;
    const double      *prev_pos;
    double             inv_h;
} mp_contact_frame_t;

/* A contact close to a pinned node moves the others by the penetration divided
 * by their small weight, which would throw them away. Free triangles of even
 * mass stay below 1.4 penetrations. */
static double mp_limit_lever(double move, double most)
{
    return fmin(move, (double)IVP_SOFT_MAX_LEVER * most);
}

/* m/s at which a surface and a rigid body that overlap may come apart */
#define MP_MAX_PART_SPEED 1.0
/* m/s at which the soft side is moved out besides, which does not count as speed */
#define MP_MAX_SHIFT_SPEED 0.5

/* Unified N-vertex (1 = node, 3 = triangle) XPBD normal + Coulomb friction resolver. */
static void mp_resolve_weighted_contact(ivp_environment_t *env,
                                        ivp_softbody_inst_t *sb,
                                        const uint32_t *verts,
                                        const double *bary,
                                        int n_verts,
                                        const mp_contact_frame_t *cf,
                                        const double contact_ws[3],
                                        const double normal_ws[3],
                                        double pen)
{
    if (pen <= 0.0 || n_verts <= 0) return;
    double ws[3] = { 0.0, 0.0, 0.0 };
    double w_soft = 0.0;
    for (int k = 0; k < n_verts; ++k) {
        ws[k] = (double)sb->nodes.inv_mass[verts[k]];
        w_soft += bary[k] * bary[k] * ws[k];
    }
    const bool two_way = sb->two_way_rigid && cf->proxy && cf->proxy->movable;
    const double into_rigid[3] = { -normal_ws[0], -normal_ws[1], -normal_ws[2] };

    double c_os[3], c_prev_ws[3];
    mp_ws_to_os(cf->obj_rot, cf->obj_pos, contact_ws, c_os);
    mp_os_to_ws(cf->prev_rot, cf->prev_pos, c_os, c_prev_ws);
    const double rigid_dp[3] = {
        contact_ws[0] - c_prev_ws[0],
        contact_ws[1] - c_prev_ws[1],
        contact_ws[2] - c_prev_ws[2]
    };

    /* Only the approach of this substep may turn into speed. What overlapped
     * before, as where a body is created inside another, is corrected without
     * launching either side: a quarter of it for a rod node, which represents
     * a centerline with a thickness envelope, and little by little for a
     * surface, as the nodes in front would squeeze the body like a spring if
     * they jumped out. A surface also keeps a small speed, as a rigid core moves
     * by its speed only. */
    double pen_dyn, pen_fix;
    double grip = 1.0; /* share of the correction that friction may count on */
    {
        double dp_soft_pre[3] = { 0.0, 0.0, 0.0 };
        for (int k = 0; k < n_verts; ++k) {
            const uint32_t vk = verts[k];
            dp_soft_pre[0] += bary[k] * (double)(sb->nodes.pos_x[vk] - sb->nodes.sub_prev_x[vk]);
            dp_soft_pre[1] += bary[k] * (double)(sb->nodes.pos_y[vk] - sb->nodes.sub_prev_y[vk]);
            dp_soft_pre[2] += bary[k] * (double)(sb->nodes.pos_z[vk] - sb->nodes.sub_prev_z[vk]);
        }
        const double rel_pre_avg[3] = {
            dp_soft_pre[0] - rigid_dp[0],
            dp_soft_pre[1] - rigid_dp[1],
            dp_soft_pre[2] - rigid_dp[2]
        };
        const double rel_n_avg = mp_dot3(rel_pre_avg, normal_ws);
        if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
            pen_dyn = fmin(pen, fmax(0.0, -rel_n_avg));
            pen_fix = 0.25 * (pen - pen_dyn);
        } else {
            pen_dyn = fmin(pen, fmax(0.0, MP_MAX_PART_SPEED / cf->inv_h - rel_n_avg));
            pen_fix = fmin(pen - pen_dyn, MP_MAX_SHIFT_SPEED / cf->inv_h);
            /* More would push a light body aside that the normal part does not hold. */
            const double pen_tot = pen_dyn + pen_fix;
            grip = pen_tot > 1.0e-30 ? (pen_dyn / pen_tot) : 0.0;
        }
    }
    const double pen_eff = pen_dyn + pen_fix;
    if (!(pen_eff > 1.0e-30)) return;
    /* The most that this contact can take: with a rigid core that stays put,
     * or with a pinned node and a core that is free. */
    double dl_n = 0.0;
    double w_most = w_soft;
    if (!(w_most > 0.0) && two_way) w_most = mp_shadow_free_inv_mass(cf->proxy, contact_ws, into_rigid);
    if (!(w_most > 1.0e-12)) return;
    double w_sum = w_soft;
    double share = 0.0;
    if (two_way) {
        const double most = pen_eff / w_most;
        w_sum += mp_shadow_try(cf->proxy, contact_ws, into_rigid, most * cf->inv_h);
        share = w_sum > w_most ? w_most / w_sum : 1.0;
        dl_n = share * most;
    } else {
        dl_n = pen_eff / w_sum;
    }

    for (int k = 0; k < n_verts; ++k) {
        if (ws[k] <= 0.0) continue;
        const uint32_t vk = verts[k];
        const double s = mp_limit_lever(ws[k] * bary[k] * dl_n, pen_eff);
        sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] + (ivp_real_t)(s * normal_ws[0]));
        sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] + (ivp_real_t)(s * normal_ws[1]));
        sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] + (ivp_real_t)(s * normal_ws[2]));
        /* Use the same dynamic multiplier on both sides, including
         * barycentric contacts. Only the static part shifts history. */
        const double excess = s * (pen_fix / pen_eff);
        if (excess > 0.0) {
            sb->nodes.sub_prev_x[vk] = ivp_soft_canon_real(sb->nodes.sub_prev_x[vk] + (ivp_real_t)(excess * normal_ws[0]));
            sb->nodes.sub_prev_y[vk] = ivp_soft_canon_real(sb->nodes.sub_prev_y[vk] + (ivp_real_t)(excess * normal_ws[1]));
            sb->nodes.sub_prev_z[vk] = ivp_soft_canon_real(sb->nodes.sub_prev_z[vk] + (ivp_real_t)(excess * normal_ws[2]));
        }
    }
    /* Apply the full pose correction, but derive velocity and spin
     * only from the impulse that cancelled relative approach. */
    if (two_way) mp_shadow_accept(cf->proxy, share, cf->inv_h, pen_dyn / pen_eff);

    const double mu = mp_combined_friction(env, sb, cf->rigid_obj, contact_ws, normal_ws);
    if (mu <= 0.0) return;

    double dp_soft[3] = { 0.0, 0.0, 0.0 };
    for (int k = 0; k < n_verts; ++k) {
        const uint32_t vk = verts[k];
        dp_soft[0] += bary[k] * (double)(sb->nodes.pos_x[vk] - sb->nodes.sub_prev_x[vk]);
        dp_soft[1] += bary[k] * (double)(sb->nodes.pos_y[vk] - sb->nodes.sub_prev_y[vk]);
        dp_soft[2] += bary[k] * (double)(sb->nodes.pos_z[vk] - sb->nodes.sub_prev_z[vk]);
    }
    const double dp_rel[3] = {
        dp_soft[0] - rigid_dp[0],
        dp_soft[1] - rigid_dp[1],
        dp_soft[2] - rigid_dp[2]
    };
    const double dn = mp_dot3(dp_rel, normal_ws);
    const double dt_vec[3] = {
        dp_rel[0] - dn * normal_ws[0],
        dp_rel[1] - dn * normal_ws[1],
        dp_rel[2] - dn * normal_ws[2]
    };
    const double dt_len = sqrt(mp_dot3(dt_vec, dt_vec));
    if (dt_len <= 1.0e-9) return;

    const double t_dir[3] = { dt_vec[0] / dt_len, dt_vec[1] / dt_len, dt_vec[2] / dt_len };
    double w_most_t = w_soft;
    if (!(w_most_t > 0.0)) w_most_t = mp_shadow_free_inv_mass(cf->proxy, contact_ws, t_dir);
    if (!(w_most_t > 1.0e-12)) return;
    double dl_t = fmin(mu * dl_n * grip, dt_len / w_most_t);
    if (!(dl_t > 0.0)) return;
    if (two_way) {
        const double w_sum_t = w_soft + mp_shadow_try(cf->proxy, contact_ws, t_dir, dl_t * cf->inv_h);
        const double share_t = dl_t * w_sum_t > dt_len ? dt_len / (dl_t * w_sum_t) : 1.0;
        mp_shadow_accept(cf->proxy, share_t, cf->inv_h, 1.0);
        dl_t *= share_t;
    }

    for (int k = 0; k < n_verts; ++k) {
        if (ws[k] <= 0.0) continue;
        const uint32_t vk = verts[k];
        const double s = mp_limit_lever(ws[k] * bary[k] * dl_t, dt_len);
        sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] - (ivp_real_t)(s * t_dir[0]));
        sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] - (ivp_real_t)(s * t_dir[1]));
        sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] - (ivp_real_t)(s * t_dir[2]));
    }
}

static inline void mp_resolve_node_contact(ivp_environment_t *env,
                                           ivp_softbody_inst_t *sb,
                                           uint32_t node_idx,
                                           const mp_contact_frame_t *cf,
                                           const double contact_ws[3],
                                           const double normal_ws[3],
                                           double pen)
{
    const double one = 1.0;
    mp_resolve_weighted_contact(env, sb, &node_idx, &one, 1, cf, contact_ws, normal_ws, pen);
}

static inline void mp_resolve_tri_contact(ivp_environment_t *env,
                                          ivp_softbody_inst_t *sb,
                                          const uint32_t tri[3],
                                          const double bary[3],
                                          const mp_contact_frame_t *cf,
                                          const double contact_ws[3],
                                          const double normal_ws[3],
                                          double pen)
{
    mp_resolve_weighted_contact(env, sb, tri, bary, 3, cf, contact_ws, normal_ws, pen);
}

/* ── Exact rigid narrowphase: Ball + Swept CCD, Polygon Ledge QBVH ──────── */

static double mp_segment_triangle_distance_sq(
    const double p[3], const double q[3],
    const double a[3], const double b[3], const double c[3],
    double axis[3], double face[3], double bary[3]);

/* The longest way that a node went in this substep */
static double mp_longest_motion(const ivp_softbody_inst_t *sb)
{
    double most = 0.0;
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        const double d[3] = {
            (double)(sb->nodes.pos_x[i] - sb->nodes.sub_prev_x[i]),
            (double)(sb->nodes.pos_y[i] - sb->nodes.sub_prev_y[i]),
            (double)(sb->nodes.pos_z[i] - sb->nodes.sub_prev_z[i])
        };
        most = fmax(most, mp_dot3(d, d));
    }
    return sqrt(most);
}

/* The axis of a ball (a point), a capsule or a cylinder, before and after the
 * substep */
typedef struct mp_swept_axis {
    double from[2][3], to[2][3];
    double radius;
} mp_swept_axis_t;

/* Finds where a cloth triangle first touches the swept axis, by conservative
 * advancement. Returns the penetration at the end of the substep against the
 * side that it came from, `thick` included; 0 if they did not meet. */
static double mp_sweep_axis_vs_triangle(const mp_swept_axis_t *sw, const ivp_softbody_inst_t *sb,
                                        const uint32_t tv[3], double thick,
                                        double n[3], double bary[3], double axis_end[3])
{
    double x0[3][3], x1[3][3], speed = 0.0;
    for (int i = 0; i < 3; ++i) {
        const uint32_t v = tv[i];
        x0[i][0] = (double)sb->nodes.sub_prev_x[v]; x1[i][0] = (double)sb->nodes.pos_x[v];
        x0[i][1] = (double)sb->nodes.sub_prev_y[v]; x1[i][1] = (double)sb->nodes.pos_y[v];
        x0[i][2] = (double)sb->nodes.sub_prev_z[v]; x1[i][2] = (double)sb->nodes.pos_z[v];
    }
    /* Motion relative to the middle of the axis */
    double mid[3];
    for (int k = 0; k < 3; ++k) {
        mid[k] = 0.5 * (sw->to[0][k] + sw->to[1][k] - sw->from[0][k] - sw->from[1][k]);
    }
    for (int i = 0; i < 3; ++i) {
        const double d[3] = { x1[i][0] - x0[i][0] - mid[0], x1[i][1] - x0[i][1] - mid[1], x1[i][2] - x0[i][2] - mid[2] };
        speed = fmax(speed, sqrt(mp_dot3(d, d)));
    }
    /* Crossing takes more than the radius. */
    if (speed <= sw->radius) return 0.0;
    double turn = 0.0;
    for (int i = 0; i < 2; ++i) {
        const double d[3] = { sw->to[i][0] - sw->from[i][0] - mid[0], sw->to[i][1] - sw->from[i][1] - mid[1],
                              sw->to[i][2] - sw->from[i][2] - mid[2] };
        turn = fmax(turn, sqrt(mp_dot3(d, d)));
    }
    speed += turn;

    double t = 0.0;
    const double close = 1.0e-3 * sw->radius;
    for (int step = 0; step < 32; ++step) {
        double ax[2][3], x[3][3], axis[3], face[3];
        for (int k = 0; k < 3; ++k) {
            for (int i = 0; i < 2; ++i) ax[i][k] = sw->from[i][k] + t * (sw->to[i][k] - sw->from[i][k]);
            for (int i = 0; i < 3; ++i) x[i][k] = x0[i][k] + t * (x1[i][k] - x0[i][k]);
        }
        const double dist = sqrt(mp_segment_triangle_distance_sq(ax[0], ax[1], x[0], x[1], x[2], axis, face, bary));
        const double gap = dist - sw->radius;
        if (gap <= close) {
            if (t <= 0.0 && gap <= 0.0) return 0.0; /* overlapped before */
            double d[3], length2 = 0.0, at = 0.0, end[3];
            for (int k = 0; k < 3; ++k) {
                n[k] = (face[k] - axis[k]) / dist;
                d[k] = ax[1][k] - ax[0][k];
                length2 += d[k] * d[k];
                at += d[k] * (axis[k] - ax[0][k]);
            }
            at = length2 > 0.0 ? at / length2 : 0.0;
            for (int k = 0; k < 3; ++k) {
                axis_end[k] = sw->to[0][k] + at * (sw->to[1][k] - sw->to[0][k]);
                end[k] = bary[0] * x1[0][k] + bary[1] * x1[1][k] + bary[2] * x1[2][k] - axis_end[k];
            }
            return fmax(0.0, sw->radius + thick - mp_dot3(end, n));
        }
        t += gap / speed;
        if (t >= 1.0) return 0.0;
    }
    return 0.0;
}

static void mp_collide_soft_vs_ball(ivp_environment_t *env,
                                    ivp_softbody_inst_t *sb,
                                    ivp_object_t *obj,
                                    mp_shadow_rigid_t *proxy,
                                    double inv_h)
{
    double rot[9], pos[3], prev_rot[9], prev_pos[3];
    mp_object_transform(obj, proxy, false, rot, pos);
    mp_object_transform(obj, proxy, true, prev_rot, prev_pos);
    const mp_contact_frame_t cf = { obj, proxy, rot, pos, prev_rot, prev_pos, inv_h };

    float ball_r_f = 0.0f, ball_dev_f = 0.0f;
    const float zero3[3] = { 0.0f, 0.0f, 0.0f };
    if (obj->surman) {
        ivp_surman_get_radius_and_deviation(obj->surman, zero3, &ball_r_f, &ball_dev_f);
    } else {
        ball_r_f = (float)obj->physical_core->upper_limit_radius;
    }
    const double radius = (double)ball_r_f + (double)sb->material.thickness;
    const double r2 = radius * radius;

    /* 1. Node-vs-ball + Swept segment CCD */
    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        const double p_curr[3] = {
            (double)sb->nodes.pos_x[i], (double)sb->nodes.pos_y[i], (double)sb->nodes.pos_z[i]
        };
        const double p_prev[3] = {
            (double)sb->nodes.sub_prev_x[i], (double)sb->nodes.sub_prev_y[i], (double)sb->nodes.sub_prev_z[i]
        };
        const double d_prev[3] = {
            p_prev[0] - prev_pos[0], p_prev[1] - prev_pos[1], p_prev[2] - prev_pos[2]
        };
        const double d_curr[3] = {
            p_curr[0] - pos[0], p_curr[1] - pos[1], p_curr[2] - pos[2]
        };
        const double seg[3] = {
            d_curr[0] - d_prev[0], d_curr[1] - d_prev[1], d_curr[2] - d_prev[2]
        };
        const double seg2 = mp_dot3(seg, seg);
        double dist2 = mp_dot3(d_curr, d_curr);
        bool swept_hit = false;
        double hit_vec[3] = { d_curr[0], d_curr[1], d_curr[2] };

        /* A node that came through the centre of the ball must not leave on
         * the other side. */
        const bool across = mp_dot3(d_prev, d_curr) < 0.0 &&
                            mp_dot3(d_prev, d_prev) > (double)ball_r_f * (double)ball_r_f;
        if ((dist2 >= r2 || across) && seg2 > 1.0e-12) {
            /* Check closest approach along relative sweep [0, 1] for tunneling */
            double tau = -mp_dot3(d_prev, seg) / seg2;
            if (tau > 0.0 && tau < 1.0) {
                double mid[3] = {
                    d_prev[0] + tau * seg[0],
                    d_prev[1] + tau * seg[1],
                    d_prev[2] + tau * seg[2]
                };
                if (mp_dot3(mid, mid) < r2) {
                    /* Tunneling detected! Push radially along closest-approach normal
                     * for grazing passes, or back along d_prev for head-on center crossings. */
                    swept_hit = true;
                    if (mp_dot3(d_prev, d_curr) < 0.0 || mp_dot3(mid, mid) < 1.0e-8) {
                        hit_vec[0] = d_prev[0];
                        hit_vec[1] = d_prev[1];
                        hit_vec[2] = d_prev[2];
                    } else {
                        hit_vec[0] = mid[0];
                        hit_vec[1] = mid[1];
                        hit_vec[2] = mid[2];
                    }
                }
            }
        }
        if (dist2 < r2 || swept_hit) {
            double n[3];
            double hlen = sqrt(mp_dot3(hit_vec, hit_vec));
            if (hlen > 1.0e-9) {
                n[0] = hit_vec[0] / hlen;
                n[1] = hit_vec[1] / hlen;
                n[2] = hit_vec[2] / hlen;
            } else {
                n[0] = 0.0; n[1] = 1.0; n[2] = 0.0;
            }
            const double signed_dist = mp_dot3(d_curr, n);
            const double pen = radius - signed_dist;
            if (pen > 0.0) {
                const double contact[3] = {
                    pos[0] + n[0] * (double)ball_r_f,
                    pos[1] + n[1] * (double)ball_r_f,
                    pos[2] + n[2] * (double)ball_r_f
                };
                mp_resolve_node_contact(env, sb, i, &cf, contact, n, pen);
                /* Refresh proxy transform for subsequent contacts */
                if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
            }
        }
    }

    /* 2. Active triangle-vs-ball & Swept sphere-vs-triangle CCD (catches fast
     *    bullets hitting the interior of cloth triangles between vertices!) */
    if (sb->mesh->kind != IVP_SOFTBODY_COSSERAT_ROD) {
        const bool is_cloth = (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL);
        const bool is_tet_vol = (sb->mesh->kind == IVP_SOFTBODY_TET_VOLUME);
        const double sweep_v[3] = {
            pos[0] - prev_pos[0], pos[1] - prev_pos[1], pos[2] - prev_pos[2]
        };
        const double sweep_len = sqrt(mp_dot3(sweep_v, sweep_v));
        /* The ball against a cloth that is the faster one */
        const double cloth_motion = is_cloth ? mp_longest_motion(sb) : 0.0;
        const bool cloth_is_fast = cloth_motion > 0.5 * (double)ball_r_f;
        mp_swept_axis_t swept;
        swept.radius = (double)ball_r_f;
        for (int i = 0; i < 2; ++i) memcpy(swept.from[i], prev_pos, sizeof(prev_pos));

        for (uint32_t t = 0u; t < sb->active_tri_count; ++t) {
            if (is_cloth && !sb->tri_alive[t]) continue;
            const uint32_t *tv = sb->tri_nodes + (size_t)t * 3u;
            const double a[3] = { (double)sb->nodes.pos_x[tv[0]], (double)sb->nodes.pos_y[tv[0]], (double)sb->nodes.pos_z[tv[0]] };
            const double b[3] = { (double)sb->nodes.pos_x[tv[1]], (double)sb->nodes.pos_y[tv[1]], (double)sb->nodes.pos_z[tv[1]] };
            const double c[3] = { (double)sb->nodes.pos_x[tv[2]], (double)sb->nodes.pos_y[tv[2]], (double)sb->nodes.pos_z[tv[2]] };

            /* Fast bounding sphere reject */
            const double pad = radius + (is_cloth ? sweep_len : 0.0) + (cloth_is_fast ? cloth_motion : 0.0);
            double mn_x = a[0] < b[0] ? a[0] : b[0]; if (c[0] < mn_x) mn_x = c[0];
            double mx_x = a[0] > b[0] ? a[0] : b[0]; if (c[0] > mx_x) mx_x = c[0];
            if (pos[0] < mn_x - pad || pos[0] > mx_x + pad) continue;
            double mn_y = a[1] < b[1] ? a[1] : b[1]; if (c[1] < mn_y) mn_y = c[1];
            double mx_y = a[1] > b[1] ? a[1] : b[1]; if (c[1] > mx_y) mx_y = c[1];
            if (pos[1] < mn_y - pad || pos[1] > mx_y + pad) continue;
            double mn_z = a[2] < b[2] ? a[2] : b[2]; if (c[2] < mn_z) mn_z = c[2];
            double mx_z = a[2] > b[2] ? a[2] : b[2]; if (c[2] > mx_z) mx_z = c[2];
            if (pos[2] < mn_z - pad || pos[2] > mx_z + pad) continue;

            double bary[3], closest[3];
            ivp_soft_closest_pt_tri_d(pos, a, b, c, bary, closest);
            double diff[3] = { closest[0] - pos[0], closest[1] - pos[1], closest[2] - pos[2] };
            double dist2 = mp_dot3(diff, diff);

            /* Swept sphere-vs-triangle plane-crossing CCD for open 2D cloth sheets */
            bool crossed = false;
            double cross_normal[3] = { 0.0, 0.0, 0.0 };
            if (is_cloth && sweep_len > 1.0e-5) {
                const double e1[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
                const double e2[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
                double fn[3];
                mp_cross3(e1, e2, fn);
                const double flen = sqrt(mp_dot3(fn, fn));
                if (flen > 1.0e-12) {
                    fn[0] /= flen; fn[1] /= flen; fn[2] /= flen;
                    const double ap0[3] = { prev_pos[0] - a[0], prev_pos[1] - a[1], prev_pos[2] - a[2] };
                    const double ap1[3] = { pos[0] - a[0], pos[1] - a[1], pos[2] - a[2] };
                    const double s0 = mp_dot3(ap0, fn);
                    const double s1 = mp_dot3(ap1, fn);
                    /* Trigger swept plane-crossing ONLY when entering from outside radius or crossing zero */
                    const bool entered_pos = (s0 >= radius && s1 < radius) || (s0 > 0.0 && s1 <= 0.0);
                    const bool entered_neg = (s0 <= -radius && s1 > -radius) || (s0 < 0.0 && s1 >= 0.0);
                    if (entered_pos || entered_neg) {
                        const double dir_sign = entered_pos ? -1.0 : 1.0;
                        const double denom = s0 - s1;
                        double tau = fabs(denom) > 1.0e-9 ? (s0 / denom) : 0.5;
                        if (tau < 0.0) tau = 0.0;
                        if (tau > 1.0) tau = 1.0;
                        const double hit_p[3] = {
                            prev_pos[0] + tau * sweep_v[0],
                            prev_pos[1] + tau * sweep_v[1],
                            prev_pos[2] + tau * sweep_v[2]
                        };
                        double hbary[3], hcl[3];
                        ivp_soft_closest_pt_tri_d(hit_p, a, b, c, hbary, hcl);
                        const double hd[3] = { hcl[0] - hit_p[0], hcl[1] - hit_p[1], hcl[2] - hit_p[2] };
                        if (mp_dot3(hd, hd) < r2) {
                            crossed = true;
                            bary[0] = hbary[0]; bary[1] = hbary[1]; bary[2] = hbary[2];
                            closest[0] = hcl[0]; closest[1] = hcl[1]; closest[2] = hcl[2];
                            cross_normal[0] = dir_sign * fn[0];
                            cross_normal[1] = dir_sign * fn[1];
                            cross_normal[2] = dir_sign * fn[2];
                        }
                    }
                }
            }

            if (!crossed && cloth_is_fast) {
                double n[3], swept_bary[3], center[3];
                for (int i = 0; i < 2; ++i) memcpy(swept.to[i], pos, sizeof(pos));
                const double pen = mp_sweep_axis_vs_triangle(&swept, sb, tv, (double)sb->material.thickness,
                                                             n, swept_bary, center);
                /* Against the nearest point only where that lies on the other side */
                if (pen > 0.0 && (dist2 >= r2 || mp_dot3(diff, n) < 0.0)) {
                    const double contact[3] = {
                        pos[0] + n[0] * (double)ball_r_f,
                        pos[1] + n[1] * (double)ball_r_f,
                        pos[2] + n[2] * (double)ball_r_f
                    };
                    mp_resolve_tri_contact(env, sb, tv, swept_bary, &cf, contact, n, pen);
                    if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
                    continue;
                }
            }
            if (crossed) {
                const double cur_pt[3] = {
                    bary[0] * a[0] + bary[1] * b[0] + bary[2] * c[0],
                    bary[0] * a[1] + bary[1] * b[1] + bary[2] * c[1],
                    bary[0] * a[2] + bary[1] * b[2] + bary[2] * c[2]
                };
                const double rel[3] = { cur_pt[0] - pos[0], cur_pt[1] - pos[1], cur_pt[2] - pos[2] };
                const double pen = radius - mp_dot3(rel, cross_normal);
                if (pen > 0.0) {
                    const double contact[3] = {
                        pos[0] + cross_normal[0] * (double)ball_r_f,
                        pos[1] + cross_normal[1] * (double)ball_r_f,
                        pos[2] + cross_normal[2] * (double)ball_r_f
                    };
                    mp_resolve_tri_contact(env, sb, tv, bary, &cf, contact, cross_normal, pen);
                    if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
                }
            } else if (dist2 < r2) {
                /* For closed 3D tet volumes, ignore back-facing interior triangles so
                 * an indenting rigid sphere never snags far-side faces and blows up. */
                if (is_tet_vol) {
                    const double e1[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
                    const double e2[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
                    double out_n[3];
                    mp_cross3(e2, e1, out_n); /* outward normal for inward-CW tet faces */
                    const double ol = sqrt(mp_dot3(out_n, out_n));
                    if (ol < 1.0e-12) continue;
                    out_n[0] /= ol; out_n[1] /= ol; out_n[2] /= ol;
                    const double ball_from_tri[3] = {
                        pos[0] - closest[0], pos[1] - closest[1], pos[2] - closest[2]
                    };
                    if (mp_dot3(ball_from_tri, out_n) < -0.02 * radius) {
                        continue;
                    }
                }
                const double dist = sqrt(dist2);
                double n[3];
                if (dist > 1.0e-9) {
                    n[0] = diff[0] / dist; n[1] = diff[1] / dist; n[2] = diff[2] / dist;
                } else {
                    const double e1[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
                    const double e2[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
                    mp_cross3(e1, e2, n);
                    const double nl = sqrt(mp_dot3(n, n));
                    if (nl > 1.0e-12) { n[0] /= nl; n[1] /= nl; n[2] /= nl; }
                    else { n[0] = 0.0; n[1] = 1.0; n[2] = 0.0; }
                }
                const double pen = radius - dist;
                const double contact[3] = {
                    pos[0] + n[0] * (double)ball_r_f,
                    pos[1] + n[1] * (double)ball_r_f,
                    pos[2] + n[2] * (double)ball_r_f
                };
                mp_resolve_tri_contact(env, sb, tv, bary, &cf, contact, n, pen);
                if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
            }
        }
    }
}

typedef struct mp_convex_plane {
    double n[3]; /* outward unit normal in object space */
    double d;    /* dot(n, v0) */
} mp_convex_plane_t;

static uint32_t mp_extract_ledge_planes(const ivp_compact_ledge_t *ledge,
                                        mp_convex_plane_t *out_planes,
                                        uint32_t max_planes,
                                        double out_min[3],
                                        double out_max[3])
{
    const int n_tris = ivp_ledge_get_n_triangles(ledge);
    const ivp_compact_triangle_t *first_tri = ivp_ledge_get_first_triangle(ledge);
    const ivp_compact_poly_point_t *pts = ivp_ledge_get_point_array(ledge);

    /* Compute convex centroid & AABB from triangle vertices */
    out_min[0] = out_min[1] = out_min[2] = DBL_MAX;
    out_max[0] = out_max[1] = out_max[2] = -DBL_MAX;
    double centroid[3] = { 0.0, 0.0, 0.0 };
    int v_total = 0;

    for (int t = 0; t < n_tris; ++t) {
        const ivp_compact_triangle_t *tri = &first_tri[t];
        for (int e = 0; e < 3; ++e) {
            const ivp_compact_edge_t *ed = ivp_tri_get_edge(tri, e);
            const ivp_compact_poly_point_t *p = &pts[ivp_edge_get_start_point_index(ed)];
            const double x = (double)p->k[0], y = (double)p->k[1], z = (double)p->k[2];
            if (x < out_min[0]) out_min[0] = x;
            if (y < out_min[1]) out_min[1] = y;
            if (z < out_min[2]) out_min[2] = z;
            if (x > out_max[0]) out_max[0] = x;
            if (y > out_max[1]) out_max[1] = y;
            if (z > out_max[2]) out_max[2] = z;
            centroid[0] += x; centroid[1] += y; centroid[2] += z;
            v_total++;
        }
    }
    if (v_total == 0) return 0u;
    centroid[0] /= (double)v_total;
    centroid[1] /= (double)v_total;
    centroid[2] /= (double)v_total;

    uint32_t plane_count = 0u;
    for (int t = 0; t < n_tris && plane_count < max_planes; ++t) {
        const ivp_compact_triangle_t *tri = &first_tri[t];
        const ivp_compact_edge_t *e0 = ivp_tri_get_edge(tri, 0);
        const ivp_compact_edge_t *e1 = ivp_tri_get_edge(tri, 1);
        const ivp_compact_edge_t *e2 = ivp_tri_get_edge(tri, 2);
        const ivp_compact_poly_point_t *p0 = &pts[ivp_edge_get_start_point_index(e0)];
        const ivp_compact_poly_point_t *p1 = &pts[ivp_edge_get_start_point_index(e1)];
        const ivp_compact_poly_point_t *p2 = &pts[ivp_edge_get_start_point_index(e2)];

        const double v0[3] = { (double)p0->k[0], (double)p0->k[1], (double)p0->k[2] };
        const double u1[3] = { (double)p1->k[0] - v0[0], (double)p1->k[1] - v0[1], (double)p1->k[2] - v0[2] };
        const double u2[3] = { (double)p2->k[0] - v0[0], (double)p2->k[1] - v0[1], (double)p2->k[2] - v0[2] };
        double n[3];
        mp_cross3(u1, u2, n);
        const double nl = sqrt(mp_dot3(n, n));
        if (nl < 1.0e-12) continue;
        n[0] /= nl; n[1] /= nl; n[2] /= nl;

        /* Ensure strictly outward orientation relative to convex centroid */
        const double to_c[3] = { centroid[0] - v0[0], centroid[1] - v0[1], centroid[2] - v0[2] };
        if (mp_dot3(n, to_c) > 0.0) {
            n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2];
        }
        const double d = mp_dot3(n, v0);

        /* Deduplicate coplanar faces (e.g., two triangles of a box quad) */
        bool dup = false;
        for (uint32_t k = 0u; k < plane_count; ++k) {
            if (mp_dot3(out_planes[k].n, n) > 0.9999 &&
                fabs(out_planes[k].d - d) < 1.0e-4) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            out_planes[plane_count].n[0] = n[0];
            out_planes[plane_count].n[1] = n[1];
            out_planes[plane_count].n[2] = n[2];
            out_planes[plane_count].d = d;
            plane_count++;
        }
    }
    /* Thin ledges consist of two opposite windings. Complete the
     * zero-depth prism with its three edge planes so swept clipping
     * stays bounded and the closest-point test handles rounded edges. */
    if (n_tris == 2 && plane_count > 0u && max_planes >= 5u) {
        const double *normal = out_planes[0].n;
        for (int k = 0; k < 3; ++k) out_planes[1].n[k] = -normal[k];
        out_planes[1].d = -out_planes[0].d;
        plane_count = 2u;
        for (int e = 0; e < 3; ++e) {
            const ivp_compact_poly_point_t *a = &pts[ivp_edge_get_start_point_index(ivp_tri_get_edge(first_tri, e))];
            const ivp_compact_poly_point_t *b = &pts[ivp_edge_get_start_point_index(ivp_tri_get_edge(first_tri, (e + 1) % 3))];
            double edge[3], v[3];
            for (int k = 0; k < 3; ++k) {
                v[k] = (double)a->k[k];
                edge[k] = (double)b->k[k] - v[k];
            }
            mp_convex_plane_t *side = &out_planes[plane_count++];
            mp_cross3(edge, normal, side->n);
            const double len = sqrt(mp_dot3(side->n, side->n));
            if (len < 1.0e-12) return 0u;
            const double sign = mp_dot3(side->n, centroid) > mp_dot3(side->n, v) ? -1.0 : 1.0;
            for (int k = 0; k < 3; ++k) side->n[k] *= sign / len;
            side->d = mp_dot3(side->n, v);
        }
    }
    return plane_count;
}

static bool mp_point_vs_convex_ledge(const ivp_compact_ledge_t *ledge,
                                     const mp_convex_plane_t *planes,
                                     uint32_t plane_count,
                                     const double p_os[3],
                                     double thick,
                                     double out_normal_os[3],
                                     double out_surface_os[3],
                                     double *out_pen)
{
    double max_sd = -DBL_MAX;
    uint32_t best_plane = 0u;
    for (uint32_t i = 0u; i < plane_count; ++i) {
        const double sd = mp_dot3(planes[i].n, p_os) - planes[i].d;
        if (sd >= thick) return false; /* strictly outside by >= thick */
        if (sd > max_sd) {
            max_sd = sd;
            best_plane = i;
        }
    }

    if (max_sd <= 0.0) {
        /* Strictly inside convex ledge: shallowest exit plane */
        out_normal_os[0] = planes[best_plane].n[0];
        out_normal_os[1] = planes[best_plane].n[1];
        out_normal_os[2] = planes[best_plane].n[2];
        out_surface_os[0] = p_os[0] - max_sd * out_normal_os[0];
        out_surface_os[1] = p_os[1] - max_sd * out_normal_os[1];
        out_surface_os[2] = p_os[2] - max_sd * out_normal_os[2];
        *out_pen = thick - max_sd;
        return true;
    }

    /* Within margin (0, thick): compute exact closest point across ledge triangles
     * so edges and corners receive smooth rounded normals without phantom box extensions! */
    const int n_tris = ivp_ledge_get_n_triangles(ledge);
    const ivp_compact_triangle_t *first_tri = ivp_ledge_get_first_triangle(ledge);
    const ivp_compact_poly_point_t *pts = ivp_ledge_get_point_array(ledge);

    double best_d2 = thick * thick;
    bool found = false;
    double best_pt[3] = { 0.0, 0.0, 0.0 };
    for (int t = 0; t < n_tris; ++t) {
        const ivp_compact_triangle_t *tri = &first_tri[t];
        const ivp_compact_poly_point_t *p0 = &pts[ivp_edge_get_start_point_index(ivp_tri_get_edge(tri, 0))];
        const ivp_compact_poly_point_t *p1 = &pts[ivp_edge_get_start_point_index(ivp_tri_get_edge(tri, 1))];
        const ivp_compact_poly_point_t *p2 = &pts[ivp_edge_get_start_point_index(ivp_tri_get_edge(tri, 2))];
        const double a[3] = { (double)p0->k[0], (double)p0->k[1], (double)p0->k[2] };
        const double b[3] = { (double)p1->k[0], (double)p1->k[1], (double)p1->k[2] };
        const double c[3] = { (double)p2->k[0], (double)p2->k[1], (double)p2->k[2] };
        double bary[3], cl[3];
        ivp_soft_closest_pt_tri_d(p_os, a, b, c, bary, cl);
        const double dx = p_os[0] - cl[0], dy = p_os[1] - cl[1], dz = p_os[2] - cl[2];
        const double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < best_d2) {
            best_d2 = d2;
            best_pt[0] = cl[0]; best_pt[1] = cl[1]; best_pt[2] = cl[2];
            found = true;
        }
    }
    if (!found) return false;

    const double dist = sqrt(best_d2);
    if (dist > 1.0e-9) {
        out_normal_os[0] = (p_os[0] - best_pt[0]) / dist;
        out_normal_os[1] = (p_os[1] - best_pt[1]) / dist;
        out_normal_os[2] = (p_os[2] - best_pt[2]) / dist;
    } else {
        out_normal_os[0] = planes[best_plane].n[0];
        out_normal_os[1] = planes[best_plane].n[1];
        out_normal_os[2] = planes[best_plane].n[2];
    }
    out_surface_os[0] = best_pt[0];
    out_surface_os[1] = best_pt[1];
    out_surface_os[2] = best_pt[2];
    *out_pen = thick - dist;
    return *out_pen > 0.0;
}

/* Collect ONLY terminal ledges overlapping sphere (center_os, query_radius),
 * descending past intermediate convex hulls so concave compound shapes (e.g.
 * voxel chunks and fractured islands) collide against their exact sub-boxes. */
static void mp_visit_terminal_ledges(const ivp_surman_t *sm,
                                       const double center_os[3],
                                       double query_radius,
                                       ivp_surman_ledge_fn visit, void *ctx)
{
    const ivp_compact_ledge_t *single = ivp_surman_get_single_convex(sm);
    if (single && ivp_ledge_is_terminal(single)) {
        visit(ctx, single);
        return;
    }

#if IVP_ENABLE_TERRAIN
    if (ivp_surman_is_mutable_tiles(sm)) {
        const double bmin_os[3] = {
            center_os[0] - query_radius,
            center_os[1] - query_radius,
            center_os[2] - query_radius
        };
        const double bmax_os[3] = {
            center_os[0] + query_radius,
            center_os[1] + query_radius,
            center_os[2] + query_radius
        };
        ivp_surman_mutable_tiles_collect_ledges_aabb_os(
            sm, bmin_os, bmax_os, visit, ctx);
        return;
    }
#endif

    const ivp_compact_ledgetree_node_t *root = ivp_surman_get_ledgetree_root(sm);
    if (!root) {
        ivp_surman_get_all_terminal_ledges(sm, visit, ctx);
        return;
    }

    const ivp_compact_ledgetree_node_t *stack[128];
    uint32_t sp = 0u;
    stack[sp++] = root;
    const float work = (float)(1.0 / 250.0);

    while (sp > 0u) {
        const ivp_compact_ledgetree_node_t *node = stack[--sp];
        const double dx = (double)node->center[0] - center_os[0];
        const double dy = (double)node->center[1] - center_os[1];
        const double dz = (double)node->center[2] - center_os[2];
        const double rsum = query_radius + (double)node->radius;
        if (dx * dx + dy * dy + dz * dz > rsum * rsum) continue;
        const double w2 = (double)(work * (float)node->radius);
        if (fabs(dx) >= (double)node->box_sizes[0] * w2 + query_radius ||
            fabs(dy) >= (double)node->box_sizes[1] * w2 + query_radius ||
            fabs(dz) >= (double)node->box_sizes[2] * w2 + query_radius) {
            continue;
        }
        if (ivp_ledgetree_is_terminal(node)) {
            const ivp_compact_ledge_t *ledge = ivp_ledgetree_get_compact_ledge(node);
            if (ledge) visit(ctx, ledge);
        } else {
            const ivp_compact_ledgetree_node_t *left = ivp_ledgetree_left_son(node);
            const ivp_compact_ledgetree_node_t *right = ivp_ledgetree_right_son(node);
            if (right && sp < 128u) stack[sp++] = right;
            if (left && sp < 128u) stack[sp++] = left;
        }
    }
}

/* ── Collecting the rigid contacts of a PSI ─────────────────────────────── */

static void mp_set_add_contact(mp_rigid_set_t *set, mp_shadow_rigid_t *a, mp_shadow_rigid_t *b,
                               const double point_ws[3], const double into_a[3],
                               double friction, double gap)
{
    const double len = sqrt(mp_dot3(into_a, into_a));
    if (!(len >= 0.5) || set->contact_count >= MP_BUS_MAX_RIGID_CONTACTS) return;
    double axis[3][3];
    for (int k = 0; k < 3; ++k) axis[0][k] = into_a[k] / len;
    const double other[3] = { fabs(axis[0][0]) < 0.6 ? 1.0 : 0.0, fabs(axis[0][0]) < 0.6 ? 0.0 : 1.0, 0.0 };
    mp_cross3(axis[0], other, axis[1]);
    const double t_len = sqrt(mp_dot3(axis[1], axis[1]));
    for (int k = 0; k < 3; ++k) axis[1][k] /= t_len;
    mp_cross3(axis[0], axis[1], axis[2]);

    mp_rigid_contact_t *c = &set->contacts[set->contact_count];
    memset(c, 0, sizeof(*c));
    c->body[0] = a;
    c->body[1] = b;
    c->friction = fmax(0.0, friction);
    c->start_gap = c->gap = fmax(0.0, gap);
    memcpy(c->point_ws, point_ws, sizeof(c->point_ws));
    for (int row = 0; row < 3; ++row) {
        c->row[row][0] = mp_shadow_free_response(a, point_ws, axis[row]);
        double w = mp_twist_dot(&c->row[row][0], &c->row[row][0]);
        if (b) {
            const double back[3] = { -axis[row][0], -axis[row][1], -axis[row][2] };
            c->row[row][1] = mp_shadow_free_response(b, point_ws, back);
            w += mp_twist_dot(&c->row[row][1], &c->row[row][1]);
        }
        if (!(w > 1.0e-12)) return;
        c->inv_w[row] = 1.0 / w;
    }
    set->contact_count++;
    a->contact_count++;
    if (b) b->contact_count++;
}

typedef struct mp_near_vertex {
    double point_ws[3]; /* on the other body */
    double into_a[3];
    double distance;
} mp_near_vertex_t;

typedef struct mp_near_search {
    const ivp_object_t *target;
    double              vertex_rot[9], vertex_pos[3];
    double              target_rot[9], target_pos[3];
    double              plane_ws[3], plane_point_ws[3];
    double              reach;     /* between the bare surfaces */
    double              sign;      /* of the normal from the target, to point into a */
    double              point_os[3];
    double              best;
    double              best_surface_os[3], best_normal_os[3];
    mp_near_vertex_t    found[MP_BUS_MAX_CANDIDATES];
    uint32_t            count;
} mp_near_search_t;

static void mp_near_measure(void *opaque, const ivp_compact_ledge_t *ledge)
{
    mp_near_search_t *ns = opaque;
    mp_convex_plane_t planes[MP_BUS_INLINE_LEDGE_FACES];
    /* A rounder ledge has contacts enough by itself. */
    if (!ledge || ivp_ledge_get_n_triangles(ledge) > (int)MP_BUS_INLINE_LEDGE_FACES) return;
    double lmin[3], lmax[3], n[3], surface[3], depth;
    const uint32_t count = mp_extract_ledge_planes(ledge, planes, MP_BUS_INLINE_LEDGE_FACES, lmin, lmax);
    if (count < 4u || !mp_point_vs_convex_ledge(ledge, planes, count, ns->point_os, ns->reach, n, surface, &depth)) return;
    if (ns->reach - depth >= ns->best) return;
    ns->best = ns->reach - depth;
    memcpy(ns->best_surface_os, surface, sizeof(surface));
    memcpy(ns->best_normal_os, n, sizeof(n));
}

static void mp_near_vertices(void *opaque, const ivp_compact_ledge_t *ledge)
{
    mp_near_search_t *ns = opaque;
    if (!ledge) return;
    const int n_tris = ivp_ledge_get_n_triangles(ledge);
    const ivp_compact_triangle_t *tris = ivp_ledge_get_first_triangle(ledge);
    const ivp_compact_poly_point_t *pts = ivp_ledge_get_point_array(ledge);
    for (int e = 0; e < 3 * n_tris && ns->count < MP_BUS_MAX_CANDIDATES; ++e) {
        const ivp_compact_poly_point_t *v = &pts[ivp_edge_get_start_point_index(ivp_tri_get_edge(&tris[e / 3], e % 3))];
        const double v_os[3] = { (double)v->k[0], (double)v->k[1], (double)v->k[2] };
        double v_ws[3], off[3];
        mp_os_to_ws(ns->vertex_rot, ns->vertex_pos, v_os, v_ws);
        for (int k = 0; k < 3; ++k) off[k] = v_ws[k] - ns->plane_point_ws[k];
        if (fabs(mp_dot3(off, ns->plane_ws)) > ns->reach) continue;
        mp_ws_to_os(ns->target_rot, ns->target_pos, v_ws, ns->point_os);
        ns->best = DBL_MAX;
        mp_visit_terminal_ledges(ns->target->surman, ns->point_os, ns->reach, mp_near_measure, ns);
        if (ns->best == DBL_MAX) continue;
        mp_near_vertex_t *near_v = &ns->found[ns->count];
        mp_os_to_ws(ns->target_rot, ns->target_pos, ns->best_surface_os, near_v->point_ws);
        mp_mat3_mul_vec(ns->target_rot, ns->best_normal_os, near_v->into_a);
        for (int k = 0; k < 3; ++k) near_v->into_a[k] *= ns->sign;
        near_v->distance = ns->best;
        bool known = false;
        for (uint32_t i = 0u; i < ns->count && !known; ++i) {
            for (int k = 0; k < 3; ++k) off[k] = ns->found[i].point_ws[k] - near_v->point_ws[k];
            known = mp_dot3(off, off) < 1.0e-8;
        }
        if (!known) ns->count++;
    }
}

/* The engine keeps few contacts of a pair: two opposite corners do for a box
 * at rest. Under a heavy load it would tip about their diagonal at once, so
 * add the vertices that are about to touch, the most distant ones first. */
static void mp_set_add_near_vertices(mp_rigid_set_t *set, mp_shadow_rigid_t *a, mp_shadow_rigid_t *b,
                                     const ivp_object_t *obj_a, const ivp_object_t *obj_b,
                                     uint32_t first_contact, double hover)
{
    if (obj_a->type != IVP_OBJECT_POLYGON || obj_b->type != IVP_OBJECT_POLYGON ||
        !obj_a->surman || !obj_b->surman || first_contact >= set->contact_count) return;
    const mp_rigid_contact_t *known = &set->contacts[first_contact];
    const double friction = known->friction;
    const double skin = (double)obj_a->extra_radius + (double)obj_b->extra_radius + fmax(0.0, hover);
    mp_near_search_t ns;
    ns.count = 0u;
    ns.reach = skin + MP_BUS_CONTACT_MARGIN;
    memcpy(ns.plane_point_ws, known->point_ws, sizeof(ns.plane_point_ws));
    /* row 0 is the normal, scaled by the root of the inverse mass */
    for (int k = 0; k < 3; ++k) ns.plane_ws[k] = known->row[0][0].k[k] / a->sqrt_inv[k];
    for (int side = 0; side < 2; ++side) {
        const ivp_object_t *from = side ? obj_b : obj_a;
        ns.target = side ? obj_a : obj_b;
        ns.sign = side ? -1.0 : 1.0;
        mp_object_transform(from, side ? b : a, false, ns.vertex_rot, ns.vertex_pos);
        mp_object_transform(ns.target, side ? a : b, false, ns.target_rot, ns.target_pos);
        const ivp_core_t *core = ns.target->physical_core;
        const double center_ws[3] = {
            (double)core->m_world_f_core_last_psi.pos.k[0],
            (double)core->m_world_f_core_last_psi.pos.k[1],
            (double)core->m_world_f_core_last_psi.pos.k[2]
        };
        double center_os[3];
        mp_ws_to_os(ns.vertex_rot, ns.vertex_pos, center_ws, center_os);
        mp_visit_terminal_ledges(from->surman, center_os, (double)core->upper_limit_radius + ns.reach,
                                 mp_near_vertices, &ns);
    }
    for (uint32_t added = 0u; added < MP_BUS_MAX_ADDED; ++added) {
        double most = 1.0e-4; /* 1 cm apart */
        const mp_near_vertex_t *pick = NULL;
        for (uint32_t i = 0u; i < ns.count; ++i) {
            double nearest = DBL_MAX;
            for (uint32_t c = first_contact; c < set->contact_count; ++c) {
                const mp_rigid_contact_t *other = &set->contacts[c];
                double off[3];
                for (int k = 0; k < 3; ++k) off[k] = ns.found[i].point_ws[k] - other->point_ws[k];
                /* The engine's points lie within the hover distance. */
                const double along = mp_dot3(off, ns.plane_ws);
                nearest = fmin(nearest, mp_dot3(off, off) - along * along);
            }
            if (nearest > most) {
                most = nearest;
                pick = &ns.found[i];
            }
        }
        if (!pick) break;
        const uint32_t before = set->contact_count;
        mp_set_add_contact(set, a, b, pick->point_ws, pick->into_a, friction, pick->distance - skin);
        if (set->contact_count == before) break;
    }
}

typedef struct mp_rigid_pair {
    const ivp_object_t *obj_a, *obj_b;
    mp_shadow_rigid_t  *b;
} mp_rigid_pair_t;

static bool mp_core_is_fixed(const ivp_core_t *core)
{
    return core->physical_unmoveable || core->pinned || core->temporarily_unmovable;
}

/* Collect the contacts of the bodies, and add the bodies that they rest on.
 * Returns the new number of proxies. */
static uint32_t mp_set_collect(mp_rigid_set_t *set, mp_shadow_rigid_t *proxies,
                               uint32_t count, uint32_t cap)
{
    for (uint32_t i = 0u; i < count; ++i) {
        mp_shadow_rigid_t *a = &proxies[i];
        a->set = set;
        ivp_fr_info_for_core_t *fi = a->movable ? ivp_core_moveable_core_has_friction_info(a->core) : NULL;
        const int n_cp = fi ? ivp_pvec_len(&fi->friction_springs) : 0;
        mp_rigid_pair_t pairs[MP_BUS_MAX_PAIRS];
        uint32_t pair_count = 0u;
        for (int k = 0; k < n_cp && pair_count < MP_BUS_MAX_PAIRS; ++k) {
            const ivp_contact_pt_t *cp = (const ivp_contact_pt_t *)ivp_pvec_at(&fi->friction_springs, k);
            if (!cp || cp->cp_status == IVP_CPBS_BROKEN) continue;
            const ivp_object_t *o0 = cp->synapse[0].l_obj;
            const ivp_object_t *o1 = cp->synapse[1].l_obj;
            if (!o0 || !o1 || o0->physical_core == o1->physical_core) continue;
            const bool first = o0->physical_core == a->core;
            if (!first && o1->physical_core != a->core) continue;
            mp_rigid_pair_t pair = { first ? o0 : o1, first ? o1 : o0, NULL };
            bool known = false;
            for (uint32_t p = 0u; p < pair_count && !known; ++p) {
                known = pairs[p].obj_a == pair.obj_a && pairs[p].obj_b == pair.obj_b;
            }
            if (known) continue;
            ivp_core_t *other = pair.obj_b->physical_core;
            if (!mp_core_is_fixed(other)) {
                pair.b = mp_find_proxy(proxies, count, other);
                if (!pair.b) {
                    if (count >= cap) continue;
                    pair.b = &proxies[count++];
                    mp_shadow_init_from_core(pair.b, other);
                }
                /* Each of the two bodies lists it. */
                if (pair.b < a) continue;
            }
            pairs[pair_count++] = pair;
        }
        for (uint32_t p = 0u; p < pair_count; ++p) {
            const uint32_t first_contact = set->contact_count;
            double hover = DBL_MAX;
            for (int k = 0; k < n_cp; ++k) {
                const ivp_contact_pt_t *cp = (const ivp_contact_pt_t *)ivp_pvec_at(&fi->friction_springs, k);
                if (!cp || cp->cp_status == IVP_CPBS_BROKEN) continue;
                const bool first = cp->synapse[0].l_obj == pairs[p].obj_a;
                if (cp->synapse[first ? 0 : 1].l_obj != pairs[p].obj_a ||
                    cp->synapse[first ? 1 : 0].l_obj != pairs[p].obj_b) continue;
                /* surf_normal_ws points from obj0 to obj1 */
                double into_a[3], point_ws[3];
                for (int d = 0; d < 3; ++d) {
                    into_a[d] = (first ? -1.0 : 1.0) * (double)cp->surf_normal_ws.k[d];
                    point_ws[d] = (double)cp->last_contact_point_ws.k[d];
                }
                mp_set_add_contact(set, a, pairs[p].b, point_ws, into_a, (double)cp->real_friction_factor, 0.0);
                hover = fmin(hover, (double)ivp_cp_get_gap_length(cp));
            }
            mp_set_add_near_vertices(set, a, pairs[p].b, pairs[p].obj_a, pairs[p].obj_b, first_contact, hover);
        }
    }
    return count;
}

/* Let the contacts correct the speeds themselves, no new impulse. */
static void mp_set_settle(mp_rigid_set_t *set, double tolerance)
{
    double most = 0.0;
    for (uint32_t i = 0u; i < set->contact_count; ++i) {
        for (int b = 0; b < 2; ++b) {
            mp_shadow_rigid_t *p = set->contacts[i].body[b];
            if (!p) continue;
            most = fmax(most, mp_twist_dot(&p->twist, &p->twist));
            mp_set_touch(set, p, 1);
        }
    }
    mp_set_solve(set, tolerance * sqrt(most), MP_BUS_START_SWEEPS);
    for (uint32_t i = 0u; set->loaded && i < set->touched_count; ++i) set->touched[i]->loaded = true;
    mp_set_finish(set, 1.0);
}

/* The speeds hold the gravity of this PSI, which the contacts have yet to
 * take up. Note how hard they push for that: a body can be lifted only by
 * more, and friction can hold no more. */
static void mp_set_begin_psi(mp_rigid_set_t *set, int substeps, double inv_h)
{
    for (uint32_t i = 0u; i < set->contact_count; ++i) {
        set->contacts[i].free_speed = set->contacts[i].gap * inv_h;
    }
    mp_set_settle(set, 1.0e-6);
    for (uint32_t i = 0u; i < set->contact_count; ++i) {
        mp_rigid_contact_t *c = &set->contacts[i];
        for (int k = 0; k < 3; ++k) c->rest[k] = c->push[k] / (double)substeps;
    }
}

static void mp_set_begin_substep(mp_rigid_set_t *set, double inv_h)
{
    for (uint32_t i = 0u; i < set->contact_count; ++i) {
        mp_rigid_contact_t *c = &set->contacts[i];
        memcpy(c->push, c->rest, sizeof(c->push));
        c->free_speed = c->gap * inv_h;
    }
    if (set->loaded) mp_set_settle(set, 1.0e-3);
}

static void mp_set_end_substep(mp_rigid_set_t *set, double h)
{
    for (uint32_t i = 0u; i < set->contact_count; ++i) {
        mp_rigid_contact_t *c = &set->contacts[i];
        c->gap = fmax(0.0, c->gap + mp_contact_speed(c, 0) * h);
    }
}

/* The cores move at their final speed for the whole PSI: no gap may close by
 * more than its width in that time. */
static void mp_set_end_psi(mp_rigid_set_t *set, double dt_psi)
{
    if (!set->loaded) return;
    for (uint32_t i = 0u; i < set->contact_count; ++i) {
        mp_rigid_contact_t *c = &set->contacts[i];
        memset(c->push, 0, sizeof(c->push));
        c->free_speed = c->start_gap / dt_psi;
    }
    mp_set_settle(set, 1.0e-3);
}

typedef struct mp_ledge_contact {
    ivp_environment_t *env;
    ivp_softbody_inst_t *sb;
    const mp_contact_frame_t *frame;
    double *rot;
    double *pos;
} mp_ledge_contact_t;

/* The plane through which the way from `from` to `to` enters the convex grown by
 * `grow`, or -1 if it starts inside or passes by */
static int32_t mp_ledge_entry_plane(const mp_convex_plane_t *planes, uint32_t count,
                                    const double from[3], const double to[3], double grow)
{
    const double d[3] = { to[0] - from[0], to[1] - from[1], to[2] - from[2] };
    double t_enter = 0.0, t_exit = 1.0;
    int32_t enter = -1;
    for (uint32_t k = 0u; k < count; ++k) {
        const double num = (planes[k].d + grow) - mp_dot3(planes[k].n, from);
        const double den = mp_dot3(planes[k].n, d);
        if (fabs(den) < 1.0e-12) {
            if (num < 0.0) return -1;
        } else {
            const double t = num / den;
            if (den < 0.0) {
                if (t > t_enter) { t_enter = t; enter = (int32_t)k; }
            } else if (t < t_exit) {
                t_exit = t;
            }
            if (t_enter > t_exit) return -1;
        }
    }
    return t_enter < 1.0 && t_exit > t_enter ? enter : -1;
}

/* Push back to the plane where the point came in */
static bool mp_back_to_plane(const mp_convex_plane_t *plane, const double p_os[3], double thick,
                             double n_os[3], double surf_os[3], double *pen)
{
    *pen = (plane->d + thick) - mp_dot3(plane->n, p_os);
    if (*pen <= 0.0) return false;
    for (int k = 0; k < 3; ++k) {
        n_os[k] = plane->n[k];
        surf_os[k] = p_os[k] + (*pen - thick) * plane->n[k];
    }
    return true;
}

/* A point that came in through one side and is nearer to the opposite one now
 * would be pushed through the convex, and gain speed on the way. */
static void mp_keep_entry_side(const mp_convex_plane_t *planes, uint32_t count,
                               const double from[3], const double p_os[3], double thick,
                               double n_os[3], double surf_os[3], double *pen)
{
    const int32_t enter = mp_ledge_entry_plane(planes, count, from, p_os, 0.0);
    if (enter < 0 || mp_dot3(planes[enter].n, n_os) >= 0.0) return;
    (void)mp_back_to_plane(&planes[enter], p_os, thick, n_os, surf_os, pen);
}

static void mp_collide_ledge_planes(void *opaque, const ivp_compact_ledge_t *ledge,
                                    const mp_convex_plane_t *planes, uint32_t pcnt,
                                    const double lmin[3], const double lmax[3])
{
    mp_ledge_contact_t *contact = opaque;
    ivp_environment_t *env = contact->env;
    ivp_softbody_inst_t *sb = contact->sb;
    const mp_contact_frame_t *cf = contact->frame;
    ivp_object_t *obj = cf->rigid_obj;
    mp_shadow_rigid_t *proxy = cf->proxy;
    double *rot = contact->rot, *pos = contact->pos;
    const double thick = (double)sb->material.thickness + (double)obj->extra_radius;
    if (pcnt < 4u) return;

    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        const double p_ws[3] = {
            (double)sb->nodes.pos_x[i],
            (double)sb->nodes.pos_y[i],
            (double)sb->nodes.pos_z[i]
        };
        double p_os[3];
        mp_ws_to_os(rot, pos, p_ws, p_os);

        const double p_prev_ws[3] = {
            (double)sb->nodes.sub_prev_x[i],
            (double)sb->nodes.sub_prev_y[i],
            (double)sb->nodes.sub_prev_z[i]
        };
        double n_os[3], surf_os[3], p_prev_os[3], pen = 0.0;
        const bool near_box = p_os[0] >= lmin[0] - thick && p_os[0] <= lmax[0] + thick &&
                              p_os[1] >= lmin[1] - thick && p_os[1] <= lmax[1] + thick &&
                              p_os[2] >= lmin[2] - thick && p_os[2] <= lmax[2] + thick;
        bool hit = near_box && mp_point_vs_convex_ledge(ledge, planes, pcnt, p_os, thick,
                                                        n_os, surf_os, &pen);
        mp_ws_to_os(cf->prev_rot, cf->prev_pos, p_prev_ws, p_prev_os);
        if (hit) {
            mp_keep_entry_side(planes, pcnt, p_prev_os, p_os, thick, n_os, surf_os, &pen);
        } else {
            /* Cyrus-Beck swept check if the node moved far: it can have
             * passed through the whole ledge. */
            const double d_os[3] = {
                p_os[0] - p_prev_os[0], p_os[1] - p_prev_os[1], p_os[2] - p_prev_os[2]
            };
            if (mp_dot3(d_os, d_os) <= thick * thick) continue;
            int32_t enter = near_box ? -1 : mp_ledge_entry_plane(planes, pcnt, p_prev_os, p_os, thick);
            /* It can also have started within the thickness. */
            if (enter < 0) enter = mp_ledge_entry_plane(planes, pcnt, p_prev_os, p_os, 0.0);
            hit = enter >= 0 && mp_back_to_plane(&planes[enter], p_os, thick, n_os, surf_os, &pen);
        }
        if (hit) {
            double n_ws[3], surf_ws[3];
            mp_mat3_mul_vec(rot, n_os, n_ws);
            mp_os_to_ws(rot, pos, surf_os, surf_ws);
            mp_resolve_node_contact(env, sb, i, cf, surf_ws, n_ws, pen);
            if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
        }
    }

    /* For 2D cloth shells, also test cloth triangle centroids & edge midpoints
     * against the convex ledge so sharp rigid corners cannot poke between vertices. */
    if (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL && sb->active_tri_count > 0u) {
        /* 1/3 is written out: under /fp:strict MSVC does not fold an
         * inexact division in a static initializer. */
        static const double k_sample_bary[4][3] = {
            { 0.3333333333333333, 0.3333333333333333, 0.3333333333333333 },
            { 0.5,       0.5,       0.0       },
            { 0.0,       0.5,       0.5       },
            { 0.5,       0.0,       0.5       }
        };
        for (uint32_t ti = 0u; ti < sb->active_tri_count; ++ti) {
            if (!sb->tri_alive[ti]) continue;
            const uint32_t *tv = sb->tri_nodes + (size_t)ti * 3u;
            for (int si = 0; si < 4; ++si) {
                const double *b = k_sample_bary[si];
                const double sp_ws[3] = {
                    b[0] * (double)sb->nodes.pos_x[tv[0]] + b[1] * (double)sb->nodes.pos_x[tv[1]] + b[2] * (double)sb->nodes.pos_x[tv[2]],
                    b[0] * (double)sb->nodes.pos_y[tv[0]] + b[1] * (double)sb->nodes.pos_y[tv[1]] + b[2] * (double)sb->nodes.pos_y[tv[2]],
                    b[0] * (double)sb->nodes.pos_z[tv[0]] + b[1] * (double)sb->nodes.pos_z[tv[1]] + b[2] * (double)sb->nodes.pos_z[tv[2]]
                };
                double sp_os[3];
                mp_ws_to_os(rot, pos, sp_ws, sp_os);
                if (sp_os[0] < lmin[0] - thick || sp_os[0] > lmax[0] + thick ||
                    sp_os[1] < lmin[1] - thick || sp_os[1] > lmax[1] + thick ||
                    sp_os[2] < lmin[2] - thick || sp_os[2] > lmax[2] + thick) {
                    continue;
                }
                double n_os[3], surf_os[3], pen = 0.0;
                if (mp_point_vs_convex_ledge(ledge, planes, pcnt, sp_os, thick,
                                             n_os, surf_os, &pen)) {
                    const double prev_ws[3] = {
                        b[0] * (double)sb->nodes.sub_prev_x[tv[0]] + b[1] * (double)sb->nodes.sub_prev_x[tv[1]] + b[2] * (double)sb->nodes.sub_prev_x[tv[2]],
                        b[0] * (double)sb->nodes.sub_prev_y[tv[0]] + b[1] * (double)sb->nodes.sub_prev_y[tv[1]] + b[2] * (double)sb->nodes.sub_prev_y[tv[2]],
                        b[0] * (double)sb->nodes.sub_prev_z[tv[0]] + b[1] * (double)sb->nodes.sub_prev_z[tv[1]] + b[2] * (double)sb->nodes.sub_prev_z[tv[2]]
                    };
                    double prev_os[3];
                    mp_ws_to_os(cf->prev_rot, cf->prev_pos, prev_ws, prev_os);
                    mp_keep_entry_side(planes, pcnt, prev_os, sp_os, thick, n_os, surf_os, &pen);
                    double n_ws[3], surf_ws[3];
                    mp_mat3_mul_vec(rot, n_os, n_ws);
                    mp_os_to_ws(rot, pos, surf_os, surf_ws);
                    mp_resolve_tri_contact(env, sb, tv, b, cf, surf_ws, n_ws, pen);
                    if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
                }
            }
        }
    }
}

static void mp_collide_ledge(void *opaque, const ivp_compact_ledge_t *ledge)
{
    if (!ledge) return;
    mp_convex_plane_t inline_planes[MP_BUS_INLINE_LEDGE_FACES];
    mp_convex_plane_t *planes = inline_planes;
    uint32_t cap = MP_BUS_INLINE_LEDGE_FACES;
    const int n_tris = ivp_ledge_get_n_triangles(ledge);
    /* Leaving out faces would let nodes into the convex through them. The
     * default allocator may be used from a worker thread. */
    const ivp_allocator_t *alloc = ivp_default_allocator();
    if (n_tris > (int)MP_BUS_INLINE_LEDGE_FACES) {
        cap = (uint32_t)n_tris;
        planes = (mp_convex_plane_t *)ivp_alloc(alloc, (size_t)cap * sizeof(*planes));
        if (!planes) return;
    }
    double lmin[3], lmax[3];
    const uint32_t pcnt = mp_extract_ledge_planes(ledge, planes, cap, lmin, lmax);
    mp_collide_ledge_planes(opaque, ledge, planes, pcnt, lmin, lmax);
    if (planes != inline_planes) ivp_free(alloc, planes, (size_t)cap * sizeof(*planes));
}

/* Minimize over the segment endpoints, a possible face crossing, and
 * the closest point of each edge to the axis. For parallel lines the
 * endpoint tests or either end of the edge attain the minimum. */
static double mp_segment_triangle_distance_sq(
    const double p[3], const double q[3],
    const double a[3], const double b[3], const double c[3],
    double axis[3], double face[3], double bary[3])
{
    const double *v[] = {a, b, c};
    double d[3], ab[3], ac[3], ap[3], normal[3];
    for (int k = 0; k < 3; ++k) {
        d[k] = q[k] - p[k];
        ab[k] = b[k] - a[k];
        ac[k] = c[k] - a[k];
        ap[k] = a[k] - p[k];
    }
    /* Seed the closest pair with the first endpoint so the result is
     * defined even when the segment has zero length. */
    memcpy(axis, p, 3 * sizeof(double));
    ivp_soft_closest_pt_tri_d(p, a, b, c, bary, face);
    const double initial[3] = {p[0] - face[0], p[1] - face[1], p[2] - face[2]};
    double best = mp_dot3(initial, initial);
    double params[5] = {1.0};
    int count = 1;
    mp_cross3(ab, ac, normal);
    const double denom = mp_dot3(d, normal);
    if (denom != 0.0) {
        const double t = mp_dot3(ap, normal) / denom;
        if (t > 0.0 && t < 1.0) params[count++] = t;
    }
    const double dd = mp_dot3(d, d);
    for (int i = 0; dd > 0.0 && i < 3; ++i) {
        double edge[3], w[3], exd[3], wxd[3];
        for (int k = 0; k < 3; ++k) {
            edge[k] = v[(i + 1) % 3][k] - v[i][k];
            w[k] = v[i][k] - p[k];
        }
        mp_cross3(edge, d, exd);
        mp_cross3(w, d, wxd);
        const double ee = mp_dot3(exd, exd);
        const double u = ee > 0.0 ? fmin(1.0, fmax(0.0, -mp_dot3(wxd, exd) / ee)) : 0.0;
        const double t = (mp_dot3(w, d) + u * mp_dot3(edge, d)) / dd;
        if (t > 0.0 && t < 1.0) params[count++] = t;
    }
    for (int i = 0; i < count; ++i) {
        double x[3], y[3], weights[3], delta[3];
        for (int k = 0; k < 3; ++k) x[k] = p[k] + params[i] * d[k];
        ivp_soft_closest_pt_tri_d(x, a, b, c, weights, y);
        for (int k = 0; k < 3; ++k) delta[k] = x[k] - y[k];
        const double d2 = mp_dot3(delta, delta);
        if (d2 < best) {
            best = d2;
            memcpy(axis, x, sizeof(x));
            memcpy(face, y, sizeof(y));
            memcpy(bary, weights, sizeof(weights));
        }
    }
    return best;
}

/* The same for the exact capsule or rounded cylinder: the contact where the way
 * from `from` to `to` enters it, by conservative advancement. */
static bool mp_analytic_entry(ivp_analytic_primitive_t kind, double radius, double half_height,
                              double convex_radius, const double from[3], const double to[3],
                              double surf_os[3], double n_os[3])
{
    const double d[3] = { to[0] - from[0], to[1] - from[1], to[2] - from[2] };
    const double len = sqrt(mp_dot3(d, d));
    /* Crossing takes more than the radius. */
    if (len <= fmin(radius, kind == IVP_ANALYTIC_CAPSULE ? radius : half_height)) return false;
    double t = 0.0;
    for (int step = 0; step < 32; ++step) {
        const double p[3] = { from[0] + t * d[0], from[1] + t * d[1], from[2] + t * d[2] };
        double pen;
        /* Farther than it goes: no contact */
        if (!ivp_sq_analytic_point_contact_os(kind, radius, half_height, convex_radius, p, len,
                                              surf_os, n_os, &pen)) return false;
        const double gap = len - pen;
        if (gap <= 1.0e-3 * radius) return t > 0.0 || gap > 0.0;
        t += gap / len;
        if (t >= 1.0) return false;
    }
    return false;
}

static void mp_collide_soft_vs_polygon(ivp_environment_t *env,
                                       ivp_softbody_inst_t *sb,
                                       ivp_object_t *obj,
                                       mp_shadow_rigid_t *proxy,
                                       double inv_h)
{
    if (!obj->surman) return;
    double rot[9], pos[3], prev_rot[9], prev_pos[3];
    mp_object_transform(obj, proxy, false, rot, pos);
    mp_object_transform(obj, proxy, true, prev_rot, prev_pos);
    const mp_contact_frame_t cf = { obj, proxy, rot, pos, prev_rot, prev_pos, inv_h };

    /* Exact analytic Capsule / rounded-Cylinder narrowphase for softbody nodes */
    float ar_f = 0.0f, ahh_f = 0.0f, acr_f = 0.0f;
    const ivp_analytic_primitive_t akind = ivp_surman_get_analytic(obj->surman, &ar_f, &ahh_f, &acr_f);
    if (akind == IVP_ANALYTIC_CAPSULE || akind == IVP_ANALYTIC_CYLINDER) {
        const double extra_base = (akind == IVP_ANALYTIC_CAPSULE) ? (double)ar_f : (double)acr_f;
        const double extra_user = (double)obj->extra_radius > extra_base
                                      ? ((double)obj->extra_radius - extra_base)
                                      : 0.0;
        const double r_outer = (double)ar_f + extra_user;
        const double hh_outer = (double)ahh_f + (akind == IVP_ANALYTIC_CYLINDER ? extra_user : 0.0);
        const double cr_outer = (akind == IVP_ANALYTIC_CYLINDER) ? ((double)acr_f + extra_user) : 0.0;
        const double thick = (double)sb->material.thickness;

        /* 1. Softbody node vs analytic capsule / cylinder */
        for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
            const double p_ws[3] = {
                (double)sb->nodes.pos_x[i],
                (double)sb->nodes.pos_y[i],
                (double)sb->nodes.pos_z[i]
            };
            double p_os[3];
            mp_ws_to_os(rot, pos, p_ws, p_os);
            double n_os[3], surf_os[3], pen = 0.0;
            bool hit = ivp_sq_analytic_point_contact_os(akind, r_outer, hh_outer, cr_outer,
                                                        p_os, thick, surf_os, n_os, &pen);
            const double p_prev_ws[3] = {
                (double)sb->nodes.sub_prev_x[i],
                (double)sb->nodes.sub_prev_y[i],
                (double)sb->nodes.sub_prev_z[i]
            };
            double p_prev_os[3], entry_n[3], entry_surf[3];
            mp_ws_to_os(prev_rot, prev_pos, p_prev_ws, p_prev_os);
            if (mp_analytic_entry(akind, r_outer, hh_outer, cr_outer, p_prev_os, p_os, entry_surf, entry_n) &&
                (!hit || mp_dot3(entry_n, n_os) < 0.0)) {
                const double off[3] = { p_os[0] - entry_surf[0], p_os[1] - entry_surf[1], p_os[2] - entry_surf[2] };
                pen = thick - mp_dot3(off, entry_n);
                memcpy(n_os, entry_n, sizeof(n_os));
                memcpy(surf_os, entry_surf, sizeof(surf_os));
                hit = true;
            }
            if (hit && pen > 0.0) {
                double n_ws[3], surf_ws[3];
                mp_mat3_mul_vec(rot, n_os, n_ws);
                mp_os_to_ws(rot, pos, surf_os, surf_ws);
                mp_resolve_node_contact(env, sb, i, &cf, surf_ws, n_ws, pen);
                if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
            }
        }

        /* 2. Active softbody surface triangles vs analytic capsule / cylinder:
         *    prevents slender dynamic capsules (e.g. ragdoll limbs) and barrels from
         *    slipping through gaps between coarser softbody surface vertices. */
        if (sb->mesh->kind != IVP_SOFTBODY_COSSERAT_ROD && sb->active_tri_count > 0u) {
            const bool is_cloth = (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL);
            const bool is_tet_vol = (sb->mesh->kind == IVP_SOFTBODY_TET_VOLUME);
            const double radius_pad = r_outer + thick;
            const double rpad2 = radius_pad * radius_pad;
            const double cloth_motion = is_cloth ? mp_longest_motion(sb) : 0.0;
            /* A ring of triangles can jump over it where no node hits it. A
             * cylinder holds a capsule, which will do for that. */
            const double swept_hh = akind == IVP_ANALYTIC_CAPSULE ? hh_outer : fmax(0.0, hh_outer - r_outer);
            double axis_motion = 0.0;
            mp_swept_axis_t swept;
            swept.radius = r_outer;
            for (int i = 0; i < 2; ++i) {
                double d[3];
                for (int k = 0; k < 3; ++k) {
                    const double reach = (i ? swept_hh : -swept_hh);
                    swept.from[i][k] = prev_pos[k] + reach * prev_rot[3 * k + 1];
                    swept.to[i][k] = pos[k] + reach * rot[3 * k + 1];
                    d[k] = swept.to[i][k] - swept.from[i][k];
                }
                axis_motion = fmax(axis_motion, sqrt(mp_dot3(d, d)));
            }
            const bool may_cross = is_cloth && cloth_motion + axis_motion > r_outer;
            const double bound_pad = hh_outer + r_outer + thick + (may_cross ? cloth_motion + axis_motion : 0.0);

            for (uint32_t t = 0u; t < sb->active_tri_count; ++t) {
                if (is_cloth && !sb->tri_alive[t]) continue;
                const uint32_t *tv = sb->tri_nodes + (size_t)t * 3u;
                const double a[3] = { (double)sb->nodes.pos_x[tv[0]], (double)sb->nodes.pos_y[tv[0]], (double)sb->nodes.pos_z[tv[0]] };
                const double b[3] = { (double)sb->nodes.pos_x[tv[1]], (double)sb->nodes.pos_y[tv[1]], (double)sb->nodes.pos_z[tv[1]] };
                const double c[3] = { (double)sb->nodes.pos_x[tv[2]], (double)sb->nodes.pos_y[tv[2]], (double)sb->nodes.pos_z[tv[2]] };

                double mn_x = a[0] < b[0] ? a[0] : b[0]; if (c[0] < mn_x) mn_x = c[0];
                double mx_x = a[0] > b[0] ? a[0] : b[0]; if (c[0] > mx_x) mx_x = c[0];
                if (pos[0] < mn_x - bound_pad || pos[0] > mx_x + bound_pad) continue;
                double mn_y = a[1] < b[1] ? a[1] : b[1]; if (c[1] < mn_y) mn_y = c[1];
                double mx_y = a[1] > b[1] ? a[1] : b[1]; if (c[1] > mx_y) mx_y = c[1];
                if (pos[1] < mn_y - bound_pad || pos[1] > mx_y + bound_pad) continue;
                double mn_z = a[2] < b[2] ? a[2] : b[2]; if (c[2] < mn_z) mn_z = c[2];
                double mx_z = a[2] > b[2] ? a[2] : b[2]; if (c[2] > mx_z) mx_z = c[2];
                if (pos[2] < mn_z - bound_pad || pos[2] > mx_z + bound_pad) continue;

                const double ax_y[3] = { rot[1], rot[4], rot[7] };
                const double seg_a[3] = {
                    pos[0] - ax_y[0] * hh_outer,
                    pos[1] - ax_y[1] * hh_outer,
                    pos[2] - ax_y[2] * hh_outer
                };
                const double seg_b[3] = {
                    pos[0] + ax_y[0] * hh_outer,
                    pos[1] + ax_y[1] * hh_outer,
                    pos[2] + ax_y[2] * hh_outer
                };

                double best_seg[3], best_cl[3], best_bary[3];
                const double best_d2 = mp_segment_triangle_distance_sq(
                    seg_a, seg_b, a, b, c, best_seg, best_cl, best_bary);

                if (may_cross) {
                    double n[3], swept_bary[3], axis_end[3];
                    for (int i = 0; i < 2; ++i) {
                        for (int k = 0; k < 3; ++k) swept.to[i][k] = pos[k] + (i ? swept_hh : -swept_hh) * ax_y[k];
                    }
                    const double pen = mp_sweep_axis_vs_triangle(&swept, sb, tv, thick, n, swept_bary, axis_end);
                    const double to_cloth[3] = {
                        best_cl[0] - best_seg[0], best_cl[1] - best_seg[1], best_cl[2] - best_seg[2]
                    };
                    if (pen > 0.0 && (best_d2 >= rpad2 || mp_dot3(to_cloth, n) < 0.0)) {
                        const double contact[3] = {
                            axis_end[0] + n[0] * r_outer, axis_end[1] + n[1] * r_outer, axis_end[2] + n[2] * r_outer
                        };
                        mp_resolve_tri_contact(env, sb, tv, swept_bary, &cf, contact, n, pen);
                        if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
                        continue;
                    }
                }

                if (is_tet_vol) {
                    const double e1[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
                    const double e2[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
                    double out_n[3];
                    mp_cross3(e2, e1, out_n); /* outward normal for inward-CW tet faces */
                    const double ol = sqrt(mp_dot3(out_n, out_n));
                    if (ol < 1.0e-12) continue;
                    out_n[0] /= ol; out_n[1] /= ol; out_n[2] /= ol;
                    const double from_tri[3] = {
                        best_seg[0] - best_cl[0],
                        best_seg[1] - best_cl[1],
                        best_seg[2] - best_cl[2]
                    };
                    if (mp_dot3(from_tri, out_n) < -0.02 * radius_pad) {
                        continue;
                    }
                }

                if (akind == IVP_ANALYTIC_CAPSULE) {
                    if (best_d2 >= rpad2) continue;
                    const double dist = sqrt(best_d2);
                    double n[3];
                    if (dist > 1.0e-9) {
                        n[0] = (best_cl[0] - best_seg[0]) / dist;
                        n[1] = (best_cl[1] - best_seg[1]) / dist;
                        n[2] = (best_cl[2] - best_seg[2]) / dist;
                    } else {
                        const double e1[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
                        const double e2[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
                        mp_cross3(e1, e2, n);
                        const double nl = sqrt(mp_dot3(n, n));
                        if (nl > 1.0e-12) { n[0] /= nl; n[1] /= nl; n[2] /= nl; }
                        else { n[0] = 0.0; n[1] = 1.0; n[2] = 0.0; }
                    }
                    const double pen = radius_pad - dist;
                    const double contact[3] = {
                        best_seg[0] + n[0] * r_outer,
                        best_seg[1] + n[1] * r_outer,
                        best_seg[2] + n[2] * r_outer
                    };
                    mp_resolve_tri_contact(env, sb, tv, best_bary, &cf, contact, n, pen);
                    if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
                } else {
                    double cl_os[3], n_os[3], surf_os[3], pen = 0.0;
                    mp_ws_to_os(rot, pos, best_cl, cl_os);
                    if (ivp_sq_analytic_point_contact_os(akind, r_outer, hh_outer, cr_outer,
                                                         cl_os, thick, surf_os, n_os, &pen) &&
                        pen > 0.0) {
                        double n_ws[3], surf_ws[3];
                        mp_mat3_mul_vec(rot, n_os, n_ws);
                        mp_os_to_ws(rot, pos, surf_os, surf_ws);
                        mp_resolve_tri_contact(env, sb, tv, best_bary, &cf, surf_ws, n_ws, pen);
                        if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
                    }
                }
            }
        }
        return;
    }

    /* Query candidate terminal ledges via ledgetree */
    const double sb_center_ws[3] = {
        0.5 * ((double)sb->fat_aabb_min.k[0] + (double)sb->fat_aabb_max.k[0]),
        0.5 * ((double)sb->fat_aabb_min.k[1] + (double)sb->fat_aabb_max.k[1]),
        0.5 * ((double)sb->fat_aabb_min.k[2] + (double)sb->fat_aabb_max.k[2])
    };
    const double sb_he[3] = {
        0.5 * ((double)sb->fat_aabb_max.k[0] - (double)sb->fat_aabb_min.k[0]),
        0.5 * ((double)sb->fat_aabb_max.k[1] - (double)sb->fat_aabb_min.k[1]),
        0.5 * ((double)sb->fat_aabb_max.k[2] - (double)sb->fat_aabb_min.k[2])
    };
    const double query_radius = sqrt(mp_dot3(sb_he, sb_he)) + (double)sb->material.thickness + (double)obj->extra_radius + 0.05;
    double center_os[3];
    mp_ws_to_os(rot, pos, sb_center_ws, center_os);

    mp_ledge_contact_t contact = { env, sb, &cf, rot, pos };
    mp_visit_terminal_ledges(obj->surman, center_os, query_radius, mp_collide_ledge, &contact);
}

/* ── Bidirectional rigid-soft anchor solver ─────────────────────────────── */

static void mp_break_anchor(ivp_softbody_inst_t *sb, ivp_soft_anchor_t *anc,
                            const double point_ws[3], const double dir_ws[3], double force)
{
    const uint32_t ni = anc->node_index;
    anc->broken_pending = true;
    sb->nodes.inv_mass[ni] = sb->nodes.pinned_mask[ni] ? 0.0f : sb->nodes.rest_inv_mass[ni];
    sb->broken_anchor_count++;

    ivp_soft_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.kind = IVP_SOFT_EV_ANCHOR_BROKEN;
    ev.soft_handle.slot = sb->slot;
    ev.soft_handle.generation = sb->generation;
    ev.anchor_handle.slot = anc->slot;
    ev.anchor_handle.generation = anc->generation;
    ev.rigid_obj = anc->rigid_obj;
    ev.element_index = ni;
    ev.point_ws = ivp_vec3r((ivp_real_t)point_ws[0], (ivp_real_t)point_ws[1], (ivp_real_t)point_ws[2]);
    ev.normal_ws = ivp_vec3r((ivp_real_t)dir_ws[0], (ivp_real_t)dir_ws[1], (ivp_real_t)dir_ws[2]);
    ev.stress_or_force = (ivp_real_t)force;
    ivp_soft_record_local_event(sb, &ev);
}

/* A pinned node holds the body that is attached to it. The core moves at its final
 * speed for the whole PSI, whatever the substeps did to the position of its proxy:
 * look for the speed that brings the anchor point to the node at the end of the PSI. */
static void mp_hold_at_pinned_node(ivp_softbody_inst_t *sb, ivp_soft_anchor_t *anc,
                                   mp_shadow_rigid_t *proxy, const double point_ws[3],
                                   double dt_psi, double inv_h)
{
    const uint32_t ni = anc->node_index;
    const double node[3] = {
        (double)sb->nodes.pos_x[ni], (double)sb->nodes.pos_y[ni], (double)sb->nodes.pos_z[ni]
    };
    const double p_os[3] = {
        (double)anc->anchor_pos_os.k[0], (double)anc->anchor_pos_os.k[1], (double)anc->anchor_pos_os.k[2]
    };
    double rot[9], pos[3], start[3];
    mp_object_transform(anc->rigid_obj, NULL, false, rot, pos); /* the start of the PSI */
    mp_os_to_ws(rot, pos, p_os, start);

    const double soft = (double)anc->compliance / dt_psi;
    double miss[3];
    for (int k = 0; k < 3; ++k) {
        double axis[3] = { 0.0, 0.0, 0.0 };
        axis[k] = 1.0;
        const mp_scaled_twist_t unit = mp_shadow_free_response(proxy, point_ws, axis);
        miss[k] = node[k] - start[k] - mp_twist_dot(&unit, &proxy->twist) * dt_psi - soft * anc->hold_ws[k];
    }
    const double dist = sqrt(mp_dot3(miss, miss));
    if (!(dist > 1.0e-11)) return;
    const double dir[3] = { miss[0] / dist, miss[1] / dist, miss[2] / dist };
    const double w_most = mp_shadow_free_inv_mass(proxy, point_ws, dir) + soft / dt_psi;
    if (!(w_most > 1.0e-18)) return;
    double imp = dist / (w_most * dt_psi);
    const double w_sum = mp_shadow_try(proxy, point_ws, dir, imp) + soft / dt_psi;
    const double share = w_sum > w_most ? w_most / w_sum : 1.0;
    imp *= share;

    double hold[3];
    for (int k = 0; k < 3; ++k) hold[k] = anc->hold_ws[k] + imp * dir[k];
    const double force = sqrt(mp_dot3(hold, hold)) / dt_psi;
    if (anc->break_force > IVP_REAL(0.0) && force > (double)anc->break_force) {
        mp_shadow_accept(proxy, 0.0, inv_h, 1.0);
        mp_break_anchor(sb, anc, point_ws, dir, force);
        return;
    }
    memcpy(anc->hold_ws, hold, sizeof(hold));
    mp_shadow_accept(proxy, share, inv_h, 1.0);
}

static void mp_solve_anchors_for_softbody(ivp_soft_system_t *sys,
                                          ivp_softbody_inst_t *sb,
                                          mp_shadow_rigid_t *proxies,
                                          uint32_t proxy_count,
                                          double dt_psi,
                                          double inv_h,
                                          bool first_in_psi,
                                          bool reset_lambda)
{
    if (!sb->active_anchors || sb->active_anchor_count == 0u) return;
    const double inv_h2 = inv_h * inv_h;
    /* Iterate ONLY this softbody's disjoint active_anchors (sorted by create_seq).
     * Never scans foreign anchors -> zero cross-worker data race! */
    for (uint32_t k = 0u; k < sb->active_anchor_count; ++k) {
        ivp_soft_anchor_t *anc = &sys->anchors[sb->active_anchors[k]];
        if (anc->broken_pending) continue;
        if (reset_lambda) anc->lambda = 0.0f;
        if (first_in_psi) memset(anc->hold_ws, 0, sizeof(anc->hold_ws));

        const uint32_t ni = anc->node_index;
        if (ni >= sb->nodes.count) continue;

        double target_ws[3];
        mp_shadow_rigid_t *proxy = NULL;
        if (anc->rigid_obj) {
            proxy = mp_find_proxy(proxies, proxy_count, anc->rigid_obj->physical_core);
            double rot[9], pos[3];
            mp_object_transform(anc->rigid_obj, proxy, false, rot, pos);
            const double p_os[3] = {
                (double)anc->anchor_pos_os.k[0],
                (double)anc->anchor_pos_os.k[1],
                (double)anc->anchor_pos_os.k[2]
            };
            mp_os_to_ws(rot, pos, p_os, target_ws);
        } else {
            target_ws[0] = (double)anc->anchor_pos_os.k[0];
            target_ws[1] = (double)anc->anchor_pos_os.k[1];
            target_ws[2] = (double)anc->anchor_pos_os.k[2];
        }

        const bool two_way = sb->two_way_rigid && proxy && proxy->movable;
        if (sb->nodes.pinned_mask[ni]) {
            if (two_way) mp_hold_at_pinned_node(sb, anc, proxy, target_ws, dt_psi, inv_h);
            continue;
        }

        const double err[3] = {
            (double)sb->nodes.pos_x[ni] - target_ws[0],
            (double)sb->nodes.pos_y[ni] - target_ws[1],
            (double)sb->nodes.pos_z[ni] - target_ws[2]
        };
        const double dist = sqrt(mp_dot3(err, err));
        if (dist < 1.0e-11) continue;
        const double dir[3] = { err[0] / dist, err[1] / dist, err[2] / dist };

        /* inv_mass is 0 while the anchor holds the node. */
        const double w_soft = (double)sb->nodes.rest_inv_mass[ni];
        const double alpha_tilde = (double)anc->compliance * inv_h2;
        /* The anchor pulls the core towards the node, except where it gives
         * back tension of an earlier pass. */
        const double err_dl = -dist - alpha_tilde * (double)anc->lambda;
        double w_most = w_soft + alpha_tilde;
        if (!(w_most > 0.0) && two_way) w_most = mp_shadow_free_inv_mass(proxy, target_ws, dir);
        if (!(w_most > 1.0e-18) || err_dl == 0.0) continue;
        double dl = err_dl / w_most;
        double share = 0.0;
        if (two_way) {
            const double w_sum = w_soft + alpha_tilde +
                                 mp_shadow_try(proxy, target_ws, dir, -dl * inv_h);
            share = w_sum > w_most ? w_most / w_sum : 1.0;
            dl *= share;
        }
        anc->lambda = ivp_soft_canon_f32(anc->lambda + (float)dl);

        /* Break force evaluation: F = |lambda| / h^2.
         * Mark broken_pending locally; main-thread post_sim_units retires alive & anchor_count. */
        if (anc->break_force > IVP_REAL(0.0)) {
            const double force = fabs((double)anc->lambda) * inv_h2;
            if (force > (double)anc->break_force) {
                if (two_way) mp_shadow_accept(proxy, 0.0, inv_h, 1.0);
                mp_break_anchor(sb, anc, target_ws, dir, force);
                continue;
            }
        }

        if (w_soft > 0.0) {
            sb->nodes.pos_x[ni] = ivp_soft_canon_real(sb->nodes.pos_x[ni] + (ivp_real_t)(w_soft * dl * dir[0]));
            sb->nodes.pos_y[ni] = ivp_soft_canon_real(sb->nodes.pos_y[ni] + (ivp_real_t)(w_soft * dl * dir[1]));
            sb->nodes.pos_z[ni] = ivp_soft_canon_real(sb->nodes.pos_z[ni] + (ivp_real_t)(w_soft * dl * dir[2]));
        }
        if (two_way) mp_shadow_accept(proxy, share, inv_h, 1.0);
    }
}

/* ── Single interleaved K-substep solver (shared by coupled & free paths) ─ */

#if IVP_ENABLE_CHARACTER
typedef struct mp_bus_kcc_rigid_ctx {
    mp_shadow_rigid_t *proxies;
    uint32_t           proxy_count;
} mp_bus_kcc_rigid_ctx_t;

static void mp_bus_kcc_apply_rigid_impulse(void *opaque,
                                           ivp_object_t *obj,
                                           const double pt_ws[3],
                                           const double imp_ws[3])
{
    if (!obj || !obj->physical_core) return;
    ivp_core_t *core = obj->physical_core;
    if (core->physical_unmoveable || core->pinned) return;

    const mp_bus_kcc_rigid_ctx_t *ctx = (const mp_bus_kcc_rigid_ctx_t *)opaque;
    mp_shadow_rigid_t *pr = (ctx && ctx->proxies && ctx->proxy_count > 0u)
                                ? mp_find_proxy(ctx->proxies, ctx->proxy_count, core)
                                : NULL;
    if (pr && pr->movable) {
        /* Apply directly to shadow rigid proxy (committed synchronously to core->speed) */
        mp_shadow_push(pr, pt_ws, imp_ws);
        for (uint32_t i = 0u; i < pr->set->touched_count; ++i) pr->set->touched[i]->loaded = true;
        pr->set->loaded = true;
        mp_set_finish(pr->set, 1.0);
        return;
    }

    /* Fallback for a movable rigid body outside this island's proxy set:
     * wake and apply synchronously directly to core->speed / rot_speed (never speed_change). */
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

static double mp_bus_kcc_speed_along(void *opaque,
                                     const ivp_object_t *obj,
                                     const double pt_ws[3],
                                     const double dir_ws[3])
{
    const mp_bus_kcc_rigid_ctx_t *ctx = (const mp_bus_kcc_rigid_ctx_t *)opaque;
    const mp_shadow_rigid_t *pr = ctx->proxy_count > 0u
        ? mp_find_proxy(ctx->proxies, ctx->proxy_count, obj->physical_core) : NULL;
    if (!pr || !pr->movable) return ivp_char_core_speed_along(NULL, obj, pt_ws, dir_ws);
    const mp_scaled_twist_t unit = mp_shadow_free_response(pr, pt_ws, dir_ws);
    return mp_twist_dot(&unit, &pr->twist);
}
#endif

static int mp_substep_count(ivp_softbody_inst_t *const *sbs, uint32_t sb_count)
{
    int substeps = 1;
    for (uint32_t i = 0u; i < sb_count; ++i) {
        if (sbs[i]->substeps_per_psi > substeps) substeps = sbs[i]->substeps_per_psi;
    }
    return substeps < IVP_SOFT_MAX_SUBSTEPS ? substeps : IVP_SOFT_MAX_SUBSTEPS;
}

static void mp_run_interleaved_substeps(ivp_soft_system_t *sys,
                                        ivp_softbody_inst_t **sbs,
                                        uint32_t sb_count,
                                        const uint32_t *char_slots,
                                        uint32_t char_count,
                                        mp_rigid_set_t *set,
                                        mp_shadow_rigid_t *proxies,
                                        uint32_t proxy_count,
                                        int substeps,
                                        double dt_psi,
                                        bool allow_inner_parallel)
{
#if !IVP_ENABLE_CHARACTER
    (void)char_slots;
    (void)char_count;
#endif
    if (sb_count == 0u || dt_psi <= 0.0) return;

    const double h_d = dt_psi / (double)substeps;
    const float h = (float)h_d;
    const double inv_h_d = 1.0 / h_d;
    const float inv_h = (float)inv_h_d;

    double grav_d[3] = { 0.0, 0.0, 0.0 };
    ivp_env_get_gravity_vec(sys->env, grav_d);
    const float gx = (float)grav_d[0];
    const float gy = (float)grav_d[1];
    const float gz = (float)grav_d[2];

    for (int s = 0; s < substeps; ++s) {
        /* 1. Advance shadow rigid proxies one substep h */
        if (set) mp_set_begin_substep(set, inv_h_d);
        for (uint32_t p = 0u; p < proxy_count; ++p) {
            mp_shadow_rigid_t *pr = &proxies[p];
            memcpy(pr->prev_pos, pr->pos, sizeof(pr->prev_pos));
            memcpy(pr->prev_rot, pr->rot, sizeof(pr->prev_rot));
            if (pr->movable) {
                pr->pos[0] += pr->vel[0] * h_d;
                pr->pos[1] += pr->vel[1] * h_d;
                pr->pos[2] += pr->vel[2] * h_d;
                mp_quat_integrate_body_omega(pr->quat, pr->omega_cs, h_d);
                mp_quat_to_mat3(pr->quat, pr->rot);
            }
        }

        /* 2. Predict softbody nodal positions + apply wind & gravity */
        for (uint32_t bi = 0u; bi < sb_count; ++bi) {
            ivp_softbody_inst_t *sb = sbs[bi];
            ivp_soft_collision_begin_substep(sb, sb_count == 1u, s == 0, substeps - s);
            ivp_soft_apply_wind_forces(sb, h);
            ivp_soft_rod_predict(sb, h);
            const uint32_t nc = sb->nodes.count;
            for (uint32_t i = 0u; i < nc; ++i) {
                sb->nodes.sub_prev_x[i] = sb->nodes.pos_x[i];
                sb->nodes.sub_prev_y[i] = sb->nodes.pos_y[i];
                sb->nodes.sub_prev_z[i] = sb->nodes.pos_z[i];
                if (sb->nodes.inv_mass[i] > 0.0f) {
                    const float vx = sb->nodes.vel_x[i] + gx * h;
                    const float vy = sb->nodes.vel_y[i] + gy * h;
                    const float vz = sb->nodes.vel_z[i] + gz * h;
                    sb->nodes.vel_x[i] = ivp_soft_canon_f32(vx);
                    sb->nodes.vel_y[i] = ivp_soft_canon_f32(vy);
                    sb->nodes.vel_z[i] = ivp_soft_canon_f32(vz);
                    sb->nodes.pos_x[i] = ivp_soft_canon_real(sb->nodes.pos_x[i] + (ivp_real_t)(vx * h));
                    sb->nodes.pos_y[i] = ivp_soft_canon_real(sb->nodes.pos_y[i] + (ivp_real_t)(vy * h));
                    sb->nodes.pos_z[i] = ivp_soft_canon_real(sb->nodes.pos_z[i] + (ivp_real_t)(vz * h));
                }
            }
        }

        /* 3. Solve internal continuum constraints (Neo-Hookean / Cloth / Cosserat) */
        for (uint32_t bi = 0u; bi < sb_count; ++bi) {
            ivp_soft_solve_internal_substep(sys, sbs[bi], h, allow_inner_parallel);
        }

        /* 4. Solve self-collisions & inter-softbody (Soft A vs Soft B) contacts */
        ivp_soft_solve_collisions(sbs, sb_count, false);

        /* 5. Interleaved bidirectional rigid-soft anchors & rigid-soft narrowphase */
        bool pushed = false;
        for (uint32_t bi = 0u; bi < sb_count; ++bi) {
            ivp_softbody_inst_t *sb = sbs[bi];
            mp_solve_anchors_for_softbody(sys, sb, proxies, proxy_count, dt_psi, inv_h_d, s == 0, true);

            for (uint32_t oi = 0u; oi < sb->overlap_count; ++oi) {
                ivp_object_t *obj = sb->overlap_objs[oi];
                if (!obj || !obj->physical_core) continue;
                mp_shadow_rigid_t *pr = mp_find_proxy(proxies, proxy_count, obj->physical_core);
                if (obj->type == IVP_OBJECT_BALL) {
                    mp_collide_soft_vs_ball(sys->env, sb, obj, pr, inv_h_d);
                } else if (obj->type == IVP_OBJECT_POLYGON) {
                    mp_collide_soft_vs_polygon(sys->env, sb, obj, pr, inv_h_d);
                }
            }
            /* Re-project anchors once after collisions to prevent anchor detachment */
            mp_solve_anchors_for_softbody(sys, sb, proxies, proxy_count, dt_psi, inv_h_d, false, false);
            pushed |= sb->overlap_count > 0u || sb->active_anchor_count > 0u;
        }
        if (pushed) ivp_soft_solve_collisions(sbs, sb_count, true);

        /* 6. Derive XPBD substep velocities (x - x_sub_prev) / h */
        for (uint32_t bi = 0u; bi < sb_count; ++bi) {
            ivp_softbody_inst_t *sb = sbs[bi];
            ivp_soft_rod_update_velocity(sb, inv_h);
            const uint32_t nc = sb->nodes.count;
            for (uint32_t i = 0u; i < nc; ++i) {
                if (sb->nodes.inv_mass[i] > 0.0f) {
                    sb->nodes.vel_x[i] = ivp_soft_canon_f32((float)(sb->nodes.pos_x[i] - sb->nodes.sub_prev_x[i]) * inv_h);
                    sb->nodes.vel_y[i] = ivp_soft_canon_f32((float)(sb->nodes.pos_y[i] - sb->nodes.sub_prev_y[i]) * inv_h);
                    sb->nodes.vel_z[i] = ivp_soft_canon_f32((float)(sb->nodes.pos_z[i] - sb->nodes.sub_prev_z[i]) * inv_h);
                } else {
                    sb->nodes.vel_x[i] = 0.0f;
                    sb->nodes.vel_y[i] = 0.0f;
                    sb->nodes.vel_z[i] = 0.0f;
                }
            }
        }

#if IVP_ENABLE_CHARACTER
        /* 7. Step coupled KCC characters in exact substep lockstep AFTER XPBD
         *    velocity derivation so KCC impulses (weight/push/recoil) drive
         *    substep s+1 directly and queries see live substep sb->nodes.pos! */
        if (char_slots && char_count > 0u) {
            mp_bus_kcc_rigid_ctx_t kcc_rctx = { proxies, proxy_count };
            const ivp_char_rigid_access_t rigid = {
                &kcc_rctx, mp_bus_kcc_apply_rigid_impulse, mp_bus_kcc_speed_along
            };
            for (uint32_t ci = 0u; ci < char_count; ++ci) {
                ivp_char_step_substep(sys->env, char_slots[ci], h_d, (s == 0), &rigid);
            }
        }
#endif
        if (set) mp_set_end_substep(set, h_d);
    }

    /* Post-substep fracture evaluation */
    for (uint32_t bi = 0u; bi < sb_count; ++bi) {
        ivp_soft_evaluate_fracture(sys, sbs[bi]);
        sbs[bi]->cached_interp_valid = false;
    }
}

/* ── Priority-460 ivp_sim_ctrl_t vtable callbacks ───────────────────────── */

static int mp_bus_get_priority(ivp_sim_ctrl_t *c)
{
    (void)c;
    return IVP_CP_STIFF_SPRINGS; /* 460 */
}

static ivp_pvec_t *mp_bus_get_associated_cores(ivp_sim_ctrl_t *c)
{
    ivp_mp_bus_ctrl_t *ctrl = (ivp_mp_bus_ctrl_t *)c;
    return &ctrl->controlled_cores;
}

static void mp_bus_core_deleted(ivp_sim_ctrl_t *c, ivp_core_t *core)
{
    ivp_mp_bus_ctrl_t *ctrl = (ivp_mp_bus_ctrl_t *)c;
    (void)ivp_pvec_remove_if_present(&ctrl->controlled_cores, core);
}

static void mp_bus_do_simulation(ivp_sim_ctrl_t *c, ivp_sim_es_t *es, ivp_pvec_t *core_list)
{
    ivp_mp_bus_ctrl_t *ctrl = (ivp_mp_bus_ctrl_t *)c;
    if (!ctrl || !ctrl->sys || ctrl->soft_count == 0u) return;
    /* Scratch memory of this PSI (ivp_mp_bus_ctrl_assign) */
    if (!ctrl->scratch_softs || !ctrl->scratch_proxies || !ctrl->scratch_set) return;
    ivp_soft_system_t *sys = ctrl->sys;

    /* Gather live softbodies belonging to this bus controller */
    ivp_softbody_inst_t **sbs = ctrl->scratch_softs;
    uint32_t sb_count = 0u;
    for (uint32_t i = 0u; i < ctrl->soft_count; ++i) {
        const uint32_t slot = ctrl->soft_slots[i];
        if (slot < sys->body_cap && sys->bodies[slot].alive) {
            ivp_softbody_inst_t *sb = &sys->bodies[slot];
            /* If the coupled rigid sim_unit is awake and running, wake the softbody too */
            sb->is_sleeping = false;
            sb->stepped_in_bus = true;
            sbs[sb_count++] = sb;
        }
    }
    if (sb_count == 0u) return;

    /* Build shadow proxies from the cores in this sim_unit */
    mp_shadow_rigid_t *proxies = ctrl->scratch_proxies;
    uint32_t proxy_count = 0u;
    const int n_cores = ivp_pvec_len(core_list);
    for (int i = 0; i < n_cores && proxy_count < ctrl->scratch_proxy_cap; ++i) {
        ivp_core_t *core = (ivp_core_t *)ivp_pvec_at(core_list, i);
        if (!core) continue;
        mp_shadow_init_from_core(&proxies[proxy_count++], core);
    }
    mp_rigid_set_t *set = ctrl->scratch_set;
    const int substeps = mp_substep_count(sbs, sb_count);
    set->contact_count = 0u;
    set->touched_count = 0u;
    set->loaded = false;
    proxy_count = mp_set_collect(set, proxies, proxy_count, ctrl->scratch_proxy_cap);
    mp_set_begin_psi(set, substeps, (double)substeps / es->delta_time);

    /* Run single interleaved K-substep loop (no nested task_pool dispatch!) */
    mp_run_interleaved_substeps(sys, sbs, sb_count,
#if IVP_ENABLE_CHARACTER
                                ctrl->char_slots, ctrl->char_count,
#else
                                NULL, 0u,
#endif
                                set, proxies, proxy_count, substeps,
                                es->delta_time, false);

    mp_set_end_psi(set, es->delta_time);

    /* Canonical binary32 velocity commit back to core->speed & core->rot_speed.
     * The contacts have taken up the gravity of a loaded core as well: the
     * rigid contact solver, which runs later, lets a body sink slowly where it
     * hovers too high, and would tip it under the load. */
    for (uint32_t i = 0u; i < proxy_count; ++i) {
        mp_shadow_rigid_t *pr = &proxies[i];
        if (!pr->movable || !pr->loaded) continue;
        ivp_vec3f_t sp = ivp_core_speed_f(pr->core);
        ivp_vec3f_t rot_sp = pr->core->rot_speed;
        for (int k = 0; k < 3; ++k) {
            sp.k[k] = ivp_soft_canon_f32((float)pr->vel[k]);
            rot_sp.k[k] = ivp_soft_canon_f32((float)pr->omega_cs[k]);
        }

        ivp_core_clip_velocity(pr->core, &sp, &rot_sp);
        ivp_core_set_speed_f(pr->core, &sp);
        pr->core->rot_speed = rot_sp;
    }
}

static const ivp_sim_ctrl_vt_t g_mp_bus_vt = {
    mp_bus_get_priority,
    mp_bus_do_simulation,
    mp_bus_get_associated_cores,
    mp_bus_core_deleted,
    NULL
};

bool ivp_mp_bus_ctrl_is_parallel_safe(const ivp_sim_ctrl_t *c)
{
    if (!c || c->vt != &g_mp_bus_vt) return false;
    const ivp_mp_bus_ctrl_t *ctrl = (const ivp_mp_bus_ctrl_t *)c;
    /* Fall back to serial main-thread dispatch if a user material_manager
     * callback is active or characters are coupled in this island (KCC queries
     * read the shared OV tree). */
    if (ctrl->sys && ctrl->sys->env && ctrl->sys->env->material_manager != NULL) {
        return false;
    }
#if IVP_ENABLE_CHARACTER
    if (ctrl->char_count > 0u) {
        return false;
    }
#endif
    return true;
}

/* ── Bus controller lifecycle & core assignment ─────────────────────────── */

ivp_mp_bus_ctrl_t *ivp_mp_bus_ctrl_create(ivp_soft_system_t *sys)
{
    ivp_mp_bus_ctrl_t *ctrl = (ivp_mp_bus_ctrl_t *)ivp_alloc(
        sys->allocator, sizeof(ivp_mp_bus_ctrl_t));
    if (!ctrl) return NULL;
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->base.vt = &g_mp_bus_vt;
    /* High-bit sequence: updated deterministically per island from group_seq */
    ctrl->base.registration_sequence = UINT64_C(1) << 63;
    ctrl->sys = sys;
    ivp_pvec_init_with_allocator(&ctrl->controlled_cores, sys->allocator);
    return ctrl;
}

void ivp_mp_bus_ctrl_drop_scratch(ivp_mp_bus_ctrl_t *ctrl)
{
    ctrl->scratch_softs = NULL;
    ctrl->scratch_proxies = NULL;
    ctrl->scratch_set = NULL;
    ctrl->scratch_proxy_cap = 0u;
}

void ivp_mp_bus_ctrl_detach(ivp_mp_bus_ctrl_t *ctrl, bool silently)
{
    if (!ctrl) return;
    if (ctrl->attached && ivp_pvec_len(&ctrl->controlled_cores) > 0) {
        ivp_ctrl_mgr_remove_controller_from_environment(
            ctrl->sys->env, &ctrl->base, silently);
    }
    ivp_pvec_remove_all(&ctrl->controlled_cores);
    ctrl->soft_count = 0u;
    ivp_mp_bus_ctrl_drop_scratch(ctrl);
#if IVP_ENABLE_CHARACTER
    ctrl->char_count = 0u;
#endif
    ctrl->attached = false;
    ctrl->in_use = false;
}

void ivp_mp_bus_ctrl_destroy(ivp_mp_bus_ctrl_t *ctrl)
{
    if (!ctrl) return;
    const ivp_allocator_t *alloc = ctrl->sys->allocator;
    ivp_mp_bus_ctrl_detach(ctrl, true);
    ivp_pvec_clear(&ctrl->controlled_cores);
    if (ctrl->soft_slots) {
        ivp_free(alloc, ctrl->soft_slots, (size_t)ctrl->soft_cap * sizeof(uint32_t));
    }
#if IVP_ENABLE_CHARACTER
    if (ctrl->char_slots) {
        ivp_free(alloc, ctrl->char_slots, (size_t)ctrl->char_cap * sizeof(uint32_t));
    }
#endif
    ivp_free(alloc, ctrl, sizeof(*ctrl));
}

bool ivp_mp_bus_ctrl_assign(ivp_mp_bus_ctrl_t *ctrl,
                            ivp_core_t *const *cores, uint32_t core_count,
                            const uint32_t *soft_slots, uint32_t soft_count,
                            const uint32_t *char_slots, uint32_t char_count,
                            uint64_t group_seq,
                            bool wake_cores)
{
#if !IVP_ENABLE_CHARACTER
    (void)char_slots;
    (void)char_count;
#endif
    if (!ctrl || core_count == 0u || soft_count == 0u) return false;
    ivp_soft_system_t *sys = ctrl->sys;
    /* The controller runs on worker threads and must not allocate there. */
    ivp_mp_bus_ctrl_drop_scratch(ctrl);
    ivp_softbody_inst_t **scratch_softs = (ivp_softbody_inst_t **)ivp_arena_alloc(
        &sys->soft_arena, (size_t)soft_count * sizeof(*scratch_softs));
    mp_shadow_rigid_t *scratch_proxies = (mp_shadow_rigid_t *)ivp_arena_alloc(
        &sys->soft_arena, (size_t)(core_count + MP_BUS_EXTRA_PROXIES) * sizeof(*scratch_proxies));
    mp_rigid_set_t *scratch_set = (mp_rigid_set_t *)ivp_arena_alloc(&sys->soft_arena, sizeof(*scratch_set));
    if (!scratch_softs || !scratch_proxies || !scratch_set) return false;
    /* Slot-history-independent deterministic sequence derived from min body create_seq */
    ctrl->base.registration_sequence = (UINT64_C(1) << 63) | (group_seq & ((UINT64_C(1) << 63) - 1u));

    if (soft_count > ctrl->soft_cap) {
        uint32_t new_cap = ctrl->soft_cap ? ctrl->soft_cap * 2u : 8u;
        while (new_cap < soft_count) new_cap *= 2u;
        uint32_t *arr = (uint32_t *)ivp_realloc(
            sys->allocator, ctrl->soft_slots,
            (size_t)ctrl->soft_cap * sizeof(uint32_t),
            (size_t)new_cap * sizeof(uint32_t));
        if (!arr) return false;
        ctrl->soft_slots = arr;
        ctrl->soft_cap = new_cap;
    }
    memcpy(ctrl->soft_slots, soft_slots, (size_t)soft_count * sizeof(uint32_t));
    ctrl->soft_count = soft_count;

#if IVP_ENABLE_CHARACTER
    if (char_count > ctrl->char_cap) {
        uint32_t new_cap = ctrl->char_cap ? ctrl->char_cap * 2u : 4u;
        while (new_cap < char_count) new_cap *= 2u;
        uint32_t *arr = (uint32_t *)ivp_realloc(
            sys->allocator, ctrl->char_slots,
            (size_t)ctrl->char_cap * sizeof(uint32_t),
            (size_t)new_cap * sizeof(uint32_t));
        if (!arr) return false;
        ctrl->char_slots = arr;
        ctrl->char_cap = new_cap;
    }
    if (char_count > 0u && char_slots) {
        memcpy(ctrl->char_slots, char_slots, (size_t)char_count * sizeof(uint32_t));
    }
    ctrl->char_count = char_count;
#endif
    ctrl->in_use = true;

    /* Check if the controlled core set is unchanged */
    bool same = ctrl->attached && (uint32_t)ivp_pvec_len(&ctrl->controlled_cores) == core_count;
    for (uint32_t i = 0u; same && i < core_count; ++i) {
        if (ivp_pvec_at(&ctrl->controlled_cores, (int)i) != cores[i]) same = false;
    }

    if (!same) {
        ivp_pvec_t prev_cores;
        ivp_pvec_init_with_allocator(&prev_cores, sys->allocator);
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
                ivp_ctrl_mgr_remove_controller_from_environment(sys->env, &ctrl->base, true);
                ctrl->attached = false;
            }
            ivp_pvec_clear(&prev_cores);
            return false;
        }

        bool ok;
        if (ctrl->attached) {
            ok = ivp_ctrl_mgr_replace_controller_cores(sys->env, &ctrl->base, &prev_cores);
        } else {
            ok = ivp_ctrl_mgr_announce_controller_to_environment(sys->env, &ctrl->base);
        }
        ivp_pvec_clear(&prev_cores);
        if (!ok) return false;
        ctrl->attached = true;
    }

    if (wake_cores && ivp_pvec_len(&ctrl->controlled_cores) > 0) {
        ivp_ctrl_mgr_ensure_controller_in_simulation(sys->env, &ctrl->base);
    }
    ctrl->scratch_softs = scratch_softs;
    ctrl->scratch_proxies = scratch_proxies;
    ctrl->scratch_set = scratch_set;
    ctrl->scratch_proxy_cap = core_count + MP_BUS_EXTRA_PROXIES;
    return true;
}

/* Free / static-only softbody island step (runs outside rigid sim_units, parallelizable
 * when no characters are coupled in the island) */
void ivp_mp_bus_solve_free_soft_group(ivp_soft_system_t *sys,
                                      ivp_softbody_inst_t **sbs,
                                      uint32_t sb_count,
                                      const uint32_t *char_slots,
                                      uint32_t char_count,
                                      double dt_psi,
                                      bool allow_inner_parallel)
{
    if (!sys || !sbs || sb_count == 0u) return;
    mp_run_interleaved_substeps(sys, sbs, sb_count, char_slots, char_count, NULL,
                                NULL, 0u, mp_substep_count(sbs, sb_count), dt_psi, allow_inner_parallel);
}
