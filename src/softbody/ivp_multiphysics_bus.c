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

#define MP_BUS_MAX_PROXIES        64u
#define MP_BUS_MAX_LEDGE_FACES    64u

/* ── Stack-resident shadow rigid proxy ──────────────────────────────────── */

typedef struct mp_support_plane {
    double point_ws[3];
    double normal_ws[3]; /* unit normal pointing INTO this rigid core */
} mp_support_plane_t;

typedef struct mp_shadow_rigid {
    ivp_core_t         *core;
    double              pos[3];        /* current substep core CoM ws     */
    double              prev_pos[3];   /* start of current substep ws     */
    double              rot[9];        /* 3x3 row-major world_f_core      */
    double              prev_rot[9];
    double              quat[4];       /* (x, y, z, w)                    */
    double              vel[3];        /* world space m/s                 */
    double              vel_init[3];
    double              omega_cs[3];   /* core space rad/s                */
    double              omega_init[3];
    double              inv_mass;
    double              inv_inertia[3];
    bool                movable;
    mp_support_plane_t  supports[IVP_SOFT_MAX_SUPPORT_NORMALS];
    uint32_t            support_count;
} mp_shadow_rigid_t;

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

static void mp_shadow_init_from_core(mp_shadow_rigid_t *p, ivp_core_t *core)
{
    memset(p, 0, sizeof(*p));
    p->core = core;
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
    p->vel[0] = (double)(float)core->speed.k[0];
    p->vel[1] = (double)(float)core->speed.k[1];
    p->vel[2] = (double)(float)core->speed.k[2];
    p->vel_init[0] = p->vel[0];
    p->vel_init[1] = p->vel[1];
    p->vel_init[2] = p->vel[2];

    p->omega_cs[0] = (double)core->rot_speed.k[0];
    p->omega_cs[1] = (double)core->rot_speed.k[1];
    p->omega_cs[2] = (double)core->rot_speed.k[2];
    p->omega_init[0] = p->omega_cs[0];
    p->omega_init[1] = p->omega_cs[1];
    p->omega_init[2] = p->omega_cs[2];

    if (core->physical_unmoveable || core->pinned || core->temporarily_unmovable) {
        p->movable = false;
        p->inv_mass = 0.0;
        p->inv_inertia[0] = 0.0;
        p->inv_inertia[1] = 0.0;
        p->inv_inertia[2] = 0.0;
    } else {
        p->movable = true;
        p->inv_mass = (double)core->inv_mass;
        p->inv_inertia[0] = (double)core->inv_rot_inertia.k[0];
        p->inv_inertia[1] = (double)core->inv_rot_inertia.k[1];
        p->inv_inertia[2] = (double)core->inv_rot_inertia.k[2];
    }

    /* Extract rigid ground/wall support normals from core_friction_info */
    if (p->movable) {
        ivp_fr_info_for_core_t *fi = ivp_core_moveable_core_has_friction_info(core);
        if (fi) {
            const int n_cp = ivp_pvec_len(&fi->friction_springs);
            for (int i = 0; i < n_cp && p->support_count < IVP_SOFT_MAX_SUPPORT_NORMALS; ++i) {
                const ivp_contact_pt_t *cp = (const ivp_contact_pt_t *)ivp_pvec_at(&fi->friction_springs, i);
                if (!cp || cp->cp_status == IVP_CPBS_BROKEN) continue;
                const ivp_object_t *o0 = cp->synapse[0].l_obj;
                const ivp_object_t *o1 = cp->synapse[1].l_obj;
                if (!o0 || !o1) continue;
                const ivp_core_t *c0 = o0->physical_core;
                const ivp_core_t *c1 = o1->physical_core;
                double sign = 0.0;
                const ivp_core_t *other = NULL;
                if (c0 == core) {
                    /* surf_normal_ws points from obj0 to obj1 => into obj0 is -n */
                    sign = -1.0;
                    other = c1;
                } else if (c1 == core) {
                    sign = 1.0;
                    other = c0;
                }
                if (!other || sign == 0.0) continue;
                /* Accept both static/pinned AND lower dynamic support contacts so stacked
                 * rigid bodies share unilateral support projection cleanly. */
                double nx = sign * (double)cp->surf_normal_ws.k[0];
                double ny = sign * (double)cp->surf_normal_ws.k[1];
                double nz = sign * (double)cp->surf_normal_ws.k[2];
                const double nlen = sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen < 0.5) continue;
                nx /= nlen; ny /= nlen; nz /= nlen;
                mp_support_plane_t *sp = &p->supports[p->support_count++];
                sp->point_ws[0] = (double)cp->last_contact_point_ws.k[0];
                sp->point_ws[1] = (double)cp->last_contact_point_ws.k[1];
                sp->point_ws[2] = (double)cp->last_contact_point_ws.k[2];
                sp->normal_ws[0] = nx;
                sp->normal_ws[1] = ny;
                sp->normal_ws[2] = nz;
            }
        }
    }
}

static inline double mp_shadow_generalized_inv_mass(const mp_shadow_rigid_t *p,
                                                    const double point_ws[3],
                                                    const double dir_ws[3])
{
    if (!p || !p->movable) return 0.0;
    const double r[3] = {
        point_ws[0] - p->pos[0],
        point_ws[1] - p->pos[1],
        point_ws[2] - p->pos[2]
    };
    double rxn[3], rxn_cs[3];
    mp_cross3(r, dir_ws, rxn);
    mp_mat3_tmul_vec(p->rot, rxn, rxn_cs);
    return p->inv_mass +
           rxn_cs[0] * rxn_cs[0] * p->inv_inertia[0] +
           rxn_cs[1] * rxn_cs[1] * p->inv_inertia[1] +
           rxn_cs[2] * rxn_cs[2] * p->inv_inertia[2];
}

static void mp_shadow_project_supports(mp_shadow_rigid_t *p)
{
    if (!p || !p->movable || p->support_count == 0u) return;
    for (uint32_t i = 0u; i < p->support_count; ++i) {
        const mp_support_plane_t *sp = &p->supports[i];
        const double r[3] = {
            sp->point_ws[0] - p->pos[0],
            sp->point_ws[1] - p->pos[1],
            sp->point_ws[2] - p->pos[2]
        };
        double omega_ws[3], v_rot[3];
        mp_mat3_mul_vec(p->rot, p->omega_cs, omega_ws);
        mp_cross3(omega_ws, r, v_rot);
        const double v_pt[3] = {
            p->vel[0] + v_rot[0],
            p->vel[1] + v_rot[1],
            p->vel[2] + v_rot[2]
        };
        const double vn = mp_dot3(v_pt, sp->normal_ws);
        if (vn < 0.0) {
            const double w_sup = mp_shadow_generalized_inv_mass(p, sp->point_ws, sp->normal_ws);
            if (w_sup > 1.0e-12) {
                const double j_mag = -vn / w_sup;
                const double j_ws[3] = {
                    j_mag * sp->normal_ws[0],
                    j_mag * sp->normal_ws[1],
                    j_mag * sp->normal_ws[2]
                };
                p->vel[0] += p->inv_mass * j_ws[0];
                p->vel[1] += p->inv_mass * j_ws[1];
                p->vel[2] += p->inv_mass * j_ws[2];
                double tau_ws[3], tau_cs[3];
                mp_cross3(r, j_ws, tau_ws);
                mp_mat3_tmul_vec(p->rot, tau_ws, tau_cs);
                p->omega_cs[0] += p->inv_inertia[0] * tau_cs[0];
                p->omega_cs[1] += p->inv_inertia[1] * tau_cs[1];
                p->omega_cs[2] += p->inv_inertia[2] * tau_cs[2];
            }
        }
    }
}

/* Apply a positional XPBD impulse (pos_imp_ws = delta_lambda * dir_ws, units kg*m)
 * symmetrically to shadow rigid pose and velocity over substep h. */
static void mp_shadow_apply_xpbd_impulse(mp_shadow_rigid_t *p,
                                         const double point_ws[3],
                                         const double pos_imp_ws[3],
                                         double inv_h)
{
    if (!p || !p->movable) return;
    const double r[3] = {
        point_ws[0] - p->pos[0],
        point_ws[1] - p->pos[1],
        point_ws[2] - p->pos[2]
    };
    double dx[3] = {
        p->inv_mass * pos_imp_ws[0],
        p->inv_mass * pos_imp_ws[1],
        p->inv_mass * pos_imp_ws[2]
    };
    /* Unilateral positional projection against active rigid supports BEFORE shifting pos */
    for (uint32_t i = 0u; i < p->support_count; ++i) {
        const double dn = mp_dot3(dx, p->supports[i].normal_ws);
        if (dn < 0.0) {
            dx[0] -= dn * p->supports[i].normal_ws[0];
            dx[1] -= dn * p->supports[i].normal_ws[1];
            dx[2] -= dn * p->supports[i].normal_ws[2];
        }
    }
    p->pos[0] += dx[0];
    p->pos[1] += dx[1];
    p->pos[2] += dx[2];
    p->vel[0] += dx[0] * inv_h;
    p->vel[1] += dx[1] * inv_h;
    p->vel[2] += dx[2] * inv_h;

    double tau_ws[3], tau_cs[3];
    mp_cross3(r, pos_imp_ws, tau_ws);
    mp_mat3_tmul_vec(p->rot, tau_ws, tau_cs);
    const double dtheta_cs[3] = {
        p->inv_inertia[0] * tau_cs[0],
        p->inv_inertia[1] * tau_cs[1],
        p->inv_inertia[2] * tau_cs[2]
    };
    p->omega_cs[0] += dtheta_cs[0] * inv_h;
    p->omega_cs[1] += dtheta_cs[1] * inv_h;
    p->omega_cs[2] += dtheta_cs[2] * inv_h;
    mp_quat_integrate_body_omega(p->quat, dtheta_cs, 1.0);
    mp_quat_to_mat3(p->quat, p->rot);

    mp_shadow_project_supports(p);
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
    const double w_rigid = two_way
                               ? mp_shadow_generalized_inv_mass(cf->proxy, contact_ws, normal_ws)
                               : 0.0;
    const double w_sum = w_soft + w_rigid;
    if (w_sum <= 1.0e-12) return;

    double c_os[3], c_prev_ws[3];
    mp_ws_to_os(cf->obj_rot, cf->obj_pos, contact_ws, c_os);
    mp_os_to_ws(cf->prev_rot, cf->prev_pos, c_os, c_prev_ws);
    const double rigid_dp[3] = {
        contact_ws[0] - c_prev_ws[0],
        contact_ws[1] - c_prev_ws[1],
        contact_ws[2] - c_prev_ws[2]
    };

    /* Preserve the surface solver's full XPBD projection and friction
     * multiplier. A rod node represents a centerline with a thickness
     * envelope. Correct its pre-existing overlap without turning that
     * correction into launch velocity on either side of the contact. */
    double pen_dyn = pen;
    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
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
        pen_dyn = fmin(pen, fmax(0.0, -rel_n_avg));
    }
    const double pen_static = pen - pen_dyn;
    const double pen_eff = pen_dyn + 0.25 * pen_static;
    const double dl_n = pen_eff / w_sum;

    for (int k = 0; k < n_verts; ++k) {
        if (ws[k] <= 0.0) continue;
        const uint32_t vk = verts[k];
        const double s = ws[k] * bary[k] * dl_n;
        sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] + (ivp_real_t)(s * normal_ws[0]));
        sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] + (ivp_real_t)(s * normal_ws[1]));
        sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] + (ivp_real_t)(s * normal_ws[2]));
        /* Use the same dynamic multiplier on both sides, including
         * barycentric contacts. Only the static part shifts history. */
        const double excess = ws[k] * bary[k] * (0.25 * pen_static / w_sum);
        if (excess > 0.0) {
            sb->nodes.sub_prev_x[vk] = ivp_soft_canon_real(sb->nodes.sub_prev_x[vk] + (ivp_real_t)(excess * normal_ws[0]));
            sb->nodes.sub_prev_y[vk] = ivp_soft_canon_real(sb->nodes.sub_prev_y[vk] + (ivp_real_t)(excess * normal_ws[1]));
            sb->nodes.sub_prev_z[vk] = ivp_soft_canon_real(sb->nodes.sub_prev_z[vk] + (ivp_real_t)(excess * normal_ws[2]));
        }
    }
    if (two_way) {
        const double imp_r[3] = {
            -dl_n * normal_ws[0],
            -dl_n * normal_ws[1],
            -dl_n * normal_ws[2]
        };
        /* Apply the full pose correction, but derive velocity and spin
         * only from the impulse that cancelled relative approach. */
        mp_shadow_apply_xpbd_impulse(cf->proxy, contact_ws, imp_r,
                                     cf->inv_h * (pen_dyn / pen_eff));
    }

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
    const double w_rigid_t = two_way
                                 ? mp_shadow_generalized_inv_mass(cf->proxy, contact_ws, t_dir)
                                 : 0.0;
    const double w_sum_t = w_soft + w_rigid_t;
    if (w_sum_t <= 1.0e-12) return;

    double dl_t = dt_len / w_sum_t;
    const double max_dl_t = mu * dl_n;
    if (dl_t > max_dl_t) dl_t = max_dl_t;

    for (int k = 0; k < n_verts; ++k) {
        if (ws[k] <= 0.0) continue;
        const uint32_t vk = verts[k];
        const double s = ws[k] * bary[k] * dl_t;
        sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] - (ivp_real_t)(s * t_dir[0]));
        sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] - (ivp_real_t)(s * t_dir[1]));
        sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] - (ivp_real_t)(s * t_dir[2]));
    }
    if (two_way) {
        const double imp_rt[3] = { dl_t * t_dir[0], dl_t * t_dir[1], dl_t * t_dir[2] };
        mp_shadow_apply_xpbd_impulse(cf->proxy, contact_ws, imp_rt, cf->inv_h);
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

        if (dist2 >= r2 && seg2 > 1.0e-12) {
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

        for (uint32_t t = 0u; t < sb->active_tri_count; ++t) {
            if (is_cloth && !sb->tri_alive[t]) continue;
            const uint32_t *tv = sb->tri_nodes + (size_t)t * 3u;
            const double a[3] = { (double)sb->nodes.pos_x[tv[0]], (double)sb->nodes.pos_y[tv[0]], (double)sb->nodes.pos_z[tv[0]] };
            const double b[3] = { (double)sb->nodes.pos_x[tv[1]], (double)sb->nodes.pos_y[tv[1]], (double)sb->nodes.pos_z[tv[1]] };
            const double c[3] = { (double)sb->nodes.pos_x[tv[2]], (double)sb->nodes.pos_y[tv[2]], (double)sb->nodes.pos_z[tv[2]] };

            /* Fast bounding sphere reject */
            const double pad = radius + (is_cloth ? sweep_len : 0.0);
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

typedef struct mp_ledge_contact {
    ivp_environment_t *env;
    ivp_softbody_inst_t *sb;
    const mp_contact_frame_t *frame;
    double *rot;
    double *pos;
} mp_ledge_contact_t;

static void mp_collide_ledge(void *opaque, const ivp_compact_ledge_t *ledge)
{
    if (!ledge) return;
    mp_ledge_contact_t *contact = opaque;
    ivp_environment_t *env = contact->env;
    ivp_softbody_inst_t *sb = contact->sb;
    const mp_contact_frame_t *cf = contact->frame;
    ivp_object_t *obj = cf->rigid_obj;
    mp_shadow_rigid_t *proxy = cf->proxy;
    double *rot = contact->rot, *pos = contact->pos;
    const double thick = (double)sb->material.thickness + (double)obj->extra_radius;
    mp_convex_plane_t planes[MP_BUS_MAX_LEDGE_FACES];
    double lmin[3], lmax[3];
    const uint32_t pcnt = mp_extract_ledge_planes(
        ledge, planes, MP_BUS_MAX_LEDGE_FACES, lmin, lmax);
    if (pcnt < 4u) return;

    for (uint32_t i = 0u; i < sb->nodes.count; ++i) {
        const double p_ws[3] = {
            (double)sb->nodes.pos_x[i],
            (double)sb->nodes.pos_y[i],
            (double)sb->nodes.pos_z[i]
        };
        double p_os[3];
        mp_ws_to_os(rot, pos, p_ws, p_os);

        if (p_os[0] < lmin[0] - thick || p_os[0] > lmax[0] + thick ||
            p_os[1] < lmin[1] - thick || p_os[1] > lmax[1] + thick ||
            p_os[2] < lmin[2] - thick || p_os[2] > lmax[2] + thick) {
            /* Optional Cyrus-Beck swept check if node moved far in OS */
            const double p_prev_ws[3] = {
                (double)sb->nodes.sub_prev_x[i],
                (double)sb->nodes.sub_prev_y[i],
                (double)sb->nodes.sub_prev_z[i]
            };
            double p_prev_os[3];
            mp_ws_to_os(cf->prev_rot, cf->prev_pos, p_prev_ws, p_prev_os);
            const double d_os[3] = {
                p_os[0] - p_prev_os[0], p_os[1] - p_prev_os[1], p_os[2] - p_prev_os[2]
            };
            if (mp_dot3(d_os, d_os) <= thick * thick) continue;

            double t_enter = 0.0, t_exit = 1.0;
            int32_t enter_plane = -1;
            bool clipped = false;
            for (uint32_t k = 0u; k < pcnt; ++k) {
                const double num = (planes[k].d + thick) - mp_dot3(planes[k].n, p_prev_os);
                const double den = mp_dot3(planes[k].n, d_os);
                if (fabs(den) < 1.0e-12) {
                    if (num < 0.0) { clipped = true; break; }
                } else {
                    const double t = num / den;
                    if (den < 0.0) {
                        if (t > t_enter) { t_enter = t; enter_plane = (int32_t)k; }
                    } else {
                        if (t < t_exit) t_exit = t;
                    }
                    if (t_enter > t_exit) { clipped = true; break; }
                }
            }
            if (clipped || enter_plane < 0 || t_enter <= 0.0 || t_enter >= 1.0 || t_exit <= t_enter) {
                continue;
            }
            /* Tunneling through convex ledge detected: project onto entry plane */
            const uint32_t ep = (uint32_t)enter_plane;
            const double pen = (planes[ep].d + thick) - mp_dot3(planes[ep].n, p_os);
            if (pen > 0.0) {
                double n_ws[3], surf_os[3], surf_ws[3];
                mp_mat3_mul_vec(rot, planes[ep].n, n_ws);
                for (int a = 0; a < 3; ++a) {
                    surf_os[a] = p_os[a] + (pen - thick) * planes[ep].n[a];
                }
                mp_os_to_ws(rot, pos, surf_os, surf_ws);
                mp_resolve_node_contact(env, sb, i, cf, surf_ws, n_ws, pen);
                if (proxy) mp_object_transform(obj, proxy, false, rot, pos);
            }
            continue;
        }

        double n_os[3], surf_os[3], pen = 0.0;
        if (mp_point_vs_convex_ledge(ledge, planes, pcnt, p_os, thick,
                                     n_os, surf_os, &pen)) {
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
            if (ivp_sq_analytic_point_contact_os(akind, r_outer, hh_outer, cr_outer,
                                                 p_os, thick, surf_os, n_os, &pen) &&
                pen > 0.0) {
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
            const double bound_pad = hh_outer + r_outer + thick;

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

static void mp_solve_anchors_for_softbody(ivp_soft_system_t *sys,
                                          ivp_softbody_inst_t *sb,
                                          mp_shadow_rigid_t *proxies,
                                          uint32_t proxy_count,
                                          double h,
                                          double inv_h,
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

        const double err[3] = {
            (double)sb->nodes.pos_x[ni] - target_ws[0],
            (double)sb->nodes.pos_y[ni] - target_ws[1],
            (double)sb->nodes.pos_z[ni] - target_ws[2]
        };
        const double dist = sqrt(mp_dot3(err, err));
        if (dist < 1.0e-11) continue;
        const double dir[3] = { err[0] / dist, err[1] / dist, err[2] / dist };

        const double w_soft = (double)sb->nodes.rest_inv_mass[ni];
        const bool two_way = sb->two_way_rigid && proxy && proxy->movable;
        const double w_rigid = two_way
                                   ? mp_shadow_generalized_inv_mass(proxy, target_ws, dir)
                                   : 0.0;
        const double alpha_tilde = (double)anc->compliance * inv_h2;
        const double denom = w_soft + w_rigid + alpha_tilde;
        if (denom <= 1.0e-18) continue;

        const double dl = (-dist - alpha_tilde * (double)anc->lambda) / denom;
        anc->lambda = ivp_soft_canon_f32(anc->lambda + (float)dl);

        /* Break force evaluation: F = |lambda| / h^2.
         * Mark broken_pending locally; main-thread post_sim_units retires alive & anchor_count. */
        if (anc->break_force > IVP_REAL(0.0)) {
            const double force = fabs((double)anc->lambda) * inv_h2;
            if (force > (double)anc->break_force) {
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
                ev.point_ws = ivp_vec3r((ivp_real_t)target_ws[0], (ivp_real_t)target_ws[1], (ivp_real_t)target_ws[2]);
                ev.normal_ws = ivp_vec3r((ivp_real_t)dir[0], (ivp_real_t)dir[1], (ivp_real_t)dir[2]);
                ev.stress_or_force = (ivp_real_t)force;
                ivp_soft_record_local_event(sb, &ev);
                continue;
            }
        }

        if (w_soft > 0.0) {
            sb->nodes.pos_x[ni] = ivp_soft_canon_real(sb->nodes.pos_x[ni] + (ivp_real_t)(w_soft * dl * dir[0]));
            sb->nodes.pos_y[ni] = ivp_soft_canon_real(sb->nodes.pos_y[ni] + (ivp_real_t)(w_soft * dl * dir[1]));
            sb->nodes.pos_z[ni] = ivp_soft_canon_real(sb->nodes.pos_z[ni] + (ivp_real_t)(w_soft * dl * dir[2]));
        }
        if (two_way) {
            const double imp_r[3] = { -dl * dir[0], -dl * dir[1], -dl * dir[2] };
            mp_shadow_apply_xpbd_impulse(proxy, target_ws, imp_r, inv_h);
        }
        (void)h;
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
        const double r[3] = {
            pt_ws[0] - pr->pos[0],
            pt_ws[1] - pr->pos[1],
            pt_ws[2] - pr->pos[2]
        };
        double tau_ws[3], tau_cs[3];
        mp_cross3(r, imp_ws, tau_ws);
        mp_mat3_tmul_vec(pr->rot, tau_ws, tau_cs);
        pr->vel[0] += imp_ws[0] * pr->inv_mass;
        pr->vel[1] += imp_ws[1] * pr->inv_mass;
        pr->vel[2] += imp_ws[2] * pr->inv_mass;
        pr->omega_cs[0] += tau_cs[0] * pr->inv_inertia[0];
        pr->omega_cs[1] += tau_cs[1] * pr->inv_inertia[1];
        pr->omega_cs[2] += tau_cs[2] * pr->inv_inertia[2];
        mp_shadow_project_supports(pr);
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
#endif

static void mp_run_interleaved_substeps(ivp_soft_system_t *sys,
                                        ivp_softbody_inst_t **sbs,
                                        uint32_t sb_count,
                                        const uint32_t *char_slots,
                                        uint32_t char_count,
                                        mp_shadow_rigid_t *proxies,
                                        uint32_t proxy_count,
                                        double dt_psi,
                                        bool allow_inner_parallel)
{
#if !IVP_ENABLE_CHARACTER
    (void)char_slots;
    (void)char_count;
#endif
    if (sb_count == 0u || dt_psi <= 0.0) return;

    int substeps = 1;
    for (uint32_t i = 0u; i < sb_count; ++i) {
        if (sbs[i]->substeps_per_psi > substeps) substeps = sbs[i]->substeps_per_psi;
    }
    if (substeps > IVP_SOFT_MAX_SUBSTEPS) substeps = IVP_SOFT_MAX_SUBSTEPS;

    const double h_d = dt_psi / (double)substeps;
    const float h = (float)h_d;
    const double inv_h_d = 1.0 / h_d;
    const float inv_h = (float)inv_h_d;

    double grav_d[3] = { 0.0, 0.0, 0.0 };
    ivp_env_get_gravity_vec(sys->env, grav_d);
    const float gx = (float)grav_d[0];
    const float gy = (float)grav_d[1];
    const float gz = (float)grav_d[2];

    /* Collect self-collision candidate pairs once per PSI using QBVH normal cones */
    ivp_soft_self_pair_t self_pairs[IVP_SOFT_MAX_SELF_PAIRS];
    uint32_t self_pair_starts[MP_BUS_MAX_PROXIES];
    uint32_t self_pair_counts[MP_BUS_MAX_PROXIES];
    uint32_t total_self_pairs = 0u;
    for (uint32_t i = 0u; i < sb_count && i < MP_BUS_MAX_PROXIES; ++i) {
        self_pair_starts[i] = total_self_pairs;
        if (sbs[i]->self_collision && total_self_pairs < IVP_SOFT_MAX_SELF_PAIRS) {
            uint32_t rem = IVP_SOFT_MAX_SELF_PAIRS - total_self_pairs;
            if (rem > 512u) rem = 512u;
            uint32_t cnt = ivp_dqbvh_collect_self_pairs(
                sbs[i], (float)sbs[i]->material.thickness * 2.0f,
                self_pairs + total_self_pairs, rem);
            self_pair_counts[i] = cnt;
            total_self_pairs += cnt;
        } else {
            self_pair_counts[i] = 0u;
        }
    }

    for (int s = 0; s < substeps; ++s) {
        /* 1. Advance shadow rigid proxies one substep h */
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
            ivp_soft_apply_wind_forces(sb, h);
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
        for (uint32_t bi = 0u; bi < sb_count && bi < MP_BUS_MAX_PROXIES; ++bi) {
            if (self_pair_counts[bi] > 0u) {
                ivp_soft_solve_self_collisions(sbs[bi],
                                               self_pairs + self_pair_starts[bi],
                                               self_pair_counts[bi], h);
            }
        }
        for (uint32_t bi = 0u; bi < sb_count; ++bi) {
            for (uint32_t bj = bi + 1u; bj < sb_count; ++bj) {
                ivp_soft_solve_pair_collision(sbs[bi], sbs[bj]);
            }
        }

        /* 5. Interleaved bidirectional rigid-soft anchors & rigid-soft narrowphase */
        for (uint32_t bi = 0u; bi < sb_count; ++bi) {
            ivp_softbody_inst_t *sb = sbs[bi];
            mp_solve_anchors_for_softbody(sys, sb, proxies, proxy_count, h_d, inv_h_d, true);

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
            mp_solve_anchors_for_softbody(sys, sb, proxies, proxy_count, h_d, inv_h_d, false);
        }

        /* 6. Derive XPBD substep velocities (x - x_sub_prev) / h */
        for (uint32_t bi = 0u; bi < sb_count; ++bi) {
            ivp_softbody_inst_t *sb = sbs[bi];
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
            for (uint32_t ci = 0u; ci < char_count; ++ci) {
                ivp_char_step_substep(sys->env, char_slots[ci], h_d, (s == 0),
                                      mp_bus_kcc_apply_rigid_impulse, &kcc_rctx);
            }
        }
#endif
    }

    /* Post-substep fracture evaluation */
    for (uint32_t bi = 0u; bi < sb_count; ++bi) {
        ivp_soft_evaluate_fracture(sbs[bi]);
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
    ivp_soft_system_t *sys = ctrl->sys;

    /* Gather live softbodies belonging to this bus controller */
    ivp_softbody_inst_t *sbs[MP_BUS_MAX_PROXIES];
    uint32_t sb_count = 0u;
    for (uint32_t i = 0u; i < ctrl->soft_count && sb_count < MP_BUS_MAX_PROXIES; ++i) {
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

    /* Build stack-resident shadow proxies from the cores in this sim_unit */
    mp_shadow_rigid_t proxies[MP_BUS_MAX_PROXIES];
    uint32_t proxy_count = 0u;
    const int n_cores = ivp_pvec_len(core_list);
    for (int i = 0; i < n_cores && proxy_count < MP_BUS_MAX_PROXIES; ++i) {
        ivp_core_t *core = (ivp_core_t *)ivp_pvec_at(core_list, i);
        if (!core) continue;
        mp_shadow_init_from_core(&proxies[proxy_count++], core);
    }

    /* Run single interleaved K-substep loop (no nested task_pool dispatch!) */
    mp_run_interleaved_substeps(sys, sbs, sb_count,
#if IVP_ENABLE_CHARACTER
                                ctrl->char_slots, ctrl->char_count,
#else
                                NULL, 0u,
#endif
                                proxies, proxy_count,
                                es->delta_time, false);

    /* Canonical binary32 velocity commit back to core->speed & core->rot_speed */
    for (uint32_t i = 0u; i < proxy_count; ++i) {
        mp_shadow_rigid_t *pr = &proxies[i];
        if (!pr->movable) continue;
        const double dvx = pr->vel[0] - pr->vel_init[0];
        const double dvy = pr->vel[1] - pr->vel_init[1];
        const double dvz = pr->vel[2] - pr->vel_init[2];
        const double dwx = pr->omega_cs[0] - pr->omega_init[0];
        const double dwy = pr->omega_cs[1] - pr->omega_init[1];
        const double dwz = pr->omega_cs[2] - pr->omega_init[2];
        if (dvx == 0.0 && dvy == 0.0 && dvz == 0.0 &&
            dwx == 0.0 && dwy == 0.0 && dwz == 0.0) {
            continue;
        }
        ivp_vec3f_t sp = ivp_core_speed_f(pr->core);
        sp.k[0] = ivp_soft_canon_f32((float)((double)sp.k[0] + dvx));
        sp.k[1] = ivp_soft_canon_f32((float)((double)sp.k[1] + dvy));
        sp.k[2] = ivp_soft_canon_f32((float)((double)sp.k[2] + dvz));

        ivp_vec3f_t rot_sp = pr->core->rot_speed;
        rot_sp.k[0] = ivp_soft_canon_f32((float)((double)rot_sp.k[0] + dwx));
        rot_sp.k[1] = ivp_soft_canon_f32((float)((double)rot_sp.k[1] + dwy));
        rot_sp.k[2] = ivp_soft_canon_f32((float)((double)rot_sp.k[2] + dwz));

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

void ivp_mp_bus_ctrl_detach(ivp_mp_bus_ctrl_t *ctrl, bool silently)
{
    if (!ctrl) return;
    if (ctrl->attached && ivp_pvec_len(&ctrl->controlled_cores) > 0) {
        ivp_ctrl_mgr_remove_controller_from_environment(
            ctrl->sys->env, &ctrl->base, silently);
    }
    ivp_pvec_remove_all(&ctrl->controlled_cores);
    ctrl->soft_count = 0u;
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
    mp_run_interleaved_substeps(sys, sbs, sb_count, char_slots, char_count,
                                NULL, 0u, dt_psi, allow_inner_parallel);
}
