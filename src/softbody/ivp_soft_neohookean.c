/* ivp_soft_neohookean.c -- Continuum constitutive solvers for ivp_softbody:
 *   1. Singularity-free Stable Neo-Hookean 3D tetrahedral FEM (2x2 coupled
 *      deviatoric + hydrostatic XPBD block with exact rest equilibrium for
 *      nu in [0.05, 0.5], Rayleigh strain-rate damping, inversion recovery,
 *      and 4-wide NEON/SSE2 graph-colored batching).
 *   2. 2D anisotropic cloth shell (in-plane stretch/area + dihedral bending +
 *      axis-agnostic aerodynamic wind).
 *   3. 1D quaternion Cosserat elastic rod (stretch-shear + Darboux bend-twist).
 *   4. Self-collision response, principal tensile stress tearing, and
 *      tear-safe cohesive embedded mesh updates.
 */
#include "softbody/ivp_soft_internal.h"
#include "base/ivp_task_pool.h"
#include "dynamics/ivp_env_pipeline.h"
#include "ivp/math/ivp_fast_math.h"

#include <math.h>
#include <string.h>

void ivp_soft_record_local_event(ivp_softbody_inst_t *sb,
                                 const ivp_soft_event_t *ev)
{
    if (!sb || !ev) return;
    if (sb->local_event_count < IVP_SOFT_LOCAL_EVENTS_CAP) {
        sb->local_events[sb->local_event_count++] = *ev;
    }
}

/* ── Closest proper rotation R in SO(3) (Irving-Teran-Fedkiw SVD) ──────── */
/* Invoked ONLY on the rare det(F) <= 0 inversion recovery branch. */
static void soft_closest_rotation_so3(const float f_col[9], float r_col[9])
{
    /* Symmetric 3x3 matrix C = F^T * F */
    float a[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            const float d = f_col[i * 3 + 0] * f_col[j * 3 + 0] +
                            f_col[i * 3 + 1] * f_col[j * 3 + 1] +
                            f_col[i * 3 + 2] * f_col[j * 3 + 2];
            a[i][j] = d;
            a[j][i] = d;
        }
    }
    /* Eigenvector columns v[col][row], initialized to I (det(V) == +1) */
    float v[3][3] = {
        { 1.0f, 0.0f, 0.0f },
        { 0.0f, 1.0f, 0.0f },
        { 0.0f, 0.0f, 1.0f }
    };

    static const int pairs[3][2] = { { 0, 1 }, { 0, 2 }, { 1, 2 } };
    for (int sweep = 0; sweep < 6; ++sweep) {
        for (int idx = 0; idx < 3; ++idx) {
            const int p = pairs[idx][0];
            const int q = pairs[idx][1];
            const float apq = a[p][q];
            if (fabsf(apq) <= 1.0e-10f) continue;
            const float tau = (a[q][q] - a[p][p]) / (2.0f * apq);
            const float t = tau >= 0.0f
                                ? (1.0f / (tau + sqrtf(1.0f + tau * tau)))
                                : (-1.0f / (-tau + sqrtf(1.0f + tau * tau)));
            const float c = 1.0f / sqrtf(1.0f + t * t);
            const float s = t * c;

            const float app = a[p][p];
            const float aqq = a[q][q];
            a[p][p] = c * c * app - 2.0f * s * c * apq + s * s * aqq;
            a[q][q] = s * s * app + 2.0f * s * c * apq + c * c * aqq;
            a[p][q] = 0.0f;
            a[q][p] = 0.0f;
            const int o = 3 - p - q;
            const float aop = a[o][p];
            const float aoq = a[o][q];
            a[o][p] = c * aop - s * aoq;
            a[p][o] = a[o][p];
            a[o][q] = s * aop + c * aoq;
            a[q][o] = a[o][q];

            for (int r = 0; r < 3; ++r) {
                const float vp = v[p][r];
                const float vq = v[q][r];
                v[p][r] = c * vp - s * vq;
                v[q][r] = s * vp + c * vq;
            }
        }
    }

    /* Sort columns of V by descending eigenvalue while preserving det(V) == +1 */
    float evals[3] = { a[0][0], a[1][1], a[2][2] };
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < 2; ++i) {
            if (evals[i] < evals[i + 1]) {
                const float tmp_e = evals[i];
                evals[i] = evals[i + 1];
                evals[i + 1] = tmp_e;
                for (int r = 0; r < 3; ++r) {
                    const float tmp_v = v[i][r];
                    v[i][r] = v[i + 1][r];
                    v[i + 1][r] = tmp_v;
                }
                for (int r = 0; r < 3; ++r) v[2][r] = -v[2][r];
            }
        }
    }

    /* B = F * V; orthonormalize first two columns into U with det(U) == +1 */
    float b0[3], b1[3];
    for (int r = 0; r < 3; ++r) {
        b0[r] = f_col[0 * 3 + r] * v[0][0] + f_col[1 * 3 + r] * v[0][1] + f_col[2 * 3 + r] * v[0][2];
        b1[r] = f_col[0 * 3 + r] * v[1][0] + f_col[1 * 3 + r] * v[1][1] + f_col[2 * 3 + r] * v[1][2];
    }

    float u0[3], u1[3], u2[3];
    const float l0 = sqrtf(b0[0] * b0[0] + b0[1] * b0[1] + b0[2] * b0[2]);
    if (l0 > 1.0e-7f) {
        const float inv = 1.0f / l0;
        u0[0] = b0[0] * inv; u0[1] = b0[1] * inv; u0[2] = b0[2] * inv;
    } else {
        u0[0] = 1.0f; u0[1] = 0.0f; u0[2] = 0.0f;
    }

    const float dot01 = b1[0] * u0[0] + b1[1] * u0[1] + b1[2] * u0[2];
    u1[0] = b1[0] - dot01 * u0[0];
    u1[1] = b1[1] - dot01 * u0[1];
    u1[2] = b1[2] - dot01 * u0[2];
    const float l1 = sqrtf(u1[0] * u1[0] + u1[1] * u1[1] + u1[2] * u1[2]);
    if (l1 > 1.0e-7f) {
        const float inv = 1.0f / l1;
        u1[0] *= inv; u1[1] *= inv; u1[2] *= inv;
    } else {
        /* Deterministic orthogonal fallback perpendicular to u0 */
        const float ax[3] = {
            fabsf(u0[0]) < 0.9f ? 1.0f : 0.0f,
            fabsf(u0[0]) < 0.9f ? 0.0f : 1.0f,
            0.0f
        };
        u1[0] = u0[1] * ax[2] - u0[2] * ax[1];
        u1[1] = u0[2] * ax[0] - u0[0] * ax[2];
        u1[2] = u0[0] * ax[1] - u0[1] * ax[0];
        const float il = 1.0f / sqrtf(u1[0] * u1[0] + u1[1] * u1[1] + u1[2] * u1[2] + 1.0e-18f);
        u1[0] *= il; u1[1] *= il; u1[2] *= il;
    }

    u2[0] = u0[1] * u1[2] - u0[2] * u1[1];
    u2[1] = u0[2] * u1[0] - u0[0] * u1[2];
    u2[2] = u0[0] * u1[1] - u0[1] * u1[0];

    /* R = U * V^T (col-major) */
    for (int col = 0; col < 3; ++col) {
        for (int row = 0; row < 3; ++row) {
            r_col[col * 3 + row] = u0[row] * v[0][col] +
                                   u1[row] * v[1][col] +
                                   u2[row] * v[2][col];
        }
    }
}

/* The two constraints |F| and det(F) carry curvature only along their
 * gradients and miss all of the shear stiffness 2 mu. A shear step therefore
 * grows with mu h^2 / m like an explicit one, and stiff or finely meshed
 * bodies gained energy: a cube of tets blows up once 2 |S| / alpha exceeds
 * 3.3 to 3.8, for any cell size, substep count, damping and nu. Beyond
 * SOFT_TET_SHEAR_LIMIT the step is held at the length it has there. As a
 * common factor on the inverse masses of the tet that keeps linear and
 * angular momentum and leaves every equilibrium where it was.
 *
 * Returns |S|, S = sum w_k q_k q_k^T, a bound for its largest eigenvalue;
 * q_k are the gradients of the shape functions. */
static float soft_tet_shear_bound(const float *q, const float ws[4])
{
    float s[3][3] = { { 0.0f } };
    float q0[3];
    for (int k = 0; k < 3; ++k) q0[k] = -(q[3 * k] + q[3 * k + 1] + q[3 * k + 2]);
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            s[i][j] = ws[0] * q0[i] * q0[j];
            for (int k = 0; k < 3; ++k) s[i][j] += ws[k + 1] * q[3 * i + k] * q[3 * j + k];
        }
    }
    return sqrtf(s[0][0] * s[0][0] + s[1][1] * s[1][1] + s[2][2] * s[2][2] +
                 2.0f * (s[0][1] * s[0][1] + s[0][2] * s[0][2] + s[1][2] * s[1][2]));
}

#define SOFT_TET_SHEAR_LIMIT 2.0f

/* Factor for the inverse masses of a tet with compliance alpha = 1/(mu V h^2) */
static inline float soft_tet_step_scale(const float *q, const float ws[4], float alpha)
{
    const float shear = 2.0f * soft_tet_shear_bound(q, ws);
    const float limit = SOFT_TET_SHEAR_LIMIT * alpha;
    return shear > limit ? limit / shear : 1.0f;
}

/* ── 3D Stable Neo-Hookean: scalar single-tet kernel ────────────────────── */

static inline void soft_solve_tet_scalar(ivp_softbody_inst_t *sb,
                                         uint32_t t,
                                         float mu,
                                         float eta,
                                         float damp_beta,
                                         float inv_h2)
{
    if (!sb->tet_alive[t]) return;

    const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
    const uint32_t v0 = tv[0], v1 = tv[1], v2 = tv[2], v3 = tv[3];
    const float w0 = sb->nodes.inv_mass[v0];
    const float w1 = sb->nodes.inv_mass[v1];
    const float w2 = sb->nodes.inv_mass[v2];
    const float w3 = sb->nodes.inv_mass[v3];
    if (w0 + w1 + w2 + w3 <= 0.0f) return;

    const ivp_real_t x0 = sb->nodes.pos_x[v0], y0 = sb->nodes.pos_y[v0], z0 = sb->nodes.pos_z[v0];
    const float d1x = (float)(sb->nodes.pos_x[v1] - x0);
    const float d1y = (float)(sb->nodes.pos_y[v1] - y0);
    const float d1z = (float)(sb->nodes.pos_z[v1] - z0);
    const float d2x = (float)(sb->nodes.pos_x[v2] - x0);
    const float d2y = (float)(sb->nodes.pos_y[v2] - y0);
    const float d2z = (float)(sb->nodes.pos_z[v2] - z0);
    const float d3x = (float)(sb->nodes.pos_x[v3] - x0);
    const float d3y = (float)(sb->nodes.pos_y[v3] - y0);
    const float d3z = (float)(sb->nodes.pos_z[v3] - z0);

    const float *q = sb->mesh->tet_dm_inv + (size_t)t * 9u;
    /* F = Ds * Dm^-1 (col-major: f0=col0, f1=col1, f2=col2) */
    const float f00 = d1x * q[0] + d2x * q[1] + d3x * q[2];
    const float f10 = d1y * q[0] + d2y * q[1] + d3y * q[2];
    const float f20 = d1z * q[0] + d2z * q[1] + d3z * q[2];

    const float f01 = d1x * q[3] + d2x * q[4] + d3x * q[5];
    const float f11 = d1y * q[3] + d2y * q[4] + d3y * q[5];
    const float f21 = d1z * q[3] + d2z * q[4] + d3z * q[5];

    const float f02 = d1x * q[6] + d2x * q[7] + d3x * q[8];
    const float f12 = d1y * q[6] + d2y * q[7] + d3y * q[8];
    const float f22 = d1z * q[6] + d2z * q[7] + d3z * q[8];

    /* Cofactor matrix cof(F) = [f1 x f2, f2 x f0, f0 x f1] */
    const float h00 = f11 * f22 - f21 * f12;
    const float h10 = f21 * f02 - f01 * f22;
    const float h20 = f01 * f12 - f11 * f02;

    const float h01 = f12 * f20 - f22 * f10;
    const float h11 = f22 * f00 - f02 * f20;
    const float h21 = f02 * f10 - f12 * f00;

    const float h02 = f10 * f21 - f20 * f11;
    const float h12 = f20 * f01 - f00 * f21;
    const float h22 = f00 * f11 - f10 * f01;

    const float det_f = f00 * h00 + f10 * h10 + f20 * h20;
    float ws[4] = { w0, w1, w2, w3 };
    const float vol = sb->mesh->tet_rest_vol[t];

    const float i2 = f00 * f00 + f10 * f10 + f20 * f20 +
                     f01 * f01 + f11 * f11 + f21 * f21 +
                     f02 * f02 + f12 * f12 + f22 * f22;
    const float c_d = sqrtf(i2 + 1.0e-12f);
    const float inv_cd = 1.0f / c_d;
    const float c_h = det_f - (1.0f + eta);

    /* Rare inversion/collapse recovery (det(F) <= 0):
     * 1. If the tet collapsed near F = 0 (c_d < 0.55), use exact SO(3) polar
     *    corotational XPBD to inflate cleanly out of the saddle point.
     * 2. Otherwise use the exact conservative decoupled hydrostatic constraint
     *    C_H = det(F) - (1 + eta) with full cof(F) (zero curl, exact outward
     *    face normals, critically damped). */
    if (det_f <= 0.0f) {
        if (c_d < 0.55f) {
            const float f_col[9] = { f00, f10, f20, f01, f11, f21, f02, f12, f22 };
            float r_col[9];
            if (c_d < 0.25f) {
                /* Near-point collapse: deterministic identity target inflates all tets coherently */
                r_col[0] = 1.0f; r_col[1] = 0.0f; r_col[2] = 0.0f;
                r_col[3] = 0.0f; r_col[4] = 1.0f; r_col[5] = 0.0f;
                r_col[6] = 0.0f; r_col[7] = 0.0f; r_col[8] = 1.0f;
            } else {
                soft_closest_rotation_so3(f_col, r_col);
            }
            float diff[9];
            float norm2 = 0.0f;
            for (int e = 0; e < 9; ++e) {
                diff[e] = f_col[e] - r_col[e];
                norm2 += diff[e] * diff[e];
            }
            const float c_r = sqrtf(norm2 + 1.0e-12f);
            const float inv_cr = 1.0f / c_r;
            float gr[4][3];
            for (int k = 0; k < 3; ++k) {
                const float qr0 = q[0 + k], qr1 = q[3 + k], qr2 = q[6 + k];
                gr[k + 1][0] = (diff[0] * qr0 + diff[3] * qr1 + diff[6] * qr2) * inv_cr;
                gr[k + 1][1] = (diff[1] * qr0 + diff[4] * qr1 + diff[7] * qr2) * inv_cr;
                gr[k + 1][2] = (diff[2] * qr0 + diff[5] * qr1 + diff[8] * qr2) * inv_cr;
            }
            gr[0][0] = -(gr[1][0] + gr[2][0] + gr[3][0]);
            gr[0][1] = -(gr[1][1] + gr[2][1] + gr[3][1]);
            gr[0][2] = -(gr[1][2] + gr[2][2] + gr[3][2]);
            float g_rr = 0.0f, damp_r = 0.0f;
            for (int k = 0; k < 4; ++k) {
                const uint32_t vk = tv[k];
                const float dx = (float)(sb->nodes.pos_x[vk] - sb->nodes.sub_prev_x[vk]);
                const float dy = (float)(sb->nodes.pos_y[vk] - sb->nodes.sub_prev_y[vk]);
                const float dz = (float)(sb->nodes.pos_z[vk] - sb->nodes.sub_prev_z[vk]);
                g_rr += ws[k] * (gr[k][0] * gr[k][0] + gr[k][1] * gr[k][1] + gr[k][2] * gr[k][2]);
                damp_r += gr[k][0] * dx + gr[k][1] * dy + gr[k][2] * dz;
            }
            const float eff_b = damp_beta > 0.5f ? damp_beta : 0.5f;
            const float denom = (1.0f + eff_b) * g_rr + inv_h2 / (mu * vol);
            if (denom > 1.0e-12f) {
                const float dl = (-c_r - eff_b * damp_r) / denom;
                for (int k = 0; k < 4; ++k) {
                    if (ws[k] <= 0.0f) continue;
                    const uint32_t vk = tv[k];
                    sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] + (ivp_real_t)(ws[k] * dl * gr[k][0]));
                    sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] + (ivp_real_t)(ws[k] * dl * gr[k][1]));
                    sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] + (ivp_real_t)(ws[k] * dl * gr[k][2]));
                }
            }
            return;
        }

        /* Exact conservative decoupled hydrostatic restoration (full cof(F)) */
        float gh_i[4][3];
        for (int k = 0; k < 3; ++k) {
            const float qr0 = q[0 + k], qr1 = q[3 + k], qr2 = q[6 + k];
            gh_i[k + 1][0] = h00 * qr0 + h01 * qr1 + h02 * qr2;
            gh_i[k + 1][1] = h10 * qr0 + h11 * qr1 + h12 * qr2;
            gh_i[k + 1][2] = h20 * qr0 + h21 * qr1 + h22 * qr2;
        }
        gh_i[0][0] = -(gh_i[1][0] + gh_i[2][0] + gh_i[3][0]);
        gh_i[0][1] = -(gh_i[1][1] + gh_i[2][1] + gh_i[3][1]);
        gh_i[0][2] = -(gh_i[1][2] + gh_i[2][2] + gh_i[3][2]);

        float g_hh_i = 0.0f, damp_h_i = 0.0f;
        for (int k = 0; k < 4; ++k) {
            const uint32_t vk = tv[k];
            const float dx = (float)(sb->nodes.pos_x[vk] - sb->nodes.sub_prev_x[vk]);
            const float dy = (float)(sb->nodes.pos_y[vk] - sb->nodes.sub_prev_y[vk]);
            const float dz = (float)(sb->nodes.pos_z[vk] - sb->nodes.sub_prev_z[vk]);
            g_hh_i += ws[k] * (gh_i[k][0] * gh_i[k][0] + gh_i[k][1] * gh_i[k][1] + gh_i[k][2] * gh_i[k][2]);
            damp_h_i += gh_i[k][0] * dx + gh_i[k][1] * dy + gh_i[k][2] * dz;
        }
        const float alpha_h_i = (eta > 0.05f ? eta : 0.05f) * (inv_h2 / (mu * vol));
        const float eff_b = damp_beta > 0.5f ? damp_beta : 0.5f;
        const float denom = (1.0f + eff_b) * g_hh_i + alpha_h_i;
        if (denom > 1.0e-12f) {
            const float dl_h_i = (-c_h - eff_b * damp_h_i) / denom;
            for (int k = 0; k < 4; ++k) {
                if (ws[k] <= 0.0f) continue;
                const uint32_t vk = tv[k];
                sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] + (ivp_real_t)(ws[k] * dl_h_i * gh_i[k][0]));
                sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] + (ivp_real_t)(ws[k] * dl_h_i * gh_i[k][1]));
                sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] + (ivp_real_t)(ws[k] * dl_h_i * gh_i[k][2]));
            }
        }
        return;
    }

    const float alpha_d_tilde = inv_h2 / (mu * vol);
    const float step_scale = soft_tet_step_scale(q, ws, alpha_d_tilde);
    for (int k = 0; k < 4; ++k) ws[k] *= step_scale;

    /* Vertex gradients g_{D,k} = (F / c_d) * Q^T[:, k-1] and g_{H,k} = cof(F) * Q^T[:, k-1] */
    float gd[4][3];
    float gh[4][3];
    for (int k = 0; k < 3; ++k) {
        const float qr0 = q[0 + k];
        const float qr1 = q[3 + k];
        const float qr2 = q[6 + k];
        gd[k + 1][0] = (f00 * qr0 + f01 * qr1 + f02 * qr2) * inv_cd;
        gd[k + 1][1] = (f10 * qr0 + f11 * qr1 + f12 * qr2) * inv_cd;
        gd[k + 1][2] = (f20 * qr0 + f21 * qr1 + f22 * qr2) * inv_cd;

        gh[k + 1][0] = h00 * qr0 + h01 * qr1 + h02 * qr2;
        gh[k + 1][1] = h10 * qr0 + h11 * qr1 + h12 * qr2;
        gh[k + 1][2] = h20 * qr0 + h21 * qr1 + h22 * qr2;
    }
    gd[0][0] = -(gd[1][0] + gd[2][0] + gd[3][0]);
    gd[0][1] = -(gd[1][1] + gd[2][1] + gd[3][1]);
    gd[0][2] = -(gd[1][2] + gd[2][2] + gd[3][2]);
    gh[0][0] = -(gh[1][0] + gh[2][0] + gh[3][0]);
    gh[0][1] = -(gh[1][1] + gh[2][1] + gh[3][1]);
    gh[0][2] = -(gh[1][2] + gh[2][2] + gh[3][2]);

    float g_dd = 0.0f, g_hh = 0.0f, g_dh = 0.0f;
    float damp_d = 0.0f, damp_h = 0.0f;
    for (int k = 0; k < 4; ++k) {
        const uint32_t vk = tv[k];
        const float dx = (float)(sb->nodes.pos_x[vk] - sb->nodes.sub_prev_x[vk]);
        const float dy = (float)(sb->nodes.pos_y[vk] - sb->nodes.sub_prev_y[vk]);
        const float dz = (float)(sb->nodes.pos_z[vk] - sb->nodes.sub_prev_z[vk]);
        g_dd += ws[k] * (gd[k][0] * gd[k][0] + gd[k][1] * gd[k][1] + gd[k][2] * gd[k][2]);
        g_hh += ws[k] * (gh[k][0] * gh[k][0] + gh[k][1] * gh[k][1] + gh[k][2] * gh[k][2]);
        g_dh += ws[k] * (gd[k][0] * gh[k][0] + gd[k][1] * gh[k][1] + gd[k][2] * gh[k][2]);
        damp_d += gd[k][0] * dx + gd[k][1] * dy + gd[k][2] * dz;
        damp_h += gh[k][0] * dx + gh[k][1] * dy + gh[k][2] * dz;
    }

    const float alpha_h_tilde = eta * alpha_d_tilde; /* exact 0.0f when nu == 0.5 */
    const float one_p_beta = 1.0f + damp_beta;

    const float s_dd = one_p_beta * g_dd + alpha_d_tilde;
    const float s_hh = one_p_beta * g_hh + alpha_h_tilde;
    const float s_dh = one_p_beta * g_dh;

    const float r_d = -c_d - alpha_d_tilde * sb->tet_lambda_dev[t] - damp_beta * damp_d;
    const float r_h = -c_h - alpha_h_tilde * sb->tet_lambda_vol[t] - damp_beta * damp_h;

    const float det_s = s_dd * s_hh - s_dh * s_dh;
    float dl_d = 0.0f;
    float dl_h = 0.0f;
    if (det_s > 1.0e-18f) {
        const float inv_det = 1.0f / det_s;
        dl_d = (s_hh * r_d - s_dh * r_h) * inv_det;
        dl_h = (-s_dh * r_d + s_dd * r_h) * inv_det;
    } else {
        /* Degenerate/flat tet fallback: solve decoupled constraints safely */
        if (s_dd > 1.0e-12f) dl_d = r_d / s_dd;
        if (s_hh > 1.0e-12f) dl_h = r_h / s_hh;
    }

    sb->tet_lambda_dev[t] = ivp_soft_canon_f32(sb->tet_lambda_dev[t] + dl_d);
    sb->tet_lambda_vol[t] = ivp_soft_canon_f32(sb->tet_lambda_vol[t] + dl_h);

    for (int k = 0; k < 4; ++k) {
        if (ws[k] <= 0.0f) continue;
        const uint32_t vk = tv[k];
        const float fx = ws[k] * (dl_d * gd[k][0] + dl_h * gh[k][0]);
        const float fy = ws[k] * (dl_d * gd[k][1] + dl_h * gh[k][1]);
        const float fz = ws[k] * (dl_d * gd[k][2] + dl_h * gh[k][2]);
        sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] + (ivp_real_t)fx);
        sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] + (ivp_real_t)fy);
        sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] + (ivp_real_t)fz);
    }
}

/* ── 4-Wide SIMD batched Neo-Hookean kernel (NEON / SSE2) ───────────────── */
/* All 4 tets belong to the same graph color => guaranteed vertex-disjoint! */

#if IVP_ARM64_NEON || IVP_X86_SSE2

#if IVP_ARM64_NEON
typedef float32x4_t soft_f4_t;
static inline soft_f4_t sf4_set1(float x) { return vdupq_n_f32(x); }
static inline soft_f4_t sf4_load(const float p[4]) { return vld1q_f32(p); }
static inline void      sf4_store(float p[4], soft_f4_t v) { vst1q_f32(p, v); }
static inline soft_f4_t sf4_add(soft_f4_t a, soft_f4_t b) { return vaddq_f32(a, b); }
static inline soft_f4_t sf4_sub(soft_f4_t a, soft_f4_t b) { return vsubq_f32(a, b); }
static inline soft_f4_t sf4_mul(soft_f4_t a, soft_f4_t b) { return vmulq_f32(a, b); }
static inline soft_f4_t sf4_div(soft_f4_t a, soft_f4_t b) { return vdivq_f32(a, b); }
static inline soft_f4_t sf4_sqrt(soft_f4_t a) { return vsqrtq_f32(a); }
static inline soft_f4_t sf4_neg(soft_f4_t a) { return vnegq_f32(a); }
#else
typedef __m128 soft_f4_t;
static inline soft_f4_t sf4_set1(float x) { return _mm_set1_ps(x); }
static inline soft_f4_t sf4_load(const float p[4]) { return _mm_loadu_ps(p); }
static inline void      sf4_store(float p[4], soft_f4_t v) { _mm_storeu_ps(p, v); }
static inline soft_f4_t sf4_add(soft_f4_t a, soft_f4_t b) { return _mm_add_ps(a, b); }
static inline soft_f4_t sf4_sub(soft_f4_t a, soft_f4_t b) { return _mm_sub_ps(a, b); }
static inline soft_f4_t sf4_mul(soft_f4_t a, soft_f4_t b) { return _mm_mul_ps(a, b); }
static inline soft_f4_t sf4_div(soft_f4_t a, soft_f4_t b) { return _mm_div_ps(a, b); }
static inline soft_f4_t sf4_sqrt(soft_f4_t a) { return _mm_sqrt_ps(a); }
static inline soft_f4_t sf4_neg(soft_f4_t a) { return _mm_sub_ps(_mm_setzero_ps(), a); }
#endif

static inline soft_f4_t sf4_mul3_add(soft_f4_t a0, soft_f4_t b0,
                                     soft_f4_t a1, soft_f4_t b1,
                                     soft_f4_t a2, soft_f4_t b2)
{
    return sf4_add(sf4_add(sf4_mul(a0, b0), sf4_mul(a1, b1)), sf4_mul(a2, b2));
}

static void soft_solve_tet_pack4(ivp_softbody_inst_t *sb,
                                 const uint32_t tids[4],
                                 float mu,
                                 float eta,
                                 float damp_beta,
                                 float inv_h2)
{
    uint32_t v[4][4];
    float w_arr[4][4];
    float d_arr[3][3][4];
    float q_arr[9][4];
    float dx_arr[4][3][4];
    float vol_arr[4];
    float ld_arr[4], lh_arr[4];

    for (int lane = 0; lane < 4; ++lane) {
        const uint32_t t = tids[lane];
        if (!sb->tet_alive[t]) {
            /* Fall back to scalar per-lane if any tet in pack is dead */
            for (int l2 = 0; l2 < 4; ++l2) {
                soft_solve_tet_scalar(sb, tids[l2], mu, eta, damp_beta, inv_h2);
            }
            return;
        }
        const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
        const uint32_t v0 = tv[0], v1 = tv[1], v2 = tv[2], v3 = tv[3];
        v[0][lane] = v0; v[1][lane] = v1; v[2][lane] = v2; v[3][lane] = v3;
        w_arr[0][lane] = sb->nodes.inv_mass[v0];
        w_arr[1][lane] = sb->nodes.inv_mass[v1];
        w_arr[2][lane] = sb->nodes.inv_mass[v2];
        w_arr[3][lane] = sb->nodes.inv_mass[v3];
        const ivp_real_t x0 = sb->nodes.pos_x[v0], y0 = sb->nodes.pos_y[v0], z0 = sb->nodes.pos_z[v0];
        d_arr[0][0][lane] = (float)(sb->nodes.pos_x[v1] - x0);
        d_arr[0][1][lane] = (float)(sb->nodes.pos_y[v1] - y0);
        d_arr[0][2][lane] = (float)(sb->nodes.pos_z[v1] - z0);
        d_arr[1][0][lane] = (float)(sb->nodes.pos_x[v2] - x0);
        d_arr[1][1][lane] = (float)(sb->nodes.pos_y[v2] - y0);
        d_arr[1][2][lane] = (float)(sb->nodes.pos_z[v2] - z0);
        d_arr[2][0][lane] = (float)(sb->nodes.pos_x[v3] - x0);
        d_arr[2][1][lane] = (float)(sb->nodes.pos_y[v3] - y0);
        d_arr[2][2][lane] = (float)(sb->nodes.pos_z[v3] - z0);

        const float *qm = sb->mesh->tet_dm_inv + (size_t)t * 9u;
        for (int e = 0; e < 9; ++e) q_arr[e][lane] = qm[e];
        for (int k = 0; k < 4; ++k) {
            const uint32_t vk = tv[k];
            dx_arr[k][0][lane] = (float)(sb->nodes.pos_x[vk] - sb->nodes.sub_prev_x[vk]);
            dx_arr[k][1][lane] = (float)(sb->nodes.pos_y[vk] - sb->nodes.sub_prev_y[vk]);
            dx_arr[k][2][lane] = (float)(sb->nodes.pos_z[vk] - sb->nodes.sub_prev_z[vk]);
        }
        vol_arr[lane] = sb->mesh->tet_rest_vol[t];
        ld_arr[lane] = sb->tet_lambda_dev[t];
        lh_arr[lane] = sb->tet_lambda_vol[t];
    }

    soft_f4_t d1x = sf4_load(d_arr[0][0]), d1y = sf4_load(d_arr[0][1]), d1z = sf4_load(d_arr[0][2]);
    soft_f4_t d2x = sf4_load(d_arr[1][0]), d2y = sf4_load(d_arr[1][1]), d2z = sf4_load(d_arr[1][2]);
    soft_f4_t d3x = sf4_load(d_arr[2][0]), d3y = sf4_load(d_arr[2][1]), d3z = sf4_load(d_arr[2][2]);

    soft_f4_t qv[9];
    for (int e = 0; e < 9; ++e) qv[e] = sf4_load(q_arr[e]);

    soft_f4_t f00 = sf4_mul3_add(d1x, qv[0], d2x, qv[1], d3x, qv[2]);
    soft_f4_t f10 = sf4_mul3_add(d1y, qv[0], d2y, qv[1], d3y, qv[2]);
    soft_f4_t f20 = sf4_mul3_add(d1z, qv[0], d2z, qv[1], d3z, qv[2]);
    soft_f4_t f01 = sf4_mul3_add(d1x, qv[3], d2x, qv[4], d3x, qv[5]);
    soft_f4_t f11 = sf4_mul3_add(d1y, qv[3], d2y, qv[4], d3y, qv[5]);
    soft_f4_t f21 = sf4_mul3_add(d1z, qv[3], d2z, qv[4], d3z, qv[5]);
    soft_f4_t f02 = sf4_mul3_add(d1x, qv[6], d2x, qv[7], d3x, qv[8]);
    soft_f4_t f12 = sf4_mul3_add(d1y, qv[6], d2y, qv[7], d3y, qv[8]);
    soft_f4_t f22 = sf4_mul3_add(d1z, qv[6], d2z, qv[7], d3z, qv[8]);

    soft_f4_t i2 = sf4_add(
        sf4_add(sf4_mul3_add(f00, f00, f10, f10, f20, f20),
                sf4_mul3_add(f01, f01, f11, f11, f21, f21)),
        sf4_mul3_add(f02, f02, f12, f12, f22, f22));
    soft_f4_t c_d = sf4_sqrt(sf4_add(i2, sf4_set1(1.0e-12f)));
    soft_f4_t inv_cd = sf4_div(sf4_set1(1.0f), c_d);

    soft_f4_t h00 = sf4_sub(sf4_mul(f11, f22), sf4_mul(f21, f12));
    soft_f4_t h10 = sf4_sub(sf4_mul(f21, f02), sf4_mul(f01, f22));
    soft_f4_t h20 = sf4_sub(sf4_mul(f01, f12), sf4_mul(f11, f02));
    soft_f4_t h01 = sf4_sub(sf4_mul(f12, f20), sf4_mul(f22, f10));
    soft_f4_t h11 = sf4_sub(sf4_mul(f22, f00), sf4_mul(f02, f20));
    soft_f4_t h21 = sf4_sub(sf4_mul(f02, f10), sf4_mul(f12, f00));
    soft_f4_t h02 = sf4_sub(sf4_mul(f10, f21), sf4_mul(f20, f11));
    soft_f4_t h12 = sf4_sub(sf4_mul(f20, f01), sf4_mul(f00, f21));
    soft_f4_t h22 = sf4_sub(sf4_mul(f00, f11), sf4_mul(f10, f01));

    soft_f4_t det_f = sf4_mul3_add(f00, h00, f10, h10, f20, h20);
    float det_a[4];
    sf4_store(det_a, det_f);
    if (det_a[0] <= 0.0f || det_a[1] <= 0.0f || det_a[2] <= 0.0f || det_a[3] <= 0.0f) {
        for (int l2 = 0; l2 < 4; ++l2) {
            soft_solve_tet_scalar(sb, tids[l2], mu, eta, damp_beta, inv_h2);
        }
        return;
    }
    soft_f4_t c_h = sf4_sub(det_f, sf4_set1(1.0f + eta));

    soft_f4_t gd[4][3], gh[4][3];
    for (int k = 0; k < 3; ++k) {
        soft_f4_t qr0 = qv[0 + k], qr1 = qv[3 + k], qr2 = qv[6 + k];
        gd[k + 1][0] = sf4_mul(sf4_mul3_add(f00, qr0, f01, qr1, f02, qr2), inv_cd);
        gd[k + 1][1] = sf4_mul(sf4_mul3_add(f10, qr0, f11, qr1, f12, qr2), inv_cd);
        gd[k + 1][2] = sf4_mul(sf4_mul3_add(f20, qr0, f21, qr1, f22, qr2), inv_cd);
        gh[k + 1][0] = sf4_mul3_add(h00, qr0, h01, qr1, h02, qr2);
        gh[k + 1][1] = sf4_mul3_add(h10, qr0, h11, qr1, h12, qr2);
        gh[k + 1][2] = sf4_mul3_add(h20, qr0, h21, qr1, h22, qr2);
    }
    for (int a = 0; a < 3; ++a) {
        gd[0][a] = sf4_neg(sf4_add(sf4_add(gd[1][a], gd[2][a]), gd[3][a]));
        gh[0][a] = sf4_neg(sf4_add(sf4_add(gh[1][a], gh[2][a]), gh[3][a]));
    }

    for (int lane = 0; lane < 4; ++lane) {
        const float ws[4] = { w_arr[0][lane], w_arr[1][lane], w_arr[2][lane], w_arr[3][lane] };
        const float scale = soft_tet_step_scale(sb->mesh->tet_dm_inv + (size_t)tids[lane] * 9u, ws,
                                                inv_h2 / (mu * vol_arr[lane]));
        for (int k = 0; k < 4; ++k) w_arr[k][lane] *= scale;
    }

    soft_f4_t g_dd = sf4_set1(0.0f), g_hh = sf4_set1(0.0f), g_dh = sf4_set1(0.0f);
    soft_f4_t damp_d = sf4_set1(0.0f), damp_h = sf4_set1(0.0f);
    soft_f4_t wv[4];
    for (int k = 0; k < 4; ++k) {
        wv[k] = sf4_load(w_arr[k]);
        soft_f4_t dkx = sf4_load(dx_arr[k][0]);
        soft_f4_t dky = sf4_load(dx_arr[k][1]);
        soft_f4_t dkz = sf4_load(dx_arr[k][2]);
        g_dd = sf4_add(g_dd, sf4_mul(wv[k], sf4_mul3_add(gd[k][0], gd[k][0], gd[k][1], gd[k][1], gd[k][2], gd[k][2])));
        g_hh = sf4_add(g_hh, sf4_mul(wv[k], sf4_mul3_add(gh[k][0], gh[k][0], gh[k][1], gh[k][1], gh[k][2], gh[k][2])));
        g_dh = sf4_add(g_dh, sf4_mul(wv[k], sf4_mul3_add(gd[k][0], gh[k][0], gd[k][1], gh[k][1], gd[k][2], gh[k][2])));
        damp_d = sf4_add(damp_d, sf4_mul3_add(gd[k][0], dkx, gd[k][1], dky, gd[k][2], dkz));
        damp_h = sf4_add(damp_h, sf4_mul3_add(gh[k][0], dkx, gh[k][1], dky, gh[k][2], dkz));
    }

    soft_f4_t alpha_d = sf4_div(sf4_set1(inv_h2), sf4_mul(sf4_set1(mu), sf4_load(vol_arr)));
    soft_f4_t alpha_h = sf4_mul(sf4_set1(eta), alpha_d);
    soft_f4_t one_p_b = sf4_set1(1.0f + damp_beta);
    soft_f4_t beta_v = sf4_set1(damp_beta);

    soft_f4_t s_dd = sf4_add(sf4_mul(one_p_b, g_dd), alpha_d);
    soft_f4_t s_hh = sf4_add(sf4_mul(one_p_b, g_hh), alpha_h);
    soft_f4_t s_dh = sf4_mul(one_p_b, g_dh);

    soft_f4_t r_d = sf4_sub(sf4_sub(sf4_neg(c_d), sf4_mul(alpha_d, sf4_load(ld_arr))),
                            sf4_mul(beta_v, damp_d));
    soft_f4_t r_h = sf4_sub(sf4_sub(sf4_neg(c_h), sf4_mul(alpha_h, sf4_load(lh_arr))),
                            sf4_mul(beta_v, damp_h));

    float s_dd_a[4], s_hh_a[4], s_dh_a[4], r_d_a[4], r_h_a[4];
    sf4_store(s_dd_a, s_dd); sf4_store(s_hh_a, s_hh); sf4_store(s_dh_a, s_dh);
    sf4_store(r_d_a, r_d);   sf4_store(r_h_a, r_h);

    float dld_a[4], dlh_a[4];
    for (int lane = 0; lane < 4; ++lane) {
        if (w_arr[0][lane] + w_arr[1][lane] + w_arr[2][lane] + w_arr[3][lane] <= 0.0f) {
            dld_a[lane] = 0.0f;
            dlh_a[lane] = 0.0f;
            continue;
        }
        const float det_s = s_dd_a[lane] * s_hh_a[lane] - s_dh_a[lane] * s_dh_a[lane];
        if (det_s > 1.0e-18f) {
            const float inv_det = 1.0f / det_s;
            dld_a[lane] = (s_hh_a[lane] * r_d_a[lane] - s_dh_a[lane] * r_h_a[lane]) * inv_det;
            dlh_a[lane] = (-s_dh_a[lane] * r_d_a[lane] + s_dd_a[lane] * r_h_a[lane]) * inv_det;
        } else {
            dld_a[lane] = s_dd_a[lane] > 1.0e-12f ? (r_d_a[lane] / s_dd_a[lane]) : 0.0f;
            dlh_a[lane] = s_hh_a[lane] > 1.0e-12f ? (r_h_a[lane] / s_hh_a[lane]) : 0.0f;
        }
        const uint32_t t = tids[lane];
        sb->tet_lambda_dev[t] = ivp_soft_canon_f32(sb->tet_lambda_dev[t] + dld_a[lane]);
        sb->tet_lambda_vol[t] = ivp_soft_canon_f32(sb->tet_lambda_vol[t] + dlh_a[lane]);
    }

    soft_f4_t dld_v = sf4_load(dld_a);
    soft_f4_t dlh_v = sf4_load(dlh_a);
    for (int k = 0; k < 4; ++k) {
        float fx[4], fy[4], fz[4];
        sf4_store(fx, sf4_mul(wv[k], sf4_add(sf4_mul(dld_v, gd[k][0]), sf4_mul(dlh_v, gh[k][0]))));
        sf4_store(fy, sf4_mul(wv[k], sf4_add(sf4_mul(dld_v, gd[k][1]), sf4_mul(dlh_v, gh[k][1]))));
        sf4_store(fz, sf4_mul(wv[k], sf4_add(sf4_mul(dld_v, gd[k][2]), sf4_mul(dlh_v, gh[k][2]))));
        for (int lane = 0; lane < 4; ++lane) {
            if (w_arr[k][lane] <= 0.0f) continue;
            const uint32_t vk = v[k][lane];
            sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] + (ivp_real_t)fx[lane]);
            sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] + (ivp_real_t)fy[lane]);
            sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] + (ivp_real_t)fz[lane]);
        }
    }
}
#endif

typedef struct tet_color_parallel_ctx {
    ivp_softbody_inst_t *sb;
    const uint32_t      *order;
    uint32_t             base;
    uint32_t             count;
    float                mu;
    float                eta;
    float                damp_beta;
    float                inv_h2;
} tet_color_parallel_ctx_t;

static void soft_tet_color_pack_task(void *opaque, size_t pack_idx)
{
    const tet_color_parallel_ctx_t *ctx = (const tet_color_parallel_ctx_t *)opaque;
    const uint32_t i = (uint32_t)(pack_idx * 4u);
    if (i + 4u <= ctx->count) {
#if IVP_ARM64_NEON || IVP_X86_SSE2
        uint32_t tids[4] = {
            ctx->order[ctx->base + i + 0u],
            ctx->order[ctx->base + i + 1u],
            ctx->order[ctx->base + i + 2u],
            ctx->order[ctx->base + i + 3u]
        };
        soft_solve_tet_pack4(ctx->sb, tids, ctx->mu, ctx->eta, ctx->damp_beta, ctx->inv_h2);
#else
        for (uint32_t k = 0u; k < 4u; ++k) {
            soft_solve_tet_scalar(ctx->sb, ctx->order[ctx->base + i + k],
                                  ctx->mu, ctx->eta, ctx->damp_beta, ctx->inv_h2);
        }
#endif
    } else {
        for (uint32_t k = i; k < ctx->count; ++k) {
            soft_solve_tet_scalar(ctx->sb, ctx->order[ctx->base + k],
                                  ctx->mu, ctx->eta, ctx->damp_beta, ctx->inv_h2);
        }
    }
}

static void soft_solve_tets(ivp_soft_system_t *sys,
                            ivp_softbody_inst_t *sb,
                            float h,
                            bool allow_inner_parallel)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    if (mesh->tet_count == 0u) return;

    float E = (float)sb->material.youngs_modulus;
    if (E < 1.0f) E = 1.0f;
    float nu = (float)sb->material.poissons_ratio;
    if (nu < 0.05f) nu = 0.05f;
    if (nu > 0.50f) nu = 0.50f;
    const float mu = E / (2.0f * (1.0f + nu));
    /* mu / (lambda + mu): the |F| term brings -mu of the first Lame constant.
     * With mu / lambda the rest shape is no energy minimum below nu = 1/7. */
    const float eta = 1.0f - 2.0f * nu; /* 0.0f at nu == 0.5 */
    float damp_beta = (float)sb->material.strain_rate_damping;
    if (damp_beta < 0.0f) damp_beta = 0.0f;
    if (damp_beta > 1.0f) damp_beta = 1.0f;
    const float inv_h2 = 1.0f / (h * h);

    /* Reset XPBD Lagrange multipliers at the start of each substep */
    memset(sb->tet_lambda_dev, 0, (size_t)mesh->tet_count * sizeof(float));
    memset(sb->tet_lambda_vol, 0, (size_t)mesh->tet_count * sizeof(float));

    const uint32_t *order = sb->has_dyn_tet_colors ? sb->dyn_tet_order : mesh->tet_colors.order;
    const uint32_t *offsets = sb->has_dyn_tet_colors ? sb->dyn_tet_offsets : mesh->tet_colors.offsets;
    const uint32_t color_count = sb->has_dyn_tet_colors ? sb->dyn_tet_color_count : mesh->tet_colors.color_count;
    ivp_task_pool_t *pool = (allow_inner_parallel && sys && sys->env && sys->env->pl)
                                ? sys->env->pl->task_pool
                                : NULL;

    for (uint32_t c = 0u; c < color_count; ++c) {
        const uint32_t start = offsets[c];
        const uint32_t count = offsets[c + 1u] - start;
        if (count == 0u) continue;
        const size_t packs = ((size_t)count + 3u) / 4u;

        if (pool && packs >= 32u) {
            tet_color_parallel_ctx_t ctx;
            ctx.sb = sb;
            ctx.order = order;
            ctx.base = start;
            ctx.count = count;
            ctx.mu = mu;
            ctx.eta = eta;
            ctx.damp_beta = damp_beta;
            ctx.inv_h2 = inv_h2;
            if (ivp_task_pool_parallel_for(pool, packs, soft_tet_color_pack_task, &ctx)) {
                continue;
            }
        }
        tet_color_parallel_ctx_t ctx;
        ctx.sb = sb;
        ctx.order = order;
        ctx.base = start;
        ctx.count = count;
        ctx.mu = mu;
        ctx.eta = eta;
        ctx.damp_beta = damp_beta;
        ctx.inv_h2 = inv_h2;
        for (size_t p = 0u; p < packs; ++p) {
            soft_tet_color_pack_task(&ctx, p);
        }
    }
}

/* ── 2D Cloth Shell: anisotropic StVK in-plane FEM + dihedral bending + wind ─ */

/* Apply one scalar 3-vertex XPBD constraint with Rayleigh damping. */
static inline void soft_apply_tri_xpbd(ivp_softbody_inst_t *sb,
                                       const uint32_t vs[3],
                                       const float ws[3],
                                       const float g[3][3],
                                       float c_val,
                                       float alpha_tilde,
                                       float damp_beta,
                                       float *io_lambda)
{
    float w_grad2 = 0.0f;
    float strain_rate = 0.0f;
    for (int k = 0; k < 3; ++k) {
        const uint32_t vk = vs[k];
        w_grad2 += ws[k] * (g[k][0] * g[k][0] + g[k][1] * g[k][1] + g[k][2] * g[k][2]);
        const float rdx = (float)(sb->nodes.pos_x[vk] - sb->nodes.sub_prev_x[vk]);
        const float rdy = (float)(sb->nodes.pos_y[vk] - sb->nodes.sub_prev_y[vk]);
        const float rdz = (float)(sb->nodes.pos_z[vk] - sb->nodes.sub_prev_z[vk]);
        strain_rate += g[k][0] * rdx + g[k][1] * rdy + g[k][2] * rdz;
    }
    const float denom = (1.0f + damp_beta) * w_grad2 + alpha_tilde;
    if (denom <= 1.0e-18f) return;
    const float dl = (-c_val - alpha_tilde * (*io_lambda) - damp_beta * strain_rate) / denom;
    *io_lambda = ivp_soft_canon_f32(*io_lambda + dl);
    for (int k = 0; k < 3; ++k) {
        if (ws[k] <= 0.0f) continue;
        const uint32_t vk = vs[k];
        sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] + (ivp_real_t)(ws[k] * dl * g[k][0]));
        sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] + (ivp_real_t)(ws[k] * dl * g[k][1]));
        sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] + (ivp_real_t)(ws[k] * dl * g[k][2]));
    }
}

static void soft_solve_cloth_tri_fem(ivp_softbody_inst_t *sb,
                                     uint32_t t,
                                     float k_plane,
                                     float k_shear_base,
                                     float warp_scale,
                                     float weft_scale,
                                     float shear_scale,
                                     float damp_beta,
                                     float inv_h2)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    const uint32_t vs[3] = {
        sb->tri_nodes[(size_t)t * 3u + 0u],
        sb->tri_nodes[(size_t)t * 3u + 1u],
        sb->tri_nodes[(size_t)t * 3u + 2u]
    };
    const float ws[3] = {
        sb->nodes.inv_mass[vs[0]],
        sb->nodes.inv_mass[vs[1]],
        sb->nodes.inv_mass[vs[2]]
    };
    if (ws[0] + ws[1] + ws[2] <= 0.0f) return;

    const float area = mesh->tri_rest_area[t] > 1.0e-7f ? mesh->tri_rest_area[t] : 1.0e-7f;
    const float *inv2 = mesh->tri_rest_inv + (size_t)t * 4u;
    const float a1 = inv2[0];
    const float a0 = -a1;
    const float b1 = inv2[2];
    const float b2 = inv2[3];
    const float b0 = -(b1 + b2);
    float *lam = sb->tri_lambda_s + (size_t)t * 3u;

    /* 1. Warp stretch: C_u = |f_u| - 1, f_u = inv2[0] * (x1 - x0) */
    {
        const float e1x = (float)(sb->nodes.pos_x[vs[1]] - sb->nodes.pos_x[vs[0]]);
        const float e1y = (float)(sb->nodes.pos_y[vs[1]] - sb->nodes.pos_y[vs[0]]);
        const float e1z = (float)(sb->nodes.pos_z[vs[1]] - sb->nodes.pos_z[vs[0]]);
        const float fux = a1 * e1x;
        const float fuy = a1 * e1y;
        const float fuz = a1 * e1z;
        const float lu = sqrtf(fux * fux + fuy * fuy + fuz * fuz);
        if (lu > 1.0e-8f) {
            const float inv_lu = 1.0f / lu;
            const float ux = fux * inv_lu, uy = fuy * inv_lu, uz = fuz * inv_lu;
            const float g[3][3] = {
                { a0 * ux, a0 * uy, a0 * uz },
                { a1 * ux, a1 * uy, a1 * uz },
                { 0.0f,    0.0f,    0.0f    }
            };
            const float k_u = k_plane * area * warp_scale;
            const float alpha_u = inv_h2 / (k_u > 1.0e-3f ? k_u : 1.0e-3f);
            soft_apply_tri_xpbd(sb, vs, ws, g, lu - 1.0f, alpha_u, damp_beta, &lam[0]);
        }
    }

    /* 2. Weft stretch: C_v = |f_v| - 1, f_v = inv2[2]*(x1 - x0) + inv2[3]*(x2 - x0) */
    {
        const float e1x = (float)(sb->nodes.pos_x[vs[1]] - sb->nodes.pos_x[vs[0]]);
        const float e1y = (float)(sb->nodes.pos_y[vs[1]] - sb->nodes.pos_y[vs[0]]);
        const float e1z = (float)(sb->nodes.pos_z[vs[1]] - sb->nodes.pos_z[vs[0]]);
        const float e2x = (float)(sb->nodes.pos_x[vs[2]] - sb->nodes.pos_x[vs[0]]);
        const float e2y = (float)(sb->nodes.pos_y[vs[2]] - sb->nodes.pos_y[vs[0]]);
        const float e2z = (float)(sb->nodes.pos_z[vs[2]] - sb->nodes.pos_z[vs[0]]);
        const float fvx = b1 * e1x + b2 * e2x;
        const float fvy = b1 * e1y + b2 * e2y;
        const float fvz = b1 * e1z + b2 * e2z;
        const float lv = sqrtf(fvx * fvx + fvy * fvy + fvz * fvz);
        if (lv > 1.0e-8f) {
            const float inv_lv = 1.0f / lv;
            const float vx = fvx * inv_lv, vy = fvy * inv_lv, vz = fvz * inv_lv;
            const float g[3][3] = {
                { b0 * vx, b0 * vy, b0 * vz },
                { b1 * vx, b1 * vy, b1 * vz },
                { b2 * vx, b2 * vy, b2 * vz }
            };
            const float k_v = k_plane * area * weft_scale;
            const float alpha_v = inv_h2 / (k_v > 1.0e-3f ? k_v : 1.0e-3f);
            soft_apply_tri_xpbd(sb, vs, ws, g, lv - 1.0f, alpha_v, damp_beta, &lam[1]);
        }
    }

    /* 3. In-plane shear: C_uv = f_u . f_v */
    {
        const float e1x = (float)(sb->nodes.pos_x[vs[1]] - sb->nodes.pos_x[vs[0]]);
        const float e1y = (float)(sb->nodes.pos_y[vs[1]] - sb->nodes.pos_y[vs[0]]);
        const float e1z = (float)(sb->nodes.pos_z[vs[1]] - sb->nodes.pos_z[vs[0]]);
        const float e2x = (float)(sb->nodes.pos_x[vs[2]] - sb->nodes.pos_x[vs[0]]);
        const float e2y = (float)(sb->nodes.pos_y[vs[2]] - sb->nodes.pos_y[vs[0]]);
        const float e2z = (float)(sb->nodes.pos_z[vs[2]] - sb->nodes.pos_z[vs[0]]);
        const float fux = a1 * e1x, fuy = a1 * e1y, fuz = a1 * e1z;
        const float fvx = b1 * e1x + b2 * e2x;
        const float fvy = b1 * e1y + b2 * e2y;
        const float fvz = b1 * e1z + b2 * e2z;
        const float c_uv = fux * fvx + fuy * fvy + fuz * fvz;
        const float g[3][3] = {
            { a0 * fvx + b0 * fux, a0 * fvy + b0 * fuy, a0 * fvz + b0 * fuz },
            { a1 * fvx + b1 * fux, a1 * fvy + b1 * fuy, a1 * fvz + b1 * fuz },
            { b2 * fux,            b2 * fuy,            b2 * fuz            }
        };
        const float k_s = k_shear_base * area * shear_scale;
        const float alpha_s = inv_h2 / (k_s > 1.0e-3f ? k_s : 1.0e-3f);
        soft_apply_tri_xpbd(sb, vs, ws, g, c_uv, alpha_s, damp_beta, &lam[2]);
    }
}

static void soft_solve_dihedral_bend(ivp_softbody_inst_t *sb,
                                     uint32_t bidx,
                                     float k_bend,
                                     float damp_beta,
                                     float inv_h2)
{
    if (!sb->bend_alive[bidx] || k_bend <= 0.0f) return;

    const uint32_t *bv = sb->bend_nodes + (size_t)bidx * 4u;
    const uint32_t v0 = bv[0], v1 = bv[1], v2 = bv[2], v3 = bv[3];
    const float w0 = sb->nodes.inv_mass[v0];
    const float w1 = sb->nodes.inv_mass[v1];
    const float w2 = sb->nodes.inv_mass[v2];
    const float w3 = sb->nodes.inv_mass[v3];
    if (w0 + w1 + w2 + w3 <= 0.0f) return;

    const ivp_real_t x0 = sb->nodes.pos_x[v0], y0 = sb->nodes.pos_y[v0], z0 = sb->nodes.pos_z[v0];
    const float p1[3] = { (float)(sb->nodes.pos_x[v1] - x0),
                          (float)(sb->nodes.pos_y[v1] - y0),
                          (float)(sb->nodes.pos_z[v1] - z0) };
    const float p2[3] = { (float)(sb->nodes.pos_x[v2] - x0),
                          (float)(sb->nodes.pos_y[v2] - y0),
                          (float)(sb->nodes.pos_z[v2] - z0) };
    const float p3[3] = { (float)(sb->nodes.pos_x[v3] - x0),
                          (float)(sb->nodes.pos_y[v3] - y0),
                          (float)(sb->nodes.pos_z[v3] - z0) };

    /* n1 = (p1 x p2), n2 = (p3 x p1) */
    float n1[3] = {
        p1[1] * p2[2] - p1[2] * p2[1],
        p1[2] * p2[0] - p1[0] * p2[2],
        p1[0] * p2[1] - p1[1] * p2[0]
    };
    float n2[3] = {
        p3[1] * p1[2] - p3[2] * p1[1],
        p3[2] * p1[0] - p3[0] * p1[2],
        p3[0] * p1[1] - p3[1] * p1[0]
    };
    const float l1 = sqrtf(n1[0] * n1[0] + n1[1] * n1[1] + n1[2] * n1[2]);
    const float l2 = sqrtf(n2[0] * n2[0] + n2[1] * n2[1] + n2[2] * n2[2]);
    const float le = sqrtf(p1[0] * p1[0] + p1[1] * p1[1] + p1[2] * p1[2]);
    if (l1 < 1.0e-9f || l2 < 1.0e-9f || le < 1.0e-9f) return;

    const float inv_l1 = 1.0f / l1;
    const float inv_l2 = 1.0f / l2;
    n1[0] *= inv_l1; n1[1] *= inv_l1; n1[2] *= inv_l1;
    n2[0] *= inv_l2; n2[1] *= inv_l2; n2[2] *= inv_l2;

    float cos_t = n1[0] * n2[0] + n1[1] * n2[1] + n1[2] * n2[2];
    if (cos_t > 1.0f) cos_t = 1.0f;
    if (cos_t < -1.0f) cos_t = -1.0f;
    const float cr[3] = {
        n1[1] * n2[2] - n1[2] * n2[1],
        n1[2] * n2[0] - n1[0] * n2[2],
        n1[0] * n2[1] - n1[1] * n2[0]
    };
    const float sin_t = (cr[0] * p1[0] + cr[1] * p1[1] + cr[2] * p1[2]) / le;
    const float theta = atan2f(sin_t, cos_t);
    const float c_val = theta - sb->mesh->bends[bidx].rest_angle;
    if (fabsf(c_val) < 1.0e-7f) return;

    /* Exact analytical gradients of dihedral angle theta w.r.t. v0..v3 */
    const float h1 = l1 / le; /* altitude of v2 over edge e */
    const float h2 = l2 / le; /* altitude of v3 over edge e */
    if (h1 < 1.0e-7f || h2 < 1.0e-7f) return;

    const float e_u[3] = { p1[0] / le, p1[1] / le, p1[2] / le };
    const float s2 = (p2[0] * e_u[0] + p2[1] * e_u[1] + p2[2] * e_u[2]) / le;
    const float s3 = (p3[0] * e_u[0] + p3[1] * e_u[1] + p3[2] * e_u[2]) / le;

    float g[4][3];
    for (int a = 0; a < 3; ++a) {
        g[2][a] = -n1[a] / h1;
        g[3][a] = -n2[a] / h2;
        g[1][a] = (s2 / h1) * n1[a] + (s3 / h2) * n2[a];
        g[0][a] = ((1.0f - s2) / h1) * n1[a] + ((1.0f - s3) / h2) * n2[a];
    }

    const float ws[4] = { w0, w1, w2, w3 };
    float w_grad2 = 0.0f;
    float strain_rate = 0.0f;
    for (int k = 0; k < 4; ++k) {
        const uint32_t vk = bv[k];
        w_grad2 += ws[k] * (g[k][0] * g[k][0] + g[k][1] * g[k][1] + g[k][2] * g[k][2]);
        const float rdx = (float)(sb->nodes.pos_x[vk] - sb->nodes.sub_prev_x[vk]);
        const float rdy = (float)(sb->nodes.pos_y[vk] - sb->nodes.sub_prev_y[vk]);
        const float rdz = (float)(sb->nodes.pos_z[vk] - sb->nodes.sub_prev_z[vk]);
        strain_rate += g[k][0] * rdx + g[k][1] * rdy + g[k][2] * rdz;
    }

    const float elen = sb->mesh->bends[bidx].edge_len > 1.0e-5f
                           ? sb->mesh->bends[bidx].edge_len
                           : 1.0e-5f;
    const float alpha_tilde = inv_h2 / (k_bend * elen);
    const float denom = (1.0f + damp_beta) * w_grad2 + alpha_tilde;
    if (denom <= 1.0e-18f) return;

    const float dl = (-c_val - alpha_tilde * sb->bend_lambda[bidx] - damp_beta * strain_rate) / denom;
    sb->bend_lambda[bidx] = ivp_soft_canon_f32(sb->bend_lambda[bidx] + dl);

    for (int k = 0; k < 4; ++k) {
        if (ws[k] <= 0.0f) continue;
        const uint32_t vk = bv[k];
        sb->nodes.pos_x[vk] = ivp_soft_canon_real(sb->nodes.pos_x[vk] + (ivp_real_t)(ws[k] * dl * g[k][0]));
        sb->nodes.pos_y[vk] = ivp_soft_canon_real(sb->nodes.pos_y[vk] + (ivp_real_t)(ws[k] * dl * g[k][1]));
        sb->nodes.pos_z[vk] = ivp_soft_canon_real(sb->nodes.pos_z[vk] + (ivp_real_t)(ws[k] * dl * g[k][2]));
    }
}

static void soft_solve_cloth(ivp_softbody_inst_t *sb, float h)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    if (mesh->tri_count == 0u) return;

    float E = (float)sb->material.youngs_modulus;
    if (E < 1.0f) E = 1.0f;
    float nu = (float)sb->material.poissons_ratio;
    if (nu < 0.0f) nu = 0.0f;
    if (nu > 0.49f) nu = 0.49f;
    float thick = (float)sb->material.thickness * 2.0f;
    if (thick < 0.002f) thick = 0.002f;
    float damp_beta = (float)sb->material.strain_rate_damping;
    if (damp_beta < 0.0f) damp_beta = 0.0f;
    if (damp_beta > 1.0f) damp_beta = 1.0f;
    const float inv_h2 = 1.0f / (h * h);

    const float warp_s = sb->material.cloth_warp_scale > IVP_REAL(0.0)
                             ? (float)sb->material.cloth_warp_scale : 1.0f;
    const float weft_s = sb->material.cloth_weft_scale > IVP_REAL(0.0)
                             ? (float)sb->material.cloth_weft_scale : 1.0f;
    const float shear_s = sb->material.cloth_shear_scale > IVP_REAL(0.0)
                              ? (float)sb->material.cloth_shear_scale : 1.0f;
    const float k_plane = (E / (1.0f - nu * nu)) * thick;
    const float k_shear_base = (E / (2.0f * (1.0f + nu))) * thick;

    memset(sb->tri_lambda_s, 0, (size_t)mesh->tri_count * 3u * sizeof(float));
    if (mesh->bend_count > 0u) {
        memset(sb->bend_lambda, 0, (size_t)mesh->bend_count * sizeof(float));
    }

    const ivp_soft_color_table_t *tct = &mesh->tri_colors;
    for (uint32_t c = 0u; c < tct->color_count; ++c) {
        const uint32_t start = tct->offsets[c];
        const uint32_t end = tct->offsets[c + 1u];
        for (uint32_t i = start; i < end; ++i) {
            const uint32_t t = tct->order[i];
            if (!sb->tri_alive[t]) continue;
            soft_solve_cloth_tri_fem(sb, t, k_plane, k_shear_base,
                                     warp_s, weft_s, shear_s, damp_beta, inv_h2);
        }
    }

    const float k_bend = (float)sb->material.bending_stiffness;
    if (k_bend > 0.0f && mesh->bend_count > 0u) {
        const ivp_soft_color_table_t *bct = &mesh->bend_colors;
        for (uint32_t c = 0u; c < bct->color_count; ++c) {
            const uint32_t start = bct->offsets[c];
            const uint32_t end = bct->offsets[c + 1u];
            for (uint32_t i = start; i < end; ++i) {
                soft_solve_dihedral_bend(sb, bct->order[i], k_bend, damp_beta, inv_h2);
            }
        }
    }
}

void ivp_soft_apply_wind_forces(ivp_softbody_inst_t *sb, float h)
{
    if (!sb || (sb->wind_drag <= IVP_REAL(0.0) && sb->wind_lift <= IVP_REAL(0.0))) {
        return;
    }
    const float wx = (float)sb->wind_vel_ws.k[0];
    const float wy = (float)sb->wind_vel_ws.k[1];
    const float wz = (float)sb->wind_vel_ws.k[2];
    const float drag_c = (float)sb->wind_drag;
    const float lift_c = (float)sb->wind_lift;
    const float half_rho_air = 0.6125f; /* 0.5 * 1.225 kg/m^3 */

    if (sb->mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        const float diam = (float)sb->material.thickness * 2.0f;
        for (uint32_t e = 0u; e < sb->mesh->edge_count; ++e) {
            if (!sb->rod_edge_alive[e]) continue;
            const uint32_t a = sb->mesh->edge_indices[(size_t)e * 2u + 0u];
            const uint32_t b = sb->mesh->edge_indices[(size_t)e * 2u + 1u];
            const float vx = 0.5f * (sb->nodes.vel_x[a] + sb->nodes.vel_x[b]);
            const float vy = 0.5f * (sb->nodes.vel_y[a] + sb->nodes.vel_y[b]);
            const float vz = 0.5f * (sb->nodes.vel_z[a] + sb->nodes.vel_z[b]);
            const float rx = wx - vx, ry = wy - vy, rz = wz - vz;
            const float spd = sqrtf(rx * rx + ry * ry + rz * rz);
            if (spd < 1.0e-5f) continue;
            const float area = diam * sb->mesh->edge_rest_len[e];
            const float fscale = 0.5f * h * half_rho_air * drag_c * area * spd;
            if (sb->nodes.inv_mass[a] > 0.0f) {
                sb->nodes.vel_x[a] = ivp_soft_canon_f32(sb->nodes.vel_x[a] + fscale * rx * sb->nodes.inv_mass[a]);
                sb->nodes.vel_y[a] = ivp_soft_canon_f32(sb->nodes.vel_y[a] + fscale * ry * sb->nodes.inv_mass[a]);
                sb->nodes.vel_z[a] = ivp_soft_canon_f32(sb->nodes.vel_z[a] + fscale * rz * sb->nodes.inv_mass[a]);
            }
            if (sb->nodes.inv_mass[b] > 0.0f) {
                sb->nodes.vel_x[b] = ivp_soft_canon_f32(sb->nodes.vel_x[b] + fscale * rx * sb->nodes.inv_mass[b]);
                sb->nodes.vel_y[b] = ivp_soft_canon_f32(sb->nodes.vel_y[b] + fscale * ry * sb->nodes.inv_mass[b]);
                sb->nodes.vel_z[b] = ivp_soft_canon_f32(sb->nodes.vel_z[b] + fscale * rz * sb->nodes.inv_mass[b]);
            }
        }
        return;
    }

    for (uint32_t t = 0u; t < sb->active_tri_count; ++t) {
        if (sb->mesh->kind == IVP_SOFTBODY_CLOTH_SHELL && !sb->tri_alive[t]) continue;
        const uint32_t v0 = sb->tri_nodes[(size_t)t * 3u + 0u];
        const uint32_t v1 = sb->tri_nodes[(size_t)t * 3u + 1u];
        const uint32_t v2 = sb->tri_nodes[(size_t)t * 3u + 2u];

        const float e1x = (float)(sb->nodes.pos_x[v1] - sb->nodes.pos_x[v0]);
        const float e1y = (float)(sb->nodes.pos_y[v1] - sb->nodes.pos_y[v0]);
        const float e1z = (float)(sb->nodes.pos_z[v1] - sb->nodes.pos_z[v0]);
        const float e2x = (float)(sb->nodes.pos_x[v2] - sb->nodes.pos_x[v0]);
        const float e2y = (float)(sb->nodes.pos_y[v2] - sb->nodes.pos_y[v0]);
        const float e2z = (float)(sb->nodes.pos_z[v2] - sb->nodes.pos_z[v0]);
        float nx = e1y * e2z - e1z * e2y;
        float ny = e1z * e2x - e1x * e2z;
        float nz = e1x * e2y - e1y * e2x;
        const float area2 = sqrtf(nx * nx + ny * ny + nz * nz);
        if (area2 < 1.0e-8f) continue;
        const float area = 0.5f * area2;
        const float inv_a2 = 1.0f / area2;
        nx *= inv_a2; ny *= inv_a2; nz *= inv_a2;

        const float vx = (sb->nodes.vel_x[v0] + sb->nodes.vel_x[v1] + sb->nodes.vel_x[v2]) * (1.0f / 3.0f);
        const float vy = (sb->nodes.vel_y[v0] + sb->nodes.vel_y[v1] + sb->nodes.vel_y[v2]) * (1.0f / 3.0f);
        const float vz = (sb->nodes.vel_z[v0] + sb->nodes.vel_z[v1] + sb->nodes.vel_z[v2]) * (1.0f / 3.0f);
        const float rx = wx - vx, ry = wy - vy, rz = wz - vz;
        const float vn = rx * nx + ry * ny + rz * nz;
        const float spd = sqrtf(rx * rx + ry * ry + rz * rz);
        if (spd < 1.0e-6f) continue;

        /* Normal aerodynamic pressure + tangential lift/skin drag (axis-agnostic) */
        const float pn = half_rho_air * drag_c * area * vn * fabsf(vn);
        const float pt = half_rho_air * lift_c * area * spd;
        const float tx = rx - vn * nx;
        const float ty = ry - vn * ny;
        const float tz = rz - vn * nz;
        const float fx = (pn * nx + pt * tx) * (h / 3.0f);
        const float fy = (pn * ny + pt * ty) * (h / 3.0f);
        const float fz = (pn * nz + pt * tz) * (h / 3.0f);

        const uint32_t vs[3] = { v0, v1, v2 };
        for (int k = 0; k < 3; ++k) {
            const uint32_t vk = vs[k];
            const float w = sb->nodes.inv_mass[vk];
            if (w <= 0.0f) continue;
            sb->nodes.vel_x[vk] = ivp_soft_canon_f32(sb->nodes.vel_x[vk] + fx * w);
            sb->nodes.vel_y[vk] = ivp_soft_canon_f32(sb->nodes.vel_y[vk] + fy * w);
            sb->nodes.vel_z[vk] = ivp_soft_canon_f32(sb->nodes.vel_z[vk] + fz * w);
        }
    }
}

/* ── 1D Quaternion Cosserat Rod (Stretch-Shear + Darboux Bend-Twist) ────── */

static inline void soft_quat_normalize(float q[4])
{
    const float len = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (len > 1.0e-9f) {
        const float inv = 1.0f / len;
        q[0] = ivp_soft_canon_f32(q[0] * inv);
        q[1] = ivp_soft_canon_f32(q[1] * inv);
        q[2] = ivp_soft_canon_f32(q[2] * inv);
        q[3] = ivp_soft_canon_f32(q[3] * inv);
    } else {
        q[0] = 0.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 1.0f;
    }
}

static inline void soft_quat_mul(const float a[4], const float b[4], float out[4])
{
    out[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    out[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    out[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    out[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
}

/* Inverse rotational inertia of a segment */
static inline float soft_rod_quat_weight(const ivp_softbody_inst_t *sb, uint32_t e)
{
    const uint32_t *ev = sb->mesh->edge_indices + (size_t)e * 2u;
    float r = (float)sb->material.thickness;
    if (r < 0.002f) r = 0.002f;
    return 2.0f * (sb->nodes.inv_mass[ev[0]] + sb->nodes.inv_mass[ev[1]]) / (r * r);
}

static inline void soft_quat_axis_z(const float q[4], float d3[3])
{
    d3[0] = 2.0f * (q[0] * q[2] + q[3] * q[1]);
    d3[1] = 2.0f * (q[1] * q[2] - q[3] * q[0]);
    d3[2] = 1.0f - 2.0f * (q[0] * q[0] + q[1] * q[1]);
}

/* Turn q by a world-space rotation vector */
static void soft_quat_turn(float q[4], const float turn[3])
{
    const float angle = sqrtf(turn[0] * turn[0] + turn[1] * turn[1] + turn[2] * turn[2]);
    const float s = angle > 1.0e-4f ? (float)ivp_sind(0.5 * (double)angle) / angle : 0.5f;
    const float dq[4] = { s * turn[0], s * turn[1], s * turn[2],
                          angle > 1.0e-4f ? (float)ivp_cosd(0.5 * (double)angle) : 1.0f };
    float out[4];
    soft_quat_mul(dq, q, out);
    memcpy(q, out, sizeof(out));
    soft_quat_normalize(q);
}

/* Segments keep turning like the nodes keep moving; without it the frames lag
 * behind the nodes and brake every rotation. */
void ivp_soft_rod_predict(ivp_softbody_inst_t *sb, float h)
{
    if (sb->mesh->kind != IVP_SOFTBODY_COSSERAT_ROD || sb->mesh->edge_count == 0u) return;
    memcpy(sb->rod_sub_q, sb->rod_q, (size_t)sb->mesh->edge_count * 4u * sizeof(float));
    for (uint32_t e = 0u; e < sb->mesh->edge_count; ++e) {
        if (!sb->rod_edge_alive[e] || soft_rod_quat_weight(sb, e) <= 0.0f) continue;
        const float *w = sb->rod_omega + (size_t)e * 3u;
        float *q = sb->rod_q + (size_t)e * 4u;
        const float turn[3] = { h * w[0], h * w[1], h * w[2] };
        soft_quat_turn(q, turn);
    }
}

void ivp_soft_rod_update_velocity(ivp_softbody_inst_t *sb, float inv_h)
{
    if (sb->mesh->kind != IVP_SOFTBODY_COSSERAT_ROD) return;
    for (uint32_t e = 0u; e < sb->mesh->edge_count; ++e) {
        const float *q = sb->rod_q + (size_t)e * 4u;
        const float *p = sb->rod_sub_q + (size_t)e * 4u;
        const float back[4] = { -p[0], -p[1], -p[2], p[3] };
        float d[4];
        soft_quat_mul(q, back, d);
        const float len = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        const float half = d[3] < 0.0f ? (float)ivp_atan2d(-(double)len, -(double)d[3])
                                      : (float)ivp_atan2d((double)len, (double)d[3]);
        const float s = (len > 1.0e-4f ? 2.0f * half / len : (d[3] < 0.0f ? -2.0f : 2.0f)) * inv_h;
        for (int k = 0; k < 3; ++k) {
            sb->rod_omega[(size_t)e * 3u + (size_t)k] = ivp_soft_canon_f32(s * d[k]);
        }
    }
}

/* Factor the symmetric positive definite `m` = L L^T in place. */
static void soft_cholesky6(double m[36])
{
    for (int j = 0; j < 6; ++j) {
        double d = m[7 * j];
        for (int k = 0; k < j; ++k) d -= m[6 * j + k] * m[6 * j + k];
        d = sqrt(d > 1.0e-30 ? d : 1.0e-30);
        m[7 * j] = d;
        for (int i = j + 1; i < 6; ++i) {
            double v = m[6 * i + j];
            for (int k = 0; k < j; ++k) v -= m[6 * i + k] * m[6 * j + k];
            m[6 * i + j] = v / d;
        }
    }
}

static void soft_cholesky6_solve(const double m[36], double *x, int stride)
{
    for (int i = 0; i < 6; ++i) {
        double v = x[i * stride];
        for (int k = 0; k < i; ++k) v -= m[6 * i + k] * x[k * stride];
        x[i * stride] = v / m[7 * i];
    }
    for (int i = 5; i >= 0; --i) {
        double v = x[i * stride];
        for (int k = i + 1; k < 6; ++k) v -= m[6 * k + i] * x[k * stride];
        x[i * stride] = v / m[7 * i];
    }
}

static inline double soft_dot3_d(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/* [v]x */
static inline void soft_skew(const double v[3], double m[9])
{
    m[0] = 0.0;   m[1] = -v[2]; m[2] = v[1];
    m[3] = v[2];  m[4] = 0.0;   m[5] = -v[0];
    m[6] = -v[1]; m[7] = v[0];  m[8] = 0.0;
}

/* out = a b^T */
static inline void soft_mat3_mul_t(const double a[9], const double b[9], double out[9])
{
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) out[3 * i + j] = soft_dot3_d(a + 3 * i, b + 3 * j);
    }
}

/* Frames are light and follow their segment. One that is far off, as after a
 * hard blow, turns to it first: the constraints hold for small angles. */
static void soft_rod_align_frame(float q[4], const double t[3])
{
    float d3[3];
    soft_quat_axis_z(q, d3);
    const double d[3] = { (double)d3[0], (double)d3[1], (double)d3[2] };
    const double cos_tilt = soft_dot3_d(t, d);
    if (cos_tilt > 0.5) return;
    double axis[3] = { d[1] * t[2] - d[2] * t[1], d[2] * t[0] - d[0] * t[2], d[0] * t[1] - d[1] * t[0] };
    double len = sqrt(soft_dot3_d(axis, axis));
    double angle = ivp_atan2d(len, cos_tilt);
    if (len < 1.0e-6) {
        /* Opposite ways: turn about any axis */
        const int k = fabs(t[0]) < 0.7 ? 0 : 1;
        for (int m = 0; m < 3; ++m) axis[m] = (m == k ? 1.0 : 0.0) - t[k] * t[m];
        len = sqrt(soft_dot3_d(axis, axis));
        angle = 3.14159265358979323846;
    }
    const float turn[3] = { (float)(angle * axis[0] / len), (float)(angle * axis[1] / len),
                            (float)(angle * axis[2] / len) };
    soft_quat_turn(q, turn);
}

/* The constraints hold for small angles: a longer step is cut and repeated. */
#define SOFT_ROD_MAX_TURN  0.5
#define SOFT_ROD_SMALL_TURN 0.1
#define SOFT_ROD_MAX_STEPS 8

static void soft_rod_turn_frame(ivp_softbody_inst_t *sb, uint32_t e, double share, const double by[3])
{
    const float turn[3] = { (float)(share * by[0]), (float)(share * by[1]), (float)(share * by[2]) };
    if (turn[0] != 0.0f || turn[1] != 0.0f || turn[2] != 0.0f) soft_quat_turn(sb->rod_q + (size_t)e * 4u, turn);
}

/* Stretch-shear C = (x_b - x_a)/L0 - d3(q) of every segment and bend-twist
 * C = 2 Im(conj(q0) q1 - rest) of every joint, which is the angle between the
 * two frames. Passing corrections from joint to joint would take about as many
 * sweeps as the fourth power of the segment count to hold up a beam, so solve
 * (J W J^T + alpha) dl = -C for a whole chain of segments at once. Each segment
 * is coupled with its neighbours only, and the matrix is block tridiagonal. */
typedef struct soft_rod_step {
    float    h;
    uint32_t first;     /* first segment of the chain */
    uint32_t bend;      /* first joint that can belong to it */
    uint32_t chain;     /* number of this step, for the marks */
    uint32_t end;       /* out: behind its last segment */
    double   share;     /* out: how much of the step was taken */
    double   turn;      /* out: the largest turn of the full step */
} soft_rod_step_t;

static void soft_rod_solve_chain(ivp_softbody_inst_t *sb, soft_rod_step_t *step)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    const float h = step->h;
    const uint32_t first = step->first, chain = step->chain;
    uint32_t next_bend = step->bend;

    double E = (double)sb->material.youngs_modulus;
    if (E < 1.0) E = 1.0;
    double r = (double)sb->material.thickness;
    if (r < 0.002) r = 0.002;
    const double area_stiffness = E * 3.14159265358979323846 * r * r;
    const double k_bend = (double)sb->material.bending_stiffness;
    const double inv_h2 = 1.0 / ((double)h * (double)h);
    const double beta = fmin(1.0, fmax(0.0, (double)sb->material.strain_rate_damping));

    sb->rod_node_chain[mesh->edge_indices[(size_t)first * 2u]] = chain;

    /* Eliminate from the first segment to the last one. */
    ivp_soft_rod_joint_t before;
    memset(&before, 0, sizeof(before));
    uint32_t end = first;
    for (uint32_t e = first; e < mesh->edge_count; ++e) {
        const uint32_t a = mesh->edge_indices[(size_t)e * 2u + 0u];
        const uint32_t b = mesh->edge_indices[(size_t)e * 2u + 1u];
        /* A chain ends where the rod does, and where it meets itself. */
        if (!sb->rod_edge_alive[e] || sb->rod_node_chain[b] == chain ||
            (e > first && mesh->edge_indices[(size_t)e * 2u - 1u] != a)) break;
        sb->rod_node_chain[b] = chain;
        end = e + 1u;

        ivp_soft_rod_joint_t *joint = &sb->rod_joints[e];
        double *m = sb->rod_factor + (size_t)e * 36u;
        double *x = sb->rod_rhs + (size_t)e * 6u;
        memset(m, 0, 36u * sizeof(double));
        for (int k = 0; k < 6; ++k) x[k] = 0.0;
        float *q = sb->rod_q + (size_t)e * 4u;
        const float *p = sb->rod_sub_q + (size_t)e * 4u;

        const double wa = (double)sb->nodes.inv_mass[a], wb = (double)sb->nodes.inv_mass[b];
        const double w_node = wa + wb;
        joint->inv_len = 1.0 / (double)mesh->edge_rest_len[e];
        joint->w_turn = 4.0 * (double)soft_rod_quat_weight(sb, e);

        /* Stretch and shear */
        const double x_ab[3] = { (double)(sb->nodes.pos_x[b] - sb->nodes.pos_x[a]),
                                 (double)(sb->nodes.pos_y[b] - sb->nodes.pos_y[a]),
                                 (double)(sb->nodes.pos_z[b] - sb->nodes.pos_z[a]) };
        const double p_ab[3] = { (double)(sb->nodes.sub_prev_x[b] - sb->nodes.sub_prev_x[a]),
                                 (double)(sb->nodes.sub_prev_y[b] - sb->nodes.sub_prev_y[a]),
                                 (double)(sb->nodes.sub_prev_z[b] - sb->nodes.sub_prev_z[a]) };
        const double len = sqrt(soft_dot3_d(x_ab, x_ab));
        if (len > 1.0e-9 && joint->w_turn > 0.0) {
            const double t[3] = { x_ab[0] / len, x_ab[1] / len, x_ab[2] / len };
            soft_rod_align_frame(q, t);
        }
        float d3[3], p3[3];
        soft_quat_axis_z(q, d3);
        soft_quat_axis_z(p, p3);
        double skew[9];
        for (int k = 0; k < 3; ++k) joint->d3[k] = (double)d3[k];
        soft_skew(joint->d3, skew);
        const double alpha_ss = inv_h2 * joint->inv_len / area_stiffness;
        const double w_axis = w_node * joint->inv_len * joint->inv_len;
        for (int i = 0; i < 3; ++i) {
            for (int k = 0; k < 3; ++k) {
                m[6 * (i + 3) + k + 3] = (1.0 + beta) *
                    ((i == k ? w_axis : 0.0) + joint->w_turn * soft_dot3_d(skew + 3 * i, skew + 3 * k));
            }
            m[7 * (i + 3)] += alpha_ss;
            x[i + 3] = joint->d3[i] - x_ab[i] * joint->inv_len -
                       beta * ((x_ab[i] - p_ab[i]) * joint->inv_len - (joint->d3[i] - (double)p3[i])) -
                       alpha_ss * (double)sb->rod_lambda_ss[(size_t)e * 3u + (size_t)i];
        }

        /* Bend and twist against the segment before */
        memset(joint->bend, 0, sizeof(joint->bend));
        joint->lambda_bt = NULL;
        while (next_bend < mesh->rod_bend_count && mesh->rod_bends[next_bend].seg1 < e) next_bend++;
        const ivp_soft_rod_bend_t *rb = next_bend < mesh->rod_bend_count ? &mesh->rod_bends[next_bend] : NULL;
        const double w_before = rb ? 4.0 * (double)soft_rod_quat_weight(sb, rb->seg0) : 0.0;
        if (k_bend > 0.0 && rb && rb->seg1 == e && sb->rod_edge_alive[rb->seg0]) {
            const float *q0 = sb->rod_q + (size_t)rb->seg0 * 4u;
            const float *p0 = sb->rod_sub_q + (size_t)rb->seg0 * 4u;
            const float c0[4] = { -q0[0], -q0[1], -q0[2], q0[3] };
            const float pc[4] = { -p0[0], -p0[1], -p0[2], p0[3] };
            float omega[4], past[4];
            soft_quat_mul(c0, q, omega);
            soft_quat_mul(pc, p, past);
            float same_rest = 0.0f, same_past = 0.0f;
            for (int k = 0; k < 4; ++k) {
                same_rest += omega[k] * rb->rest_darboux[k];
                same_past += omega[k] * past[k];
            }
            /* q and -q are the same turn: take the shorter way */
            const double sign = same_rest >= 0.0f ? 1.0 : -1.0;
            const double psign = same_past >= 0.0f ? 1.0 : -1.0;

            /* d C = (w I - [v]x) R0^T turn, for omega = (v, w) */
            const double v[3] = { (double)omega[0], (double)omega[1], (double)omega[2] };
            double vx[9], rows[9];
            soft_skew(v, vx);
            for (int k = 0; k < 9; ++k) vx[k] = (k % 4 == 0 ? (double)omega[3] : 0.0) - vx[k];
            const double qx = (double)q0[0], qy = (double)q0[1], qz = (double)q0[2], qw = (double)q0[3];
            const double r0[9] = {
                1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz), 2.0 * (qx * qz + qw * qy),
                2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx),
                2.0 * (qx * qz - qw * qy), 2.0 * (qy * qz + qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy)
            };
            soft_mat3_mul_t(vx, r0, joint->bend);
            soft_mat3_mul_t(joint->bend, joint->bend, rows);
            const double alpha_bt = inv_h2 * (double)rb->mean_len / k_bend;
            double cross[9];
            soft_mat3_mul_t(joint->bend, skew, cross);
            for (int i = 0; i < 3; ++i) {
                for (int k = 0; k < 3; ++k) {
                    m[6 * i + k] = (1.0 + beta) * (joint->w_turn + w_before) * rows[3 * i + k];
                    const double c = (1.0 + beta) * joint->w_turn * cross[3 * i + k];
                    m[6 * i + k + 3] = c;
                    m[6 * (k + 3) + i] = c;
                }
                m[7 * i] += alpha_bt;
                x[i] = -2.0 * ((double)omega[i] - sign * (double)rb->rest_darboux[i]) -
                       2.0 * beta * ((double)omega[i] - psign * (double)past[i]) -
                       alpha_bt * (double)sb->rod_lambda_bt[(size_t)next_bend * 3u + (size_t)i];
            }
            joint->lambda_bt = sb->rod_lambda_bt + (size_t)next_bend * 3u;
        } else {
            for (int i = 0; i < 3; ++i) m[7 * i] = 1.0;
        }

        if (e > first) {
            /* Coupling u: rows of the segment before, columns of this one */
            double u[36], y[36];
            memset(u, 0, sizeof(u));
            double bb[9], sb0[9], skew0[9];
            soft_skew(before.d3, skew0);
            soft_mat3_mul_t(before.bend, joint->bend, bb);
            soft_mat3_mul_t(skew0, joint->bend, sb0);
            const double shared = (1.0 + beta) * wa * before.inv_len * joint->inv_len;
            for (int i = 0; i < 3; ++i) {
                for (int k = 0; k < 3; ++k) {
                    u[6 * i + k] = -(1.0 + beta) * before.w_turn * bb[3 * i + k];
                    u[6 * (i + 3) + k] = -(1.0 + beta) * before.w_turn * sb0[3 * i + k];
                }
                u[7 * (i + 3)] = -shared;
            }
            memcpy(y, u, sizeof(u));
            const double *m0 = m - 36, *x0 = x - 6;
            for (int k = 0; k < 6; ++k) soft_cholesky6_solve(m0, y + k, 6);
            for (int i = 0; i < 6; ++i) {
                for (int k = 0; k < 6; ++k) {
                    double v = 0.0;
                    for (int n = 0; n < 6; ++n) v += u[6 * n + i] * y[6 * n + k];
                    m[6 * i + k] -= v;
                }
                for (int n = 0; n < 6; ++n) x[i] -= u[6 * n + i] * x0[n];
            }
            memcpy(sb->rod_coupling + (size_t)e * 36u, y, sizeof(y));
        }
        soft_cholesky6(m);
        soft_cholesky6_solve(m, x, 1);
        before = *joint;
    }
    step->end = end;
    step->turn = 0.0;
    step->share = 1.0;
    if (end == first) return; /* both ends are one node */

    /* And back, which gives the multipliers */
    for (uint32_t e = end - 1u; e > first; --e) {
        const double *y = sb->rod_coupling + (size_t)e * 36u;
        const double *x1 = sb->rod_rhs + (size_t)e * 6u;
        double *x0 = sb->rod_rhs + (size_t)(e - 1u) * 6u;
        for (int i = 0; i < 6; ++i) {
            for (int k = 0; k < 6; ++k) x0[i] -= y[6 * i + k] * x1[k];
        }
    }

    /* turn = w J^T l: [d3]x^T s from the stretch and shear, and the two joints */
    for (uint32_t e = first; e < end; ++e) {
        ivp_soft_rod_joint_t *joint = &sb->rod_joints[e];
        const double *x = sb->rod_rhs + (size_t)e * 6u;
        const double *s = x + 3, *d = joint->d3;
        const double *next = e + 1u < end ? sb->rod_rhs + (size_t)(e + 1u) * 6u : NULL;
        double turn[3] = { s[1] * d[2] - s[2] * d[1], s[2] * d[0] - s[0] * d[2], s[0] * d[1] - s[1] * d[0] };
        for (int k = 0; k < 3; ++k) {
            for (int i = 0; i < 3; ++i) {
                turn[k] += joint->bend[3 * i + k] * x[i];
                if (next) turn[k] -= sb->rod_joints[e + 1u].bend[3 * i + k] * next[i];
            }
            joint->turn[k] = joint->w_turn * turn[k];
        }
        step->turn = fmax(step->turn, sqrt(soft_dot3_d(joint->turn, joint->turn)));
    }
    if (!(step->turn <= SOFT_ROD_MAX_TURN)) step->share = SOFT_ROD_MAX_TURN / step->turn;
    const double share = step->share;

    for (uint32_t e = first; e < end; ++e) {
        const ivp_soft_rod_joint_t *joint = &sb->rod_joints[e];
        const double *x = sb->rod_rhs + (size_t)e * 6u;
        const double *s = x + 3;
        const uint32_t ab[2] = { mesh->edge_indices[(size_t)e * 2u], mesh->edge_indices[(size_t)e * 2u + 1u] };
        for (int n = 0; n < 2; ++n) {
            const double w = (n ? share : -share) * (double)sb->nodes.inv_mass[ab[n]] * joint->inv_len;
            if (w == 0.0) continue;
            sb->nodes.pos_x[ab[n]] = ivp_soft_canon_real(sb->nodes.pos_x[ab[n]] + (ivp_real_t)(w * s[0]));
            sb->nodes.pos_y[ab[n]] = ivp_soft_canon_real(sb->nodes.pos_y[ab[n]] + (ivp_real_t)(w * s[1]));
            sb->nodes.pos_z[ab[n]] = ivp_soft_canon_real(sb->nodes.pos_z[ab[n]] + (ivp_real_t)(w * s[2]));
        }
        soft_rod_turn_frame(sb, e, share, joint->turn);
        float *lam = sb->rod_lambda_ss + (size_t)e * 3u;
        for (int k = 0; k < 3; ++k) lam[k] = ivp_soft_canon_f32(lam[k] + (float)(share * s[k]));
        if (joint->lambda_bt) {
            for (int k = 0; k < 3; ++k) {
                joint->lambda_bt[k] = ivp_soft_canon_f32(joint->lambda_bt[k] + (float)(share * x[k]));
            }
        }
    }
    /* The joint with the chain before turns its last segment too. */
    if (sb->rod_joints[first].lambda_bt) {
        const ivp_soft_rod_joint_t *joint = &sb->rod_joints[first];
        const double *x = sb->rod_rhs + (size_t)first * 6u;
        const double w = 4.0 * (double)soft_rod_quat_weight(sb, first - 1u);
        double turn[3] = { 0.0, 0.0, 0.0 };
        for (int k = 0; k < 3; ++k) {
            for (int i = 0; i < 3; ++i) turn[k] -= w * joint->bend[3 * i + k] * x[i];
        }
        soft_rod_turn_frame(sb, first - 1u, share, turn);
    }
}

static void soft_solve_cosserat_rod(ivp_softbody_inst_t *sb, float h)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    if (mesh->edge_count == 0u) return;
    memset(sb->rod_lambda_ss, 0, (size_t)mesh->edge_count * 3u * sizeof(float));
    if (mesh->rod_bend_count > 0u) {
        memset(sb->rod_lambda_bt, 0, (size_t)mesh->rod_bend_count * 3u * sizeof(float));
    }
    memset(sb->rod_node_chain, 0, (size_t)sb->nodes.count * sizeof(uint32_t));

    soft_rod_step_t step = { h, 0u, 0u, 0u, 0u, 1.0, 0.0 };
    while (step.first < mesh->edge_count) {
        if (!sb->rod_edge_alive[step.first]) {
            step.first++;
            continue;
        }
        while (step.bend < mesh->rod_bend_count && mesh->rod_bends[step.bend].seg1 < step.first) step.bend++;
        for (int i = 0; i < SOFT_ROD_MAX_STEPS; ++i) {
            step.chain++;
            soft_rod_solve_chain(sb, &step);
            if (step.turn <= SOFT_ROD_SMALL_TURN) break;
        }
        step.first = step.end > step.first ? step.end : step.first + 1u;
    }
}

void ivp_soft_solve_internal_substep(ivp_soft_system_t *sys,
                                     ivp_softbody_inst_t *sb,
                                     float h,
                                     bool allow_inner_parallel)
{
    switch (sb->mesh->kind) {
    case IVP_SOFTBODY_TET_VOLUME:
        soft_solve_tets(sys, sb, h, allow_inner_parallel);
        break;
    case IVP_SOFTBODY_CLOTH_SHELL:
        soft_solve_cloth(sb, h);
        break;
    case IVP_SOFTBODY_COSSERAT_ROD:
        soft_solve_cosserat_rod(sb, h);
        break;
    }
}

/* ── Soft-soft Coulomb friction helper ─────────────────── */

static inline void soft_apply_vertex_tri_coulomb(
    ivp_softbody_inst_t *sb_v,
    uint32_t vq,
    ivp_softbody_inst_t *sb_t,
    const uint32_t tri[3],
    const float bary[3],
    const float n[3],
    float pen,
    float wq,
    const float ws[3],
    float w_eff,
    float mu_fric)
{
    if (mu_fric <= 0.0f) return;
    const float dpx = (float)(sb_v->nodes.pos_x[vq] - sb_v->nodes.sub_prev_x[vq]) -
                      (bary[0] * (float)(sb_t->nodes.pos_x[tri[0]] - sb_t->nodes.sub_prev_x[tri[0]]) +
                       bary[1] * (float)(sb_t->nodes.pos_x[tri[1]] - sb_t->nodes.sub_prev_x[tri[1]]) +
                       bary[2] * (float)(sb_t->nodes.pos_x[tri[2]] - sb_t->nodes.sub_prev_x[tri[2]]));
    const float dpy = (float)(sb_v->nodes.pos_y[vq] - sb_v->nodes.sub_prev_y[vq]) -
                      (bary[0] * (float)(sb_t->nodes.pos_y[tri[0]] - sb_t->nodes.sub_prev_y[tri[0]]) +
                       bary[1] * (float)(sb_t->nodes.pos_y[tri[1]] - sb_t->nodes.sub_prev_y[tri[1]]) +
                       bary[2] * (float)(sb_t->nodes.pos_y[tri[2]] - sb_t->nodes.sub_prev_y[tri[2]]));
    const float dpz = (float)(sb_v->nodes.pos_z[vq] - sb_v->nodes.sub_prev_z[vq]) -
                      (bary[0] * (float)(sb_t->nodes.pos_z[tri[0]] - sb_t->nodes.sub_prev_z[tri[0]]) +
                       bary[1] * (float)(sb_t->nodes.pos_z[tri[1]] - sb_t->nodes.sub_prev_z[tri[1]]) +
                       bary[2] * (float)(sb_t->nodes.pos_z[tri[2]] - sb_t->nodes.sub_prev_z[tri[2]]));
    const float dn = dpx * n[0] + dpy * n[1] + dpz * n[2];
    const float tx = dpx - dn * n[0];
    const float ty = dpy - dn * n[1];
    const float tz = dpz - dn * n[2];
    const float tlen = sqrtf(tx * tx + ty * ty + tz * tz);
    if (tlen <= 1.0e-7f) return;

    const float max_t = mu_fric * pen;
    const float scale = tlen <= max_t ? 1.0f : (max_t / tlen);
    const float f_lam = scale / w_eff;
    if (wq > 0.0f) {
        sb_v->nodes.pos_x[vq] = ivp_soft_canon_real(sb_v->nodes.pos_x[vq] - (ivp_real_t)(wq * f_lam * tx));
        sb_v->nodes.pos_y[vq] = ivp_soft_canon_real(sb_v->nodes.pos_y[vq] - (ivp_real_t)(wq * f_lam * ty));
        sb_v->nodes.pos_z[vq] = ivp_soft_canon_real(sb_v->nodes.pos_z[vq] - (ivp_real_t)(wq * f_lam * tz));
    }
    for (int k = 0; k < 3; ++k) {
        if (ws[k] <= 0.0f) continue;
        const uint32_t vk = tri[k];
        const float s = ws[k] * bary[k] * f_lam;
        sb_t->nodes.pos_x[vk] = ivp_soft_canon_real(sb_t->nodes.pos_x[vk] + (ivp_real_t)(s * tx));
        sb_t->nodes.pos_y[vk] = ivp_soft_canon_real(sb_t->nodes.pos_y[vk] + (ivp_real_t)(s * ty));
        sb_t->nodes.pos_z[vk] = ivp_soft_canon_real(sb_t->nodes.pos_z[vk] + (ivp_real_t)(s * tz));
    }
}

static bool soft_tet_has_positive_vol(const ivp_softbody_inst_t *sb, uint32_t t)
{
    if (!sb->tet_nodes || t >= sb->mesh->tet_count) return true;
    const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
    const double x0 = (double)sb->nodes.pos_x[tv[0]];
    const double y0 = (double)sb->nodes.pos_y[tv[0]];
    const double z0 = (double)sb->nodes.pos_z[tv[0]];
    const double ax = (double)sb->nodes.pos_x[tv[1]] - x0;
    const double ay = (double)sb->nodes.pos_y[tv[1]] - y0;
    const double az = (double)sb->nodes.pos_z[tv[1]] - z0;
    const double bx = (double)sb->nodes.pos_x[tv[2]] - x0;
    const double by = (double)sb->nodes.pos_y[tv[2]] - y0;
    const double bz = (double)sb->nodes.pos_z[tv[2]] - z0;
    const double cx = (double)sb->nodes.pos_x[tv[3]] - x0;
    const double cy = (double)sb->nodes.pos_y[tv[3]] - y0;
    const double cz = (double)sb->nodes.pos_z[tv[3]] - z0;
    const double det = ax * (by * cz - bz * cy) -
                       ay * (bx * cz - bz * cx) +
                       az * (bx * cy - by * cx);
    return det > 0.0;
}

/* ── Nodes of one body against the surface of a tetrahedral one ─────────── */

static bool soft_node_is_in_tet(const double p[3], const ivp_softbody_inst_t *sb, uint32_t t)
{
    const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
    double x[4][3], lo[3], hi[3];
    if (!sb->tet_alive[t]) return false;
    for (int i = 0; i < 4; ++i) {
        x[i][0] = (double)sb->nodes.pos_x[tv[i]] - p[0];
        x[i][1] = (double)sb->nodes.pos_y[tv[i]] - p[1];
        x[i][2] = (double)sb->nodes.pos_z[tv[i]] - p[2];
        for (int k = 0; k < 3; ++k) {
            lo[k] = i == 0 || x[i][k] < lo[k] ? x[i][k] : lo[k];
            hi[k] = i == 0 || x[i][k] > hi[k] ? x[i][k] : hi[k];
        }
    }
    for (int k = 0; k < 3; ++k) {
        if (lo[k] > 0.0 || hi[k] < 0.0) return false;
    }
    /* The volumes that the node spans with the four faces have the same sign. */
    static const uint8_t face[4][3] = { { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 } };
    double vol[4], sum = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double *a = x[face[i][0]], *b = x[face[i][1]], *c = x[face[i][2]];
        vol[i] = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) +
                 a[2] * (b[0] * c[1] - b[1] * c[0]);
        sum += vol[i];
    }
    for (int i = 0; i < 4; ++i) {
        if (vol[i] * sum < -1.0e-6 * sum * sum) return false;
    }
    return true;
}

#define IVP_SOFT_NEAR_TRIS 256u

/* `guess`: the tetrahedron that it is most likely in */
static bool soft_node_is_in_tets(const ivp_softbody_inst_t *sb_v, uint32_t v,
                                 const ivp_softbody_inst_t *sb, uint32_t guess)
{
    const double p[3] = {
        (double)sb_v->nodes.pos_x[v], (double)sb_v->nodes.pos_y[v], (double)sb_v->nodes.pos_z[v]
    };
    if (soft_node_is_in_tet(p, sb, guess)) return true;
    for (uint32_t t = 0u; t < sb->mesh->tet_count; ++t) {
        if (soft_node_is_in_tet(p, sb, t)) return true;
    }
    return false;
}

bool ivp_soft_push_nodes_out_of_tets(ivp_softbody_inst_t *sb_v, ivp_softbody_inst_t *sb_t,
                                     float min_dist, float mu_fric, bool from_inside,
                                     const double *through)
{
    bool moved = false;
    if (sb_t->active_tri_count == 0u || sb_v->nodes.count == 0u) return false;

    /* Compute live AABB of sb_t to prune non-overlapping nodes of sb_v */
    float tmin[3] = { 1.0e30f, 1.0e30f, 1.0e30f };
    float tmax[3] = { -1.0e30f, -1.0e30f, -1.0e30f };
    for (uint32_t i = 0u; i < sb_t->nodes.count; ++i) {
        const float x = (float)sb_t->nodes.pos_x[i];
        const float y = (float)sb_t->nodes.pos_y[i];
        const float z = (float)sb_t->nodes.pos_z[i];
        if (x < tmin[0]) tmin[0] = x;
        if (y < tmin[1]) tmin[1] = y;
        if (z < tmin[2]) tmin[2] = z;
        if (x > tmax[0]) tmax[0] = x;
        if (y > tmax[1]) tmax[1] = y;
        if (z > tmax[2]) tmax[2] = z;
    }

    const bool check_owner_tet = sb_t->tri_owner_tet != NULL;
    const float max_inside = min_dist * 2.5f;
    const float pad = max_inside;
    const float pad2 = pad * pad;
    /* The boxes of the tree reach farther, so that they hold while the nodes move a little. */
    const float reach = 1.25f * pad;
    bool boxes_hold = false;
    uint32_t near_tris[IVP_SOFT_NEAR_TRIS];

    for (uint32_t vq = 0u; vq < sb_v->nodes.count; ++vq) {
        const float px = (float)sb_v->nodes.pos_x[vq];
        const float py = (float)sb_v->nodes.pos_y[vq];
        const float pz = (float)sb_v->nodes.pos_z[vq];
        if (px + pad < tmin[0] || px - pad > tmax[0] ||
            py + pad < tmin[1] || py - pad > tmax[1] ||
            pz + pad < tmin[2] || pz - pad > tmax[2]) {
            continue;
        }

        const float wq = sb_v->nodes.inv_mass[vq];

        /* Find the single CLOSEST surface triangle on sb_t (minimum d2).
         * Picking the closest triangle rather than maximum penetration avoids
         * false deep-penetration projections against distant perpendicular faces. */
        bool found = false;
        float best_d2 = pad2;
        float best_signed_d = 0.0f;
        uint32_t best_ti = 0u;
        float best_dx[3] = { 0.0f, 0.0f, 0.0f };
        float best_fn[3] = { 0.0f, 1.0f, 0.0f };
        float best_bary[3] = { 1.0f, 0.0f, 0.0f };
        uint32_t best_tri[3] = { 0u, 0u, 0u };

        if (!boxes_hold) {
            ivp_dqbvh_refit(sb_t, reach);
            sb_t->boxes_margin = -1.0f; /* not the ones of the collision passes */
            boxes_hold = true;
        }
        const float at[3] = { px, py, pz };
        uint32_t near_count;
        const bool listed = ivp_dqbvh_collect_at(sb_t, at, near_tris, IVP_SOFT_NEAR_TRIS, &near_count);
        if (!listed) near_count = sb_t->active_tri_count;

        for (uint32_t ni = 0u; ni < near_count; ++ni) {
            const uint32_t ti = listed ? near_tris[ni] : ni;
            if (check_owner_tet && !soft_tet_has_positive_vol(sb_t, sb_t->tri_owner_tet[ti])) {
                continue;
            }
            const uint32_t *tv = sb_t->tri_nodes + (size_t)ti * 3u;
            const float ax = (float)sb_t->nodes.pos_x[tv[0]];
            const float ay = (float)sb_t->nodes.pos_y[tv[0]];
            const float az = (float)sb_t->nodes.pos_z[tv[0]];
            const float bx = (float)sb_t->nodes.pos_x[tv[1]];
            const float by = (float)sb_t->nodes.pos_y[tv[1]];
            const float bz = (float)sb_t->nodes.pos_z[tv[1]];
            const float cx = (float)sb_t->nodes.pos_x[tv[2]];
            const float cy = (float)sb_t->nodes.pos_y[tv[2]];
            const float cz = (float)sb_t->nodes.pos_z[tv[2]];

            float mnx = ax < bx ? ax : bx; if (cx < mnx) mnx = cx;
            float mxx = ax > bx ? ax : bx; if (cx > mxx) mxx = cx;
            if (px + pad < mnx || px - pad > mxx) continue;
            float mny = ay < by ? ay : by; if (cy < mny) mny = cy;
            float mxy = ay > by ? ay : by; if (cy > mxy) mxy = cy;
            if (py + pad < mny || py - pad > mxy) continue;
            float mnz = az < bz ? az : bz; if (cz < mnz) mnz = cz;
            float mxz = az > bz ? az : bz; if (cz > mxz) mxz = cz;
            if (pz + pad < mnz || pz - pad > mxz) continue;

            const float a[3] = { 0.0f, 0.0f, 0.0f };
            const float b[3] = { bx - ax, by - ay, bz - az };
            const float c[3] = { cx - ax, cy - ay, cz - az };
            const float p[3] = { px - ax, py - ay, pz - az };
            float bary[3], closest[3];
            ivp_soft_closest_pt_tri_f(p, a, b, c, bary, closest);

            const float dx = p[0] - closest[0];
            const float dy = p[1] - closest[1];
            const float dz = p[2] - closest[2];
            const float d2 = dx * dx + dy * dy + dz * dz;
            if (d2 > best_d2 + 1.0e-7f) continue;

            /* Outward face normal: for TET_VOLUME, k_nh_tet_face_verts is inward-CW
             * so (c - a) x (b - a) points strictly outward! */
            float fnx = c[1] * b[2] - c[2] * b[1];
            float fny = c[2] * b[0] - c[0] * b[2];
            float fnz = c[0] * b[1] - c[1] * b[0];
            const float fnl = sqrtf(fnx * fnx + fny * fny + fnz * fnz);
            if (fnl < 1.0e-8f) continue;
            fnx /= fnl; fny /= fnl; fnz /= fnl;

            const float signed_d = dx * fnx + dy * fny + dz * fnz;
            const bool strictly_closer = (!found || d2 < best_d2 - 1.0e-7f);
            /* On distance ties at shared edges/corners, prefer outside faces (signed_d >= 0).
             * What is not closer is a tie here: comparing the difference again would leave a
             * gap from rounding, where a node beside the body seems to be behind its top. */
            const bool better_tie = signed_d > best_signed_d;
            if (strictly_closer || better_tie) {
                found = true;
                best_d2 = d2;
                best_ti = ti;
                best_signed_d = signed_d;
                best_dx[0] = dx; best_dx[1] = dy; best_dx[2] = dz;
                best_fn[0] = fnx; best_fn[1] = fny; best_fn[2] = fnz;
                best_bary[0] = bary[0]; best_bary[1] = bary[1]; best_bary[2] = bary[2];
                best_tri[0] = tv[0]; best_tri[1] = tv[1]; best_tri[2] = tv[2];
            }
        }

        if (!found) continue;

        const float dist = sqrtf(best_d2);
        float best_pen = 0.0f;
        float best_n[3] = { best_fn[0], best_fn[1], best_fn[2] };

        if (best_signed_d < -1.0e-5f) {
            /* Node penetrated behind its closest exterior face: push out along +fn. In a body
             * that is crushed so that tetrahedra are turned over, it can also be outside. */
            if (from_inside && dist < max_inside &&
                soft_node_is_in_tets(sb_v, vq, sb_t, check_owner_tet ? sb_t->tri_owner_tet[best_ti] : 0u)) {
                best_pen = min_dist + dist;
            }
        } else if (dist < min_dist) {
            if (dist > 1.0e-6f) {
                best_n[0] = best_dx[0] / dist;
                best_n[1] = best_dx[1] / dist;
                best_n[2] = best_dx[2] / dist;
            }
            best_pen = min_dist - dist;
        }

        if (best_pen <= 0.0f) continue;
        if (through && (double)best_n[0] * through[0] + (double)best_n[1] * through[1] +
                       (double)best_n[2] * through[2] < -IVP_SOFT_LED_BLOCKED) continue;

        const float w0 = sb_t->nodes.inv_mass[best_tri[0]];
        const float w1 = sb_t->nodes.inv_mass[best_tri[1]];
        const float w2 = sb_t->nodes.inv_mass[best_tri[2]];
        const float w_eff = wq + best_bary[0] * best_bary[0] * w0 +
                                 best_bary[1] * best_bary[1] * w1 +
                                 best_bary[2] * best_bary[2] * w2;
        if (w_eff <= 1.0e-12f) continue;
        const float lam = best_pen / w_eff;
        moved = true;

        /* A cloth or a rod that was much too close before the substep, as when it comes out of the
         * body, does not gain speed: the previous positions move along. */
        float quiet = 0.0f;
        if (sb_v->mesh->kind != IVP_SOFTBODY_TET_VOLUME) {
            float gap = 0.0f;
            for (int k = 0; k < 3; ++k) {
                const uint32_t v = best_tri[k];
                gap += best_bary[k] *
                       ((float)(sb_v->nodes.sub_prev_x[vq] - sb_t->nodes.sub_prev_x[v]) * best_n[0] +
                        (float)(sb_v->nodes.sub_prev_y[vq] - sb_t->nodes.sub_prev_y[v]) * best_n[1] +
                        (float)(sb_v->nodes.sub_prev_z[vq] - sb_t->nodes.sub_prev_z[v]) * best_n[2]);
            }
            if (gap < 0.5f * min_dist) quiet = (min_dist - gap) / best_pen;
            if (quiet > 1.0f) quiet = 1.0f;
        }

        if (wq > 0.0f) {
            sb_v->nodes.pos_x[vq] = ivp_soft_canon_real(sb_v->nodes.pos_x[vq] + (ivp_real_t)(wq * lam * best_n[0]));
            sb_v->nodes.pos_y[vq] = ivp_soft_canon_real(sb_v->nodes.pos_y[vq] + (ivp_real_t)(wq * lam * best_n[1]));
            sb_v->nodes.pos_z[vq] = ivp_soft_canon_real(sb_v->nodes.pos_z[vq] + (ivp_real_t)(wq * lam * best_n[2]));
            sb_v->nodes.sub_prev_x[vq] = ivp_soft_canon_real(sb_v->nodes.sub_prev_x[vq] + (ivp_real_t)(quiet * wq * lam * best_n[0]));
            sb_v->nodes.sub_prev_y[vq] = ivp_soft_canon_real(sb_v->nodes.sub_prev_y[vq] + (ivp_real_t)(quiet * wq * lam * best_n[1]));
            sb_v->nodes.sub_prev_z[vq] = ivp_soft_canon_real(sb_v->nodes.sub_prev_z[vq] + (ivp_real_t)(quiet * wq * lam * best_n[2]));
        }
        const float ws[3] = { w0, w1, w2 };
        for (int k = 0; k < 3; ++k) {
            if (ws[k] <= 0.0f) continue;
            const uint32_t vk = best_tri[k];
            /* Close to a pinned node the others have small weights only. */
            const float s = fminf(ws[k] * best_bary[k] * lam, IVP_SOFT_MAX_LEVER * best_pen);
            sb_t->nodes.pos_x[vk] = ivp_soft_canon_real(sb_t->nodes.pos_x[vk] - (ivp_real_t)(s * best_n[0]));
            sb_t->nodes.pos_y[vk] = ivp_soft_canon_real(sb_t->nodes.pos_y[vk] - (ivp_real_t)(s * best_n[1]));
            sb_t->nodes.pos_z[vk] = ivp_soft_canon_real(sb_t->nodes.pos_z[vk] - (ivp_real_t)(s * best_n[2]));
            sb_t->nodes.sub_prev_x[vk] = ivp_soft_canon_real(sb_t->nodes.sub_prev_x[vk] - (ivp_real_t)(quiet * s * best_n[0]));
            sb_t->nodes.sub_prev_y[vk] = ivp_soft_canon_real(sb_t->nodes.sub_prev_y[vk] - (ivp_real_t)(quiet * s * best_n[1]));
            sb_t->nodes.sub_prev_z[vk] = ivp_soft_canon_real(sb_t->nodes.sub_prev_z[vk] - (ivp_real_t)(quiet * s * best_n[2]));
        }


        /* Coulomb tangential friction between Soft A and Soft B */
        soft_apply_vertex_tri_coulomb(sb_v, vq, sb_t, best_tri, best_bary,
                                      best_n, best_pen, wq, ws, w_eff, mu_fric);
        for (int k = 0; k < 3; ++k) {
            const uint32_t vk = best_tri[k];
            const float *box = sb_t->qbvh.node_boxes + (size_t)vk * IVP_SOFT_BOX_STRIDE;
            const float x[3] = { (float)sb_t->nodes.pos_x[vk], (float)sb_t->nodes.pos_y[vk], (float)sb_t->nodes.pos_z[vk] };
            for (int m = 0; m < 3; ++m) {
                if (x[m] - pad < box[m] || x[m] + pad > box[m + 4]) boxes_hold = false;
            }
        }
    }
    return moved;
}

/* ── Principal tensile stress evaluation & fracture ─────────────────────── */

/* Largest eigenvalue of symmetric 3x3 matrix C = F^T F (closed-form Cardano). */
static float soft_sym3x3_max_eigenvalue(float c00, float c11, float c22,
                                        float c01, float c02, float c12)
{
    const float p1 = c01 * c01 + c02 * c02 + c12 * c12;
    if (p1 < 1.0e-12f) {
        float mx = c00 > c11 ? c00 : c11;
        return c22 > mx ? c22 : mx;
    }
    const float q = (c00 + c11 + c22) * (1.0f / 3.0f);
    const float b00 = c00 - q;
    const float b11 = c11 - q;
    const float b22 = c22 - q;
    const float p2 = b00 * b00 + b11 * b11 + b22 * b22 + 2.0f * p1;
    const float p = sqrtf(p2 * (1.0f / 6.0f));
    if (p < 1.0e-12f) return q;
    const float inv_p = 1.0f / p;
    const float d00 = b00 * inv_p, d11 = b11 * inv_p, d22 = b22 * inv_p;
    const float d01 = c01 * inv_p, d02 = c02 * inv_p, d12 = c12 * inv_p;
    const float det_b = d00 * (d11 * d22 - d12 * d12) -
                        d01 * (d01 * d22 - d12 * d02) +
                        d02 * (d01 * d12 - d11 * d02);
    float r = 0.5f * det_b;
    if (r < -1.0f) r = -1.0f;
    if (r > 1.0f) r = 1.0f;
    const float phi = acosf(r) * (1.0f / 3.0f);
    return q + 2.0f * p * cosf(phi);
}

static uint32_t soft_clone_node(ivp_softbody_inst_t *sb, uint32_t src_node)
{
    if (sb->nodes.count >= sb->nodes.capacity) return src_node;
    const uint32_t nid = sb->nodes.count++;
    sb->nodes.last_psi_x[nid] = sb->nodes.last_psi_x[src_node];
    sb->nodes.last_psi_y[nid] = sb->nodes.last_psi_y[src_node];
    sb->nodes.last_psi_z[nid] = sb->nodes.last_psi_z[src_node];
    sb->nodes.pos_x[nid] = sb->nodes.pos_x[src_node];
    sb->nodes.pos_y[nid] = sb->nodes.pos_y[src_node];
    sb->nodes.pos_z[nid] = sb->nodes.pos_z[src_node];
    sb->nodes.sub_prev_x[nid] = sb->nodes.sub_prev_x[src_node];
    sb->nodes.sub_prev_y[nid] = sb->nodes.sub_prev_y[src_node];
    sb->nodes.sub_prev_z[nid] = sb->nodes.sub_prev_z[src_node];
    sb->nodes.interp_x[nid] = sb->nodes.interp_x[src_node];
    sb->nodes.interp_y[nid] = sb->nodes.interp_y[src_node];
    sb->nodes.interp_z[nid] = sb->nodes.interp_z[src_node];
    sb->nodes.vel_x[nid] = sb->nodes.vel_x[src_node];
    sb->nodes.vel_y[nid] = sb->nodes.vel_y[src_node];
    sb->nodes.vel_z[nid] = sb->nodes.vel_z[src_node];

    /* Conserve mass across the split: m_src -> m_src/2 + m_src/2 (inv_mass *= 2).
     * Never freeze the detached cloned node even when src_node was pinned. */
    float split_inv_m = sb->nodes.rest_inv_mass[src_node] * 2.0f;
    if (split_inv_m > 1.0e6f) split_inv_m = 1.0e6f;
    split_inv_m = ivp_soft_canon_f32(split_inv_m);
    sb->nodes.rest_inv_mass[src_node] = split_inv_m;
    if (!sb->nodes.pinned_mask[src_node]) {
        sb->nodes.inv_mass[src_node] = split_inv_m;
    }
    sb->nodes.rest_inv_mass[nid] = split_inv_m;
    sb->nodes.inv_mass[nid] = split_inv_m;
    sb->nodes.pinned_mask[nid] = 0u;
    sb->nodes.orig_node_id[nid] = sb->nodes.orig_node_id[src_node];
    return nid;
}

static bool soft_tet_contains_vertex(const uint32_t tv[4], uint32_t v)
{
    return tv[0] == v || tv[1] == v || tv[2] == v || tv[3] == v;
}

static void soft_rebuild_tet_surface_tris(ivp_softbody_inst_t *sb)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    uint32_t out = 0u;
    for (uint32_t t = 0u; t < mesh->tet_count; ++t) {
        if (!sb->tet_alive[t]) continue;
        const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
        for (uint32_t f = 0u; f < 4u; ++f) {
            const uint32_t fa = tv[k_ivp_soft_tet_face_verts[f][0]];
            const uint32_t fb = tv[k_ivp_soft_tet_face_verts[f][1]];
            const uint32_t fc = tv[k_ivp_soft_tet_face_verts[f][2]];
            const int32_t nb = mesh->tet_neighbors[(size_t)t * 4u + f];
            bool exposed = (nb < 0) || (!sb->tet_alive[(uint32_t)nb]);
            if (!exposed) {
                /* A split vertex detaches face f from its former neighbor nb. */
                const uint32_t *nbv = sb->tet_nodes + (size_t)(uint32_t)nb * 4u;
                if (!soft_tet_contains_vertex(nbv, fa) ||
                    !soft_tet_contains_vertex(nbv, fb) ||
                    !soft_tet_contains_vertex(nbv, fc)) {
                    exposed = true;
                }
            }
            if (exposed && out < sb->tri_cap) {
                sb->tri_nodes[(size_t)out * 3u + 0u] = fa;
                sb->tri_nodes[(size_t)out * 3u + 1u] = fb;
                sb->tri_nodes[(size_t)out * 3u + 2u] = fc;
                sb->tri_owner_tet[out] = t;
                out++;
            }
        }
    }
    sb->active_tri_count = out;
    sb->qbvh_topology_dirty = true;
}

static void soft_rebuild_tet_coloring(ivp_softbody_inst_t *sb)
{
    const uint32_t tc = sb->mesh->tet_count;
    if (!sb->dyn_tet_order || !sb->dyn_tet_offsets || tc == 0u) return;

    const uint32_t max_bits = 32768u;
    if (tc > max_bits || sb->nodes.capacity > max_bits) {
        /* Conservative race-free fallback: 1 surviving tet per color */
        uint32_t color = 0u;
        sb->dyn_tet_offsets[0] = 0u;
        for (uint32_t t = 0u; t < tc; ++t) {
            if (!sb->tet_alive[t]) continue;
            sb->dyn_tet_order[color] = t;
            color++;
            sb->dyn_tet_offsets[color] = color;
        }
        sb->dyn_tet_color_count = color;
        sb->has_dyn_tet_colors = true;
        return;
    }

    uint64_t placed_tet[512];
    uint64_t used_node[512];
    const size_t tet_words = ((size_t)tc + 63u) / 64u;
    const size_t node_words = ((size_t)sb->nodes.capacity + 63u) / 64u;
    memset(placed_tet, 0, tet_words * sizeof(uint64_t));

    uint32_t remaining = 0u;
    for (uint32_t t = 0u; t < tc; ++t) {
        if (sb->tet_alive[t]) remaining++;
    }

    uint32_t out_pos = 0u;
    uint32_t color = 0u;
    sb->dyn_tet_offsets[0] = 0u;
    while (remaining > 0u && color < tc) {
        memset(used_node, 0, node_words * sizeof(uint64_t));
        for (uint32_t t = 0u; t < tc; ++t) {
            if (!sb->tet_alive[t]) continue;
            if ((placed_tet[t >> 6] & (1ULL << (t & 63u))) != 0ULL) continue;
            const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
            if ((used_node[tv[0] >> 6] & (1ULL << (tv[0] & 63u))) != 0ULL ||
                (used_node[tv[1] >> 6] & (1ULL << (tv[1] & 63u))) != 0ULL ||
                (used_node[tv[2] >> 6] & (1ULL << (tv[2] & 63u))) != 0ULL ||
                (used_node[tv[3] >> 6] & (1ULL << (tv[3] & 63u))) != 0ULL) {
                continue;
            }
            placed_tet[t >> 6] |= (1ULL << (t & 63u));
            used_node[tv[0] >> 6] |= (1ULL << (tv[0] & 63u));
            used_node[tv[1] >> 6] |= (1ULL << (tv[1] & 63u));
            used_node[tv[2] >> 6] |= (1ULL << (tv[2] & 63u));
            used_node[tv[3] >> 6] |= (1ULL << (tv[3] & 63u));
            sb->dyn_tet_order[out_pos++] = t;
            remaining--;
        }
        color++;
        sb->dyn_tet_offsets[color] = out_pos;
    }
    sb->dyn_tet_color_count = color;
    sb->has_dyn_tet_colors = true;
}

static void soft_refresh_cloth_bends(ivp_softbody_inst_t *sb)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    for (uint32_t b = 0u; b < mesh->bend_count; ++b) {
        if (!sb->bend_alive[b]) continue;
        const ivp_soft_bend_pair_t *bp = &mesh->bends[b];
        if (!sb->tri_alive[bp->tri_a] || !sb->tri_alive[bp->tri_b]) {
            sb->bend_alive[b] = 0u;
            continue;
        }
        const uint32_t *ta = sb->tri_nodes + (size_t)bp->tri_a * 3u;
        const uint32_t *tb = sb->tri_nodes + (size_t)bp->tri_b * 3u;
        uint32_t shared[2] = { 0u, 0u };
        uint32_t n_shared = 0u;
        uint32_t opp_a = ta[0];
        for (int i = 0; i < 3; ++i) {
            bool in_b = (ta[i] == tb[0] || ta[i] == tb[1] || ta[i] == tb[2]);
            if (in_b) {
                if (n_shared < 2u) shared[n_shared] = ta[i];
                n_shared++;
            } else {
                opp_a = ta[i];
            }
        }
        if (n_shared != 2u) {
            /* Vertex split disconnected this dihedral hinge. */
            sb->bend_alive[b] = 0u;
            continue;
        }
        uint32_t opp_b = tb[0];
        for (int j = 0; j < 3; ++j) {
            if (tb[j] != shared[0] && tb[j] != shared[1]) {
                opp_b = tb[j];
                break;
            }
        }
        uint32_t *bv = sb->bend_nodes + (size_t)b * 4u;
        if (sb->nodes.orig_node_id[shared[0]] == bp->v0 &&
            sb->nodes.orig_node_id[shared[1]] == bp->v1) {
            bv[0] = shared[0];
            bv[1] = shared[1];
        } else {
            bv[0] = shared[1];
            bv[1] = shared[0];
        }
        bv[2] = opp_a;
        bv[3] = opp_b;
    }
}

/* The node of a torn edge to split; UINT32_MAX if both are held in place, since
 * a split would let intact elements off the pin or the anchor. */
static uint32_t soft_pick_split_node(const ivp_soft_system_t *sys, const ivp_softbody_inst_t *sb,
                                     uint32_t va, uint32_t vb)
{
    const uint32_t node[2] = { va, vb };
    for (int i = 0; i < 2; ++i) {
        bool held = sb->nodes.pinned_mask[node[i]] != 0u || sb->nodes.inv_mass[node[i]] <= 0.0f;
        /* Only inspect this softbody's island-owned active_anchors slice so
         * parallel islands tearing concurrently never read foreign anchor flags. */
        if (sb->active_anchors) {
            for (uint32_t a = 0u; a < sb->active_anchor_count && !held; ++a) {
                const ivp_soft_anchor_t *anc = &sys->anchors[sb->active_anchors[a]];
                held = anc->alive && !anc->broken_pending && anc->node_index == node[i];
            }
        } else {
            for (uint32_t k = 0u; k < sys->anchor_cap && !held; ++k) {
                const ivp_soft_anchor_t *anc = &sys->anchors[k];
                if (!anc->alive || anc->soft_slot != sb->slot || anc->soft_gen != sb->generation) {
                    continue;
                }
                held = !anc->broken_pending && anc->node_index == node[i];
            }
        }
        if (!held) return node[i];
    }
    return UINT32_MAX;
}

/* Whether a cloth triangle at node v lies ahead of it along dir */
static bool soft_tri_is_ahead(const ivp_softbody_inst_t *sb, const uint32_t tv[3],
                              uint32_t v, const float dir[3])
{
    float s = 0.0f;
    for (int k = 0; k < 3; ++k) {
        s += (float)(sb->nodes.pos_x[tv[k]] - sb->nodes.pos_x[v]) * dir[0] +
             (float)(sb->nodes.pos_y[tv[k]] - sb->nodes.pos_y[v]) * dir[1] +
             (float)(sb->nodes.pos_z[tv[k]] - sb->nodes.pos_z[v]) * dir[2];
    }
    return s > 0.0f;
}

void ivp_soft_evaluate_fracture(const ivp_soft_system_t *sys, ivp_softbody_inst_t *sb)
{
    if (!sb || !(sb->material.fracture_stress > IVP_REAL(0.0))) return;

    const float threshold = (float)sb->material.fracture_stress;
    const float E = (float)sb->material.youngs_modulus;
    float nu = (float)sb->material.poissons_ratio;
    if (nu < 0.05f) nu = 0.05f;
    if (nu > 0.50f) nu = 0.50f;
    const float mu = E / (2.0f * (1.0f + nu));
    const float eta = (1.0f - 2.0f * nu) / (2.0f * nu);
    const ivp_soft_mesh_t *mesh = sb->mesh;
    bool tore_any = false;

    if (mesh->kind == IVP_SOFTBODY_TET_VOLUME) {
        static const uint32_t k_tet_edges[6][2] = {
            { 0u, 1u }, { 0u, 2u }, { 0u, 3u },
            { 1u, 2u }, { 1u, 3u }, { 2u, 3u }
        };
        for (uint32_t t = 0u; t < mesh->tet_count; ++t) {
            if (!sb->tet_alive[t]) continue;
            const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
            const uint32_t v0 = tv[0], v1 = tv[1], v2 = tv[2], v3 = tv[3];
            const ivp_real_t x0 = sb->nodes.pos_x[v0], y0 = sb->nodes.pos_y[v0], z0 = sb->nodes.pos_z[v0];
            const float d1x = (float)(sb->nodes.pos_x[v1] - x0);
            const float d1y = (float)(sb->nodes.pos_y[v1] - y0);
            const float d1z = (float)(sb->nodes.pos_z[v1] - z0);
            const float d2x = (float)(sb->nodes.pos_x[v2] - x0);
            const float d2y = (float)(sb->nodes.pos_y[v2] - y0);
            const float d2z = (float)(sb->nodes.pos_z[v2] - z0);
            const float d3x = (float)(sb->nodes.pos_x[v3] - x0);
            const float d3y = (float)(sb->nodes.pos_y[v3] - y0);
            const float d3z = (float)(sb->nodes.pos_z[v3] - z0);

            const float *q = mesh->tet_dm_inv + (size_t)t * 9u;
            const float f00 = d1x * q[0] + d2x * q[1] + d3x * q[2];
            const float f10 = d1y * q[0] + d2y * q[1] + d3y * q[2];
            const float f20 = d1z * q[0] + d2z * q[1] + d3z * q[2];
            const float f01 = d1x * q[3] + d2x * q[4] + d3x * q[5];
            const float f11 = d1y * q[3] + d2y * q[4] + d3y * q[5];
            const float f21 = d1z * q[3] + d2z * q[4] + d3z * q[5];
            const float f02 = d1x * q[6] + d2x * q[7] + d3x * q[8];
            const float f12 = d1y * q[6] + d2y * q[7] + d3y * q[8];
            const float f22 = d1z * q[6] + d2z * q[7] + d3z * q[8];

            const float c00 = f00 * f00 + f10 * f10 + f20 * f20;
            const float c11 = f01 * f01 + f11 * f11 + f21 * f21;
            const float c22 = f02 * f02 + f12 * f12 + f22 * f22;
            const float c01 = f00 * f01 + f10 * f11 + f20 * f21;
            const float c02 = f00 * f02 + f10 * f12 + f20 * f22;
            const float c12 = f01 * f02 + f11 * f12 + f21 * f22;

            const float lam_max = soft_sym3x3_max_eigenvalue(c00, c11, c22, c01, c02, c12);
            const float s_max = sqrtf(lam_max > 0.0f ? lam_max : 0.0f);
            if (s_max <= 1.0f) continue;

            const float det_f = f00 * (f11 * f22 - f21 * f12) +
                                f10 * (f21 * f02 - f01 * f22) +
                                f20 * (f01 * f12 - f11 * f02);
            float sigma_max;
            if (eta > 1.0e-5f) {
                sigma_max = mu * (s_max - 1.0f / s_max) + (mu / eta) * (det_f - 1.0f) * s_max;
            } else {
                sigma_max = E * (s_max - 1.0f);
            }
            if (sigma_max > threshold) {
                /* Identify the highest-stretch edge to orient the fracture plane. */
                float best_ratio = -1.0f;
                uint32_t best_va = v0, best_vb = v1;
                const uint32_t *rest_tv = mesh->tet_indices + (size_t)t * 4u;
                for (int e = 0; e < 6; ++e) {
                    const uint32_t ia = tv[k_tet_edges[e][0]];
                    const uint32_t ib = tv[k_tet_edges[e][1]];
                    const uint32_t ra = rest_tv[k_tet_edges[e][0]];
                    const uint32_t rb = rest_tv[k_tet_edges[e][1]];
                    const float rx = (float)(mesh->rest_pos_x[rb] - mesh->rest_pos_x[ra]);
                    const float ry = (float)(mesh->rest_pos_y[rb] - mesh->rest_pos_y[ra]);
                    const float rz = (float)(mesh->rest_pos_z[rb] - mesh->rest_pos_z[ra]);
                    const float rlen = sqrtf(rx * rx + ry * ry + rz * rz);
                    const float cx = (float)(sb->nodes.pos_x[ib] - sb->nodes.pos_x[ia]);
                    const float cy = (float)(sb->nodes.pos_y[ib] - sb->nodes.pos_y[ia]);
                    const float cz = (float)(sb->nodes.pos_z[ib] - sb->nodes.pos_z[ia]);
                    const float clen = sqrtf(cx * cx + cy * cy + cz * cz);
                    const float ratio = rlen > 1.0e-7f ? (clen / rlen) : 1.0f;
                    if (ratio > best_ratio) {
                        best_ratio = ratio;
                        best_va = ia;
                        best_vb = ib;
                    }
                }
                float fdir[3] = {
                    (float)(sb->nodes.pos_x[best_vb] - sb->nodes.pos_x[best_va]),
                    (float)(sb->nodes.pos_y[best_vb] - sb->nodes.pos_y[best_va]),
                    (float)(sb->nodes.pos_z[best_vb] - sb->nodes.pos_z[best_va])
                };
                const float fd_len = sqrtf(fdir[0] * fdir[0] + fdir[1] * fdir[1] + fdir[2] * fdir[2]);
                if (fd_len > 1.0e-7f) {
                    fdir[0] /= fd_len; fdir[1] /= fd_len; fdir[2] /= fd_len;
                } else {
                    fdir[0] = 0.0f; fdir[1] = 1.0f; fdir[2] = 0.0f;
                }
                const float fmid[3] = {
                    0.5f * (float)(sb->nodes.pos_x[best_va] + sb->nodes.pos_x[best_vb]),
                    0.5f * (float)(sb->nodes.pos_y[best_va] + sb->nodes.pos_y[best_vb]),
                    0.5f * (float)(sb->nodes.pos_z[best_va] + sb->nodes.pos_z[best_vb])
                };

                sb->tet_alive[t] = 0u;
                sb->tear_count++;
                tore_any = true;

                /* Vertex split along the fracture plane when spare node capacity allows
                 * and surviving tets span both sides of the plane. */
                const uint32_t split_v = soft_pick_split_node(sys, sb, best_va, best_vb);
                if (split_v != UINT32_MAX && sb->nodes.count < sb->nodes.capacity) {
                    uint32_t pos_side = 0u, neg_side = 0u;
                    for (uint32_t nt = 0u; nt < mesh->tet_count; ++nt) {
                        if (!sb->tet_alive[nt]) continue;
                        const uint32_t *ntv = sb->tet_nodes + (size_t)nt * 4u;
                        if (!soft_tet_contains_vertex(ntv, split_v)) continue;
                        const float cx = 0.25f * (float)(sb->nodes.pos_x[ntv[0]] + sb->nodes.pos_x[ntv[1]] +
                                                         sb->nodes.pos_x[ntv[2]] + sb->nodes.pos_x[ntv[3]]);
                        const float cy = 0.25f * (float)(sb->nodes.pos_y[ntv[0]] + sb->nodes.pos_y[ntv[1]] +
                                                         sb->nodes.pos_y[ntv[2]] + sb->nodes.pos_y[ntv[3]]);
                        const float cz = 0.25f * (float)(sb->nodes.pos_z[ntv[0]] + sb->nodes.pos_z[ntv[1]] +
                                                         sb->nodes.pos_z[ntv[2]] + sb->nodes.pos_z[ntv[3]]);
                        const float s = (cx - fmid[0]) * fdir[0] +
                                        (cy - fmid[1]) * fdir[1] +
                                        (cz - fmid[2]) * fdir[2];
                        if (s > 0.0f) pos_side++; else neg_side++;
                    }
                    if (pos_side > 0u && neg_side > 0u) {
                        const uint32_t cloned = soft_clone_node(sb, split_v);
                        if (cloned != split_v) {
                            for (uint32_t nt = 0u; nt < mesh->tet_count; ++nt) {
                                if (!sb->tet_alive[nt]) continue;
                                uint32_t *ntv = sb->tet_nodes + (size_t)nt * 4u;
                                if (!soft_tet_contains_vertex(ntv, split_v)) continue;
                                const float cx = 0.25f * (float)(sb->nodes.pos_x[ntv[0]] + sb->nodes.pos_x[ntv[1]] +
                                                                 sb->nodes.pos_x[ntv[2]] + sb->nodes.pos_x[ntv[3]]);
                                const float cy = 0.25f * (float)(sb->nodes.pos_y[ntv[0]] + sb->nodes.pos_y[ntv[1]] +
                                                                 sb->nodes.pos_y[ntv[2]] + sb->nodes.pos_y[ntv[3]]);
                                const float cz = 0.25f * (float)(sb->nodes.pos_z[ntv[0]] + sb->nodes.pos_z[ntv[1]] +
                                                                 sb->nodes.pos_z[ntv[2]] + sb->nodes.pos_z[ntv[3]]);
                                const float s = (cx - fmid[0]) * fdir[0] +
                                                (cy - fmid[1]) * fdir[1] +
                                                (cz - fmid[2]) * fdir[2];
                                if (s > 0.0f) {
                                    for (int k = 0; k < 4; ++k) {
                                        if (ntv[k] == split_v) ntv[k] = cloned;
                                    }
                                }
                            }
                        }
                    }
                }

                ivp_soft_event_t ev;
                memset(&ev, 0, sizeof(ev));
                ev.kind = IVP_SOFT_EV_TORN;
                ev.soft_handle.slot = sb->slot;
                ev.soft_handle.generation = sb->generation;
                ev.element_index = t;
                ev.point_ws = ivp_vec3r(
                    (sb->nodes.pos_x[v0] + sb->nodes.pos_x[v1] + sb->nodes.pos_x[v2] + sb->nodes.pos_x[v3]) * IVP_REAL(0.25),
                    (sb->nodes.pos_y[v0] + sb->nodes.pos_y[v1] + sb->nodes.pos_y[v2] + sb->nodes.pos_y[v3]) * IVP_REAL(0.25),
                    (sb->nodes.pos_z[v0] + sb->nodes.pos_z[v1] + sb->nodes.pos_z[v2] + sb->nodes.pos_z[v3]) * IVP_REAL(0.25));
                ev.normal_ws = ivp_vec3r((ivp_real_t)fdir[0], (ivp_real_t)fdir[1], (ivp_real_t)fdir[2]);
                ev.stress_or_force = (ivp_real_t)sigma_max;
                ivp_soft_record_local_event(sb, &ev);
            }
        }
        if (tore_any) {
            soft_rebuild_tet_surface_tris(sb);
            soft_rebuild_tet_coloring(sb);
        }
    } else if (mesh->kind == IVP_SOFTBODY_CLOTH_SHELL) {
        for (uint32_t t = 0u; t < mesh->tri_count; ++t) {
            if (!sb->tri_alive[t]) continue;
            const uint32_t v0 = sb->tri_nodes[(size_t)t * 3u + 0u];
            const uint32_t v1 = sb->tri_nodes[(size_t)t * 3u + 1u];
            const uint32_t v2 = sb->tri_nodes[(size_t)t * 3u + 2u];
            const uint32_t ea[3] = { v0, v1, v2 };
            const uint32_t eb[3] = { v1, v2, v0 };
            const float *rl = mesh->tri_rest_edge_len + (size_t)t * 3u;
            float max_stress = 0.0f;
            int best_e = 0;
            for (int e = 0; e < 3; ++e) {
                const float dx = (float)(sb->nodes.pos_x[eb[e]] - sb->nodes.pos_x[ea[e]]);
                const float dy = (float)(sb->nodes.pos_y[eb[e]] - sb->nodes.pos_y[ea[e]]);
                const float dz = (float)(sb->nodes.pos_z[eb[e]] - sb->nodes.pos_z[ea[e]]);
                const float len = sqrtf(dx * dx + dy * dy + dz * dz);
                const float strain = rl[e] > 1.0e-7f ? ((len - rl[e]) / rl[e]) : 0.0f;
                const float stress = E * strain;
                if (stress > max_stress) {
                    max_stress = stress;
                    best_e = e;
                }
            }
            if (max_stress > threshold) {
                const uint32_t va = ea[best_e];
                const uint32_t vb = eb[best_e];
                float fdir[3] = {
                    (float)(sb->nodes.pos_x[vb] - sb->nodes.pos_x[va]),
                    (float)(sb->nodes.pos_y[vb] - sb->nodes.pos_y[va]),
                    (float)(sb->nodes.pos_z[vb] - sb->nodes.pos_z[va])
                };
                const float fd_len = sqrtf(fdir[0] * fdir[0] + fdir[1] * fdir[1] + fdir[2] * fdir[2]);
                if (fd_len > 1.0e-7f) {
                    fdir[0] /= fd_len; fdir[1] /= fd_len; fdir[2] /= fd_len;
                } else {
                    fdir[0] = 0.0f; fdir[1] = 1.0f; fdir[2] = 0.0f;
                }

                sb->tri_alive[t] = 0u;
                sb->tri_nodes[(size_t)t * 3u + 1u] = v0;
                sb->tri_nodes[(size_t)t * 3u + 2u] = v0;
                sb->tear_count++;
                tore_any = true;

                /* Split a free endpoint of the highest-strain edge across the pull. */
                const uint32_t split_v = soft_pick_split_node(sys, sb, va, vb);
                if (split_v != UINT32_MAX && sb->nodes.count < sb->nodes.capacity) {
                    uint32_t ahead = 0u, behind = 0u;
                    for (uint32_t nt = 0u; nt < mesh->tri_count; ++nt) {
                        if (!sb->tri_alive[nt]) continue;
                        const uint32_t *ntv = sb->tri_nodes + (size_t)nt * 3u;
                        if (ntv[0] == split_v || ntv[1] == split_v || ntv[2] == split_v) {
                            if (soft_tri_is_ahead(sb, ntv, split_v, fdir)) ahead++; else behind++;
                        }
                    }
                    if (ahead > 0u && behind > 0u) {
                        const uint32_t cloned = soft_clone_node(sb, split_v);
                        if (cloned != split_v) {
                            for (uint32_t nt = 0u; nt < mesh->tri_count; ++nt) {
                                if (!sb->tri_alive[nt]) continue;
                                uint32_t *ntv = sb->tri_nodes + (size_t)nt * 3u;
                                if (!soft_tri_is_ahead(sb, ntv, split_v, fdir)) continue;
                                for (int k = 0; k < 3; ++k) {
                                    if (ntv[k] == split_v) ntv[k] = cloned;
                                }
                            }
                        }
                    }
                }

                ivp_soft_event_t ev;
                memset(&ev, 0, sizeof(ev));
                ev.kind = IVP_SOFT_EV_TORN;
                ev.soft_handle.slot = sb->slot;
                ev.soft_handle.generation = sb->generation;
                ev.element_index = t;
                ev.point_ws = ivp_vec3r(
                    (sb->nodes.pos_x[v0] + sb->nodes.pos_x[v1] + sb->nodes.pos_x[v2]) * (IVP_REAL(1.0) / IVP_REAL(3.0)),
                    (sb->nodes.pos_y[v0] + sb->nodes.pos_y[v1] + sb->nodes.pos_y[v2]) * (IVP_REAL(1.0) / IVP_REAL(3.0)),
                    (sb->nodes.pos_z[v0] + sb->nodes.pos_z[v1] + sb->nodes.pos_z[v2]) * (IVP_REAL(1.0) / IVP_REAL(3.0)));
                ev.normal_ws = ivp_vec3r((ivp_real_t)fdir[0], (ivp_real_t)fdir[1], (ivp_real_t)fdir[2]);
                ev.stress_or_force = (ivp_real_t)max_stress;
                ivp_soft_record_local_event(sb, &ev);
            }
        }
        if (tore_any) {
            soft_refresh_cloth_bends(sb);
            sb->qbvh_topology_dirty = true;
        }
    } else if (mesh->kind == IVP_SOFTBODY_COSSERAT_ROD) {
        for (uint32_t e = 0u; e < mesh->edge_count; ++e) {
            if (!sb->rod_edge_alive[e]) continue;
            const uint32_t a = mesh->edge_indices[(size_t)e * 2u + 0u];
            const uint32_t b = mesh->edge_indices[(size_t)e * 2u + 1u];
            const float dx = (float)(sb->nodes.pos_x[b] - sb->nodes.pos_x[a]);
            const float dy = (float)(sb->nodes.pos_y[b] - sb->nodes.pos_y[a]);
            const float dz = (float)(sb->nodes.pos_z[b] - sb->nodes.pos_z[a]);
            const float len = sqrtf(dx * dx + dy * dy + dz * dz);
            const float L0 = mesh->edge_rest_len[e];
            const float stress = L0 > 1.0e-7f ? (E * (len - L0) / L0) : 0.0f;
            if (stress > threshold) {
                sb->rod_edge_alive[e] = 0u;
                sb->tear_count++;
                tore_any = true;

                ivp_soft_event_t ev;
                memset(&ev, 0, sizeof(ev));
                ev.kind = IVP_SOFT_EV_TORN;
                ev.soft_handle.slot = sb->slot;
                ev.soft_handle.generation = sb->generation;
                ev.element_index = e;
                ev.point_ws = ivp_vec3r(
                    (sb->nodes.pos_x[a] + sb->nodes.pos_x[b]) * IVP_REAL(0.5),
                    (sb->nodes.pos_y[a] + sb->nodes.pos_y[b]) * IVP_REAL(0.5),
                    (sb->nodes.pos_z[a] + sb->nodes.pos_z[b]) * IVP_REAL(0.5));
                ev.normal_ws = ivp_vec3r(IVP_REAL(0.0), IVP_REAL(1.0), IVP_REAL(0.0));
                ev.stress_or_force = (ivp_real_t)stress;
                ivp_soft_record_local_event(sb, &ev);
            }
        }
        if (tore_any) {
            sb->qbvh_topology_dirty = true;
        }
    }
}

/* ── Tear-safe cohesive embedded high-res mesh evaluation ───────────────── */

static bool soft_tets_are_cohesive(const ivp_softbody_inst_t *sb, uint32_t ta, uint32_t tb)
{
    if (ta == tb) return true;
    const ivp_soft_mesh_t *mesh = sb->mesh;
    if (!sb->tet_alive[ta] || !sb->tet_alive[tb]) return false;
    if (sb->tear_count == 0u) return true;

    /* Check direct face adjacency or shared vertex between two intact tets */
    for (int f = 0; f < 4; ++f) {
        if (mesh->tet_neighbors[(size_t)ta * 4u + (size_t)f] == (int32_t)tb) {
            return true;
        }
    }
    const uint32_t *va = sb->tet_nodes + (size_t)ta * 4u;
    const uint32_t *vb = sb->tet_nodes + (size_t)tb * 4u;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            if (va[i] == vb[j]) return true;
        }
    }
    return false;
}

void ivp_soft_update_embedded_mesh(ivp_softbody_inst_t *sb, bool use_interp)
{
    const ivp_soft_mesh_t *mesh = sb->mesh;
    if (!sb || mesh->embedded_vertex_count == 0u || !sb->embedded_deformed) return;

    const ivp_real_t *px = use_interp ? sb->nodes.interp_x : sb->nodes.pos_x;
    const ivp_real_t *py = use_interp ? sb->nodes.interp_y : sb->nodes.pos_y;
    const ivp_real_t *pz = use_interp ? sb->nodes.interp_z : sb->nodes.pos_z;

    for (uint32_t v = 0u; v < mesh->embedded_vertex_count; ++v) {
        const uint32_t t = mesh->embedded_tet[v];
        const uint32_t *tv = sb->tet_nodes + (size_t)t * 4u;
        const float *b = mesh->embedded_bary + (size_t)v * 4u;
        const double x = (double)b[0] * (double)px[tv[0]] + (double)b[1] * (double)px[tv[1]] +
                         (double)b[2] * (double)px[tv[2]] + (double)b[3] * (double)px[tv[3]];
        const double y = (double)b[0] * (double)py[tv[0]] + (double)b[1] * (double)py[tv[1]] +
                         (double)b[2] * (double)py[tv[2]] + (double)b[3] * (double)py[tv[3]];
        const double z = (double)b[0] * (double)pz[tv[0]] + (double)b[1] * (double)pz[tv[1]] +
                         (double)b[2] * (double)pz[tv[2]] + (double)b[3] * (double)pz[tv[3]];
        sb->embedded_deformed[(size_t)v * 3u + 0u] = ivp_soft_canon_f32((float)x);
        sb->embedded_deformed[(size_t)v * 3u + 1u] = ivp_soft_canon_f32((float)y);
        sb->embedded_deformed[(size_t)v * 3u + 2u] = ivp_soft_canon_f32((float)z);
    }

    if (mesh->embedded_tri_count > 0u && sb->active_embedded_tris) {
        uint32_t out = 0u;
        for (uint32_t t = 0u; t < mesh->embedded_tri_count; ++t) {
            const uint32_t t0 = mesh->embedded_tri_tets[(size_t)t * 3u + 0u];
            const uint32_t t1 = mesh->embedded_tri_tets[(size_t)t * 3u + 1u];
            const uint32_t t2 = mesh->embedded_tri_tets[(size_t)t * 3u + 2u];
            if (!sb->tet_alive[t0] || !sb->tet_alive[t1] || !sb->tet_alive[t2]) {
                continue;
            }
            if (sb->tear_count > 0u) {
                if (!soft_tets_are_cohesive(sb, t0, t1) ||
                    !soft_tets_are_cohesive(sb, t1, t2) ||
                    !soft_tets_are_cohesive(sb, t2, t0)) {
                    continue;
                }
            }
            sb->active_embedded_tris[(size_t)out * 3u + 0u] = mesh->embedded_tris[(size_t)t * 3u + 0u];
            sb->active_embedded_tris[(size_t)out * 3u + 1u] = mesh->embedded_tris[(size_t)t * 3u + 1u];
            sb->active_embedded_tris[(size_t)out * 3u + 2u] = mesh->embedded_tris[(size_t)t * 3u + 2u];
            out++;
        }
        sb->active_embedded_tri_count = out;
    }
}
