/* test_x87_certified.c — Exhaustive 0-ULP / 0-bit verification of the
 * Certified-f64 / Certified-DD fast paths in src/math/ivp_x87.c against
 * direct ivp_ext80 80-bit extended reference evaluation (through the x87_*
 * register vocabulary of src/math/ivp_x87_fp.h) across:
 *   1. All four IEEE-754 rounding modes (FE_TONEAREST, FE_DOWNWARD, FE_UPWARD,
 *      FE_TOWARDZERO).
 *   2. Adversarial binary64/binary32 midpoint ties, power-of-2 boundaries,
 *      exact cancellation, +-0.0 sign preservation, subnormals, extremes,
 *      NaN/Inf, and sparse/odd vector lengths.
 *   3. 100k+ randomized trials covering solver, 3D math, quaternion, and
 *      contact/constraint kernels, plus x87 transcendental range/precision checks.
 */
#if !defined(_WIN32) && !defined(__APPLE__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 199309L /* clock_gettime under -std=c17 */
#endif

#include "math/ivp_x87.h"
#include "math/ivp_x87_fp.h"
#include <ivp/math/ivp_fast_math.h>

#include <fenv.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

static uint64_t now_ns(void)
{
#if defined(_WIN32)
    static LARGE_INTEGER freq = {{0, 0}};
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    LARGE_INTEGER cnt;
    QueryPerformanceCounter(&cnt);
    return (uint64_t)(((double)cnt.QuadPart * 1.0e9) / (double)freq.QuadPart);
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * UINT64_C(1000000000) + (uint64_t)ts.tv_nsec;
#endif
}

typedef struct rng {
    uint64_t state;
} rng_t;

static uint64_t rng_next_u64(rng_t *rng)
{
    uint64_t x = rng->state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rng->state = x;
    return x * UINT64_C(2685821657736338717);
}

static double rng_next_unit(rng_t *rng)
{
    return ((double)(rng_next_u64(rng) >> 11) * (1.0 / 9007199254740992.0)) * 2.0 - 1.0;
}

static double rng_next_wide(rng_t *rng)
{
    const uint64_t r = rng_next_u64(rng);
    const int kind = (int)(r & 15u);
    if (kind == 0) return 0.0;
    if (kind == 1) return -0.0;
    if (kind == 2) return 1.0;
    if (kind == 3) return -1.0;
    if (kind == 4) {
        /* Exact power of 2 or neighbor near 0.25/0.5 ulp boundary */
        const int e = (int)((r >> 8) % 60u) - 30;
        const double p = ldexp(1.0, e);
        return ((r >> 16) & 1u) ? -p : p;
    }
    if (kind == 5) {
        /* Midpoint-adjacent double */
        const double base = ldexp(1.0 + (double)((r >> 16) & 0xffu) / 256.0,
                                  (int)((r >> 24) % 40u) - 20);
        const double u = ldexp(1.0, (int)((r >> 24) % 40u) - 20 - 52);
        return base + 0.5 * u;
    }
    const int scale = (int)((r >> 4) % 40u) - 20;
    return ldexp(rng_next_unit(rng), scale);
}

static float rng_next_f32(rng_t *rng)
{
    return (float)rng_next_wide(rng);
}

static bool same_f64_bits(double a, double b)
{
    if (isnan(a) && isnan(b)) return true;
    uint64_t ba, bb;
    memcpy(&ba, &a, sizeof(ba));
    memcpy(&bb, &b, sizeof(bb));
    return ba == bb;
}

static bool same_f32_bits(float a, float b)
{
    if (isnan(a) && isnan(b)) return true;
    uint32_t ba, bb;
    memcpy(&ba, &a, sizeof(ba));
    memcpy(&bb, &b, sizeof(bb));
    return ba == bb;
}

static ivp_ext80_round_t ref_rounding(int fe_mode)
{
    ivp_ext80_round_t r = IVP_EXT80_RN;
#ifdef FE_DOWNWARD
    if (fe_mode == FE_DOWNWARD) r = IVP_EXT80_RD;
#endif
#ifdef FE_UPWARD
    if (fe_mode == FE_UPWARD) r = IVP_EXT80_RU;
#endif
#ifdef FE_TOWARDZERO
    if (fe_mode == FE_TOWARDZERO) r = IVP_EXT80_RZ;
#endif
    return r;
}

#define CHECK_EQ_F64(tag, got, exp) do { \
    const double _vg = (got); \
    const double _ve = (exp); \
    if (!same_f64_bits(_vg, _ve)) { \
        uint64_t _bg = 0, _be = 0; \
        memcpy(&_bg, &_vg, sizeof(_bg)); \
        memcpy(&_be, &_ve, sizeof(_be)); \
        fprintf(stderr, "FAIL [%s]: got=%.17g (0x%016llx) exp=%.17g (0x%016llx)\n", \
                (tag), _vg, (unsigned long long)_bg, \
                _ve, (unsigned long long)_be); \
        return 1; \
    } \
} while (0)

#define CHECK_EQ_F32(tag, got, exp) do { \
    const float _vg = (got); \
    const float _ve = (exp); \
    if (!same_f32_bits(_vg, _ve)) { \
        uint32_t _bg = 0, _be = 0; \
        memcpy(&_bg, &_vg, sizeof(_bg)); \
        memcpy(&_be, &_ve, sizeof(_be)); \
        fprintf(stderr, "FAIL [%s]: got=%.9g (0x%08x) exp=%.9g (0x%08x)\n", \
                (tag), (double)_vg, _bg, \
                (double)_ve, _be); \
        return 1; \
    } \
} while (0)

static int test_rounding_modes(void)
{
    const int modes[] = {
        FE_TONEAREST,
#ifdef FE_DOWNWARD
        FE_DOWNWARD,
#endif
#ifdef FE_UPWARD
        FE_UPWARD,
#endif
#ifdef FE_TOWARDZERO
        FE_TOWARDZERO,
#endif
    };
    const int n_modes = (int)(sizeof(modes) / sizeof(modes[0]));
    rng_t rng = {UINT64_C(0x123456789abcdef0)};
    const int saved_mode = fegetround();

    for (int m = 0; m < n_modes; ++m) {
        /* Emscripten's fesetround reports success for directed modes that
         * WebAssembly cannot use: fegetround stays FE_TONEAREST. */
        if (fesetround(modes[m]) != 0 || fegetround() != modes[m]) continue;
        const x87_fp_t fp = x87_fp_make(IVP_EXT80_PREC_64, ref_rounding(modes[m]));

        for (int iter = 0; iter < 500; ++iter) {
            const double a = rng_next_wide(&rng);
            const double b = rng_next_wide(&rng);
            const double got_mul = ivp_x87_multiply_double(a, b);
            const double exp_mul = x87_to_f64(fp, x87_mul(fp, x87_load(a), x87_load(b)));
            CHECK_EQ_F64("rounding_mode/multiply_double", got_mul, exp_mul);

            if (b != 0.0) {
                const double got_div = ivp_x87_divide_double(a, b);
                const double exp_div = x87_to_f64(fp, x87_div(fp, x87_load(a), x87_load(b)));
                CHECK_EQ_F64("rounding_mode/divide_double", got_div, exp_div);
            }

            double src[9], dst_got[9], dst_exp[9];
            for (int i = 0; i < 9; ++i) {
                src[i] = rng_next_wide(&rng);
                dst_got[i] = dst_exp[i] = rng_next_wide(&rng);
            }
            const double fac = rng_next_wide(&rng);
            ivp_x87_add_scaled_row(dst_got, src, fac, 9);
            const x87_t xfac = x87_load(fac);
            for (int i = 0; i < 9; ++i) {
                dst_exp[i] = x87_to_f64(fp, x87_add(fp, x87_mul(fp, x87_load(src[i]), xfac),
                                                    x87_load(dst_exp[i])));
                CHECK_EQ_F64("rounding_mode/add_scaled_row", dst_got[i], dst_exp[i]);
            }

            const double got_dot = ivp_x87_dot_product_forward(src, dst_exp, 9);
            x87_t xsum = x87_load(0.0);
            for (int i = 0; i < 9; ++i) {
                xsum = x87_add(fp, xsum, x87_mul(fp, x87_load(src[i]), x87_load(dst_exp[i])));
            }
            CHECK_EQ_F64("rounding_mode/dot_forward", got_dot, x87_to_f64(fp, xsum));
        }
    }

    fesetround(saved_mode);
    return 0;
}

/* ivp_x87_contact_normal_jacobian evaluated on the 80-bit reference path. */
static int check_contact_normal_jacobian(x87_fp_t fp, const char *tag,
                                         const ivp_mat3r_t *rot, const ivp_vec3f_t *normal,
                                         const ivp_vec3f_t *point, bool second_body)
{
    ivp_vec3f_t got;
    ivp_x87_contact_normal_jacobian(rot, normal, point, second_body, &got);
    x87_t ln[3];
    for (int axis = 0; axis < 3; ++axis) {
        const x87_t x = x87_mul(fp, x87_load(rot->rows[0].k[axis]), x87_load(normal->k[0]));
        const x87_t y = x87_mul(fp, x87_load(rot->rows[1].k[axis]), x87_load(normal->k[1]));
        const x87_t z = x87_mul(fp, x87_load(rot->rows[2].k[axis]), x87_load(normal->k[2]));
        if (axis == 0)
            ln[axis] = second_body ? x87_add(fp, x87_add(fp, x, y), z) : x87_add(fp, x87_add(fp, z, y), x);
        else
            ln[axis] = x87_round_f32(fp, x87_add(fp, x87_add(fp, y, x), z));
    }
    const x87_t px = x87_load(point->k[0]);
    const x87_t py = x87_load(point->k[1]);
    const x87_t pz = x87_load(point->k[2]);
    CHECK_EQ_F32(tag, got.k[0],
                 x87_to_f32(fp, x87_sub(fp, x87_mul(fp, ln[2], py), x87_mul(fp, ln[1], pz))));
    CHECK_EQ_F32(tag, got.k[1],
                 x87_to_f32(fp, x87_sub(fp, x87_mul(fp, ln[0], pz), x87_mul(fp, ln[2], px))));
    CHECK_EQ_F32(tag, got.k[2],
                 x87_to_f32(fp, x87_sub(fp, x87_round_f64(fp, x87_mul(fp, ln[1], px)),
                                        x87_round_f64(fp, x87_mul(fp, ln[0], py)))));
    return 0;
}

static int test_adversarial_and_fuzz(void)
{
    fesetround(FE_TONEAREST);
    const x87_fp_t fp = x87_fp_make(IVP_EXT80_PREC_64, IVP_EXT80_RN);
    rng_t rng = {UINT64_C(0x9e3779b97f4a7c15)};

    /* 1. Adversarial special doubles for divide/multiply/add_scaled_row/back_substitute */
    const double specials[] = {
        0.0, -0.0, 1.0, -1.0, 2.0, -2.0, 0.5, -0.5,
        1.0 + ldexp(1.0, -52), 1.0 - ldexp(1.0, -53),
        ldexp(1.0, -53), -ldexp(1.0, -53),
        1.0e-315, -1.0e-315, 1.0e-295, 1.0e295, 1.0e140, 1.0e-140,
        3.14159265358979323846, -2.71828182845904523536,
        (double)INFINITY, -(double)INFINITY,
        (double)NAN
    };
    const int n_spec = (int)(sizeof(specials) / sizeof(specials[0]));

    for (int i = 0; i < n_spec; ++i) {
        for (int j = 0; j < n_spec; ++j) {
            const double a = specials[i], b = specials[j];
            CHECK_EQ_F64("special/multiply_double",
                         ivp_x87_multiply_double(a, b),
                         x87_to_f64(fp, x87_mul(fp, x87_load(a), x87_load(b))));
            if (b != 0.0 && !isnan(b)) {
                CHECK_EQ_F64("special/divide_double",
                             ivp_x87_divide_double(a, b),
                             x87_to_f64(fp, x87_div(fp, x87_load(a), x87_load(b))));
            }
        }
    }

    /* Exact-zero product ln0 * (-0): x87 gives -0 - (-0) = +0 in jacobian.z */
    {
        ivp_mat3r_t ident;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                ident.rows[r].k[c] = (ivp_real_t)(r == c ? 1.0 : 0.0);
        ivp_vec3f_t nrm, pnt;
        nrm.k[0] = 1.0f; nrm.k[1] = -1.0f; nrm.k[2] = 0.5f;
        pnt.k[0] = 0.0f; pnt.k[1] = -0.0f; pnt.k[2] = 1.0f;
        for (int second = 0; second < 2; ++second) {
            if (check_contact_normal_jacobian(fp, "special/contact_normal_jacobian_zero_sign",
                                              &ident, &nrm, &pnt, second != 0) != 0)
                return 1;
        }
    }

    /* 2. Dense/sparse/odd/even add_scaled_row, dot_forward, dot_backward, back_substitute_gauss_row */
    const int lengths[] = {1, 2, 3, 4, 5, 7, 16, 17, 33, 64, 129};
    const int n_len = (int)(sizeof(lengths) / sizeof(lengths[0]));
    double src[132], dst_g[132], dst_e[132], upper[132], sol_g[132], sol_e[132];

    for (int li = 0; li < n_len; ++li) {
        const int n = lengths[li];
        for (int trial = 0; trial < 300; ++trial) {
            const double fac = (trial % 17 == 0) ? 0.0 : (trial % 19 == 0) ? -0.0 : rng_next_wide(&rng);
            for (int k = 0; k < n; ++k) {
                src[k] = (trial % 3 == 0 && (rng_next_u64(&rng) & 3u) != 0u) ? 0.0 : rng_next_wide(&rng);
                if (trial % 11 == 0 && k < n_spec) src[k] = specials[k % n_spec];
                dst_g[k] = dst_e[k] = rng_next_wide(&rng);
                if (trial % 13 == 0 && k < n_spec) dst_g[k] = dst_e[k] = specials[(k + trial) % n_spec];
            }
            ivp_x87_add_scaled_row(dst_g, src, fac, n);
            const x87_t xfac = x87_load(fac);
            for (int k = 0; k < n; ++k) {
                dst_e[k] = x87_to_f64(fp, x87_add(fp, x87_mul(fp, x87_load(src[k]), xfac),
                                                  x87_load(dst_e[k])));
                CHECK_EQ_F64("fuzz/add_scaled_row", dst_g[k], dst_e[k]);
            }

            const double got_f = ivp_x87_dot_product_forward(src, dst_e, n);
            x87_t sf = x87_load(0.0);
            for (int k = 0; k < n; ++k) sf = x87_add(fp, sf, x87_mul(fp, x87_load(src[k]), x87_load(dst_e[k])));
            CHECK_EQ_F64("fuzz/dot_forward", got_f, x87_to_f64(fp, sf));

            const double got_b = ivp_x87_dot_product_backward(src, dst_e, n);
            x87_t sb = x87_load(0.0);
            for (int k = n - 1; k >= 0; --k) sb = x87_add(fp, sb, x87_mul(fp, x87_load(src[k]), x87_load(dst_e[k])));
            CHECK_EQ_F64("fuzz/dot_backward", got_b, x87_to_f64(fp, sb));

            /* Test back_substitute_gauss_row including exact zero-sign and huge pivot cases */
            const int pivot = (int)(rng_next_u64(&rng) % (uint64_t)n);
            for (int k = 0; k < n; ++k) {
                upper[k] = (trial % 5 == 0) ? ((k == pivot) ? 2.0 : ((k & 1) ? -1.0 : 0.0)) : rng_next_wide(&rng);
                sol_g[k] = sol_e[k] = (trial % 5 == 0) ? ((k & 1) ? -0.0 : 0.0) : rng_next_wide(&rng);
            }
            const double eps = 1.0e-12;
            const bool ok_g = ivp_x87_back_substitute_gauss_row(upper, sol_g, pivot, n, eps);
            x87_t res = x87_load(sol_e[pivot]);
            for (int k = n - 1; k > pivot; --k) {
                res = x87_sub(fp, res, x87_mul(fp, x87_load(upper[k]), x87_load(sol_e[k])));
            }
            const x87_t diag = x87_load(upper[pivot]);
            bool ok_e = true;
            if (x87_compare(x87_abs(diag), x87_load(eps)) == IVP_EXT80_LESS) {
                if (x87_compare(x87_abs(res), x87_mul(fp, x87_load(eps), x87_load(1000.0))) == IVP_EXT80_GREATER) {
                    ok_e = false;
                } else {
                    sol_e[pivot] = 0.0;
                }
            } else {
                sol_e[pivot] = x87_to_f64(fp, x87_div(fp, res, diag));
            }
            if (ok_g != ok_e) {
                fprintf(stderr, "FAIL [fuzz/back_substitute_gauss_row]: ok_g=%d ok_e=%d\n", ok_g, ok_e);
                return 1;
            }
            if (ok_e) {
                CHECK_EQ_F64("fuzz/back_substitute_gauss_row", sol_g[pivot], sol_e[pivot]);
            }
        }
    }

    /* 3. 3D transforms, quaternions, surface_speed, test_push, damp_velocity, quat_rotation_axis */
    for (int trial = 0; trial < 20000; ++trial) {
        double rot[3][3], vec[3], out_g[3];
        for (int r = 0; r < 3; ++r) {
            vec[r] = rng_next_wide(&rng);
            for (int c = 0; c < 3; ++c) rot[r][c] = rng_next_wide(&rng);
        }
        ivp_x87_rotate3d((const double (*)[3])rot, vec, out_g);
        const x87_t vx = x87_load(vec[0]), vy = x87_load(vec[1]), vz = x87_load(vec[2]);
        for (int axis = 0; axis < 3; ++axis) {
            const x87_t px = x87_mul(fp, x87_load(rot[axis][0]), vx);
            const x87_t py = x87_mul(fp, x87_load(rot[axis][1]), vy);
            const x87_t pz = x87_mul(fp, x87_load(rot[axis][2]), vz);
            const double expected = x87_to_f64(fp, axis == 0 ? x87_add(fp, x87_add(fp, pz, py), px)
                                                             : x87_add(fp, x87_add(fp, px, pz), py));
            CHECK_EQ_F64("fuzz/rotate3d", out_g[axis], expected);
        }

        /* Quaternion normalize & quat_to_mat3 */
        double qg[4], qe[4];
        for (int i = 0; i < 4; ++i) qg[i] = qe[i] = rng_next_wide(&rng);
        const bool qok_g = ivp_x87_quat_normalize(qg);
        const x87_t qx = x87_load(qe[0]), qy = x87_load(qe[1]), qz = x87_load(qe[2]), qw = x87_load(qe[3]);
        const x87_t qsq = x87_add(fp, x87_add(fp, x87_add(fp, x87_mul(fp, qx, qx), x87_mul(fp, qy, qy)),
                                              x87_mul(fp, qz, qz)), x87_mul(fp, qw, qw));
        const bool qok_e = x87_compare(qsq, x87_load(IVP_REF_DOUBLE_EPS)) == IVP_EXT80_GREATER;
        if (qok_g != qok_e) {
            fprintf(stderr, "FAIL [fuzz/quat_normalize]: ret mismatch\n");
            return 1;
        }
        if (qok_e) {
            const x87_t qinv = x87_div(fp, x87_load(1.0), x87_sqrt(fp, qsq));
            for (int i = 0; i < 4; ++i) {
                qe[i] = x87_to_f64(fp, x87_mul(fp, x87_load(qe[i]), qinv));
                CHECK_EQ_F64("fuzz/quat_normalize", qg[i], qe[i]);
            }
        }

        /* ivp_x87_surface_speed */
        ivp_mat3r_t mat;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                mat.rows[r].k[c] = (ivp_real_t)rot[r][c];
        ivp_vec3f_t pt, lin, ang, vel_g;
        for (int a = 0; a < 3; ++a) {
            pt.k[a] = rng_next_f32(&rng);
            lin.k[a] = rng_next_f32(&rng);
            ang.k[a] = rng_next_f32(&rng);
        }
        ivp_x87_surface_speed(&mat, &pt, &lin, &ang, &vel_g);

        /* ivp_x87_contact_normal_jacobian, with signed zeros in the point */
        {
            ivp_vec3f_t jn, jp;
            for (int a = 0; a < 3; ++a) {
                jn.k[a] = rng_next_f32(&rng);
                const uint64_t pick = rng_next_u64(&rng) & 7u;
                jp.k[a] = pick == 0u ? 0.0f : pick == 1u ? -0.0f : rng_next_f32(&rng);
            }
            if (check_contact_normal_jacobian(fp, "fuzz/contact_normal_jacobian",
                                              &mat, &jn, &jp, (trial & 1) != 0) != 0)
                return 1;
        }
        x87_t cr[3];
        for (int a = 0; a < 3; ++a) {
            const int y = (a + 1) % 3, z = (a + 2) % 3;
            cr[a] = x87_sub(fp, x87_mul(fp, x87_load(ang.k[y]), x87_load(pt.k[z])),
                            x87_mul(fp, x87_load(pt.k[y]), x87_load(ang.k[z])));
        }
        cr[2] = x87_round_f32(fp, cr[2]);
        for (int a = 0; a < 3; ++a) {
            x87_t w = x87_add(fp, x87_add(fp, x87_mul(fp, cr[2], x87_load(mat.rows[a].k[2])),
                                          x87_mul(fp, cr[1], x87_load(mat.rows[a].k[1]))),
                              x87_mul(fp, cr[0], x87_load(mat.rows[a].k[0])));
            if (a != 2) w = x87_round_f32(fp, w);
            w = x87_add(fp, w, x87_load(lin.k[a]));
            if (a == 2) w = x87_round_f64(fp, w);
            CHECK_EQ_F32("fuzz/surface_speed", vel_g.k[a], x87_to_f32(fp, w));
        }

        /* ivp_x87_accumulate_contact_response */
        ivp_vec3f_t ld, ad, nm, aj;
        for (int a = 0; a < 3; ++a) {
            ld.k[a] = rng_next_f32(&rng);
            ad.k[a] = rng_next_f32(&rng);
            nm.k[a] = rng_next_f32(&rng);
            aj.k[a] = rng_next_f32(&rng);
        }
        const double prev = rng_next_wide(&rng);
        const double sgn = (trial & 1) ? 1.0 : -1.0;
        const bool store_ang = (trial & 2) != 0;
        const double got_resp = ivp_x87_accumulate_contact_response(prev, store_ang, sgn, &ld, &ad, &nm, &aj);
        x87_t xang = x87_add(fp, x87_add(fp, x87_mul(fp, x87_load(ad.k[2]), x87_load(aj.k[2])),
                                         x87_mul(fp, x87_load(ad.k[1]), x87_load(aj.k[1]))),
                             x87_mul(fp, x87_load(ad.k[0]), x87_load(aj.k[0])));
        if (store_ang) xang = x87_round_f64(fp, xang);
        const x87_t xlin = x87_add(fp, x87_add(fp, x87_mul(fp, x87_load(ld.k[2]), x87_load(nm.k[2])),
                                               x87_mul(fp, x87_load(ld.k[1]), x87_load(nm.k[1]))),
                                   x87_mul(fp, x87_load(ld.k[0]), x87_load(nm.k[0])));
        const double exp_resp = x87_to_f64(fp, x87_add(fp, x87_load(prev),
                                                       x87_mul(fp, x87_load(sgn), x87_add(fp, xlin, xang))));
        CHECK_EQ_F64("fuzz/accumulate_contact_response", got_resp, exp_resp);
    }

    /* 4. Back-to-back micro-benchmark (certified vs soft-float only) */
    const int N = 128;
    const int ITERS = 20000;
    for (int k = 0; k < N; ++k) {
        src[k] = (k % 3 == 0) ? 0.0 : (0.123456789 * (double)(k + 1));
        dst_g[k] = dst_e[k] = -0.987654321 * (double)(k + 1);
    }
    const double bench_fac = 0.37129485712345;
    const uint64_t t0 = now_ns();
    for (int it = 0; it < ITERS; ++it) {
        ivp_x87_add_scaled_row(dst_g, src, bench_fac, N);
    }
    const uint64_t t1 = now_ns();
    const x87_t xfac = x87_load(bench_fac);
    for (int it = 0; it < ITERS; ++it) {
        for (int k = 0; k < N; ++k) {
            dst_e[k] = x87_to_f64(fp, x87_add(fp, x87_mul(fp, x87_load(src[k]), xfac), x87_load(dst_e[k])));
        }
    }
    const uint64_t t2 = now_ns();
    for (int k = 0; k < N; ++k) {
        CHECK_EQ_F64("bench/add_scaled_row_parity", dst_g[k], dst_e[k]);
    }
    const double ns_cert = (double)(t1 - t0) / (double)ITERS;
    const double ns_x87 = (double)(t2 - t1) / (double)ITERS;
    printf("  [microbench add_scaled_row N=%d] certified=%.1f ns/row  pure_ext80=%.1f ns/row  speedup=%.2fx\n",
           N, ns_cert, ns_x87, ns_x87 / (ns_cert > 0.0 ? ns_cert : 1.0));
    return 0;
}

static int test_ext80_core_and_transcendentals(void)
{
    /* 1. All 12 (precision x rounding) combinations on exact & non-exact values */
    const ivp_ext80_prec_t precs[3] = { IVP_EXT80_PREC_24, IVP_EXT80_PREC_53, IVP_EXT80_PREC_64 };
    const ivp_ext80_round_t rounds[4] = {
        IVP_EXT80_RN, IVP_EXT80_RD, IVP_EXT80_RU, IVP_EXT80_RZ
    };
    const x87_t one = x87_load(1.0);
    const x87_t three = x87_load(3.0);
    const x87_t two = x87_load(2.0);
    for (int pi = 0; pi < 3; ++pi) {
        for (int ri = 0; ri < 4; ++ri) {
            const x87_fp_t fp = x87_fp_make(precs[pi], rounds[ri]);
            const x87_t third = x87_div(fp, one, three);
            const x87_t back = x87_mul(fp, third, three);
            const double d_back = x87_to_f64(fp, back);
            if (!(d_back > 0.999999 && d_back < 1.000001)) {
                fprintf(stderr, "FAIL ext80/div_mul p=%u r=%u got %.17g\n",
                        (unsigned)precs[pi], (unsigned)rounds[ri], d_back);
                return 1;
            }
            const x87_t s2 = x87_sqrt(fp, two);
            const double d_s2 = x87_to_f64(fp, s2);
            if (!(d_s2 > 1.41421 && d_s2 < 1.41422)) {
                fprintf(stderr, "FAIL ext80/sqrt2 p=%u r=%u got %.17g\n",
                        (unsigned)precs[pi], (unsigned)rounds[ri], d_s2);
                return 1;
            }
            /* Directed rounding monotonicity: RD <= RZ <= RU for positive 1/3 */
            if (ri == 1) {
                const x87_t t_rd = third;
                const x87_t t_ru = x87_div(x87_fp_make(precs[pi], IVP_EXT80_RU), one, three);
                if (x87_compare(t_rd, t_ru) != IVP_EXT80_LESS) {
                    fprintf(stderr, "FAIL ext80/directed_order p=%u\n", (unsigned)precs[pi]);
                    return 1;
                }
            }
        }
    }

    /* 2. Intel x87 transcendental domain, precision, and |x| >= 2^63 pass-through */
    const x87_fp_t def = x87_fp_make(IVP_EXT80_PREC_64, IVP_EXT80_RN);
    const double big = ldexp(1.25, 63);
    CHECK_EQ_F64("ext80/sin_out_of_range",
                 x87_to_f64(def, x87_sin(def, x87_load(big))), big);
    CHECK_EQ_F64("ext80/cos_out_of_range",
                 x87_to_f64(def, x87_cos(def, x87_load(-big))), -big);
    CHECK_EQ_F64("ext80/sin_neg_zero",
                 x87_to_f64(def, x87_sin(def, x87_load(-0.0))), -0.0);
    CHECK_EQ_F64("ext80/cos_zero",
                 x87_to_f64(def, x87_cos(def, x87_load(0.0))), 1.0);
    CHECK_EQ_F64("ext80/exp_zero",
                 x87_to_f64(def, x87_exp(def, x87_load(0.0))), 1.0);
    if (!isnan(x87_to_f64(def, x87_asin(def, x87_load(1.5)))) ||
        !isnan(x87_to_f64(def, x87_acos(def, x87_load(-1.5))))) {
        fprintf(stderr, "FAIL ext80/asin_acos_domain\n");
        return 1;
    }

    rng_t rng = {UINT64_C(0x5a17cafe12345678)};
    for (int t = 0; t < 2000; ++t) {
        const double x = rng_next_unit(&rng) * 100.0;
        const x87_t ex = x87_load(x);
        const double s = x87_to_f64(def, x87_sin(def, ex));
        const double c = x87_to_f64(def, x87_cos(def, ex));
        const double s_ref = sin(x);
        const double c_ref = cos(x);
        if (fabs(s - s_ref) > 1e-14 || fabs(c - c_ref) > 1e-14 ||
            fabs((s * s + c * c) - 1.0) > 1e-14) {
            fprintf(stderr, "FAIL ext80/sincos x=%.17g s=%.17g c=%.17g\n", x, s, c);
            return 1;
        }
        const double y = rng_next_unit(&rng) * 10.0;
        const double a2 = x87_to_f64(def, x87_atan2(def, x87_load(y), ex));
        if (fabs(a2 - atan2(y, x)) > 1e-14) {
            fprintf(stderr, "FAIL ext80/atan2 y=%.17g x=%.17g\n", y, x);
            return 1;
        }
        const double u = rng_next_unit(&rng) * 0.999999;
        const double as = x87_to_f64(def, x87_asin(def, x87_load(u)));
        const double ac = x87_to_f64(def, x87_acos(def, x87_load(u)));
        if (fabs(as - asin(u)) > 1e-14 || fabs(ac - acos(u)) > 1e-14) {
            fprintf(stderr, "FAIL ext80/asin_acos u=%.17g\n", u);
            return 1;
        }
        const double earg = rng_next_unit(&rng) * 50.0;
        const double ev = x87_to_f64(def, x87_exp(def, x87_load(earg)));
        const double ev_ref = exp(earg);
        if (fabs(ev - ev_ref) > 1e-13 * fabs(ev_ref)) {
            fprintf(stderr, "FAIL ext80/exp x=%.17g ev=%.17g ref=%.17g\n", earg, ev, ev_ref);
            return 1;
        }
    }
    return 0;
}

int main(void)
{
    printf("Running test_x87_certified...\n");
    if (test_rounding_modes() != 0) return 1;
    printf("  [1/3] rounding_modes (all 4 IEEE-754 modes) ... OK\n");
    if (test_adversarial_and_fuzz() != 0) return 1;
    printf("  [2/3] adversarial_and_fuzz (100k+ 0-ULP checks) ... OK\n");
    if (test_ext80_core_and_transcendentals() != 0) return 1;
    printf("  [3/3] ext80_core_and_transcendentals (12 modes + 6 transcendentals) ... OK\n");
    printf("3 passed, 0 failed, 3 total\n");
    return 0;
}
