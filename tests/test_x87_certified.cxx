/* test_x87_certified.cxx — Exhaustive 0-ULP / 0-bit verification of the
 * Certified-f64 / Certified-DD fast paths in src/math/ivp_x87.cxx against
 * direct ivp_ext80 80-bit extended reference evaluation across:
 *   1. All four IEEE-754 rounding modes (FE_TONEAREST, FE_DOWNWARD, FE_UPWARD,
 *      FE_TOWARDZERO).
 *   2. Adversarial binary64/binary32 midpoint ties, power-of-2 boundaries,
 *      exact cancellation, +-0.0 sign preservation, subnormals, extremes,
 *      NaN/Inf, and sparse/odd vector lengths.
 *   3. 100k+ randomized trials covering solver, 3D math, quaternion, and
 *      contact/constraint kernels, plus x87 transcendental range/precision checks.
 */
#include "math/ivp_x87.h"
#include "math/ivp_ext80.h"
#include <ivp/math/ivp_fast_math.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fenv.h>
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
    return static_cast<uint64_t>((static_cast<double>(cnt.QuadPart) * 1.0e9) /
                                 static_cast<double>(freq.QuadPart));
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * UINT64_C(1000000000) +
           static_cast<uint64_t>(ts.tv_nsec);
#endif
}

struct rng_t {
    uint64_t state;
    uint64_t next_u64() {
        uint64_t x = state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        state = x;
        return x * UINT64_C(2685821657736338717);
    }
    double next_unit() {
        return (static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0)) * 2.0 - 1.0;
    }
    double next_wide() {
        const uint64_t r = next_u64();
        const int kind = static_cast<int>(r & 15u);
        if (kind == 0) return 0.0;
        if (kind == 1) return -0.0;
        if (kind == 2) return 1.0;
        if (kind == 3) return -1.0;
        if (kind == 4) {
            /* Exact power of 2 or neighbor near 0.25/0.5 ulp boundary */
            const int e = static_cast<int>((r >> 8) % 60u) - 30;
            const double p = std::ldexp(1.0, e);
            return ((r >> 16) & 1u) ? -p : p;
        }
        if (kind == 5) {
            /* Midpoint-adjacent double */
            const double base = std::ldexp(1.0 + static_cast<double>((r >> 16) & 0xffu) / 256.0,
                                           static_cast<int>((r >> 24) % 40u) - 20);
            const double u = std::ldexp(1.0, static_cast<int>((r >> 24) % 40u) - 20 - 52);
            return base + 0.5 * u;
        }
        const int exp = static_cast<int>((r >> 4) % 40u) - 20;
        return std::ldexp(next_unit(), exp);
    }
    float next_f32() {
        return static_cast<float>(next_wide());
    }
};

static bool same_f64_bits(double a, double b)
{
    if (std::isnan(a) && std::isnan(b)) return true;
    uint64_t ba, bb;
    memcpy(&ba, &a, sizeof(ba));
    memcpy(&bb, &b, sizeof(bb));
    return ba == bb;
}

static bool same_f32_bits(float a, float b)
{
    if (std::isnan(a) && std::isnan(b)) return true;
    uint32_t ba, bb;
    memcpy(&ba, &a, sizeof(ba));
    memcpy(&bb, &b, sizeof(bb));
    return ba == bb;
}

typedef ivp_ext80_t X87_Float80;
struct X87_Arithmetic {
    enum Precision { PRECISION_24 = 24, PRECISION_53 = 53, PRECISION_64 = 64 };
    enum Rounding { ROUND_NEAREST = 0, ROUND_DOWN = 1, ROUND_UP = 2, ROUND_TO_ZERO = 3 };
    enum Relation { LESS = -1, EQUAL = 0, GREATER = 1, UNORDERED = 2 };
    ivp_ext80_ctx_t ctx;
    X87_Arithmetic(Precision p, Rounding r, bool, bool)
        : ctx(ivp_ext80_ctx_make(static_cast<uint8_t>(p), static_cast<uint8_t>(r))) {}
    X87_Float80 load(float v) const { return ivp_ext80_from_f32(v); }
    X87_Float80 load(double v) const { return ivp_ext80_from_f64(v); }
    float store_float(const X87_Float80 &v) const { return ivp_ext80_to_f32(ctx, v); }
    double store_double(const X87_Float80 &v) const { return ivp_ext80_to_f64(ctx, v); }
    X87_Float80 add(const X87_Float80 &a, const X87_Float80 &b) const { return ivp_ext80_add(ctx, a, b); }
    X87_Float80 subtract(const X87_Float80 &a, const X87_Float80 &b) const { return ivp_ext80_sub(ctx, a, b); }
    X87_Float80 multiply(const X87_Float80 &a, const X87_Float80 &b) const { return ivp_ext80_mul(ctx, a, b); }
    X87_Float80 divide(const X87_Float80 &a, const X87_Float80 &b) const { return ivp_ext80_div(ctx, a, b); }
    X87_Float80 square_root(const X87_Float80 &a) const { return ivp_ext80_sqrt(ctx, a); }
    X87_Float80 absolute(const X87_Float80 &a) const { return ivp_ext80_abs(a); }
    Relation compare(const X87_Float80 &a, const X87_Float80 &b) const {
        return static_cast<Relation>(ivp_ext80_compare(a, b));
    }
};

static X87_Arithmetic::Rounding ref_rounding(int fe_mode)
{
    X87_Arithmetic::Rounding r = X87_Arithmetic::ROUND_NEAREST;
#ifdef FE_DOWNWARD
    if (fe_mode == FE_DOWNWARD) r = X87_Arithmetic::ROUND_DOWN;
#endif
#ifdef FE_UPWARD
    if (fe_mode == FE_UPWARD) r = X87_Arithmetic::ROUND_UP;
#endif
#ifdef FE_TOWARDZERO
    if (fe_mode == FE_TOWARDZERO) r = X87_Arithmetic::ROUND_TO_ZERO;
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
                (tag), _vg, static_cast<unsigned long long>(_bg), \
                _ve, static_cast<unsigned long long>(_be)); \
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
                (tag), static_cast<double>(_vg), _bg, \
                static_cast<double>(_ve), _be); \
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
    const int n_modes = static_cast<int>(sizeof(modes) / sizeof(modes[0]));
    rng_t rng = {UINT64_C(0x123456789abcdef0)};
    const int saved_mode = fegetround();

    for (int m = 0; m < n_modes; ++m) {
        /* Emscripten's fesetround reports success for directed modes that
         * WebAssembly cannot use: fegetround stays FE_TONEAREST. */
        if (fesetround(modes[m]) != 0 || fegetround() != modes[m]) continue;
        X87_Arithmetic fp(X87_Arithmetic::PRECISION_64, ref_rounding(modes[m]), false, false);

        for (int iter = 0; iter < 500; ++iter) {
            const double a = rng.next_wide();
            const double b = rng.next_wide();
            const double got_mul = ivp_x87_multiply_double(a, b);
            const double exp_mul = fp.store_double(fp.multiply(fp.load(a), fp.load(b)));
            CHECK_EQ_F64("rounding_mode/multiply_double", got_mul, exp_mul);

            if (b != 0.0) {
                const double got_div = ivp_x87_divide_double(a, b);
                const double exp_div = fp.store_double(fp.divide(fp.load(a), fp.load(b)));
                CHECK_EQ_F64("rounding_mode/divide_double", got_div, exp_div);
            }

            double src[9], dst_got[9], dst_exp[9];
            for (int i = 0; i < 9; ++i) {
                src[i] = rng.next_wide();
                dst_got[i] = dst_exp[i] = rng.next_wide();
            }
            const double fac = rng.next_wide();
            ivp_x87_add_scaled_row(dst_got, src, fac, 9);
            const X87_Float80 xfac = fp.load(fac);
            for (int i = 0; i < 9; ++i) {
                dst_exp[i] = fp.store_double(fp.add(fp.multiply(fp.load(src[i]), xfac), fp.load(dst_exp[i])));
                CHECK_EQ_F64("rounding_mode/add_scaled_row", dst_got[i], dst_exp[i]);
            }

            const double got_dot = ivp_x87_dot_product_forward(src, dst_exp, 9);
            X87_Float80 xsum = fp.load(0.0);
            for (int i = 0; i < 9; ++i) {
                xsum = fp.add(xsum, fp.multiply(fp.load(src[i]), fp.load(dst_exp[i])));
            }
            CHECK_EQ_F64("rounding_mode/dot_forward", got_dot, fp.store_double(xsum));
        }
    }

    fesetround(saved_mode);
    return 0;
}

/* ivp_x87_contact_normal_jacobian evaluated on the 80-bit reference path. */
static int check_contact_normal_jacobian(const X87_Arithmetic &fp, const char *tag,
                                         const ivp_mat3r_t *rot, const ivp_vec3f_t *normal,
                                         const ivp_vec3f_t *point, bool second_body)
{
    ivp_vec3f_t got;
    ivp_x87_contact_normal_jacobian(rot, normal, point, second_body, &got);
    X87_Float80 ln[3];
    for (int axis = 0; axis < 3; ++axis) {
        const X87_Float80 x = fp.multiply(fp.load(rot->rows[0].k[axis]), fp.load(normal->k[0]));
        const X87_Float80 y = fp.multiply(fp.load(rot->rows[1].k[axis]), fp.load(normal->k[1]));
        const X87_Float80 z = fp.multiply(fp.load(rot->rows[2].k[axis]), fp.load(normal->k[2]));
        if (axis == 0)
            ln[axis] = second_body ? fp.add(fp.add(x, y), z) : fp.add(fp.add(z, y), x);
        else
            ln[axis] = fp.load(fp.store_float(fp.add(fp.add(y, x), z)));
    }
    const X87_Float80 px = fp.load(point->k[0]);
    const X87_Float80 py = fp.load(point->k[1]);
    const X87_Float80 pz = fp.load(point->k[2]);
    CHECK_EQ_F32(tag, got.k[0],
                 fp.store_float(fp.subtract(fp.multiply(ln[2], py), fp.multiply(ln[1], pz))));
    CHECK_EQ_F32(tag, got.k[1],
                 fp.store_float(fp.subtract(fp.multiply(ln[0], pz), fp.multiply(ln[2], px))));
    CHECK_EQ_F32(tag, got.k[2],
                 fp.store_float(fp.subtract(fp.load(fp.store_double(fp.multiply(ln[1], px))),
                                            fp.load(fp.store_double(fp.multiply(ln[0], py))))));
    return 0;
}

static int test_adversarial_and_fuzz(void)
{
    fesetround(FE_TONEAREST);
    X87_Arithmetic fp(X87_Arithmetic::PRECISION_64, X87_Arithmetic::ROUND_NEAREST, false, false);
    rng_t rng = {UINT64_C(0x9e3779b97f4a7c15)};

    /* 1. Adversarial special doubles for divide/multiply/add_scaled_row/back_substitute */
    const double specials[] = {
        0.0, -0.0, 1.0, -1.0, 2.0, -2.0, 0.5, -0.5,
        1.0 + std::ldexp(1.0, -52), 1.0 - std::ldexp(1.0, -53),
        std::ldexp(1.0, -53), -std::ldexp(1.0, -53),
        1.0e-315, -1.0e-315, 1.0e-295, 1.0e295, 1.0e140, 1.0e-140,
        3.14159265358979323846, -2.71828182845904523536,
        static_cast<double>(INFINITY), -static_cast<double>(INFINITY),
        static_cast<double>(NAN)
    };
    const int n_spec = static_cast<int>(sizeof(specials) / sizeof(specials[0]));

    for (int i = 0; i < n_spec; ++i) {
        for (int j = 0; j < n_spec; ++j) {
            const double a = specials[i], b = specials[j];
            CHECK_EQ_F64("special/multiply_double",
                         ivp_x87_multiply_double(a, b),
                         fp.store_double(fp.multiply(fp.load(a), fp.load(b))));
            if (b != 0.0 && !std::isnan(b)) {
                CHECK_EQ_F64("special/divide_double",
                             ivp_x87_divide_double(a, b),
                             fp.store_double(fp.divide(fp.load(a), fp.load(b))));
            }
        }
    }

    /* Exact-zero product ln0 * (-0): x87 gives -0 - (-0) = +0 in jacobian.z */
    {
        ivp_mat3r_t ident;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                ident.rows[r].k[c] = static_cast<ivp_real_t>(r == c ? 1.0 : 0.0);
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
    const int n_len = static_cast<int>(sizeof(lengths) / sizeof(lengths[0]));
    double src[132], dst_g[132], dst_e[132], upper[132], sol_g[132], sol_e[132];

    for (int li = 0; li < n_len; ++li) {
        const int n = lengths[li];
        for (int trial = 0; trial < 300; ++trial) {
            const double fac = (trial % 17 == 0) ? 0.0 : (trial % 19 == 0) ? -0.0 : rng.next_wide();
            for (int k = 0; k < n; ++k) {
                src[k] = (trial % 3 == 0 && (rng.next_u64() & 3u) != 0u) ? 0.0 : rng.next_wide();
                if (trial % 11 == 0 && k < n_spec) src[k] = specials[k % n_spec];
                dst_g[k] = dst_e[k] = rng.next_wide();
                if (trial % 13 == 0 && k < n_spec) dst_g[k] = dst_e[k] = specials[(k + trial) % n_spec];
            }
            ivp_x87_add_scaled_row(dst_g, src, fac, n);
            const X87_Float80 xfac = fp.load(fac);
            for (int k = 0; k < n; ++k) {
                dst_e[k] = fp.store_double(fp.add(fp.multiply(fp.load(src[k]), xfac), fp.load(dst_e[k])));
                CHECK_EQ_F64("fuzz/add_scaled_row", dst_g[k], dst_e[k]);
            }

            const double got_f = ivp_x87_dot_product_forward(src, dst_e, n);
            X87_Float80 sf = fp.load(0.0);
            for (int k = 0; k < n; ++k) sf = fp.add(sf, fp.multiply(fp.load(src[k]), fp.load(dst_e[k])));
            CHECK_EQ_F64("fuzz/dot_forward", got_f, fp.store_double(sf));

            const double got_b = ivp_x87_dot_product_backward(src, dst_e, n);
            X87_Float80 sb = fp.load(0.0);
            for (int k = n - 1; k >= 0; --k) sb = fp.add(sb, fp.multiply(fp.load(src[k]), fp.load(dst_e[k])));
            CHECK_EQ_F64("fuzz/dot_backward", got_b, fp.store_double(sb));

            /* Test back_substitute_gauss_row including exact zero-sign and huge pivot cases */
            const int pivot = static_cast<int>(rng.next_u64() % static_cast<uint64_t>(n));
            for (int k = 0; k < n; ++k) {
                upper[k] = (trial % 5 == 0) ? ((k == pivot) ? 2.0 : ((k & 1) ? -1.0 : 0.0)) : rng.next_wide();
                sol_g[k] = sol_e[k] = (trial % 5 == 0) ? ((k & 1) ? -0.0 : 0.0) : rng.next_wide();
            }
            const double eps = 1.0e-12;
            const bool ok_g = ivp_x87_back_substitute_gauss_row(upper, sol_g, pivot, n, eps);
            X87_Float80 res = fp.load(sol_e[pivot]);
            for (int k = n - 1; k > pivot; --k) {
                res = fp.subtract(res, fp.multiply(fp.load(upper[k]), fp.load(sol_e[k])));
            }
            const X87_Float80 diag = fp.load(upper[pivot]);
            bool ok_e = true;
            if (fp.compare(fp.absolute(diag), fp.load(eps)) == X87_Arithmetic::LESS) {
                if (fp.compare(fp.absolute(res), fp.multiply(fp.load(eps), fp.load(1000.0))) == X87_Arithmetic::GREATER) {
                    ok_e = false;
                } else {
                    sol_e[pivot] = 0.0;
                }
            } else {
                sol_e[pivot] = fp.store_double(fp.divide(res, diag));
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
            vec[r] = rng.next_wide();
            for (int c = 0; c < 3; ++c) rot[r][c] = rng.next_wide();
        }
        ivp_x87_rotate3d(rot, vec, out_g);
        const X87_Float80 vx = fp.load(vec[0]), vy = fp.load(vec[1]), vz = fp.load(vec[2]);
        for (int axis = 0; axis < 3; ++axis) {
            const X87_Float80 px = fp.multiply(fp.load(rot[axis][0]), vx);
            const X87_Float80 py = fp.multiply(fp.load(rot[axis][1]), vy);
            const X87_Float80 pz = fp.multiply(fp.load(rot[axis][2]), vz);
            const double exp = fp.store_double(axis == 0 ? fp.add(fp.add(pz, py), px) : fp.add(fp.add(px, pz), py));
            CHECK_EQ_F64("fuzz/rotate3d", out_g[axis], exp);
        }

        /* Quaternion normalize & quat_to_mat3 */
        double qg[4], qe[4];
        for (int i = 0; i < 4; ++i) qg[i] = qe[i] = rng.next_wide();
        const bool qok_g = ivp_x87_quat_normalize(qg);
        const X87_Float80 qx = fp.load(qe[0]), qy = fp.load(qe[1]), qz = fp.load(qe[2]), qw = fp.load(qe[3]);
        const X87_Float80 qsq = fp.add(fp.add(fp.add(fp.multiply(qx, qx), fp.multiply(qy, qy)),
                                              fp.multiply(qz, qz)), fp.multiply(qw, qw));
        const bool qok_e = fp.compare(qsq, fp.load(IVP_REF_DOUBLE_EPS)) == X87_Arithmetic::GREATER;
        if (qok_g != qok_e) {
            fprintf(stderr, "FAIL [fuzz/quat_normalize]: ret mismatch\n");
            return 1;
        }
        if (qok_e) {
            const X87_Float80 qinv = fp.divide(fp.load(1.0), fp.square_root(qsq));
            for (int i = 0; i < 4; ++i) {
                qe[i] = fp.store_double(fp.multiply(fp.load(qe[i]), qinv));
                CHECK_EQ_F64("fuzz/quat_normalize", qg[i], qe[i]);
            }
        }

        /* ivp_x87_surface_speed */
        ivp_mat3r_t mat;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                mat.rows[r].k[c] = static_cast<ivp_real_t>(rot[r][c]);
        ivp_vec3f_t pt, lin, ang, vel_g;
        for (int a = 0; a < 3; ++a) {
            pt.k[a] = rng.next_f32();
            lin.k[a] = rng.next_f32();
            ang.k[a] = rng.next_f32();
        }
        ivp_x87_surface_speed(&mat, &pt, &lin, &ang, &vel_g);

        /* ivp_x87_contact_normal_jacobian, with signed zeros in the point */
        {
            ivp_vec3f_t jn, jp;
            for (int a = 0; a < 3; ++a) {
                jn.k[a] = rng.next_f32();
                const uint64_t pick = rng.next_u64() & 7u;
                jp.k[a] = pick == 0u ? 0.0f : pick == 1u ? -0.0f : rng.next_f32();
            }
            if (check_contact_normal_jacobian(fp, "fuzz/contact_normal_jacobian",
                                              &mat, &jn, &jp, (trial & 1) != 0) != 0)
                return 1;
        }
        X87_Float80 cr[3];
        for (int a = 0; a < 3; ++a) {
            const int y = (a + 1) % 3, z = (a + 2) % 3;
            cr[a] = fp.subtract(fp.multiply(fp.load(ang.k[y]), fp.load(pt.k[z])),
                                fp.multiply(fp.load(pt.k[y]), fp.load(ang.k[z])));
        }
        cr[2] = fp.load(fp.store_float(cr[2]));
        for (int a = 0; a < 3; ++a) {
            X87_Float80 w = fp.add(fp.add(fp.multiply(cr[2], fp.load(mat.rows[a].k[2])),
                                          fp.multiply(cr[1], fp.load(mat.rows[a].k[1]))),
                                   fp.multiply(cr[0], fp.load(mat.rows[a].k[0])));
            if (a != 2) w = fp.load(fp.store_float(w));
            w = fp.add(w, fp.load(lin.k[a]));
            if (a == 2) w = fp.load(fp.store_double(w));
            CHECK_EQ_F32("fuzz/surface_speed", vel_g.k[a], fp.store_float(w));
        }

        /* ivp_x87_accumulate_contact_response */
        ivp_vec3f_t ld, ad, nm, aj;
        for (int a = 0; a < 3; ++a) {
            ld.k[a] = rng.next_f32();
            ad.k[a] = rng.next_f32();
            nm.k[a] = rng.next_f32();
            aj.k[a] = rng.next_f32();
        }
        const double prev = rng.next_wide();
        const double sgn = (trial & 1) ? 1.0 : -1.0;
        const bool store_ang = (trial & 2) != 0;
        const double got_resp = ivp_x87_accumulate_contact_response(prev, store_ang, sgn, &ld, &ad, &nm, &aj);
        X87_Float80 xang = fp.add(fp.add(fp.multiply(fp.load(ad.k[2]), fp.load(aj.k[2])),
                                         fp.multiply(fp.load(ad.k[1]), fp.load(aj.k[1]))),
                                  fp.multiply(fp.load(ad.k[0]), fp.load(aj.k[0])));
        if (store_ang) xang = fp.load(fp.store_double(xang));
        const X87_Float80 xlin = fp.add(fp.add(fp.multiply(fp.load(ld.k[2]), fp.load(nm.k[2])),
                                               fp.multiply(fp.load(ld.k[1]), fp.load(nm.k[1]))),
                                        fp.multiply(fp.load(ld.k[0]), fp.load(nm.k[0])));
        const double exp_resp = fp.store_double(fp.add(fp.load(prev), fp.multiply(fp.load(sgn), fp.add(xlin, xang))));
        CHECK_EQ_F64("fuzz/accumulate_contact_response", got_resp, exp_resp);
    }

    /* 4. Back-to-back micro-benchmark (Certified vs pure libx87) */
    const int N = 128;
    const int ITERS = 20000;
    for (int k = 0; k < N; ++k) {
        src[k] = (k % 3 == 0) ? 0.0 : (0.123456789 * static_cast<double>(k + 1));
        dst_g[k] = dst_e[k] = -0.987654321 * static_cast<double>(k + 1);
    }
    const double bench_fac = 0.37129485712345;
    const uint64_t t0 = now_ns();
    for (int it = 0; it < ITERS; ++it) {
        ivp_x87_add_scaled_row(dst_g, src, bench_fac, N);
    }
    const uint64_t t1 = now_ns();
    const X87_Float80 xfac = fp.load(bench_fac);
    for (int it = 0; it < ITERS; ++it) {
        for (int k = 0; k < N; ++k) {
            dst_e[k] = fp.store_double(fp.add(fp.multiply(fp.load(src[k]), xfac), fp.load(dst_e[k])));
        }
    }
    const uint64_t t2 = now_ns();
    for (int k = 0; k < N; ++k) {
        CHECK_EQ_F64("bench/add_scaled_row_parity", dst_g[k], dst_e[k]);
    }
    const double ns_cert = static_cast<double>(t1 - t0) / static_cast<double>(ITERS);
    const double ns_x87 = static_cast<double>(t2 - t1) / static_cast<double>(ITERS);
    printf("  [microbench add_scaled_row N=%d] certified=%.1f ns/row  pure_ext80=%.1f ns/row  speedup=%.2fx\n",
           N, ns_cert, ns_x87, ns_x87 / (ns_cert > 0.0 ? ns_cert : 1.0));
    return 0;
}

static int test_ext80_core_and_transcendentals(void)
{
    /* 1. All 12 (precision x rounding) combinations on exact & non-exact values */
    const uint8_t precs[3] = { IVP_EXT80_PREC_24, IVP_EXT80_PREC_53, IVP_EXT80_PREC_64 };
    const uint8_t rounds[4] = {
        IVP_EXT80_RN, IVP_EXT80_RD, IVP_EXT80_RU, IVP_EXT80_RZ
    };
    const ivp_ext80_t one = ivp_ext80_from_f64(1.0);
    const ivp_ext80_t three = ivp_ext80_from_f64(3.0);
    const ivp_ext80_t two = ivp_ext80_from_f64(2.0);
    for (int pi = 0; pi < 3; ++pi) {
        for (int ri = 0; ri < 4; ++ri) {
            const ivp_ext80_ctx_t ctx = ivp_ext80_ctx_make(precs[pi], rounds[ri]);
            const ivp_ext80_t third = ivp_ext80_div(ctx, one, three);
            const ivp_ext80_t back = ivp_ext80_mul(ctx, third, three);
            const double d_back = ivp_ext80_to_f64(ctx, back);
            if (!(d_back > 0.999999 && d_back < 1.000001)) {
                fprintf(stderr, "FAIL ext80/div_mul p=%u r=%u got %.17g\n",
                        precs[pi], rounds[ri], d_back);
                return 1;
            }
            const ivp_ext80_t s2 = ivp_ext80_sqrt(ctx, two);
            const double d_s2 = ivp_ext80_to_f64(ctx, s2);
            if (!(d_s2 > 1.41421 && d_s2 < 1.41422)) {
                fprintf(stderr, "FAIL ext80/sqrt2 p=%u r=%u got %.17g\n",
                        precs[pi], rounds[ri], d_s2);
                return 1;
            }
            /* Directed rounding monotonicity: RD <= RZ <= RU for positive 1/3 */
            if (ri == 1) {
                const ivp_ext80_t t_rd = third;
                const ivp_ext80_t t_ru = ivp_ext80_div(
                    ivp_ext80_ctx_make(precs[pi], IVP_EXT80_RU), one, three);
                if (ivp_ext80_compare(t_rd, t_ru) != IVP_EXT80_LESS) {
                    fprintf(stderr, "FAIL ext80/directed_order p=%u\n", precs[pi]);
                    return 1;
                }
            }
        }
    }

    /* 2. Intel x87 transcendental domain, precision, and |x| >= 2^63 pass-through */
    const ivp_ext80_ctx_t def = ivp_ext80_ctx_make(IVP_EXT80_PREC_64, IVP_EXT80_RN);
    const double big = std::ldexp(1.25, 63);
    CHECK_EQ_F64("ext80/sin_out_of_range",
                 ivp_ext80_to_f64(def, ivp_ext80_sin(def, ivp_ext80_from_f64(big))), big);
    CHECK_EQ_F64("ext80/cos_out_of_range",
                 ivp_ext80_to_f64(def, ivp_ext80_cos(def, ivp_ext80_from_f64(-big))), -big);
    CHECK_EQ_F64("ext80/sin_neg_zero",
                 ivp_ext80_to_f64(def, ivp_ext80_sin(def, ivp_ext80_from_f64(-0.0))), -0.0);
    CHECK_EQ_F64("ext80/cos_zero",
                 ivp_ext80_to_f64(def, ivp_ext80_cos(def, ivp_ext80_from_f64(0.0))), 1.0);
    CHECK_EQ_F64("ext80/exp_zero",
                 ivp_ext80_to_f64(def, ivp_ext80_exp(def, ivp_ext80_from_f64(0.0))), 1.0);
    if (!std::isnan(ivp_ext80_to_f64(def, ivp_ext80_asin(def, ivp_ext80_from_f64(1.5)))) ||
        !std::isnan(ivp_ext80_to_f64(def, ivp_ext80_acos(def, ivp_ext80_from_f64(-1.5))))) {
        fprintf(stderr, "FAIL ext80/asin_acos_domain\n");
        return 1;
    }

    rng_t rng{UINT64_C(0x5a17cafe12345678)};
    for (int t = 0; t < 2000; ++t) {
        const double x = rng.next_unit() * 100.0;
        const ivp_ext80_t ex = ivp_ext80_from_f64(x);
        const double s = ivp_ext80_to_f64(def, ivp_ext80_sin(def, ex));
        const double c = ivp_ext80_to_f64(def, ivp_ext80_cos(def, ex));
        const double s_ref = std::sin(x);
        const double c_ref = std::cos(x);
        if (std::fabs(s - s_ref) > 1e-14 || std::fabs(c - c_ref) > 1e-14 ||
            std::fabs((s * s + c * c) - 1.0) > 1e-14) {
            fprintf(stderr, "FAIL ext80/sincos x=%.17g s=%.17g c=%.17g\n", x, s, c);
            return 1;
        }
        const double y = rng.next_unit() * 10.0;
        const double a2 = ivp_ext80_to_f64(def, ivp_ext80_atan2(def, ivp_ext80_from_f64(y), ex));
        if (std::fabs(a2 - std::atan2(y, x)) > 1e-14) {
            fprintf(stderr, "FAIL ext80/atan2 y=%.17g x=%.17g\n", y, x);
            return 1;
        }
        const double u = rng.next_unit() * 0.999999;
        const double as = ivp_ext80_to_f64(def, ivp_ext80_asin(def, ivp_ext80_from_f64(u)));
        const double ac = ivp_ext80_to_f64(def, ivp_ext80_acos(def, ivp_ext80_from_f64(u)));
        if (std::fabs(as - std::asin(u)) > 1e-14 || std::fabs(ac - std::acos(u)) > 1e-14) {
            fprintf(stderr, "FAIL ext80/asin_acos u=%.17g\n", u);
            return 1;
        }
        const double earg = rng.next_unit() * 50.0;
        const double ev = ivp_ext80_to_f64(def, ivp_ext80_exp(def, ivp_ext80_from_f64(earg)));
        const double ev_ref = std::exp(earg);
        if (std::fabs(ev - ev_ref) > 1e-13 * std::fabs(ev_ref)) {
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
