/* ivp_x87_cert.hxx — Certified hardware f64 / double-double fast paths for
 * 80-bit x87 software emulation (IVP_X87_ARITHMETIC == IVP_X87_SOFT).
 *
 * Soundness contract:
 *   Every certified helper computes a hardware IEEE-754 value together with a
 *   mathematically rigorous upper bound on |X_x87 - value| under FE_TONEAREST
 *   with FP contraction disabled (-ffp-contract=off / /fp:strict).  A result is
 *   accepted ONLY when the entire interval [value - bound, value + bound] lies
 *   strictly between adjacent binary64 (or binary32) rounding midpoints in the
 *   normal range, or when err == 0.0 and hi == 0.0 && lo == 0.0 (exact zero
 *   with IEEE-754 sign bit preserved).  Any non-default rounding mode, extreme
 *   or subnormal value, non-exact cancellation near zero, or midpoint boundary
 *   falls back transparently to libx87.
 */
#ifndef IVP_X87_CERT_HXX
#define IVP_X87_CERT_HXX

#include <cmath>
#include <cstdint>
#include <cstring>
#include <fenv.h>
#include <new>

#if defined(_MSC_VER)
#define IVP_CERT_INLINE __forceinline
#define IVP_CERT_COLD_NOINLINE __declspec(noinline)
#elif defined(__clang__) || defined(__GNUC__)
#define IVP_CERT_INLINE __attribute__((always_inline)) inline
#define IVP_CERT_COLD_NOINLINE __attribute__((noinline, cold))
#else
#define IVP_CERT_INLINE inline
#define IVP_CERT_COLD_NOINLINE
#endif

#if defined(__aarch64__) || defined(_M_ARM64)
#include <arm_neon.h>
#define IVP_X87_CERT_NEON 1
#else
#define IVP_X87_CERT_NEON 0
#endif

#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#include <emmintrin.h>
#define IVP_X87_CERT_SSE2 1
#else
#define IVP_X87_CERT_SSE2 0
#endif

namespace ivp_x87_cert {

/* Strictly greater than 2^-64 (~5.42101e-20) and 2^-53 (~1.11022e-16). */
static constexpr double U64_GUARD = 6.5e-20;
static constexpr double U53_GUARD = 1.5e-16;
static constexpr double MIDPOINT_SAFETY = 1.0 - 1.0e-7;
static constexpr double F64_FAST_HALF_ULP = 2.7e-17; /* < 2^-55 (~2.7755e-17) */
static constexpr double F32_FAST_HALF_ULP = 2.9e-8;  /* < 2^-25 (~2.9802e-8) */
static constexpr double F64_CERT_MIN = 1.0e-290;
static constexpr double F64_CERT_MAX = 1.0e290;
static constexpr double F64_IN_MIN = 1.0e-130;
static constexpr double F64_IN_MAX = 1.0e130;
static constexpr double F32_CERT_MIN = 1.0e-34;
static constexpr double F32_CERT_MAX = 1.0e34;
static constexpr float F32_IN_MIN = 1.0e-34f;
static constexpr float F32_IN_MAX = 1.0e34f;

struct dd_t {
    double hi;
    double lo;
};

struct cert_dd {
    double hi;
    double lo;
    double err; /* Rigorous upper bound: |X_x87 - (hi + lo)| <= err */
};

static IVP_CERT_INLINE bool round_nearest()
{
#if defined(__aarch64__) && (defined(__clang__) || defined(__GNUC__))
    uint64_t fpcr;
    __asm__ __volatile__("mrs %0, fpcr" : "=r"(fpcr));
    return ((fpcr >> 22) & 3u) == 0u;
#elif IVP_X87_CERT_SSE2
    return (_mm_getcsr() & 0x6000u) == 0u;
#elif defined(__EMSCRIPTEN__)
    return true;
#else
    return fegetround() == FE_TONEAREST;
#endif
}

/* Pure-FP range guard (zero FP<->GPR moves). Rejects NaN, Inf, and subnormals.
 * For any two safe inputs, a * b and fma(a, b, -p) cannot overflow or underflow
 * into subnormals, so TwoProd is exact in R. */
static IVP_CERT_INLINE bool input_safe(double x)
{
    const double ax = std::fabs(x);
    return x == 0.0 || (ax >= F64_IN_MIN && ax <= F64_IN_MAX);
}

static IVP_CERT_INLINE bool f32_input_safe(float x)
{
    const float ax = std::fabs(x);
    return x == 0.0f || (ax >= F32_IN_MIN && ax <= F32_IN_MAX);
}

/* Knuth TwoSum: exact in R whenever a + b does not overflow. */
static IVP_CERT_INLINE dd_t two_sum(double a, double b)
{
    const double s = a + b;
    const double bb = s - a;
    const double err = (a - (s - bb)) + (b - bb);
    return {s, err};
}

/* Renormalize (hi, lo) without corrupting exact -0.0 when lo == 0.0. */
static IVP_CERT_INLINE dd_t fast_renorm(double hi, double lo)
{
    if (lo == 0.0) return {hi, 0.0};
    return two_sum(hi, lo);
}

/* Dekker/FMA TwoProd: exact in R for normal non-overflowing products. */
static IVP_CERT_INLINE dd_t two_prod(double a, double b)
{
    const double p = a * b;
    const double err = std::fma(a, b, -p);
    return {p, err};
}

/* Exact distance from a normal non-zero double `x` to its nearest rounding
 * midpoint (0.25 * ulp(x) if |x| is a power of 2, else 0.5 * ulp(x)). */
static IVP_CERT_INLINE double half_ulp_f64(double x)
{
    uint64_t bits;
    memcpy(&bits, &x, sizeof(bits));
    const uint64_t exp = (bits >> 52) & UINT64_C(0x7ff);
    const uint64_t is_pow2 = ((bits & UINT64_C(0x000fffffffffffff)) == 0u) ? 1u : 0u;
    const uint64_t half_bits = (exp - 53u - is_pow2) << 52;
    double half_ulp;
    memcpy(&half_ulp, &half_bits, sizeof(half_ulp));
    return half_ulp;
}

/* Exact distance from a normal non-zero float `f` to its nearest binary32
 * rounding midpoint, returned exactly as double. */
static IVP_CERT_INLINE double half_ulp_f32(float f)
{
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    const uint32_t exp = (bits >> 23) & 0xffu;
    const uint32_t is_pow2 = ((bits & 0x007fffffu) == 0u) ? 1u : 0u;
    const uint64_t d_exp = static_cast<uint64_t>(exp) + (1023u - 127u) - 24u - is_pow2;
    const uint64_t half_bits = d_exp << 52;
    double half_ulp;
    memcpy(&half_ulp, &half_bits, sizeof(half_ulp));
    return half_ulp;
}

/* Certify that store_double(X_x87) == *out when |X_x87 - (hi + lo)| <= err. */
static IVP_CERT_INLINE bool to_double(double hi, double lo, double err, double *out)
{
    if (!(err >= 0.0)) return false;
    if (hi == 0.0 && lo == 0.0 && err == 0.0) {
        *out = hi;
        return true;
    }
    const dd_t r = fast_renorm(hi, lo);
    const double a = std::fabs(r.hi);
    if (!(a >= F64_CERT_MIN && a <= F64_CERT_MAX)) {
        return false;
    }
    const double dist = std::fabs(r.lo) + err;
    if (dist < F64_FAST_HALF_ULP * a) {
        *out = r.hi;
        return true;
    }
    if (dist < half_ulp_f64(r.hi) * MIDPOINT_SAFETY) {
        *out = r.hi;
        return true;
    }
    return false;
}

static IVP_CERT_INLINE bool to_double(const cert_dd &v, double *out)
{
    return to_double(v.hi, v.lo, v.err, out);
}

/* Certify that store_float(X_x87) == *out when |X_x87 - val| <= err. */
static IVP_CERT_INLINE bool to_float_f64(double val, double err, float *out)
{
    if (!(err >= 0.0)) return false;
    if (val == 0.0 && err == 0.0) {
        *out = static_cast<float>(val);
        return true;
    }
    const double a = std::fabs(val);
    if (!(a >= F32_CERT_MIN && a <= F32_CERT_MAX)) {
        return false;
    }
    const float f = static_cast<float>(val);
    const double dist = std::fabs(val - static_cast<double>(f)) + err;
    if (dist < F32_FAST_HALF_ULP * a) {
        *out = f;
        return true;
    }
    if (dist < half_ulp_f32(f) * MIDPOINT_SAFETY) {
        *out = f;
        return true;
    }
    return false;
}

static IVP_CERT_INLINE bool to_float(const cert_dd &v, float *out)
{
    if (!(v.err >= 0.0)) return false;
    if (v.hi == 0.0 && v.lo == 0.0 && v.err == 0.0) {
        *out = static_cast<float>(v.hi);
        return true;
    }
    const dd_t r = fast_renorm(v.hi, v.lo);
    return to_float_f64(r.hi, std::fabs(r.lo) + v.err, out);
}

/* ── Certified double-double arithmetic mirroring 80-bit x87 ────────────── */

static IVP_CERT_INLINE cert_dd dd_exact(double a)
{
    return {a, 0.0, 0.0};
}

static IVP_CERT_INLINE cert_dd dd_neg(const cert_dd &a)
{
    return {-a.hi, -a.lo, a.err};
}

static IVP_CERT_INLINE cert_dd dd_mul_f64(double a, double b)
{
    const dd_t p = two_prod(a, b);
    return {p.hi, p.lo, U64_GUARD * std::fabs(p.hi)};
}

static IVP_CERT_INLINE cert_dd dd_add(const cert_dd &a, const cert_dd &b)
{
    const dd_t s = two_sum(a.hi, b.hi);
    const double lo = (s.lo + a.lo) + b.lo;
    const dd_t r = fast_renorm(s.hi, lo);
    const double err = (a.err + b.err) * (1.0 + U64_GUARD)
                     + U64_GUARD * std::fabs(r.hi)
                     + (2.0 * U53_GUARD) * (std::fabs(s.lo) + std::fabs(a.lo) + std::fabs(b.lo));
    return {r.hi, r.lo, err * (1.0 + 1.0e-12)};
}

static IVP_CERT_INLINE cert_dd dd_sub(const cert_dd &a, const cert_dd &b)
{
    return dd_add(a, dd_neg(b));
}

static IVP_CERT_INLINE cert_dd dd_add_f64(const cert_dd &a, double b)
{
    const dd_t s = two_sum(a.hi, b);
    const double lo = s.lo + a.lo;
    const dd_t r = fast_renorm(s.hi, lo);
    const double err = a.err * (1.0 + U64_GUARD)
                     + U64_GUARD * std::fabs(r.hi)
                     + U53_GUARD * (std::fabs(s.lo) + std::fabs(a.lo));
    return {r.hi, r.lo, err * (1.0 + 1.0e-12)};
}

static IVP_CERT_INLINE cert_dd dd_sub_f64(const cert_dd &a, double b)
{
    return dd_add_f64(a, -b);
}

/* Product of two cert_dd values (caller ensures operands are within safe range). */
static IVP_CERT_INLINE cert_dd dd_mul(const cert_dd &a, const cert_dd &b)
{
    const dd_t p = two_prod(a.hi, b.hi);
    const double t0 = a.hi * b.lo;
    const double t1 = a.lo * b.hi;
    const double cross = t0 + t1;
    const dd_t r = fast_renorm(p.hi, p.lo + cross);
    const double mag_a = std::fabs(a.hi) + std::fabs(a.lo);
    const double mag_b = std::fabs(b.hi) + std::fabs(b.lo);
    const double approx_err = std::fabs(a.lo * b.lo)
                            + (3.0 * U53_GUARD) * (std::fabs(p.lo) + std::fabs(t0) + std::fabs(t1));
    const double prop_err = a.err * mag_b + b.err * mag_a + a.err * b.err;
    const double total = (prop_err + approx_err + U64_GUARD * std::fabs(r.hi)) * (1.0 + 1.0e-12);
    return {r.hi, r.lo, total};
}

static IVP_CERT_INLINE cert_dd dd_mul_by_f64(const cert_dd &a, double b)
{
    const dd_t p = two_prod(a.hi, b);
    const double t = a.lo * b;
    const dd_t r = fast_renorm(p.hi, p.lo + t);
    const double approx_err = (2.0 * U53_GUARD) * (std::fabs(p.lo) + std::fabs(t));
    const double total = (a.err * std::fabs(b) + approx_err + U64_GUARD * std::fabs(r.hi)) * (1.0 + 1.0e-12);
    return {r.hi, r.lo, total};
}

/* Quotient a / b where b is an exact non-zero safe double. */
static inline cert_dd dd_div_f64(const cert_dd &a, double b)
{
    const double q_hi = a.hi / b;
    const double rem_hi = std::fma(-q_hi, b, a.hi);
    const double rem = rem_hi + a.lo;
    const double q_lo = rem / b;
    const dd_t r = fast_renorm(q_hi, q_lo);
    const double inv_b = 1.0 / std::fabs(b);
    const double approx_err = (2.0 * U53_GUARD) * ((std::fabs(rem_hi) + std::fabs(a.lo)) * inv_b + std::fabs(q_lo));
    const double total = (a.err * inv_b + approx_err + U64_GUARD * std::fabs(r.hi)) * (1.0 + 1.0e-12);
    return {r.hi, r.lo, total};
}

/* 1.0 / b to ~106 bits (requires b != 0 and input_safe(b)). */
static inline cert_dd dd_recip_f64(double b)
{
    const double q_hi = 1.0 / b;
    const double rem = std::fma(-q_hi, b, 1.0);
    const double q_lo = rem / b;
    const dd_t r = fast_renorm(q_hi, q_lo);
    const double approx_err = (2.0 * U53_GUARD) * std::fabs(q_lo);
    const double total = (approx_err + U64_GUARD * std::fabs(r.hi)) * (1.0 + 1.0e-12);
    return {r.hi, r.lo, total};
}

/* Certified num / den where den is a non-zero cert_dd with den.err < 0.05 * |den.hi|. */
static inline bool dd_div_scalar_by_dd(double num, const cert_dd &den, cert_dd *out)
{
    const double ad = std::fabs(den.hi);
    if (!input_safe(num) || !(ad >= F64_IN_MIN && ad <= F64_IN_MAX) ||
        !(den.err >= 0.0) || den.err + std::fabs(den.lo) >= 0.05 * ad) {
        return false;
    }
    const double q_hi = num / den.hi;
    if (!input_safe(q_hi)) return false;
    const double rem = std::fma(-q_hi, den.hi, num) - q_hi * den.lo;
    const double q_lo = rem / den.hi;
    const dd_t r = fast_renorm(q_hi, q_lo);
    const double inv_d = 1.0 / ad;
    const double prop = (std::fabs(num) * den.err) * (inv_d * inv_d * 1.15);
    const double approx = (4.0 * U53_GUARD) * (std::fabs(q_lo) + std::fabs(q_hi * den.lo) * inv_d)
                        + std::fabs(q_lo * den.lo) * inv_d * 2.0;
    const double total = (prop + approx + U64_GUARD * std::fabs(r.hi)) * (1.0 + 1.0e-12);
    *out = {r.hi, r.lo, total};
    return true;
}

/* Certified sqrt(a) for positive safe normal a with a.err < 0.25 * a.hi. */
static inline bool dd_sqrt(const cert_dd &a, cert_dd *out)
{
    if (!(a.hi >= F64_IN_MIN && a.hi <= F64_IN_MAX) || !(a.err >= 0.0) || a.err >= 0.25 * a.hi) {
        return false;
    }
    const double s_hi = std::sqrt(a.hi);
    const double rem_hi = std::fma(-s_hi, s_hi, a.hi);
    const double rem = rem_hi + a.lo;
    const double denom = 2.0 * s_hi;
    const double s_lo = rem / denom;
    const dd_t r = fast_renorm(s_hi, s_lo);
    const double inv_2s = 1.0 / denom;
    const double quad = (std::fabs(rem) * std::fabs(rem)) * (inv_2s / a.hi);
    const double approx_err = quad + (2.0 * U53_GUARD) * ((std::fabs(rem_hi) + std::fabs(a.lo)) * inv_2s + std::fabs(s_lo));
    const double total = (a.err / (1.5 * s_hi) + approx_err + U64_GUARD * std::fabs(r.hi)) * (1.0 + 1.0e-12);
    *out = {r.hi, r.lo, total};
    return true;
}

/* Certified 3-term dot product of binary32 vectors.
 * Every float*float product (48 bits) is 100% exact in binary64 and x87,
 * eliminating all Three TwoProd/FMA calls and cutting instruction count in half. */
static IVP_CERT_INLINE bool dd_dot3_f32(float a0, float b0, float a1, float b1, float a2, float b2,
                                        cert_dd *out)
{
    if (!f32_input_safe(a0) || !f32_input_safe(b0) ||
        !f32_input_safe(a1) || !f32_input_safe(b1) ||
        !f32_input_safe(a2) || !f32_input_safe(b2)) {
        return false;
    }
    const double p0 = static_cast<double>(a0) * static_cast<double>(b0);
    const double p1 = static_cast<double>(a1) * static_cast<double>(b1);
    const double p2 = static_cast<double>(a2) * static_cast<double>(b2);
    const dd_t s01 = two_sum(p0, p1);
    const dd_t s = two_sum(s01.hi, p2);
    const dd_t r = fast_renorm(s.hi, s01.lo + s.lo);
    const double mag = std::fabs(p0) + std::fabs(p1) + std::fabs(p2);
    const double err = (3.5 * U64_GUARD) * mag;
    *out = {r.hi, r.lo, err};
    return true;
}

/* Certified 3-term dot product a0*b0 + a1*b1 + a2*b2 with exact double inputs.
 * Note: x87 error for 3 products + 2 additions (any order) <= 5 * U64_GUARD * mag. */
static IVP_CERT_INLINE bool dd_dot3(double a0, double b0, double a1, double b1, double a2, double b2,
                                    cert_dd *out)
{
    if (!input_safe(a0) || !input_safe(b0) ||
        !input_safe(a1) || !input_safe(b1) ||
        !input_safe(a2) || !input_safe(b2)) {
        return false;
    }
    const dd_t p0 = two_prod(a0, b0);
    const dd_t p1 = two_prod(a1, b1);
    const dd_t p2 = two_prod(a2, b2);
    const dd_t s01 = two_sum(p0.hi, p1.hi);
    const dd_t s = two_sum(s01.hi, p2.hi);
    const double lo = ((s01.lo + s.lo) + (p0.lo + p1.lo)) + p2.lo;
    const dd_t r = fast_renorm(s.hi, lo);
    const double mag = std::fabs(p0.hi) + std::fabs(p1.hi) + std::fabs(p2.hi);
    const double err = (5.0 * U64_GUARD) * mag;
    *out = {r.hi, r.lo, err};
    return true;
}

/* Certified 4-term dot product a0*b0 + a1*b1 + a2*b2 + a3*b3 (quaternions). */
static IVP_CERT_INLINE bool dd_dot4(double a0, double b0, double a1, double b1,
                                    double a2, double b2, double a3, double b3,
                                    cert_dd *out)
{
    if (!input_safe(a0) || !input_safe(b0) ||
        !input_safe(a1) || !input_safe(b1) ||
        !input_safe(a2) || !input_safe(b2) ||
        !input_safe(a3) || !input_safe(b3)) {
        return false;
    }
    const dd_t p0 = two_prod(a0, b0);
    const dd_t p1 = two_prod(a1, b1);
    const dd_t p2 = two_prod(a2, b2);
    const dd_t p3 = two_prod(a3, b3);
    const dd_t s01 = two_sum(p0.hi, p1.hi);
    const dd_t s23 = two_sum(p2.hi, p3.hi);
    const dd_t s = two_sum(s01.hi, s23.hi);
    const double lo = ((s01.lo + s23.lo) + s.lo) + ((p0.lo + p1.lo) + (p2.lo + p3.lo));
    const dd_t r = fast_renorm(s.hi, lo);
    const double mag = std::fabs(p0.hi) + std::fabs(p1.hi) + std::fabs(p2.hi) + std::fabs(p3.hi);
    const double err = (6.0 * U64_GUARD) * mag;
    *out = {r.hi, r.lo, err};
    return true;
}

/* Certified Dot2 for general length-N vectors (forward, backward, or indexed). */
static inline bool dd_dot_forward(const double *left, const double *right, int count,
                                  cert_dd *out)
{
    if (count < 0 || count > 2048) return false;
    double sum_hi = 0.0;
    double sum_lo = 0.0;
    double mag = 0.0;
    for (int i = 0; i < count; ++i) {
        const double l = left[i];
        const double r = right[i];
        if (l == 0.0 || r == 0.0) {
            if (!std::isfinite(l) || !std::isfinite(r)) return false;
            continue;
        }
        if (!input_safe(l) || !input_safe(r)) return false;
        const dd_t p = two_prod(l, r);
        const dd_t s = two_sum(sum_hi, p.hi);
        sum_hi = s.hi;
        sum_lo = (sum_lo + s.lo) + p.lo;
        mag += std::fabs(p.hi);
    }
    const dd_t res = fast_renorm(sum_hi, sum_lo);
    const double err = static_cast<double>(count + 4) * U64_GUARD * mag;
    *out = {res.hi, res.lo, err};
    return true;
}

static inline bool dd_dot_backward(const double *left, const double *right, int count,
                                   cert_dd *out)
{
    if (count < 0 || count > 2048) return false;
    double sum_hi = 0.0;
    double sum_lo = 0.0;
    double mag = 0.0;
    for (int i = count - 1; i >= 0; --i) {
        const double l = left[i];
        const double r = right[i];
        if (l == 0.0 || r == 0.0) {
            if (!std::isfinite(l) || !std::isfinite(r)) return false;
            continue;
        }
        if (!input_safe(l) || !input_safe(r)) return false;
        const dd_t p = two_prod(l, r);
        const dd_t s = two_sum(sum_hi, p.hi);
        sum_hi = s.hi;
        sum_lo = (sum_lo + s.lo) + p.lo;
        mag += std::fabs(p.hi);
    }
    const dd_t res = fast_renorm(sum_hi, sum_lo);
    const double err = static_cast<double>(count + 4) * U64_GUARD * mag;
    *out = {res.hi, res.lo, err};
    return true;
}

static inline bool dd_dot_indexed(const double *left, const double *right,
                                  const int *indices, int count, cert_dd *out)
{
    if (count < 0 || count > 2048) return false;
    double sum_hi = 0.0;
    double sum_lo = 0.0;
    double mag = 0.0;
    for (int i = 0; i < count; ++i) {
        const int idx = indices[i];
        const double l = left[idx];
        const double r = right[idx];
        if (l == 0.0 || r == 0.0) {
            if (!std::isfinite(l) || !std::isfinite(r)) return false;
            continue;
        }
        if (!input_safe(l) || !input_safe(r)) return false;
        const dd_t p = two_prod(l, r);
        const dd_t s = two_sum(sum_hi, p.hi);
        sum_hi = s.hi;
        sum_lo = (sum_lo + s.lo) + p.lo;
        mag += std::fabs(p.hi);
    }
    const dd_t res = fast_renorm(sum_hi, sum_lo);
    const double err = static_cast<double>(count + 4) * U64_GUARD * mag;
    *out = {res.hi, res.lo, err};
    return true;
}

#if IVP_X87_CERT_NEON
/* 2-wide ARM64 NEON certified axpy pair: target[0..1] += source[0..1] * factor.
 * Computes exact half_ulp_f64 strictly inside SIMD registers (zero GPR moves),
 * and handles both all-zero and mixed (0, nonzero) sparse pairs without fallback.
 * Caller guarantees round_nearest() && factor != 0.0 && input_safe(factor). */
static IVP_CERT_INLINE bool neon_add_scaled_pair(double *target, const double *source, float64x2_t fv)
{
    const float64x2_t sv = vld1q_f64(source);
    const float64x2_t tv = vld1q_f64(target);
    const float64x2_t abs_s = vabsq_f64(sv);
    const float64x2_t abs_t = vabsq_f64(tv);
    const uint64x2_t t_ok = vcleq_f64(abs_t, vdupq_n_f64(1.0e280));
    const float64x2_t p_hi = vmulq_f64(sv, fv);
    const float64x2_t s_hi = vaddq_f64(p_hi, tv);

    /* Fast path for all-zero sparse pairs (dominant in contact/LCP matrices). */
    const uint64x2_t s_zero = vceqq_f64(sv, vdupq_n_f64(0.0));
    if (vminvq_u32(vreinterpretq_u32_u64(vandq_u64(s_zero, t_ok))) != 0u) {
        vst1q_f64(target, s_hi);
        return true;
    }

    const float64x2_t p_lo = vfmaq_f64(vnegq_f64(p_hi), sv, fv);
    const float64x2_t s_bb = vsubq_f64(s_hi, p_hi);
    const float64x2_t s_lo = vaddq_f64(vsubq_f64(p_hi, vsubq_f64(s_hi, s_bb)),
                                       vsubq_f64(tv, s_bb));
    const float64x2_t lo = vaddq_f64(s_lo, p_lo);
    const float64x2_t r_hi = vaddq_f64(s_hi, lo);
    const float64x2_t r_lo = vsubq_f64(lo, vsubq_f64(r_hi, s_hi));

    const float64x2_t abs_r = vabsq_f64(r_hi);
    const float64x2_t err = vaddq_f64(
        vmulq_f64(vdupq_n_f64(2.01 * U64_GUARD), vaddq_f64(vabsq_f64(p_hi), vabsq_f64(s_hi))),
        vmulq_f64(vdupq_n_f64(1.01 * U53_GUARD), vaddq_f64(vabsq_f64(s_lo), vabsq_f64(p_lo))));

    const uint64x2_t r_bits = vreinterpretq_u64_f64(abs_r);
    const uint64x2_t exp_b = vandq_u64(r_bits, vdupq_n_u64(UINT64_C(0x7ff0000000000000)));
    const uint64x2_t is_pow2 = vceqq_u64(
        vandq_u64(r_bits, vdupq_n_u64(UINT64_C(0x000fffffffffffff))), vdupq_n_u64(0u));
    const uint64x2_t shift = vaddq_u64(vdupq_n_u64(UINT64_C(53) << 52),
                                       vandq_u64(is_pow2, vdupq_n_u64(UINT64_C(1) << 52)));
    const float64x2_t limit = vmulq_f64(vreinterpretq_f64_u64(vsubq_u64(exp_b, shift)),
                                        vdupq_n_f64(MIDPOINT_SAFETY));

    const uint64x2_t s_nz_ok = vandq_u64(vcgeq_f64(abs_s, vdupq_n_f64(F64_IN_MIN)),
                                         vcleq_f64(abs_s, vdupq_n_f64(F64_IN_MAX)));
    const uint64x2_t r_ok = vandq_u64(vcgeq_f64(abs_r, vdupq_n_f64(F64_CERT_MIN)),
                                      vcleq_f64(abs_r, vdupq_n_f64(F64_CERT_MAX)));
    const uint64x2_t c_ok = vcltq_f64(vaddq_f64(vabsq_f64(r_lo), err), limit);
    const uint64x2_t lane_ok = vorrq_u64(s_zero, vandq_u64(s_nz_ok, vandq_u64(r_ok, c_ok)));
    const uint64x2_t all_ok = vandq_u64(t_ok, lane_ok);
    if (vminvq_u32(vreinterpretq_u32_u64(all_ok)) != 0u) {
        vst1q_f64(target, vbslq_f64(s_zero, s_hi, r_hi));
        return true;
    }
    return false;
}

/* 2-wide ARM64 NEON certified scale pair: row[0..1] *= recip (cert_dd). */
static IVP_CERT_INLINE bool neon_scale_pair_by_dd(double *row, const cert_dd &recip)
{
    const float64x2_t vv = vld1q_f64(row);
    const float64x2_t abs_v = vabsq_f64(vv);
    const float64x2_t rhi_v = vdupq_n_f64(recip.hi);
    const float64x2_t p_hi = vmulq_f64(rhi_v, vv);
    const uint64x2_t v_zero = vceqq_f64(vv, vdupq_n_f64(0.0));

    if (vminvq_u32(vreinterpretq_u32_u64(v_zero)) != 0u) {
        vst1q_f64(row, p_hi);
        return true;
    }

    const float64x2_t rlo_v = vdupq_n_f64(recip.lo);
    const float64x2_t p_lo = vfmaq_f64(vnegq_f64(p_hi), rhi_v, vv);
    const float64x2_t t = vmulq_f64(rlo_v, vv);
    const float64x2_t lo = vaddq_f64(p_lo, t);
    const float64x2_t res_hi = vaddq_f64(p_hi, lo);
    const float64x2_t res_bb = vsubq_f64(res_hi, p_hi);
    const float64x2_t res_lo = vaddq_f64(vsubq_f64(p_hi, vsubq_f64(res_hi, res_bb)),
                                         vsubq_f64(lo, res_bb));

    const float64x2_t abs_res = vabsq_f64(res_hi);
    const float64x2_t approx = vmulq_f64(vdupq_n_f64(2.0 * U53_GUARD),
                                         vaddq_f64(vabsq_f64(p_lo), vabsq_f64(t)));
    const float64x2_t err = vmulq_f64(
        vaddq_f64(vaddq_f64(vmulq_f64(vdupq_n_f64(recip.err), abs_v), approx),
                  vmulq_f64(vdupq_n_f64(U64_GUARD), abs_res)),
        vdupq_n_f64(1.0 + 1.0e-12));

    const uint64x2_t r_bits = vreinterpretq_u64_f64(abs_res);
    const uint64x2_t exp_b = vandq_u64(r_bits, vdupq_n_u64(UINT64_C(0x7ff0000000000000)));
    const uint64x2_t is_pow2 = vceqq_u64(
        vandq_u64(r_bits, vdupq_n_u64(UINT64_C(0x000fffffffffffff))), vdupq_n_u64(0u));
    const uint64x2_t shift = vaddq_u64(vdupq_n_u64(UINT64_C(53) << 52),
                                       vandq_u64(is_pow2, vdupq_n_u64(UINT64_C(1) << 52)));
    const float64x2_t limit = vmulq_f64(vreinterpretq_f64_u64(vsubq_u64(exp_b, shift)),
                                        vdupq_n_f64(MIDPOINT_SAFETY));

    const uint64x2_t v_ok = vandq_u64(vcgeq_f64(abs_v, vdupq_n_f64(F64_IN_MIN)),
                                      vcleq_f64(abs_v, vdupq_n_f64(F64_IN_MAX)));
    const uint64x2_t r_ok = vandq_u64(vcgeq_f64(abs_res, vdupq_n_f64(F64_CERT_MIN)),
                                      vcleq_f64(abs_res, vdupq_n_f64(F64_CERT_MAX)));
    const uint64x2_t c_ok = vcltq_f64(vaddq_f64(vabsq_f64(res_lo), err), limit);
    const uint64x2_t all_ok = vorrq_u64(v_zero, vandq_u64(v_ok, vandq_u64(r_ok, c_ok)));
    if (vminvq_u32(vreinterpretq_u32_u64(all_ok)) != 0u) {
        vst1q_f64(row, vbslq_f64(v_zero, p_hi, res_hi));
        return true;
    }
    return false;
}
#endif

} /* namespace ivp_x87_cert */

#endif /* IVP_X87_CERT_HXX */
