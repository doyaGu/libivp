/* ivp_x87_cert.h -- Certified hardware f64 / double-double fast paths for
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
 *   falls back transparently to the ivp_ext80 soft-float.
 */
#ifndef IVP_X87_CERT_H
#define IVP_X87_CERT_H

#include <fenv.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#if defined(_MSC_VER)
#define CERT_INLINE static __forceinline
#define CERT_COLD_NOINLINE __declspec(noinline)
#elif defined(__clang__) || defined(__GNUC__)
#define CERT_INLINE static inline __attribute__((always_inline))
#define CERT_COLD_NOINLINE __attribute__((noinline, cold))
#else
#define CERT_INLINE static inline
#define CERT_COLD_NOINLINE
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

/* Strictly greater than 2^-64 (~5.42101e-20) and 2^-53 (~1.11022e-16). */
#define CERT_U64_GUARD 6.5e-20
#define CERT_U53_GUARD 1.5e-16
#define CERT_MIDPOINT_SAFETY (1.0 - 1.0e-7)
#define CERT_F64_FAST_HALF_ULP 2.7e-17 /* < 2^-55 (~2.7755e-17) */
#define CERT_F32_FAST_HALF_ULP 2.9e-8  /* < 2^-25 (~2.9802e-8) */
#define CERT_F64_MIN 1.0e-290
#define CERT_F64_MAX 1.0e290
#define CERT_F64_IN_MIN 1.0e-130
#define CERT_F64_IN_MAX 1.0e130
#define CERT_F32_MIN 1.0e-34
#define CERT_F32_MAX 1.0e34
#define CERT_F32_IN_MIN 1.0e-34f
#define CERT_F32_IN_MAX 1.0e34f
/* Longest vector the certified dot products accept. */
#define CERT_DOT_MAX_COUNT 2048

/* hi + lo, exactly (an error-free transformation result). */
typedef struct cert_pair {
    double hi;
    double lo;
} cert_pair_t;

/* hi + lo with a rigorous bound: |X_x87 - (hi + lo)| <= err. */
typedef struct cert_dd {
    double hi;
    double lo;
    double err;
} cert_dd_t;

CERT_INLINE bool cert_round_nearest(void)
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
CERT_INLINE bool cert_input_safe(double x)
{
    const double ax = fabs(x);
    return x == 0.0 || (ax >= CERT_F64_IN_MIN && ax <= CERT_F64_IN_MAX);
}

CERT_INLINE bool cert_input_safe_f32(float x)
{
    const float ax = fabsf(x);
    return x == 0.0f || (ax >= CERT_F32_IN_MIN && ax <= CERT_F32_IN_MAX);
}

/* Knuth TwoSum: exact in R whenever a + b does not overflow. */
CERT_INLINE cert_pair_t cert_two_sum(double a, double b)
{
    const double s = a + b;
    const double bb = s - a;
    const double err = (a - (s - bb)) + (b - bb);
    return (cert_pair_t){s, err};
}

/* Renormalize (hi, lo) without corrupting exact -0.0 when lo == 0.0. */
CERT_INLINE cert_pair_t cert_renorm(double hi, double lo)
{
    if (lo == 0.0) return (cert_pair_t){hi, 0.0};
    return cert_two_sum(hi, lo);
}

/* Dekker/FMA TwoProd: exact in R for normal non-overflowing products. */
CERT_INLINE cert_pair_t cert_two_prod(double a, double b)
{
    const double p = a * b;
    const double err = fma(a, b, -p);
    return (cert_pair_t){p, err};
}

/* Exact distance from a normal non-zero double `x` to its nearest rounding
 * midpoint (0.25 * ulp(x) if |x| is a power of 2, else 0.5 * ulp(x)). */
CERT_INLINE double cert_half_ulp_f64(double x)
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
CERT_INLINE double cert_half_ulp_f32(float f)
{
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    const uint32_t exp = (bits >> 23) & 0xffu;
    const uint32_t is_pow2 = ((bits & 0x007fffffu) == 0u) ? 1u : 0u;
    const uint64_t d_exp = (uint64_t)exp + (1023u - 127u) - 24u - is_pow2;
    const uint64_t half_bits = d_exp << 52;
    double half_ulp;
    memcpy(&half_ulp, &half_bits, sizeof(half_ulp));
    return half_ulp;
}

/* Certify that store_double(X_x87) == *out when |X_x87 - (hi + lo)| <= err. */
CERT_INLINE bool cert_to_double(double hi, double lo, double err, double *out)
{
    if (!(err >= 0.0)) return false;
    if (hi == 0.0 && lo == 0.0 && err == 0.0) {
        *out = hi;
        return true;
    }
    const cert_pair_t r = cert_renorm(hi, lo);
    const double a = fabs(r.hi);
    if (!(a >= CERT_F64_MIN && a <= CERT_F64_MAX)) {
        return false;
    }
    const double dist = fabs(r.lo) + err;
    if (dist < CERT_F64_FAST_HALF_ULP * a) {
        *out = r.hi;
        return true;
    }
    if (dist < cert_half_ulp_f64(r.hi) * CERT_MIDPOINT_SAFETY) {
        *out = r.hi;
        return true;
    }
    return false;
}

CERT_INLINE bool cert_dd_to_double(cert_dd_t v, double *out)
{
    return cert_to_double(v.hi, v.lo, v.err, out);
}

/* Certify that store_float(X_x87) == *out when |X_x87 - val| <= err. */
CERT_INLINE bool cert_to_float(double val, double err, float *out)
{
    if (!(err >= 0.0)) return false;
    if (val == 0.0 && err == 0.0) {
        *out = (float)val;
        return true;
    }
    const double a = fabs(val);
    if (!(a >= CERT_F32_MIN && a <= CERT_F32_MAX)) {
        return false;
    }
    const float f = (float)val;
    const double dist = fabs(val - (double)f) + err;
    if (dist < CERT_F32_FAST_HALF_ULP * a) {
        *out = f;
        return true;
    }
    if (dist < cert_half_ulp_f32(f) * CERT_MIDPOINT_SAFETY) {
        *out = f;
        return true;
    }
    return false;
}

CERT_INLINE bool cert_dd_to_float(cert_dd_t v, float *out)
{
    if (!(v.err >= 0.0)) return false;
    if (v.hi == 0.0 && v.lo == 0.0 && v.err == 0.0) {
        *out = (float)v.hi;
        return true;
    }
    const cert_pair_t r = cert_renorm(v.hi, v.lo);
    return cert_to_float(r.hi, fabs(r.lo) + v.err, out);
}

/* ── Certified double-double arithmetic mirroring 80-bit x87 ────────────── */

CERT_INLINE cert_dd_t cert_dd_exact(double a)
{
    return (cert_dd_t){a, 0.0, 0.0};
}

CERT_INLINE cert_dd_t cert_dd_neg(cert_dd_t a)
{
    return (cert_dd_t){-a.hi, -a.lo, a.err};
}

CERT_INLINE cert_dd_t cert_dd_mul_f64(double a, double b)
{
    const cert_pair_t p = cert_two_prod(a, b);
    return (cert_dd_t){p.hi, p.lo, CERT_U64_GUARD * fabs(p.hi)};
}

CERT_INLINE cert_dd_t cert_dd_add(cert_dd_t a, cert_dd_t b)
{
    const cert_pair_t s = cert_two_sum(a.hi, b.hi);
    const double lo = (s.lo + a.lo) + b.lo;
    const cert_pair_t r = cert_renorm(s.hi, lo);
    const double err = (a.err + b.err) * (1.0 + CERT_U64_GUARD)
                     + CERT_U64_GUARD * fabs(r.hi)
                     + (2.0 * CERT_U53_GUARD) * (fabs(s.lo) + fabs(a.lo) + fabs(b.lo));
    return (cert_dd_t){r.hi, r.lo, err * (1.0 + 1.0e-12)};
}

CERT_INLINE cert_dd_t cert_dd_sub(cert_dd_t a, cert_dd_t b)
{
    return cert_dd_add(a, cert_dd_neg(b));
}

CERT_INLINE cert_dd_t cert_dd_add_f64(cert_dd_t a, double b)
{
    const cert_pair_t s = cert_two_sum(a.hi, b);
    const double lo = s.lo + a.lo;
    const cert_pair_t r = cert_renorm(s.hi, lo);
    const double err = a.err * (1.0 + CERT_U64_GUARD)
                     + CERT_U64_GUARD * fabs(r.hi)
                     + CERT_U53_GUARD * (fabs(s.lo) + fabs(a.lo));
    return (cert_dd_t){r.hi, r.lo, err * (1.0 + 1.0e-12)};
}

CERT_INLINE cert_dd_t cert_dd_sub_f64(cert_dd_t a, double b)
{
    return cert_dd_add_f64(a, -b);
}

/* Product of two cert_dd values (caller ensures operands are within safe range). */
CERT_INLINE cert_dd_t cert_dd_mul(cert_dd_t a, cert_dd_t b)
{
    const cert_pair_t p = cert_two_prod(a.hi, b.hi);
    const double t0 = a.hi * b.lo;
    const double t1 = a.lo * b.hi;
    const double cross = t0 + t1;
    const cert_pair_t r = cert_renorm(p.hi, p.lo + cross);
    const double mag_a = fabs(a.hi) + fabs(a.lo);
    const double mag_b = fabs(b.hi) + fabs(b.lo);
    const double approx_err = fabs(a.lo * b.lo)
                            + (3.0 * CERT_U53_GUARD) * (fabs(p.lo) + fabs(t0) + fabs(t1));
    const double prop_err = a.err * mag_b + b.err * mag_a + a.err * b.err;
    const double total = (prop_err + approx_err + CERT_U64_GUARD * fabs(r.hi)) * (1.0 + 1.0e-12);
    return (cert_dd_t){r.hi, r.lo, total};
}

CERT_INLINE cert_dd_t cert_dd_mul_by_f64(cert_dd_t a, double b)
{
    const cert_pair_t p = cert_two_prod(a.hi, b);
    const double t = a.lo * b;
    const cert_pair_t r = cert_renorm(p.hi, p.lo + t);
    const double approx_err = (2.0 * CERT_U53_GUARD) * (fabs(p.lo) + fabs(t));
    const double total = (a.err * fabs(b) + approx_err + CERT_U64_GUARD * fabs(r.hi)) * (1.0 + 1.0e-12);
    return (cert_dd_t){r.hi, r.lo, total};
}

/* Quotient a / b where b is an exact non-zero safe double. */
static inline cert_dd_t cert_dd_div_f64(cert_dd_t a, double b)
{
    const double q_hi = a.hi / b;
    const double rem_hi = fma(-q_hi, b, a.hi);
    const double rem = rem_hi + a.lo;
    const double q_lo = rem / b;
    const cert_pair_t r = cert_renorm(q_hi, q_lo);
    const double inv_b = 1.0 / fabs(b);
    const double approx_err = (2.0 * CERT_U53_GUARD) * ((fabs(rem_hi) + fabs(a.lo)) * inv_b + fabs(q_lo));
    const double total = (a.err * inv_b + approx_err + CERT_U64_GUARD * fabs(r.hi)) * (1.0 + 1.0e-12);
    return (cert_dd_t){r.hi, r.lo, total};
}

/* 1.0 / b to ~106 bits (requires b != 0 and cert_input_safe(b)). */
static inline cert_dd_t cert_dd_recip_f64(double b)
{
    const double q_hi = 1.0 / b;
    const double rem = fma(-q_hi, b, 1.0);
    const double q_lo = rem / b;
    const cert_pair_t r = cert_renorm(q_hi, q_lo);
    const double approx_err = (2.0 * CERT_U53_GUARD) * fabs(q_lo);
    const double total = (approx_err + CERT_U64_GUARD * fabs(r.hi)) * (1.0 + 1.0e-12);
    return (cert_dd_t){r.hi, r.lo, total};
}

/* Certified num / den where den is a non-zero cert_dd with den.err < 0.05 * |den.hi|. */
static inline bool cert_dd_div_scalar_by_dd(double num, cert_dd_t den, cert_dd_t *out)
{
    const double ad = fabs(den.hi);
    if (!cert_input_safe(num) || !(ad >= CERT_F64_IN_MIN && ad <= CERT_F64_IN_MAX) ||
        !(den.err >= 0.0) || den.err + fabs(den.lo) >= 0.05 * ad) {
        return false;
    }
    const double q_hi = num / den.hi;
    if (!cert_input_safe(q_hi)) return false;
    const double rem = fma(-q_hi, den.hi, num) - q_hi * den.lo;
    const double q_lo = rem / den.hi;
    const cert_pair_t r = cert_renorm(q_hi, q_lo);
    const double inv_d = 1.0 / ad;
    const double prop = (fabs(num) * den.err) * (inv_d * inv_d * 1.15);
    const double approx = (4.0 * CERT_U53_GUARD) * (fabs(q_lo) + fabs(q_hi * den.lo) * inv_d)
                        + fabs(q_lo * den.lo) * inv_d * 2.0;
    const double total = (prop + approx + CERT_U64_GUARD * fabs(r.hi)) * (1.0 + 1.0e-12);
    *out = (cert_dd_t){r.hi, r.lo, total};
    return true;
}

/* Certified sqrt(a) for positive safe normal a with a.err < 0.25 * a.hi. */
static inline bool cert_dd_sqrt(cert_dd_t a, cert_dd_t *out)
{
    if (!(a.hi >= CERT_F64_IN_MIN && a.hi <= CERT_F64_IN_MAX) || !(a.err >= 0.0) || a.err >= 0.25 * a.hi) {
        return false;
    }
    const double s_hi = sqrt(a.hi);
    const double rem_hi = fma(-s_hi, s_hi, a.hi);
    const double rem = rem_hi + a.lo;
    const double denom = 2.0 * s_hi;
    const double s_lo = rem / denom;
    const cert_pair_t r = cert_renorm(s_hi, s_lo);
    const double inv_2s = 1.0 / denom;
    const double quad = (fabs(rem) * fabs(rem)) * (inv_2s / a.hi);
    const double approx_err = quad + (2.0 * CERT_U53_GUARD) * ((fabs(rem_hi) + fabs(a.lo)) * inv_2s + fabs(s_lo));
    const double total = (a.err / (1.5 * s_hi) + approx_err + CERT_U64_GUARD * fabs(r.hi)) * (1.0 + 1.0e-12);
    *out = (cert_dd_t){r.hi, r.lo, total};
    return true;
}

/* Certified 3-term dot product of binary32 vectors.
 * Every float*float product (48 bits) is exact in binary64 and x87, so no
 * TwoProd is needed. */
CERT_INLINE bool cert_dd_dot3_f32(float a0, float b0, float a1, float b1, float a2, float b2,
                                  cert_dd_t *out)
{
    if (!cert_input_safe_f32(a0) || !cert_input_safe_f32(b0) ||
        !cert_input_safe_f32(a1) || !cert_input_safe_f32(b1) ||
        !cert_input_safe_f32(a2) || !cert_input_safe_f32(b2)) {
        return false;
    }
    const double p0 = (double)a0 * (double)b0;
    const double p1 = (double)a1 * (double)b1;
    const double p2 = (double)a2 * (double)b2;
    const cert_pair_t s01 = cert_two_sum(p0, p1);
    const cert_pair_t s = cert_two_sum(s01.hi, p2);
    const cert_pair_t r = cert_renorm(s.hi, s01.lo + s.lo);
    const double mag = fabs(p0) + fabs(p1) + fabs(p2);
    const double err = (3.5 * CERT_U64_GUARD) * mag;
    *out = (cert_dd_t){r.hi, r.lo, err};
    return true;
}

/* Certified 3-term dot product a0*b0 + a1*b1 + a2*b2 with exact double inputs.
 * Note: x87 error for 3 products + 2 additions (any order) <= 5 * U64_GUARD * mag. */
CERT_INLINE bool cert_dd_dot3(double a0, double b0, double a1, double b1, double a2, double b2,
                              cert_dd_t *out)
{
    if (!cert_input_safe(a0) || !cert_input_safe(b0) ||
        !cert_input_safe(a1) || !cert_input_safe(b1) ||
        !cert_input_safe(a2) || !cert_input_safe(b2)) {
        return false;
    }
    const cert_pair_t p0 = cert_two_prod(a0, b0);
    const cert_pair_t p1 = cert_two_prod(a1, b1);
    const cert_pair_t p2 = cert_two_prod(a2, b2);
    const cert_pair_t s01 = cert_two_sum(p0.hi, p1.hi);
    const cert_pair_t s = cert_two_sum(s01.hi, p2.hi);
    const double lo = ((s01.lo + s.lo) + (p0.lo + p1.lo)) + p2.lo;
    const cert_pair_t r = cert_renorm(s.hi, lo);
    const double mag = fabs(p0.hi) + fabs(p1.hi) + fabs(p2.hi);
    const double err = (5.0 * CERT_U64_GUARD) * mag;
    *out = (cert_dd_t){r.hi, r.lo, err};
    return true;
}

/* Certified 4-term dot product a0*b0 + a1*b1 + a2*b2 + a3*b3 (quaternions). */
CERT_INLINE bool cert_dd_dot4(double a0, double b0, double a1, double b1,
                              double a2, double b2, double a3, double b3,
                              cert_dd_t *out)
{
    if (!cert_input_safe(a0) || !cert_input_safe(b0) ||
        !cert_input_safe(a1) || !cert_input_safe(b1) ||
        !cert_input_safe(a2) || !cert_input_safe(b2) ||
        !cert_input_safe(a3) || !cert_input_safe(b3)) {
        return false;
    }
    const cert_pair_t p0 = cert_two_prod(a0, b0);
    const cert_pair_t p1 = cert_two_prod(a1, b1);
    const cert_pair_t p2 = cert_two_prod(a2, b2);
    const cert_pair_t p3 = cert_two_prod(a3, b3);
    const cert_pair_t s01 = cert_two_sum(p0.hi, p1.hi);
    const cert_pair_t s23 = cert_two_sum(p2.hi, p3.hi);
    const cert_pair_t s = cert_two_sum(s01.hi, s23.hi);
    const double lo = ((s01.lo + s23.lo) + s.lo) + ((p0.lo + p1.lo) + (p2.lo + p3.lo));
    const cert_pair_t r = cert_renorm(s.hi, lo);
    const double mag = fabs(p0.hi) + fabs(p1.hi) + fabs(p2.hi) + fabs(p3.hi);
    const double err = (6.0 * CERT_U64_GUARD) * mag;
    *out = (cert_dd_t){r.hi, r.lo, err};
    return true;
}

/* ── Certified Dot2 for general length-N vectors ───────────────────────── */

/* Running compensated sum of products: x87 adds them in the same order. */
typedef struct cert_dot {
    double hi;
    double lo;
    double mag;
} cert_dot_t;

/* Adds l * r; false if a term is unsafe (a zero term must still be finite). */
CERT_INLINE bool cert_dot_add(cert_dot_t *sum, double l, double r)
{
    if (l == 0.0 || r == 0.0) {
        return isfinite(l) && isfinite(r);
    }
    if (!cert_input_safe(l) || !cert_input_safe(r)) return false;
    const cert_pair_t p = cert_two_prod(l, r);
    const cert_pair_t s = cert_two_sum(sum->hi, p.hi);
    sum->hi = s.hi;
    sum->lo = (sum->lo + s.lo) + p.lo;
    sum->mag += fabs(p.hi);
    return true;
}

CERT_INLINE cert_dd_t cert_dot_finish(const cert_dot_t *sum, int count)
{
    const cert_pair_t res = cert_renorm(sum->hi, sum->lo);
    const double err = (double)(count + 4) * CERT_U64_GUARD * sum->mag;
    return (cert_dd_t){res.hi, res.lo, err};
}

/* sum(left[i] * right[i]) accumulated from i = 0 upwards. */
static inline bool cert_dd_dot_forward(const double *left, const double *right, int count,
                                       cert_dd_t *out)
{
    if (count < 0 || count > CERT_DOT_MAX_COUNT) return false;
    cert_dot_t sum = {0.0, 0.0, 0.0};
    for (int i = 0; i < count; ++i) {
        if (!cert_dot_add(&sum, left[i], right[i])) return false;
    }
    *out = cert_dot_finish(&sum, count);
    return true;
}

/* sum(left[i] * right[i]) accumulated from i = count - 1 downwards. */
static inline bool cert_dd_dot_backward(const double *left, const double *right, int count,
                                        cert_dd_t *out)
{
    if (count < 0 || count > CERT_DOT_MAX_COUNT) return false;
    cert_dot_t sum = {0.0, 0.0, 0.0};
    for (int i = count - 1; i >= 0; --i) {
        if (!cert_dot_add(&sum, left[i], right[i])) return false;
    }
    *out = cert_dot_finish(&sum, count);
    return true;
}

/* sum(left[indices[i]] * right[indices[i]]) accumulated in index order. */
static inline bool cert_dd_dot_indexed(const double *left, const double *right,
                                       const int *indices, int count, cert_dd_t *out)
{
    if (count < 0 || count > CERT_DOT_MAX_COUNT) return false;
    cert_dot_t sum = {0.0, 0.0, 0.0};
    for (int i = 0; i < count; ++i) {
        const int idx = indices[i];
        if (!cert_dot_add(&sum, left[idx], right[idx])) return false;
    }
    *out = cert_dot_finish(&sum, count);
    return true;
}

#if IVP_X87_CERT_NEON
/* True if every lane of the mask is set. */
CERT_INLINE bool cert_neon_all(uint64x2_t mask)
{
    return vminvq_u32(vreinterpretq_u32_u64(mask)) != 0u;
}

/* Lane-wise cert_half_ulp_f64(abs_value) * CERT_MIDPOINT_SAFETY, computed
 * inside SIMD registers (no GPR moves). */
CERT_INLINE float64x2_t cert_neon_midpoint_limit(float64x2_t abs_value)
{
    const uint64x2_t bits = vreinterpretq_u64_f64(abs_value);
    const uint64x2_t exp_b = vandq_u64(bits, vdupq_n_u64(UINT64_C(0x7ff0000000000000)));
    const uint64x2_t is_pow2 = vceqq_u64(
        vandq_u64(bits, vdupq_n_u64(UINT64_C(0x000fffffffffffff))), vdupq_n_u64(0u));
    const uint64x2_t shift = vaddq_u64(vdupq_n_u64(UINT64_C(53) << 52),
                                       vandq_u64(is_pow2, vdupq_n_u64(UINT64_C(1) << 52)));
    return vmulq_f64(vreinterpretq_f64_u64(vsubq_u64(exp_b, shift)),
                     vdupq_n_f64(CERT_MIDPOINT_SAFETY));
}

/* Lane-wise lo <= |x| <= hi. */
CERT_INLINE uint64x2_t cert_neon_in_range(float64x2_t abs_x, double lo, double hi)
{
    return vandq_u64(vcgeq_f64(abs_x, vdupq_n_f64(lo)), vcleq_f64(abs_x, vdupq_n_f64(hi)));
}

/* 2-wide ARM64 NEON certified axpy pair: target[0..1] += source[0..1] * factor.
 * Handles both all-zero and mixed (0, nonzero) sparse pairs without fallback.
 * Caller guarantees cert_round_nearest() && factor != 0.0 && cert_input_safe(factor). */
CERT_INLINE bool cert_neon_add_scaled_pair(double *target, const double *source, float64x2_t fv)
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
    if (cert_neon_all(vandq_u64(s_zero, t_ok))) {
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
        vmulq_f64(vdupq_n_f64(2.01 * CERT_U64_GUARD), vaddq_f64(vabsq_f64(p_hi), vabsq_f64(s_hi))),
        vmulq_f64(vdupq_n_f64(1.01 * CERT_U53_GUARD), vaddq_f64(vabsq_f64(s_lo), vabsq_f64(p_lo))));
    const float64x2_t limit = cert_neon_midpoint_limit(abs_r);

    const uint64x2_t s_nz_ok = cert_neon_in_range(abs_s, CERT_F64_IN_MIN, CERT_F64_IN_MAX);
    const uint64x2_t r_ok = cert_neon_in_range(abs_r, CERT_F64_MIN, CERT_F64_MAX);
    const uint64x2_t c_ok = vcltq_f64(vaddq_f64(vabsq_f64(r_lo), err), limit);
    const uint64x2_t lane_ok = vorrq_u64(s_zero, vandq_u64(s_nz_ok, vandq_u64(r_ok, c_ok)));
    if (cert_neon_all(vandq_u64(t_ok, lane_ok))) {
        vst1q_f64(target, vbslq_f64(s_zero, s_hi, r_hi));
        return true;
    }
    return false;
}

/* 2-wide ARM64 NEON certified scale pair: row[0..1] *= recip. */
CERT_INLINE bool cert_neon_scale_pair_by_dd(double *row, cert_dd_t recip)
{
    const float64x2_t vv = vld1q_f64(row);
    const float64x2_t abs_v = vabsq_f64(vv);
    const float64x2_t rhi_v = vdupq_n_f64(recip.hi);
    const float64x2_t p_hi = vmulq_f64(rhi_v, vv);
    const uint64x2_t v_zero = vceqq_f64(vv, vdupq_n_f64(0.0));

    if (cert_neon_all(v_zero)) {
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
    const float64x2_t approx = vmulq_f64(vdupq_n_f64(2.0 * CERT_U53_GUARD),
                                         vaddq_f64(vabsq_f64(p_lo), vabsq_f64(t)));
    const float64x2_t err = vmulq_f64(
        vaddq_f64(vaddq_f64(vmulq_f64(vdupq_n_f64(recip.err), abs_v), approx),
                  vmulq_f64(vdupq_n_f64(CERT_U64_GUARD), abs_res)),
        vdupq_n_f64(1.0 + 1.0e-12));
    const float64x2_t limit = cert_neon_midpoint_limit(abs_res);

    const uint64x2_t v_ok = cert_neon_in_range(abs_v, CERT_F64_IN_MIN, CERT_F64_IN_MAX);
    const uint64x2_t r_ok = cert_neon_in_range(abs_res, CERT_F64_MIN, CERT_F64_MAX);
    const uint64x2_t c_ok = vcltq_f64(vaddq_f64(vabsq_f64(res_lo), err), limit);
    if (cert_neon_all(vorrq_u64(v_zero, vandq_u64(v_ok, vandq_u64(r_ok, c_ok))))) {
        vst1q_f64(row, vbslq_f64(v_zero, p_hi, res_hi));
        return true;
    }
    return false;
}
#endif

#endif /* IVP_X87_CERT_H */
