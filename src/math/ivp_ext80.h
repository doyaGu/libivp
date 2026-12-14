/* ivp_ext80.h — Self-contained pure-C17 IEEE-754 80-bit extended-precision
 * arithmetic and x87 transcendental engine (zero external dependencies).
 *
 * Implements exact 64-bit-significand extended precision (all 3 precision
 * controls: 24/53/64-bit, and all 4 IEEE-754 rounding modes: RN/RD/RU/RZ)
 * plus Intel x87 transcendental semantics (fsin/fcos with 66-bit pi/2
 * reduction and 2^63 range limit, fpatan, f2xm1, exp, MSVC CRT asin/acos).
 */
#ifndef IVP_EXT80_H
#define IVP_EXT80_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#if defined(_MSC_VER)
#include <intrin.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ivp_ext80 {
    uint64_t sig; /* 64-bit significand (bit 63 = explicit integer bit) */
    uint16_t se;  /* bit 15 = sign, bits 14..0 = biased exponent (bias 0x3fff) */
} ivp_ext80_t;

typedef enum ivp_ext80_round {
    IVP_EXT80_RN = 0, /* Round to nearest even */
    IVP_EXT80_RD = 1, /* Round toward -infinity */
    IVP_EXT80_RU = 2, /* Round toward +infinity */
    IVP_EXT80_RZ = 3  /* Round toward zero */
} ivp_ext80_round_t;

typedef enum ivp_ext80_prec {
    IVP_EXT80_PREC_24 = 24,
    IVP_EXT80_PREC_53 = 53,
    IVP_EXT80_PREC_64 = 64
} ivp_ext80_prec_t;

typedef enum ivp_ext80_rel {
    IVP_EXT80_LESS      = -1,
    IVP_EXT80_EQUAL     =  0,
    IVP_EXT80_GREATER   =  1,
    IVP_EXT80_UNORDERED =  2
} ivp_ext80_rel_t;

typedef struct ivp_ext80_ctx {
    uint8_t prec;   /* IVP_EXT80_PREC_24 / _53 / _64 */
    uint8_t round;  /* IVP_EXT80_RN / _RD / _RU / _RZ */
    bool fast_64rn; /* prec == 64 && round == RN */
} ivp_ext80_ctx_t;

static inline ivp_ext80_ctx_t ivp_ext80_ctx_make(uint8_t prec, uint8_t round)
{
    ivp_ext80_ctx_t ctx;
    ctx.prec = prec;
    ctx.round = round;
    ctx.fast_64rn = (prec == IVP_EXT80_PREC_64 && round == IVP_EXT80_RN);
    return ctx;
}

static inline ivp_ext80_t ivp_ext80_from_bits(uint16_t se, uint64_t sig)
{
    ivp_ext80_t r;
    r.sig = sig;
    r.se = se;
    return r;
}

static inline ivp_ext80_t ivp_ext80_abs(ivp_ext80_t a)
{
    a.se = (uint16_t)(a.se & 0x7fffu);
    return a;
}

static inline ivp_ext80_t ivp_ext80_neg(ivp_ext80_t a)
{
    a.se = (uint16_t)(a.se ^ 0x8000u);
    return a;
}

/* General software implementations (all precisions, rounding modes, specials). */
ivp_ext80_t ivp_ext80_from_f32_slow(float v);
ivp_ext80_t ivp_ext80_from_f64_slow(double v);
ivp_ext80_t ivp_ext80_from_i32(int32_t v);
float ivp_ext80_to_f32_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a);
double ivp_ext80_to_f64_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a);

ivp_ext80_t ivp_ext80_add_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b, uint32_t neg_b);
ivp_ext80_t ivp_ext80_mul_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b);
ivp_ext80_t ivp_ext80_div_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b);
ivp_ext80_t ivp_ext80_sqrt(ivp_ext80_ctx_t ctx, ivp_ext80_t a);
ivp_ext80_rel_t ivp_ext80_compare(ivp_ext80_t a, ivp_ext80_t b);
ivp_ext80_t ivp_ext80_round_to_int(ivp_ext80_ctx_t ctx, ivp_ext80_t a);
ivp_ext80_t ivp_ext80_scale(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t exp_val);

/* x87 transcendentals and constants. */
ivp_ext80_t ivp_ext80_ln2(ivp_ext80_ctx_t ctx);
ivp_ext80_t ivp_ext80_log2e(ivp_ext80_ctx_t ctx);
ivp_ext80_t ivp_ext80_sin(ivp_ext80_ctx_t ctx, ivp_ext80_t a);
ivp_ext80_t ivp_ext80_cos(ivp_ext80_ctx_t ctx, ivp_ext80_t a);
ivp_ext80_t ivp_ext80_atan2(ivp_ext80_ctx_t ctx, ivp_ext80_t y, ivp_ext80_t x);
ivp_ext80_t ivp_ext80_asin(ivp_ext80_ctx_t ctx, ivp_ext80_t a);
ivp_ext80_t ivp_ext80_acos(ivp_ext80_ctx_t ctx, ivp_ext80_t a);
ivp_ext80_t ivp_ext80_f2xm1(ivp_ext80_ctx_t ctx, ivp_ext80_t a);
ivp_ext80_t ivp_ext80_exp(ivp_ext80_ctx_t ctx, ivp_ext80_t a);

/* ── Fast inline paths for 64-bit nearest-even normal/zero operands ─────── */

static inline bool ivp_ext80_is_normal_fast(ivp_ext80_t a)
{
    return (unsigned)((a.se & 0x7fffu) - 1u) < 0x7ffeu && (a.sig >> 63) != 0u;
}

static inline bool ivp_ext80_is_zero_fast(ivp_ext80_t a)
{
    return (a.se & 0x7fffu) == 0u && a.sig == 0u;
}

static inline ivp_ext80_t ivp_ext80_from_f32(float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    if ((bits & 0x7fffffffu) == 0u) {
        return ivp_ext80_from_bits((uint16_t)((bits >> 31) << 15), 0u);
    }
    const uint32_t exp = (bits >> 23) & 0xffu;
    if (exp - 1u < 0xfeu) {
        return ivp_ext80_from_bits(
            (uint16_t)((exp - 127u + 0x3fffu) | ((bits >> 31) << 15)),
            (uint64_t)((bits & 0x7fffffu) | 0x800000u) << 40);
    }
    return ivp_ext80_from_f32_slow(v);
}

static inline ivp_ext80_t ivp_ext80_from_f64(double v)
{
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    if ((bits << 1) == 0u) {
        return ivp_ext80_from_bits((uint16_t)((bits >> 63) << 15), 0u);
    }
    const uint32_t exp = (uint32_t)((bits >> 52) & 0x7ffu);
    if (exp - 1u < 0x7feu) {
        return ivp_ext80_from_bits(
            (uint16_t)((exp - 1023u + 0x3fffu) | (uint32_t)((bits >> 63) << 15)),
            ((bits & UINT64_C(0xfffffffffffff)) | (UINT64_C(1) << 52)) << 11);
    }
    return ivp_ext80_from_f64_slow(v);
}

static inline float ivp_ext80_to_f32(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    if (ctx.round == IVP_EXT80_RN) {
        if (ivp_ext80_is_zero_fast(a)) {
            const uint32_t bits = (uint32_t)(a.se >> 15) << 31;
            float r;
            memcpy(&r, &bits, sizeof(r));
            return r;
        }
        if (ivp_ext80_is_normal_fast(a)) {
            int biased = (int)(a.se & 0x7fffu) - 0x3fff + 127;
            if (biased > 0) {
                uint64_t kept = a.sig >> 40;
                const uint64_t rest = a.sig << 24;
                const uint64_t half = UINT64_C(1) << 63;
                kept += (uint64_t)(rest > half) | ((uint64_t)(rest == half) & kept);
                if (kept >> 24) {
                    kept >>= 1;
                    ++biased;
                }
                if (biased < 0xff) {
                    const uint32_t bits = ((uint32_t)(a.se >> 15) << 31) |
                                          ((uint32_t)biased << 23) |
                                          (uint32_t)(kept & 0x7fffffu);
                    float r;
                    memcpy(&r, &bits, sizeof(r));
                    return r;
                }
            }
        }
    }
    return ivp_ext80_to_f32_slow(ctx, a);
}

static inline double ivp_ext80_to_f64(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    if (ctx.round == IVP_EXT80_RN) {
        if (ivp_ext80_is_zero_fast(a)) {
            const uint64_t bits = (uint64_t)(a.se >> 15) << 63;
            double r;
            memcpy(&r, &bits, sizeof(r));
            return r;
        }
        if (ivp_ext80_is_normal_fast(a)) {
            int biased = (int)(a.se & 0x7fffu) - 0x3fff + 1023;
            if (biased > 0) {
                uint64_t kept = a.sig >> 11;
                const uint64_t rest = a.sig << 53;
                const uint64_t half = UINT64_C(1) << 63;
                kept += (uint64_t)(rest > half) | ((uint64_t)(rest == half) & kept);
                if (kept >> 53) {
                    kept >>= 1;
                    ++biased;
                }
                if (biased < 0x7ff) {
                    const uint64_t bits = ((uint64_t)(a.se >> 15) << 63) |
                                          ((uint64_t)biased << 52) |
                                          (kept & UINT64_C(0xfffffffffffff));
                    double r;
                    memcpy(&r, &bits, sizeof(r));
                    return r;
                }
            }
        }
    }
    return ivp_ext80_to_f64_slow(ctx, a);
}

static inline ivp_ext80_t ivp_ext80_add(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b)
{
    return ivp_ext80_add_slow(ctx, a, b, 0u);
}

static inline ivp_ext80_t ivp_ext80_sub(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b)
{
    return ivp_ext80_add_slow(ctx, a, b, 1u);
}

static inline ivp_ext80_t ivp_ext80_mul(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b)
{
    if (ctx.fast_64rn && ivp_ext80_is_normal_fast(a) && ivp_ext80_is_normal_fast(b)) {
        const uint32_t sign = (uint32_t)((a.se ^ b.se) >> 15);
        int exp = (int)(a.se & 0x7fffu) + (int)(b.se & 0x7fffu) - 0x3fff;
        uint64_t hi, lo;
#if defined(_MSC_VER) && defined(_M_X64)
        lo = _umul128(a.sig, b.sig, &hi);
#elif defined(__SIZEOF_INT128__)
        __extension__ unsigned __int128 p = (unsigned __int128)a.sig * (unsigned __int128)b.sig;
        hi = (uint64_t)(p >> 64);
        lo = (uint64_t)p;
#else
        const uint64_t a_lo = (uint32_t)a.sig, a_hi = a.sig >> 32;
        const uint64_t b_lo = (uint32_t)b.sig, b_hi = b.sig >> 32;
        const uint64_t ll = a_lo * b_lo, lh = a_lo * b_hi, hl = a_hi * b_lo, hh = a_hi * b_hi;
        const uint64_t mid = (ll >> 32) + (uint32_t)lh + (uint32_t)hl;
        hi = hh + (lh >> 32) + (hl >> 32) + (mid >> 32);
        lo = (mid << 32) | (uint32_t)ll;
#endif
        const uint64_t carry = hi >> 63;
        const uint64_t keep = carry - 1u;
        uint64_t sig = (hi & ~keep) | (((hi << 1) | (lo >> 63)) & keep);
        const uint64_t rest = (lo & ~keep) | ((lo << 1) & keep);
        exp += (int)carry;
        if (exp > 0) {
            const uint64_t half = UINT64_C(1) << 63;
            const uint64_t up = (uint64_t)(rest > half) | ((uint64_t)(rest == half) & sig);
            sig += up;
            const uint64_t c2 = (uint64_t)(sig == 0u) & up;
            sig |= c2 << 63;
            exp += (int)c2;
            if (exp < 0x7fff) {
                return ivp_ext80_from_bits((uint16_t)((uint32_t)exp | (sign << 15)), sig);
            }
        }
    }
    return ivp_ext80_mul_slow(ctx, a, b);
}

static inline ivp_ext80_t ivp_ext80_div(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b)
{
    return ivp_ext80_div_slow(ctx, a, b);
}

#ifdef __cplusplus
}
#endif

#endif /* IVP_EXT80_H */
