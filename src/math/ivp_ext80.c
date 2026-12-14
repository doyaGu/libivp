/* ivp_ext80.c — Self-contained pure-C17 IEEE-754 80-bit extended-precision
 * arithmetic and Intel x87 transcendental engine.
 */
#include "math/ivp_ext80.h"

#include <math.h>
#include <stddef.h>

/* ── Portable 128-bit unsigned arithmetic ───────────────────────────────── */

typedef struct u128 {
    uint64_t hi;
    uint64_t lo;
} u128_t;

#define U128_C(h, l) ((u128_t){ UINT64_C(h), UINT64_C(l) })
/* Brace initializer for objects of static storage duration: a compound
 * literal is not a constant expression in ISO C (GCC -Wpedantic, MSVC). */
#define U128_INIT(h, l) { UINT64_C(h), UINT64_C(l) }

static inline u128_t u128_make(uint64_t hi, uint64_t lo)
{
    u128_t r;
    r.hi = hi;
    r.lo = lo;
    return r;
}

static inline int clz64(uint64_t v)
{
#if defined(_MSC_VER) && defined(_M_X64)
    unsigned long idx;
    _BitScanReverse64(&idx, v);
    return 63 - (int)idx;
#elif defined(_MSC_VER)
    unsigned long idx;
    if (_BitScanReverse(&idx, (unsigned long)(v >> 32))) return 31 - (int)idx;
    _BitScanReverse(&idx, (unsigned long)v);
    return 63 - (int)idx;
#elif defined(__GNUC__) || defined(__clang__)
    return __builtin_clzll(v);
#else
    int n = 0;
    while ((v & (UINT64_C(1) << 63)) == 0u) {
        v <<= 1;
        ++n;
    }
    return n;
#endif
}

static inline u128_t u128_add(u128_t a, u128_t b)
{
    const uint64_t lo = a.lo + b.lo;
    const uint64_t hi = a.hi + b.hi + (uint64_t)(lo < a.lo);
    return u128_make(hi, lo);
}

static inline u128_t u128_sub(u128_t a, u128_t b)
{
    const uint64_t lo = a.lo - b.lo;
    const uint64_t hi = a.hi - b.hi - (uint64_t)(a.lo < b.lo);
    return u128_make(hi, lo);
}

static inline bool u128_lt(u128_t a, u128_t b)
{
    return (a.hi < b.hi) || (a.hi == b.hi && a.lo < b.lo);
}

static inline bool u128_le(u128_t a, u128_t b)
{
    return (a.hi < b.hi) || (a.hi == b.hi && a.lo <= b.lo);
}

static inline u128_t u128_mul64(uint64_t a, uint64_t b)
{
#if defined(_MSC_VER) && defined(_M_X64)
    u128_t r;
    r.lo = _umul128(a, b, &r.hi);
    return r;
#elif defined(__SIZEOF_INT128__)
    __extension__ typedef unsigned __int128 native_u128;
    const native_u128 p = (native_u128)a * (native_u128)b;
    return u128_make((uint64_t)(p >> 64), (uint64_t)p);
#else
    const uint64_t a_lo = (uint32_t)a, a_hi = a >> 32;
    const uint64_t b_lo = (uint32_t)b, b_hi = b >> 32;
    const uint64_t ll = a_lo * b_lo, lh = a_lo * b_hi, hl = a_hi * b_lo, hh = a_hi * b_hi;
    const uint64_t mid = (ll >> 32) + (uint32_t)lh + (uint32_t)hl;
    return u128_make(hh + (lh >> 32) + (hl >> 32) + (mid >> 32),
                     (mid << 32) | (uint32_t)ll);
#endif
}

/* (hi:lo) / divisor where (divisor >> 63) == 1 and hi < divisor. */
static inline uint64_t u128_div64(uint64_t hi, uint64_t lo, uint64_t divisor, uint64_t *rem_out)
{
#if defined(_MSC_VER) && !defined(__clang__) && defined(_M_X64) && _MSC_VER >= 1920
    return _udiv128(hi, lo, divisor, rem_out);
#elif (defined(__GNUC__) || defined(__clang__)) && defined(__x86_64__)
    uint64_t q, r;
    __asm__("divq %4" : "=a"(q), "=d"(r) : "a"(lo), "d"(hi), "rm"(divisor));
    *rem_out = r;
    return q;
#else
    /* Knuth Algorithm D (2 base-2^32 digits). */
    const uint64_t base = UINT64_C(1) << 32;
    const uint64_t d1 = divisor >> 32;
    const uint64_t d0 = divisor & UINT64_C(0xffffffff);
    const uint64_t n1 = lo >> 32;
    const uint64_t n0 = lo & UINT64_C(0xffffffff);
    uint64_t q1 = hi / d1;
    uint64_t rhat = hi - q1 * d1;
    while (q1 >= base || q1 * d0 > base * rhat + n1) {
        --q1;
        rhat += d1;
        if (rhat >= base) break;
    }
    const uint64_t partial = hi * base + n1 - q1 * divisor;
    uint64_t q0 = partial / d1;
    rhat = partial - q0 * d1;
    while (q0 >= base || q0 * d0 > base * rhat + n0) {
        --q0;
        rhat += d1;
        if (rhat >= base) break;
    }
    *rem_out = partial * base + n0 - q0 * divisor;
    return q1 * base + q0;
#endif
}

static inline u128_t u128_shr_jam(u128_t v, int shift)
{
    if (shift <= 0) return v;
    if (shift < 64) {
        const uint64_t sticky = (uint64_t)((v.lo << (64 - shift)) != 0u);
        return u128_make(v.hi >> shift, (v.lo >> shift) | (v.hi << (64 - shift)) | sticky);
    }
    if (shift == 64) {
        return u128_make(0u, v.hi | (uint64_t)(v.lo != 0u));
    }
    if (shift < 128) {
        const int s = shift - 64;
        const uint64_t sticky = (uint64_t)(((v.hi << (64 - s)) | v.lo) != 0u);
        return u128_make(0u, (v.hi >> s) | sticky);
    }
    return u128_make(0u, (uint64_t)((v.hi | v.lo) != 0u));
}

static inline u128_t u128_shl(u128_t v, int shift)
{
    if (shift <= 0) return v;
    if (shift < 64) return u128_make((v.hi << shift) | (v.lo >> (64 - shift)), v.lo << shift);
    if (shift < 128) return u128_make(v.lo << (shift - 64), 0u);
    return u128_make(0u, 0u);
}

/* ── Classification & NaN propagation ───────────────────────────────────── */

#define EXT80_QBIT (UINT64_C(1) << 62)
#define EXT80_IBIT (UINT64_C(1) << 63)

static inline ivp_ext80_t ext80_default_nan(void)
{
    return ivp_ext80_from_bits(0xffffu, UINT64_C(0xc000000000000000));
}

static inline bool ext80_is_nan(ivp_ext80_t a)
{
    return (a.se & 0x7fffu) == 0x7fffu && (a.sig & ~EXT80_IBIT) != 0u;
}

static inline bool ext80_is_inf(ivp_ext80_t a)
{
    return (a.se & 0x7fffu) == 0x7fffu && (a.sig & ~EXT80_IBIT) == 0u;
}

static inline bool ext80_is_zero(ivp_ext80_t a)
{
    return (a.se & 0x7fffu) == 0u && a.sig == 0u;
}

static inline ivp_ext80_t ext80_quiet_nan(ivp_ext80_t a)
{
    return ivp_ext80_from_bits(a.se, a.sig | EXT80_IBIT | EXT80_QBIT);
}

/* Intel x87 2-operand NaN propagation rule. */
static ivp_ext80_t ext80_propagate_nan(ivp_ext80_t a, ivp_ext80_t b)
{
    const bool a_nan = ext80_is_nan(a);
    const bool b_nan = ext80_is_nan(b);
    if (a_nan && !b_nan) return ext80_quiet_nan(a);
    if (!a_nan && b_nan) return ext80_quiet_nan(b);
    const uint64_t a_mag = a.sig << 1;
    const uint64_t b_mag = b.sig << 1;
    if (b_mag > a_mag) return ext80_quiet_nan(b);
    if (a_mag > b_mag) return ext80_quiet_nan(a);
    return ext80_quiet_nan(a);
}

/* Normalize finite non-zero ext80 into (exp_biased, sig) with bit 63 set. */
static inline void ext80_norm_finite(ivp_ext80_t a, int *exp_out, uint64_t *sig_out)
{
    int exp = (int)(a.se & 0x7fffu);
    uint64_t sig = a.sig;
    if (exp == 0) {
        /* Subnormal or pseudo-denormal: effective biased exponent starts at 1. */
        exp = 1;
    }
    if ((sig & EXT80_IBIT) == 0u) {
        const int lz = clz64(sig);
        sig <<= lz;
        exp -= lz;
    }
    *exp_out = exp;
    *sig_out = sig;
}

/* ── Universal IEEE-754 / x87 round-and-pack ────────────────────────────── */

static ivp_ext80_t ext80_round_pack(ivp_ext80_ctx_t ctx, uint32_t sign, int exp,
                                    uint64_t sig, uint64_t rest)
{
    const uint64_t step = (ctx.prec == IVP_EXT80_PREC_64) ? UINT64_C(1)
                        : (ctx.prec == IVP_EXT80_PREC_53) ? (UINT64_C(1) << 11)
                        : (UINT64_C(1) << 40);
    const uint64_t mask = ~(step - UINT64_C(1));
    const uint64_t half = UINT64_C(1) << 63;

    if (exp <= 0) {
        /* Subnormal underflow */
        const u128_t shifted = u128_shr_jam(u128_make(sig, rest), 1 - exp);
        sig = shifted.hi;
        rest = shifted.lo;
        uint64_t r_sig = sig & mask;
        uint64_t r_rest = rest;
        if (ctx.prec == IVP_EXT80_PREC_53) {
            r_rest = (sig << 53) | (uint64_t)(rest != 0u);
        } else if (ctx.prec == IVP_EXT80_PREC_24) {
            r_rest = (sig << 24) | (uint64_t)(rest != 0u);
        }
        bool up = false;
        if (ctx.round == IVP_EXT80_RN) {
            up = (r_rest > half) || (r_rest == half && (r_sig & step) != 0u);
        } else if (ctx.round == IVP_EXT80_RD) {
            up = (sign != 0u) && (r_rest != 0u);
        } else if (ctx.round == IVP_EXT80_RU) {
            up = (sign == 0u) && (r_rest != 0u);
        }
        if (up) r_sig += step;
        if ((r_sig & EXT80_IBIT) != 0u) {
            return ivp_ext80_from_bits((uint16_t)((sign << 15) | 1u), r_sig);
        }
        return ivp_ext80_from_bits((uint16_t)(sign << 15), r_sig);
    }

    uint64_t r_sig = sig & mask;
    uint64_t r_rest = rest;
    if (ctx.prec == IVP_EXT80_PREC_53) {
        r_rest = (sig << 53) | (uint64_t)(rest != 0u);
    } else if (ctx.prec == IVP_EXT80_PREC_24) {
        r_rest = (sig << 24) | (uint64_t)(rest != 0u);
    }
    bool up = false;
    if (ctx.round == IVP_EXT80_RN) {
        up = (r_rest > half) || (r_rest == half && (r_sig & step) != 0u);
    } else if (ctx.round == IVP_EXT80_RD) {
        up = (sign != 0u) && (r_rest != 0u);
    } else if (ctx.round == IVP_EXT80_RU) {
        up = (sign == 0u) && (r_rest != 0u);
    }
    if (up) {
        r_sig += step;
        if (r_sig == 0u) {
            r_sig = EXT80_IBIT;
            ++exp;
        }
    }
    if (exp >= 0x7fff) {
        const bool to_inf = (ctx.round == IVP_EXT80_RN) ||
                            (ctx.round == IVP_EXT80_RU && sign == 0u) ||
                            (ctx.round == IVP_EXT80_RD && sign != 0u);
        if (to_inf) {
            return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu), EXT80_IBIT);
        }
        return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7ffeu), UINT64_MAX & mask);
    }
    return ivp_ext80_from_bits((uint16_t)((sign << 15) | (uint32_t)exp), r_sig);
}

/* ── Conversions ────────────────────────────────────────────────────────── */

ivp_ext80_t ivp_ext80_from_f32_slow(float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    const uint32_t sign = bits >> 31;
    const uint32_t exp = (bits >> 23) & 0xffu;
    const uint32_t frac = bits & 0x7fffffu;
    if (exp == 0xffu) {
        if (frac == 0u) return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu), EXT80_IBIT);
        return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu),
                                   EXT80_IBIT | EXT80_QBIT | ((uint64_t)frac << 40));
    }
    if (exp == 0u) {
        if (frac == 0u) return ivp_ext80_from_bits((uint16_t)(sign << 15), 0u);
        uint64_t sig = (uint64_t)frac << 40;
        const int lz = clz64(sig);
        sig <<= lz;
        const int e = 0x3fff - 126 - lz;
        return ivp_ext80_from_bits((uint16_t)((sign << 15) | (uint32_t)e), sig);
    }
    return ivp_ext80_from_bits((uint16_t)((sign << 15) | (exp - 127u + 0x3fffu)),
                               ((uint64_t)frac | UINT64_C(0x800000)) << 40);
}

ivp_ext80_t ivp_ext80_from_f64_slow(double v)
{
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    const uint32_t sign = (uint32_t)(bits >> 63);
    const uint32_t exp = (uint32_t)((bits >> 52) & 0x7ffu);
    const uint64_t frac = bits & UINT64_C(0xfffffffffffff);
    if (exp == 0x7ffu) {
        if (frac == 0u) return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu), EXT80_IBIT);
        return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu),
                                   EXT80_IBIT | EXT80_QBIT | (frac << 11));
    }
    if (exp == 0u) {
        if (frac == 0u) return ivp_ext80_from_bits((uint16_t)(sign << 15), 0u);
        uint64_t sig = frac << 11;
        const int lz = clz64(sig);
        sig <<= lz;
        const int e = 0x3fff - 1022 - lz;
        return ivp_ext80_from_bits((uint16_t)((sign << 15) | (uint32_t)e), sig);
    }
    return ivp_ext80_from_bits((uint16_t)((sign << 15) | (exp - 1023u + 0x3fffu)),
                               (frac | (UINT64_C(1) << 52)) << 11);
}

ivp_ext80_t ivp_ext80_from_i32(int32_t v)
{
    if (v == 0) return ivp_ext80_from_bits(0u, 0u);
    const uint32_t sign = (v < 0) ? 1u : 0u;
    const uint64_t mag = (v < 0) ? (uint64_t)(-(int64_t)v) : (uint64_t)v;
    const int lz = clz64(mag);
    return ivp_ext80_from_bits((uint16_t)((sign << 15) | (uint32_t)(0x3fff + 63 - lz)), mag << lz);
}

static uint64_t ext80_narrow_ieee(ivp_ext80_ctx_t ctx, ivp_ext80_t a,
                                  int sig_bits, int bias, int max_exp)
{
    const uint32_t sign = (uint32_t)(a.se >> 15);
    const int exp_bits = sig_bits - 1;
    const uint64_t frac_mask = (UINT64_C(1) << exp_bits) - UINT64_C(1);
    const uint64_t sign_shift = (uint64_t)sign << (sig_bits == 53 ? 63 : 31);

    if (ext80_is_nan(a)) {
        const uint64_t payload = (a.sig >> (64 - sig_bits)) & frac_mask;
        const uint64_t qbit = UINT64_C(1) << (exp_bits - 1);
        return sign_shift | ((uint64_t)max_exp << exp_bits) | qbit | payload;
    }
    if (ext80_is_inf(a)) {
        return sign_shift | ((uint64_t)max_exp << exp_bits);
    }
    if (ext80_is_zero(a)) {
        return sign_shift;
    }

    int exp_n;
    uint64_t sig;
    ext80_norm_finite(a, &exp_n, &sig);
    int biased = exp_n - 0x3fff + bias;

    uint64_t kept = 0u;
    uint64_t rest = 0u;
    if (biased <= 0) {
        const u128_t sh = u128_shr_jam(u128_make(sig, 0u), (64 - sig_bits) + (1 - biased));
        /* sh.hi holds top bits if shift < 64; for shift >= 64 it's in sh.lo. */
        const int total_shift = (64 - sig_bits) + (1 - biased);
        if (total_shift < 64) {
            kept = sig >> total_shift;
            rest = sig << (64 - total_shift);
        } else if (total_shift == 64) {
            kept = 0u;
            rest = sig;
        } else if (total_shift < 128) {
            const int s = total_shift - 64;
            kept = 0u;
            rest = (sig >> s) | (uint64_t)((sig << (64 - s)) != 0u);
        } else {
            kept = 0u;
            rest = (uint64_t)(sig != 0u);
        }
        (void)sh;
        biased = 0;
    } else {
        kept = sig >> (64 - sig_bits);
        rest = sig << sig_bits;
    }

    const uint64_t half = UINT64_C(1) << 63;
    bool up = false;
    if (ctx.round == IVP_EXT80_RN) {
        up = (rest > half) || (rest == half && (kept & 1u) != 0u);
    } else if (ctx.round == IVP_EXT80_RD) {
        up = (sign != 0u) && (rest != 0u);
    } else if (ctx.round == IVP_EXT80_RU) {
        up = (sign == 0u) && (rest != 0u);
    }
    if (up) ++kept;

    if (biased == 0) {
        if ((kept >> exp_bits) != 0u) {
            biased = 1;
            kept &= frac_mask;
        }
        return sign_shift | ((uint64_t)biased << exp_bits) | kept;
    }

    if ((kept >> sig_bits) != 0u) {
        kept >>= 1;
        ++biased;
    }
    if (biased >= max_exp) {
        const bool to_inf = (ctx.round == IVP_EXT80_RN) ||
                            (ctx.round == IVP_EXT80_RU && sign == 0u) ||
                            (ctx.round == IVP_EXT80_RD && sign != 0u);
        if (to_inf) {
            return sign_shift | ((uint64_t)max_exp << exp_bits);
        }
        return sign_shift | ((uint64_t)(max_exp - 1) << exp_bits) | frac_mask;
    }
    return sign_shift | ((uint64_t)biased << exp_bits) | (kept & frac_mask);
}

float ivp_ext80_to_f32_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    const uint32_t bits = (uint32_t)ext80_narrow_ieee(ctx, a, 24, 127, 0xff);
    float r;
    memcpy(&r, &bits, sizeof(r));
    return r;
}

double ivp_ext80_to_f64_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    const uint64_t bits = ext80_narrow_ieee(ctx, a, 53, 1023, 0x7ff);
    double r;
    memcpy(&r, &bits, sizeof(r));
    return r;
}

/* ── Core arithmetic: add / sub / mul / div / sqrt / compare ────────────── */

ivp_ext80_t ivp_ext80_add_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b, uint32_t neg_b)
{
    b.se = (uint16_t)(b.se ^ (neg_b << 15));

    /* Fast path for 64-bit RN normals */
    if (ctx.fast_64rn && ivp_ext80_is_normal_fast(a) && ivp_ext80_is_normal_fast(b)) {
        const int a_exp = (int)(a.se & 0x7fffu), b_exp = (int)(b.se & 0x7fffu);
        const uint64_t a_sig = a.sig, b_sig = b.sig;
        const bool swap = (a_exp < b_exp) || (a_exp == b_exp && a_sig < b_sig);
        const uint64_t big_sig = swap ? b_sig : a_sig;
        const uint64_t small_sig = swap ? a_sig : b_sig;
        const int big_exp = swap ? b_exp : a_exp;
        const int gap = big_exp - (swap ? a_exp : b_exp);
        const uint32_t sign = (uint32_t)((swap ? b.se : a.se) >> 15);

        if (((a.se ^ b.se) & 0x8000u) == 0u) {
            const u128_t aligned = u128_shr_jam(u128_make(small_sig >> 1, small_sig << 63), gap);
            const uint64_t lo = (big_sig << 63) + aligned.lo;
            const uint64_t hi = (big_sig >> 1) + aligned.hi + (uint64_t)(lo < (big_sig << 63));
            const uint64_t carry = hi >> 63;
            const uint64_t keep = carry - 1u;
            uint64_t sig = (hi & ~keep) | (((hi << 1) | (lo >> 63)) & keep);
            const uint64_t rest = (lo & ~keep) | ((lo << 1) & keep);
            int exp = big_exp + (int)carry;
            const uint64_t half = UINT64_C(1) << 63;
            const uint64_t up = (uint64_t)(rest > half) | ((uint64_t)(rest == half) & sig);
            sig += up;
            const uint64_t c2 = (uint64_t)(sig == 0u) & up;
            sig |= c2 << 63;
            exp += (int)c2;
            if (exp < 0x7fff) {
                return ivp_ext80_from_bits((uint16_t)((uint32_t)exp | (sign << 15)), sig);
            }
            return ext80_round_pack(ctx, sign, exp, sig, 0u);
        }

        if (gap == 0 && big_sig == small_sig) {
            return ivp_ext80_from_bits(0u, 0u);
        }
        const u128_t aligned = u128_shr_jam(u128_make(small_sig, 0u), gap);
        uint64_t lo = 0u - aligned.lo;
        uint64_t hi = big_sig - aligned.hi - (uint64_t)(aligned.lo != 0u);
        const int shift = hi ? clz64(hi) : 64 + clz64(lo);
        if (shift >= 64) {
            hi = lo << (shift - 64);
            lo = 0u;
        } else if (shift > 0) {
            hi = (hi << shift) | (lo >> (64 - shift));
            lo <<= shift;
        }
        return ext80_round_pack(ctx, sign, big_exp - shift, hi, lo);
    }

    /* Special values: NaN / Inf / Zero */
    if (ext80_is_nan(a) || ext80_is_nan(b)) return ext80_propagate_nan(a, b);
    const bool a_inf = ext80_is_inf(a), b_inf = ext80_is_inf(b);
    if (a_inf || b_inf) {
        if (a_inf && b_inf && ((a.se ^ b.se) & 0x8000u) != 0u) return ext80_default_nan();
        return a_inf ? a : b;
    }
    const bool a_zero = ext80_is_zero(a), b_zero = ext80_is_zero(b);
    if (a_zero && b_zero) {
        const uint32_t s = (ctx.round == IVP_EXT80_RD)
            ? (uint32_t)((a.se | b.se) & 0x8000u)
            : (uint32_t)((a.se & b.se) & 0x8000u);
        return ivp_ext80_from_bits((uint16_t)s, 0u);
    }
    if (a_zero) {
        int e; uint64_t s;
        ext80_norm_finite(b, &e, &s);
        return ext80_round_pack(ctx, (uint32_t)(b.se >> 15), e, s, 0u);
    }
    if (b_zero) {
        int e; uint64_t s;
        ext80_norm_finite(a, &e, &s);
        return ext80_round_pack(ctx, (uint32_t)(a.se >> 15), e, s, 0u);
    }

    int a_exp, b_exp;
    uint64_t a_sig, b_sig;
    ext80_norm_finite(a, &a_exp, &a_sig);
    ext80_norm_finite(b, &b_exp, &b_sig);

    const bool swap = (a_exp < b_exp) || (a_exp == b_exp && a_sig < b_sig);
    const uint64_t big_sig = swap ? b_sig : a_sig;
    const uint64_t small_sig = swap ? a_sig : b_sig;
    const int big_exp = swap ? b_exp : a_exp;
    const int gap = big_exp - (swap ? a_exp : b_exp);
    const uint32_t sign = (uint32_t)((swap ? b.se : a.se) >> 15);

    if (((a.se ^ b.se) & 0x8000u) == 0u) {
        const u128_t aligned = u128_shr_jam(u128_make(small_sig >> 1, small_sig << 63), gap);
        const uint64_t lo = (big_sig << 63) + aligned.lo;
        const uint64_t hi = (big_sig >> 1) + aligned.hi + (uint64_t)(lo < (big_sig << 63));
        const uint64_t carry = hi >> 63;
        const uint64_t sig = carry ? hi : ((hi << 1) | (lo >> 63));
        const uint64_t rest = carry ? lo : (lo << 1);
        return ext80_round_pack(ctx, sign, big_exp + (int)carry, sig, rest);
    }

    if (gap == 0 && big_sig == small_sig) {
        return ivp_ext80_from_bits((uint16_t)(ctx.round == IVP_EXT80_RD ? 0x8000u : 0u), 0u);
    }
    const u128_t aligned = u128_shr_jam(u128_make(small_sig, 0u), gap);
    uint64_t lo = 0u - aligned.lo;
    uint64_t hi = big_sig - aligned.hi - (uint64_t)(aligned.lo != 0u);
    const int shift = hi ? clz64(hi) : 64 + clz64(lo);
    if (shift >= 64) {
        hi = lo << (shift - 64);
        lo = 0u;
    } else if (shift > 0) {
        hi = (hi << shift) | (lo >> (64 - shift));
        lo <<= shift;
    }
    return ext80_round_pack(ctx, sign, big_exp - shift, hi, lo);
}

ivp_ext80_t ivp_ext80_mul_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b)
{
    if (ext80_is_nan(a) || ext80_is_nan(b)) return ext80_propagate_nan(a, b);
    const uint32_t sign = (uint32_t)((a.se ^ b.se) >> 15);
    const bool a_inf = ext80_is_inf(a), b_inf = ext80_is_inf(b);
    const bool a_zero = ext80_is_zero(a), b_zero = ext80_is_zero(b);
    if (a_inf || b_inf) {
        if (a_zero || b_zero) return ext80_default_nan();
        return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu), EXT80_IBIT);
    }
    if (a_zero || b_zero) {
        return ivp_ext80_from_bits((uint16_t)(sign << 15), 0u);
    }
    int a_exp, b_exp;
    uint64_t a_sig, b_sig;
    ext80_norm_finite(a, &a_exp, &a_sig);
    ext80_norm_finite(b, &b_exp, &b_sig);
    const u128_t p = u128_mul64(a_sig, b_sig);
    const uint64_t carry = p.hi >> 63;
    const uint64_t sig = carry ? p.hi : ((p.hi << 1) | (p.lo >> 63));
    const uint64_t rest = carry ? p.lo : (p.lo << 1);
    return ext80_round_pack(ctx, sign, a_exp + b_exp - 0x3fff + (int)carry, sig, rest);
}

ivp_ext80_t ivp_ext80_div_slow(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t b)
{
    if (ext80_is_nan(a) || ext80_is_nan(b)) return ext80_propagate_nan(a, b);
    const uint32_t sign = (uint32_t)((a.se ^ b.se) >> 15);
    const bool a_inf = ext80_is_inf(a), b_inf = ext80_is_inf(b);
    const bool a_zero = ext80_is_zero(a), b_zero = ext80_is_zero(b);
    if (a_inf) {
        if (b_inf) return ext80_default_nan();
        return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu), EXT80_IBIT);
    }
    if (b_inf) return ivp_ext80_from_bits((uint16_t)(sign << 15), 0u);
    if (b_zero) {
        if (a_zero) return ext80_default_nan();
        return ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu), EXT80_IBIT);
    }
    if (a_zero) return ivp_ext80_from_bits((uint16_t)(sign << 15), 0u);

    int a_exp, b_exp;
    uint64_t a_sig, b_sig;
    ext80_norm_finite(a, &a_exp, &a_sig);
    ext80_norm_finite(b, &b_exp, &b_sig);
    int exp = a_exp - b_exp + 0x3fff;
    uint64_t hi, lo;
    if (a_sig >= b_sig) {
        hi = a_sig >> 1;
        lo = a_sig << 63;
    } else {
        hi = a_sig;
        lo = 0u;
        --exp;
    }
    uint64_t rem;
    const uint64_t q = u128_div64(hi, lo, b_sig, &rem);
    const uint64_t half = UINT64_C(1) << 63;
    const uint64_t rest = (rem == 0u) ? 0u
                        : (rem > b_sig - rem) ? (half | 1u)
                        : (rem == b_sig - rem) ? half : 1u;
    return ext80_round_pack(ctx, sign, exp, q, rest);
}

ivp_ext80_t ivp_ext80_sqrt(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    if (ext80_is_nan(a)) return ext80_quiet_nan(a);
    if (ext80_is_zero(a)) return a; /* preserves -0.0 */
    if ((a.se & 0x8000u) != 0u) return ext80_default_nan();
    if (ext80_is_inf(a)) return a;

    int exp_n;
    uint64_t sig;
    ext80_norm_finite(a, &exp_n, &sig);
    const int e_unb = exp_n - 0x3fff;
    u128_t N;
    int res_exp;
    if ((e_unb & 1) == 0) {
        N = u128_make(sig >> 1, sig << 63);
        res_exp = (e_unb >> 1) + 0x3fff;
    } else {
        N = u128_make(sig, 0u);
        res_exp = ((e_unb - 1) >> 1) + 0x3fff;
    }
    /* N is in [2^126, 2^128), so floor(sqrt(N)) is in [2^63, 2^64). */
    const double approx = sqrt((double)N.hi) * 4294967296.0;
    uint64_t q = (approx >= 18446744073709551616.0) ? UINT64_MAX
               : (approx < 9223372036854775808.0) ? EXT80_IBIT
               : (uint64_t)approx;

    /* One fast FP-assisted Newton step brings q within +-1 (zero 128-bit div!).
     * Since q is already accurate to ~52 bits, |N - q^2| < 2^78, so double
     * division computes delta = (N - q^2) / (2*q) to within +-1 in ~4 cycles. */
    u128_t q2 = u128_mul64(q, q);
    if (u128_lt(q2, N)) {
        const u128_t diff = u128_sub(N, q2);
        const double diff_d = (double)diff.hi * 18446744073709551616.0 + (double)diff.lo;
        const uint64_t delta = (uint64_t)(diff_d / (2.0 * (double)q));
        q = (delta > UINT64_MAX - q) ? UINT64_MAX : (q + delta);
    } else if (u128_lt(N, q2)) {
        const u128_t diff = u128_sub(q2, N);
        const double diff_d = (double)diff.hi * 18446744073709551616.0 + (double)diff.lo;
        const uint64_t delta = (uint64_t)(diff_d / (2.0 * (double)q));
        q = (delta >= q - EXT80_IBIT) ? EXT80_IBIT : (q - delta);
    }

    /* Final exact correction to floor(sqrt(N)) without extra 64x64 multiplies:
     * (q + 1)^2 = q^2 + 2q + 1, so (q + 1)^2 <= N iff (N - q^2) >= 2q + 1. */
    q2 = u128_mul64(q, q);
    while (u128_lt(N, q2)) {
        const u128_t step = u128_make(q >> 63, (q << 1) - 1u);
        q2 = u128_sub(q2, step);
        --q;
    }
    u128_t rem = u128_sub(N, q2);
    while (q < UINT64_MAX) {
        const u128_t step = u128_make(q >> 63, (q << 1) | 1u);
        if (u128_le(step, rem)) {
            rem = u128_sub(rem, step);
            ++q;
        } else {
            break;
        }
    }
    /* Since N is an integer, sqrt(N) is never an exact half-integer q + 0.5.
     * Compare rem with q: (q + 0.5)^2 = q^2 + q + 0.25, so sqrt(N) > q + 0.5 iff rem > q. */
    uint64_t rest = 0u;
    if (rem.hi != 0u || rem.lo != 0u) {
        const bool above_half = (rem.hi != 0u) || (rem.lo > q);
        rest = above_half ? ((UINT64_C(1) << 63) | 1u) : 1u;
    }
    return ext80_round_pack(ctx, 0u, res_exp, q, rest);
}

ivp_ext80_rel_t ivp_ext80_compare(ivp_ext80_t a, ivp_ext80_t b)
{
    if (ext80_is_nan(a) || ext80_is_nan(b)) return IVP_EXT80_UNORDERED;
    const bool az = ext80_is_zero(a), bz = ext80_is_zero(b);
    if (az && bz) return IVP_EXT80_EQUAL;
    const uint32_t sa = (uint32_t)(a.se >> 15);
    const uint32_t sb = (uint32_t)(b.se >> 15);
    if (az) return sb ? IVP_EXT80_GREATER : IVP_EXT80_LESS;
    if (bz) return sa ? IVP_EXT80_LESS : IVP_EXT80_GREATER;
    if (sa != sb) return sa ? IVP_EXT80_LESS : IVP_EXT80_GREATER;

    const bool ai = ext80_is_inf(a), bi = ext80_is_inf(b);
    if (ai || bi) {
        if (ai && bi) return IVP_EXT80_EQUAL;
        const bool a_bigger = ai;
        return (a_bigger ^ (sa != 0u)) ? IVP_EXT80_GREATER : IVP_EXT80_LESS;
    }

    int ae, be;
    uint64_t as, bs;
    ext80_norm_finite(a, &ae, &as);
    ext80_norm_finite(b, &be, &bs);
    if (ae == be && as == bs) return IVP_EXT80_EQUAL;
    const bool a_bigger = (ae > be) || (ae == be && as > bs);
    return (a_bigger ^ (sa != 0u)) ? IVP_EXT80_GREATER : IVP_EXT80_LESS;
}

ivp_ext80_t ivp_ext80_round_to_int(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    if (ext80_is_nan(a)) return ext80_quiet_nan(a);
    if (ext80_is_inf(a) || ext80_is_zero(a)) return a;

    const uint32_t sign = (uint32_t)(a.se >> 15);
    int exp_n;
    uint64_t sig;
    ext80_norm_finite(a, &exp_n, &sig);
    const int e_unb = exp_n - 0x3fff;
    if (e_unb >= 63) return a; /* already an exact integer */

    if (e_unb < 0) {
        bool up = false;
        if (ctx.round == IVP_EXT80_RN) {
            up = (e_unb == -1) && ((sig & ~EXT80_IBIT) != 0u);
        } else if (ctx.round == IVP_EXT80_RD) {
            up = (sign != 0u);
        } else if (ctx.round == IVP_EXT80_RU) {
            up = (sign == 0u);
        }
        return up ? ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x3fffu), EXT80_IBIT)
                  : ivp_ext80_from_bits((uint16_t)(sign << 15), 0u);
    }

    const int frac_bits = 63 - e_unb; /* 1..63 */
    const uint64_t step = UINT64_C(1) << frac_bits;
    const uint64_t half = step >> 1;
    const uint64_t frac = sig & (step - UINT64_C(1));
    uint64_t res = sig & ~(step - UINT64_C(1));
    bool up = false;
    if (ctx.round == IVP_EXT80_RN) {
        up = (frac > half) || (frac == half && (res & step) != 0u);
    } else if (ctx.round == IVP_EXT80_RD) {
        up = (sign != 0u) && (frac != 0u);
    } else if (ctx.round == IVP_EXT80_RU) {
        up = (sign == 0u) && (frac != 0u);
    }
    int out_exp = exp_n;
    if (up) {
        res += step;
        if (res == 0u) {
            res = EXT80_IBIT;
            ++out_exp;
        }
    }
    return ivp_ext80_from_bits((uint16_t)((sign << 15) | (uint32_t)out_exp), res);
}

ivp_ext80_t ivp_ext80_scale(ivp_ext80_ctx_t ctx, ivp_ext80_t a, ivp_ext80_t exp_val)
{
    if (ext80_is_nan(a) || ext80_is_nan(exp_val)) return ext80_propagate_nan(a, exp_val);
    const uint32_t sign = (uint32_t)(a.se >> 15);
    if (ext80_is_inf(exp_val)) {
        const bool neg_inf = (exp_val.se & 0x8000u) != 0u;
        if (ext80_is_inf(a)) {
            return neg_inf ? ext80_default_nan() : a;
        }
        if (ext80_is_zero(a)) {
            return neg_inf ? a : ext80_default_nan();
        }
        return neg_inf ? ivp_ext80_from_bits((uint16_t)(sign << 15), 0u)
                       : ivp_ext80_from_bits((uint16_t)((sign << 15) | 0x7fffu), EXT80_IBIT);
    }
    if (ext80_is_inf(a) || ext80_is_zero(a)) return a;
    if (ext80_is_zero(exp_val)) return a;

    int sc_exp;
    uint64_t sc_sig;
    ext80_norm_finite(exp_val, &sc_exp, &sc_sig);
    const int sc_unb = sc_exp - 0x3fff;
    int64_t k = 0;
    if (sc_unb >= 0) {
        if (sc_unb >= 20) {
            k = (exp_val.se & 0x8000u) ? -100000 : 100000;
        } else {
            const uint64_t mag = sc_sig >> (63 - sc_unb);
            k = (exp_val.se & 0x8000u) ? -(int64_t)mag : (int64_t)mag;
        }
    }
    int a_exp;
    uint64_t a_sig;
    ext80_norm_finite(a, &a_exp, &a_sig);
    const int64_t new_exp = (int64_t)a_exp + k;
    const int clamped_exp = (new_exp > 0x7fff) ? 0x7fff
                          : (new_exp < -100) ? -100
                          : (int)new_exp;
    ivp_ext80_ctx_t full_ctx = ivp_ext80_ctx_make(IVP_EXT80_PREC_64, ctx.round);
    return ext80_round_pack(full_ctx, sign, clamped_exp, a_sig, 0u);
}

/* ── x87 constants & 128-bit Q2.126 fixed-point transcendentals ─────────── */

ivp_ext80_t ivp_ext80_ln2(ivp_ext80_ctx_t ctx)
{
    const uint64_t sig = UINT64_C(0xb17217f7d1cf79ac) -
                         (uint64_t)(ctx.round == IVP_EXT80_RD || ctx.round == IVP_EXT80_RZ);
    return ivp_ext80_from_bits(0x3ffeu, sig);
}

ivp_ext80_t ivp_ext80_log2e(ivp_ext80_ctx_t ctx)
{
    const uint64_t sig = UINT64_C(0xb8aa3b295c17f0bc) -
                         (uint64_t)(ctx.round == IVP_EXT80_RD || ctx.round == IVP_EXT80_RZ);
    return ivp_ext80_from_bits(0x3fffu, sig);
}

/* Exact Q2.126 fixed-point constants (value * 2^126, rounded to nearest). */
static const u128_t Q126_ONE     = U128_INIT(0x4000000000000000, 0x0000000000000000);
static const u128_t Q126_TWO     = U128_INIT(0x8000000000000000, 0x0000000000000000);
static const u128_t Q126_PI_HALF = U128_INIT(0x6487ed5110b4611a, 0x62633145c06e0e69);
static const u128_t Q126_PI      = U128_INIT(0xc90fdaa22168c234, 0xc4c6628b80dc1cd1);
static const u128_t Q126_LN2     = U128_INIT(0x2c5c85fdf473de6a, 0xf278ece600fcbdac);

static const u128_t Q126_INV_FACT[23] = {
    U128_INIT(0x4000000000000000, 0x0000000000000000), /* 1/0! */
    U128_INIT(0x4000000000000000, 0x0000000000000000), /* 1/1! */
    U128_INIT(0x2000000000000000, 0x0000000000000000), /* 1/2! */
    U128_INIT(0x0aaaaaaaaaaaaaaa, 0xaaaaaaaaaaaaaaab), /* 1/3! */
    U128_INIT(0x02aaaaaaaaaaaaaa, 0xaaaaaaaaaaaaaaab), /* 1/4! */
    U128_INIT(0x0088888888888888, 0x8888888888888889), /* 1/5! */
    U128_INIT(0x0016c16c16c16c16, 0xc16c16c16c16c16c), /* 1/6! */
    U128_INIT(0x0003403403403403, 0x4034034034034034), /* 1/7! */
    U128_INIT(0x0000680680680680, 0x6806806806806807), /* 1/8! */
    U128_INIT(0x00000b8ef1d2ab63, 0x99c7d560e4472801), /* 1/9! */
    U128_INIT(0x00000127e4fb7789, 0xf5c72ef016d3ea66), /* 1/10! */
    U128_INIT(0x0000001ae64567f5, 0x44e38fe747e4b838), /* 1/11! */
    U128_INIT(0x000000023ddb1dff, 0x1b12f6a89b530f5a), /* 1/12! */
    U128_INIT(0x000000002c248c27, 0x50da12f9470663a4), /* 1/13! */
    U128_INIT(0x0000000003272e95, 0x180f93a4175be28c), /* 1/14! */
    U128_INIT(0x000000000035cfe7, 0xce67703e23b0cad6), /* 1/15! */
    U128_INIT(0x0000000000035cfe, 0x7ce67703e23b0cad), /* 1/16! */
    U128_INIT(0x00000000000032a5, 0x8ee0615a94d64c0a), /* 1/17! */
    U128_INIT(0x00000000000002d0, 0x4f0c772fb2ef7601), /* 1/18! */
    U128_INIT(0x0000000000000025, 0xe9368d0282ae4994), /* 1/19! */
    U128_INIT(0x0000000000000001, 0xe542ba402022507b), /* 1/20! */
    U128_INIT(0x0000000000000000, 0x171b8ef6dcf5718c), /* 1/21! */
    U128_INIT(0x0000000000000000, 0x010ce396db7f8529)  /* 1/22! */
};

static const u128_t Q126_ATAN_TAB[17] = {
    U128_INIT(0x0000000000000000, 0x0000000000000000), /* atan( 0/16) */
    U128_INIT(0x03feab76e59fbd38, 0xdb2c9e4b7038b835), /* atan( 1/16) */
    U128_INIT(0x07f56ea6ab0bdb71, 0x9644bcc4f9f44478), /* atan( 2/16) */
    U128_INIT(0x0bdcbda5e72d8113, 0x47b0b4f881c9c748), /* atan( 3/16) */
    U128_INIT(0x0fadbafc96406eb1, 0x56dc79ef5f7a217e), /* atan( 4/16) */
    U128_INIT(0x1362773707ebcbcd, 0x38b576931a4f5e65), /* atan( 5/16) */
    U128_INIT(0x16f61941e4def08e, 0x715464245b9fc890), /* atan( 6/16) */
    U128_INIT(0x1a64eec3cc23fcb6, 0xc84f92bd2003ce27), /* atan( 7/16) */
    U128_INIT(0x1dac670561bb4f68, 0xadfc88bd978751a0), /* atan( 8/16) */
    U128_INIT(0x20cafd29b6619f8a, 0x92da8272d8694570), /* atan( 9/16) */
    U128_INIT(0x23c01757bdfd67e6, 0xd720d78599710dd2), /* atan(10/16) */
    U128_INIT(0x268be0399c6f7688, 0x1089be388813fcef), /* atan(11/16) */
    U128_INIT(0x292f1f464d3dc249, 0x066a1fca915f6b28), /* atan(12/16) */
    U128_INIT(0x2bab130e2d363020, 0x051c978bcf9481c3), /* atan(13/16) */
    U128_INIT(0x2e014f8af08c679c, 0xf2cb69548429110f), /* atan(14/16) */
    U128_INIT(0x3033a16e2b149990, 0x227758b11ba4be89), /* atan(15/16) */
    U128_INIT(0x3243f6a8885a308d, 0x313198a2e0370734)  /* atan(16/16) = pi/4 */
};

static const u128_t Q126_INV_ODD[11] = {
    U128_INIT(0x4000000000000000, 0x0000000000000000), /* 1/1 */
    U128_INIT(0x1555555555555555, 0x5555555555555555), /* 1/3 */
    U128_INIT(0x0ccccccccccccccc, 0xcccccccccccccccd), /* 1/5 */
    U128_INIT(0x0924924924924924, 0x9249249249249249), /* 1/7 */
    U128_INIT(0x071c71c71c71c71c, 0x71c71c71c71c71c7), /* 1/9 */
    U128_INIT(0x05d1745d1745d174, 0x5d1745d1745d1746), /* 1/11 */
    U128_INIT(0x04ec4ec4ec4ec4ec, 0x4ec4ec4ec4ec4ec5), /* 1/13 */
    U128_INIT(0x0444444444444444, 0x4444444444444444), /* 1/15 */
    U128_INIT(0x03c3c3c3c3c3c3c3, 0xc3c3c3c3c3c3c3c4), /* 1/17 */
    U128_INIT(0x035e50d79435e50d, 0x79435e50d79435e5), /* 1/19 */
    U128_INIT(0x030c30c30c30c30c, 0x30c30c30c30c30c3)  /* 1/21 */
};

/* Unsigned Q2.126 multiplication: round((a * b) / 2^126). */
static inline u128_t q126_mul(u128_t a, u128_t b)
{
#if defined(__SIZEOF_INT128__)
    __extension__ typedef unsigned __int128 nu128;
    const nu128 ll = (nu128)a.lo * (nu128)b.lo;
    const nu128 lh = (nu128)a.lo * (nu128)b.hi;
    const nu128 hl = (nu128)a.hi * (nu128)b.lo;
    const nu128 hh = (nu128)a.hi * (nu128)b.hi;

    const nu128 mid = (ll >> 64) + (uint64_t)lh + (uint64_t)hl;
    const nu128 hi = hh + (lh >> 64) + (hl >> 64) + (mid >> 64);
    const uint64_t w1 = (uint64_t)mid;
    const uint64_t w2 = (uint64_t)hi;
    const uint64_t w3 = (uint64_t)(hi >> 64);
    const nu128 res = (((nu128)((w3 << 2) | (w2 >> 62)) << 64) |
                       ((w2 << 2) | (w1 >> 62))) + ((w1 >> 61) & 1u);
    return u128_make((uint64_t)(res >> 64), (uint64_t)res);
#else
    const u128_t ll = u128_mul64(a.lo, b.lo);
    const u128_t lh = u128_mul64(a.lo, b.hi);
    const u128_t hl = u128_mul64(a.hi, b.lo);
    const u128_t hh = u128_mul64(a.hi, b.hi);

    /* Accumulate 256-bit product as (w3, w2, w1, w0). */
    uint64_t w1 = ll.hi;
    uint64_t c1 = 0u;
    w1 += lh.lo; c1 += (w1 < lh.lo);
    w1 += hl.lo; c1 += (w1 < hl.lo);

    uint64_t w2 = hh.lo;
    uint64_t c2 = 0u;
    w2 += lh.hi; c2 += (w2 < lh.hi);
    w2 += hl.hi; c2 += (w2 < hl.hi);
    w2 += c1;    c2 += (w2 < c1);

    const uint64_t w3 = hh.hi + c2;
    /* Result is (w3:w2:w1:w0) >> 126 = (w3 << 2 | w2 >> 62) : (w2 << 2 | w1 >> 62). */
    const uint64_t r_hi = (w3 << 2) | (w2 >> 62);
    const uint64_t r_lo = (w2 << 2) | (w1 >> 62);
    const uint64_t rnd = (w1 >> 61) & 1u;
    return u128_add(u128_make(r_hi, r_lo), u128_make(0u, rnd));
#endif
}

/* Fast Q2.126 multiply when b < 2^-24 (b.hi < 2^38): 1-2 muls instead of 4,
 * accurate to > 100 bits (36+ guard bits beyond 64-bit x87!). */
static inline u128_t q126_mul_small(u128_t a, u128_t b)
{
    const u128_t p_hi = u128_mul64(a.hi, b.hi);
    const u128_t p_lo = u128_mul64(a.hi, b.lo);
    const u128_t sum = u128_add(p_hi, u128_make(0u, p_lo.hi));
    return u128_shl(sum, 2);
}

/* Convert unsigned Q2.126 value to ext80 (always using full 64-bit precision
 * with caller's rounding mode, matching hardware x87 transcendentals). */
static ivp_ext80_t q126_to_ext80(ivp_ext80_ctx_t ctx, uint32_t sign, u128_t v)
{
    if (v.hi == 0u && v.lo == 0u) {
        return ivp_ext80_from_bits((uint16_t)(sign << 15), 0u);
    }
    int shift;
    uint64_t hi, lo;
    if (v.hi != 0u) {
        shift = clz64(v.hi);
        if (shift > 0) {
            hi = (v.hi << shift) | (v.lo >> (64 - shift));
            lo = v.lo << shift;
        } else {
            hi = v.hi;
            lo = v.lo;
        }
    } else {
        const int lz = clz64(v.lo);
        shift = 64 + lz;
        hi = v.lo << lz;
        lo = 0u;
    }
    /* Bit 126 of v has weight 2^0; bit 127 has weight 2^1.
     * After left-shifting by `shift`, MSB is at bit 127 -> unbiased exp = 1 - shift. */
    const int exp = 0x3fff + 1 - shift;
    ivp_ext80_ctx_t full_ctx = ivp_ext80_ctx_make(IVP_EXT80_PREC_64, ctx.round);
    return ext80_round_pack(full_ctx, sign, exp, hi, lo);
}

/* Convert normalized non-negative ext80 with unbiased exp <= 0 into Q2.126. */
static u128_t ext80_mag_to_q126(int exp_unb, uint64_t sig)
{
    /* sig * 2^(exp_unb - 63) in Q2.126 is sig * 2^(exp_unb + 63). */
    const int shift = 1 - exp_unb; /* >= 1 */
    /* Position sig at bit 127..64, then shift right by `shift`. */
    if (shift <= 0) return u128_shl(u128_make(sig, 0u), -shift);
    if (shift < 64) return u128_make(sig >> shift, sig << (64 - shift));
    if (shift < 128) return u128_make(0u, sig >> (shift - 64));
    return u128_make(0u, 0u);
}

/* Reciprocal 1 / b in Q2.126 for b in [1.0, 2.0] (Newton-Raphson, ~125-bit accurate). */
static u128_t q126_recip_1_2(u128_t b)
{
    const double bd = (double)b.hi * (1.0 / 4611686018427387904.0); /* / 2^62 */
    const double rd = 1.0 / bd;
    uint64_t r0_hi = (uint64_t)(rd * 4611686018427387904.0);
    u128_t r = u128_make(r0_hi, 0u);
    /* Two Newton steps: r <- r * (2 - b * r) */
    for (int i = 0; i < 2; ++i) {
        const u128_t br = q126_mul(b, r);
        const u128_t two_minus_br = u128_sub(Q126_TWO, br);
        r = q126_mul(r, two_minus_br);
    }
    return r;
}

/* Intel Pentium 66-bit pi/2 range reduction + Q2.126 sin/cos evaluation. */
static ivp_ext80_t ext80_sincos(ivp_ext80_ctx_t ctx, ivp_ext80_t a, bool is_cos)
{
    if (ext80_is_nan(a)) return ext80_quiet_nan(a);
    if (ext80_is_inf(a)) return ext80_default_nan();
    if (ext80_is_zero(a)) {
        return is_cos ? ivp_ext80_from_bits(0x3fffu, EXT80_IBIT) : a;
    }

    const uint32_t x_sign = (uint32_t)(a.se >> 15);
    int exp_n;
    uint64_t sig;
    ext80_norm_finite(a, &exp_n, &sig);
    const int e_unb = exp_n - 0x3fff;

    /* Intel x87 C2 out-of-range: |x| >= 2^63 leaves ST(0) unchanged. */
    if (e_unb >= 63) return a;

    /* Fast path for tiny angles |x| < 2^-33 (sin(x) ~= x, cos(x) ~= 1). */
    if (e_unb < -33) {
        ivp_ext80_ctx_t full_ctx = ivp_ext80_ctx_make(IVP_EXT80_PREC_64, ctx.round);
        if (is_cos) {
            return ext80_round_pack(full_ctx, 0u, 0x3ffeu, UINT64_MAX, UINT64_MAX);
        }
        /* |sin(x)| is strictly slightly less than |x|. */
        uint64_t s = sig - 1u;
        int e = exp_n;
        if ((s & EXT80_IBIT) == 0u) {
            s = UINT64_MAX;
            --e;
        }
        return ext80_round_pack(full_ctx, x_sign, e, s, UINT64_MAX);
    }

    /* Check if |x| < pi/4 (no reduction needed). */
    uint64_t q = 0u;
    bool r_neg = false;
    u128_t r;
    if (e_unb < -1 || (e_unb == -1 && sig < UINT64_C(0xc90fdaa22168c234))) {
        r = ext80_mag_to_q126(e_unb, sig);
    } else {
        /* Exact 66-bit Intel Pentium pi/2: P = 0x3243f6a8885a308d3 = (pi_x87/2) * 2^65.
         * X = sig * 2^(e_unb + 2) fits strictly in 128 bits for all e_unb <= 62! */
        const u128_t P = U128_C(0x0000000000000003, 0x243f6a8885a308d3);
        const uint64_t P_top = UINT64_C(0xc90fdaa22168c234); /* P >> 2, MSB = 1 */
        const u128_t X = u128_shl(u128_make(0u, sig), e_unb + 2);
        /* Estimate q = (X >> 2) / P_top (exact or +1). */
        const uint64_t x2_hi = X.hi >> 2;
        const uint64_t x2_lo = (X.lo >> 2) | (X.hi << 62);
        uint64_t rem_tmp;
        q = (x2_hi < P_top) ? u128_div64(x2_hi, x2_lo, P_top, &rem_tmp) : UINT64_MAX;
        /* Exact 128-bit product q * P = q * (3 * 2^64 + P.lo). */
        u128_t prod = u128_mul64(q, P.lo);
        prod.hi += q * 3u;
        while (u128_lt(X, prod)) {
            --q;
            prod = u128_sub(prod, P);
        }
        u128_t rem = u128_sub(X, prod);
        while (u128_le(P, rem)) {
            ++q;
            rem = u128_sub(rem, P);
        }
        /* Fold remainder into [-P/2, P/2] so |r| <= pi/4. */
        const u128_t half_P = U128_C(0x0000000000000001, 0x921fb54442d18469);
        if (u128_lt(half_P, rem)) {
            ++q;
            rem = u128_sub(P, rem);
            r_neg = true;
        }
        /* rem * 2^-65 in Q2.126 is rem << 61. */
        r = u128_shl(rem, 61);
    }

    const uint32_t quad = (uint32_t)(q & 3u);
    const bool eval_cos = is_cos ? ((quad & 1u) == 0u) : ((quad & 1u) != 0u);
    uint32_t out_sign;
    if (!is_cos) {
        if (quad == 0u) out_sign = x_sign ^ (uint32_t)r_neg;
        else if (quad == 1u) out_sign = x_sign;
        else if (quad == 2u) out_sign = x_sign ^ (uint32_t)r_neg ^ 1u;
        else out_sign = x_sign ^ 1u;
    } else {
        if (quad == 0u) out_sign = 0u;
        else if (quad == 1u) out_sign = (uint32_t)r_neg ^ 1u;
        else if (quad == 2u) out_sign = 1u;
        else out_sign = (uint32_t)r_neg;
    }

    if (r.hi == 0u && r.lo == 0u) {
        if (eval_cos) return ivp_ext80_from_bits((uint16_t)((out_sign << 15) | 0x3fffu), EXT80_IBIT);
        return ivp_ext80_from_bits((uint16_t)(out_sign << 15), 0u);
    }

    const u128_t r2 = q126_mul(r, r);
    const u128_t r4 = q126_mul(r2, r2);
    u128_t val;
    if (eval_cos) {
        /* Terms n >= 10 have value < 2^-21: q126_mul_small gives > 100 bits accuracy. */
        u128_t acc = u128_sub(Q126_INV_FACT[20], q126_mul_small(r2, Q126_INV_FACT[22]));
        acc = u128_add(u128_sub(Q126_INV_FACT[16], q126_mul_small(r2, Q126_INV_FACT[18])),
                       q126_mul_small(r4, acc));
        acc = u128_add(u128_sub(Q126_INV_FACT[12], q126_mul_small(r2, Q126_INV_FACT[14])),
                       q126_mul_small(r4, acc));
        acc = u128_add(u128_sub(Q126_INV_FACT[8], q126_mul_small(r2, Q126_INV_FACT[10])),
                       q126_mul_small(r4, acc));
        acc = u128_add(u128_sub(Q126_INV_FACT[4], q126_mul(r2, Q126_INV_FACT[6])),
                       q126_mul(r4, acc));
        const u128_t head = u128_sub(Q126_ONE, q126_mul(r2, Q126_INV_FACT[2]));
        val = u128_add(head, q126_mul(r4, acc));
    } else {
        u128_t acc = u128_sub(Q126_INV_FACT[19], q126_mul_small(r2, Q126_INV_FACT[21]));
        acc = u128_add(u128_sub(Q126_INV_FACT[15], q126_mul_small(r2, Q126_INV_FACT[17])),
                       q126_mul_small(r4, acc));
        acc = u128_add(u128_sub(Q126_INV_FACT[11], q126_mul_small(r2, Q126_INV_FACT[13])),
                       q126_mul_small(r4, acc));
        acc = u128_add(u128_sub(Q126_INV_FACT[7], q126_mul_small(r2, Q126_INV_FACT[9])),
                       q126_mul_small(r4, acc));
        acc = u128_add(u128_sub(Q126_INV_FACT[3], q126_mul(r2, Q126_INV_FACT[5])),
                       q126_mul(r4, acc));
        val = q126_mul(r, u128_sub(Q126_INV_FACT[1], q126_mul(r2, acc)));
    }
    return q126_to_ext80(ctx, out_sign, val);
}

ivp_ext80_t ivp_ext80_sin(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    return ext80_sincos(ctx, a, false);
}

ivp_ext80_t ivp_ext80_cos(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    return ext80_sincos(ctx, a, true);
}

ivp_ext80_t ivp_ext80_atan2(ivp_ext80_ctx_t ctx, ivp_ext80_t y, ivp_ext80_t x)
{
    if (ext80_is_nan(y) || ext80_is_nan(x)) return ext80_propagate_nan(y, x);
    const uint32_t sy = (uint32_t)(y.se >> 15);
    const uint32_t sx = (uint32_t)(x.se >> 15);
    const bool yz = ext80_is_zero(y), xz = ext80_is_zero(x);
    const bool yi = ext80_is_inf(y), xi = ext80_is_inf(x);

    if (yz) {
        return sx ? q126_to_ext80(ctx, sy, Q126_PI)
                  : ivp_ext80_from_bits((uint16_t)(sy << 15), 0u);
    }
    if (xz) {
        return q126_to_ext80(ctx, sy, Q126_PI_HALF);
    }
    if (yi && xi) {
        const u128_t q = sx ? u128_sub(Q126_PI, Q126_ATAN_TAB[16]) : Q126_ATAN_TAB[16];
        return q126_to_ext80(ctx, sy, q);
    }
    if (yi) return q126_to_ext80(ctx, sy, Q126_PI_HALF);
    if (xi) {
        return sx ? q126_to_ext80(ctx, sy, Q126_PI)
                  : ivp_ext80_from_bits((uint16_t)(sy << 15), 0u);
    }

    int ey, ex;
    uint64_t my, mx;
    ext80_norm_finite(y, &ey, &my);
    ext80_norm_finite(x, &ex, &mx);

    const bool swap = (ey > ex) || (ey == ex && my > mx);
    const int e_num = swap ? ex : ey;
    const uint64_t m_num = swap ? mx : my;
    const int e_den = swap ? ey : ex;
    const uint64_t m_den = swap ? my : mx;
    const int e_diff = e_num - e_den; /* <= 0 */

    /* Tiny ratio |num/den| < 2^-40: atan(t) ~= t (or pi/2 - t / pi - t). */
    if (e_diff < -40 && !swap && !sx) {
        ivp_ext80_ctx_t full_ctx = ivp_ext80_ctx_make(IVP_EXT80_PREC_64, ctx.round);
        return ivp_ext80_div(full_ctx, y, x);
    }

    /* Compute exact Q2.126 ratio t = (m_num / m_den) * 2^e_diff in [0, 1]. */
    u128_t t;
    if (e_diff < -126) {
        t = u128_make(0u, 0u);
    } else {
        /* Represent m_num and m_den in [1.0, 2.0) in Q2.126: hi = m >> 1, lo = m << 63. */
        const u128_t q_num = u128_make(m_num >> 1, m_num << 63);
        const u128_t q_den = u128_make(m_den >> 1, m_den << 63);
        const u128_t inv_den = q126_recip_1_2(q_den);
        const u128_t ratio = q126_mul(q_num, inv_den);
        t = u128_shr_jam(ratio, -e_diff);
    }

    /* Table-assisted reduction: k = round(t * 16) in [0..16], c = k/16. */
    const int k = (int)((t.hi + (UINT64_C(1) << 57)) >> 58);
    const u128_t c = u128_make((uint64_t)k << 58, 0u);
    const bool diff_neg = u128_lt(t, c);
    const u128_t diff = diff_neg ? u128_sub(c, t) : u128_sub(t, c);
    /* denom = 1 + c*t in [1, 2]. */
    const u128_t denom = u128_add(Q126_ONE, q126_mul(c, t));
    const u128_t u = q126_mul(diff, q126_recip_1_2(denom));
    const u128_t u2 = q126_mul(u, u);

    u128_t acc = Q126_INV_ODD[10];
    for (int i = 9; i >= 0; --i) {
        acc = u128_sub(Q126_INV_ODD[i], q126_mul(u2, acc));
    }
    const u128_t atan_u = q126_mul(u, acc);
    u128_t res = diff_neg ? u128_sub(Q126_ATAN_TAB[k], atan_u)
                          : u128_add(Q126_ATAN_TAB[k], atan_u);
    if (swap) res = u128_sub(Q126_PI_HALF, res);
    if (sx) res = u128_sub(Q126_PI, res);
    return q126_to_ext80(ctx, sy, res);
}

/* MSVC CRT x87 asin/acos sequence matching retail behavior. */
enum unit_domain_e { UNIT_INSIDE, UNIT_PLUS_ONE, UNIT_MINUS_ONE, UNIT_NAN, UNIT_OUTSIDE };

static enum unit_domain_e classify_unit_domain(ivp_ext80_ctx_t rt, ivp_ext80_t a)
{
    const double rounded = ivp_ext80_to_f64(rt, a);
    uint64_t bits;
    memcpy(&bits, &rounded, sizeof(bits));
    const uint32_t exp = (uint32_t)((bits >> 52) & 0x7ffu);
    const uint64_t frac = bits & UINT64_C(0xfffffffffffff);
    if (exp < 0x3ffu) return UNIT_INSIDE;
    if (exp == 0x3ffu && frac == 0u) return (bits >> 63) ? UNIT_MINUS_ONE : UNIT_PLUS_ONE;
    if (exp == 0x7ffu && frac != 0u) return UNIT_NAN;
    return UNIT_OUTSIDE;
}

static ivp_ext80_t ext80_unit_root(ivp_ext80_ctx_t rt, ivp_ext80_t a)
{
    const ivp_ext80_t one = ivp_ext80_from_bits(0x3fffu, EXT80_IBIT);
    return ivp_ext80_sqrt(rt, ivp_ext80_mul(rt, ivp_ext80_add(rt, one, a), ivp_ext80_sub(rt, one, a)));
}

static ivp_ext80_t ext80_crt_finish(ivp_ext80_ctx_t caller, ivp_ext80_ctx_t rt, ivp_ext80_t res)
{
    if (caller.prec != IVP_EXT80_PREC_53 || caller.round != IVP_EXT80_RN) {
        return ivp_ext80_from_f64(ivp_ext80_to_f64(rt, res));
    }
    return res;
}

ivp_ext80_t ivp_ext80_asin(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    const ivp_ext80_ctx_t rt = ivp_ext80_ctx_make(ctx.prec, IVP_EXT80_RN);
    ivp_ext80_t res;
    switch (classify_unit_domain(rt, a)) {
    case UNIT_INSIDE:    res = ivp_ext80_atan2(rt, a, ext80_unit_root(rt, a)); break;
    case UNIT_PLUS_ONE:  res = ivp_ext80_from_bits(0x3fffu, UINT64_C(0xc90fdaa22168c235)); break;
    case UNIT_MINUS_ONE: res = ivp_ext80_from_bits(0xbfffu, UINT64_C(0xc90fdaa22168c235)); break;
    case UNIT_NAN:       return ext80_quiet_nan(a);
    default:             return ext80_default_nan();
    }
    return ext80_crt_finish(ctx, rt, res);
}

ivp_ext80_t ivp_ext80_acos(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    const ivp_ext80_ctx_t rt = ivp_ext80_ctx_make(ctx.prec, IVP_EXT80_RN);
    ivp_ext80_t res;
    switch (classify_unit_domain(rt, a)) {
    case UNIT_INSIDE:    res = ivp_ext80_atan2(rt, ext80_unit_root(rt, a), a); break;
    case UNIT_PLUS_ONE:  res = ivp_ext80_from_bits(0u, 0u); break;
    case UNIT_MINUS_ONE: res = ivp_ext80_from_bits(0x4000u, UINT64_C(0xc90fdaa22168c235)); break;
    case UNIT_NAN:       return ext80_quiet_nan(a);
    default:             return ext80_default_nan();
    }
    return ext80_crt_finish(ctx, rt, res);
}

ivp_ext80_t ivp_ext80_f2xm1(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    if (ext80_is_nan(a)) return ext80_quiet_nan(a);
    if (ext80_is_zero(a)) return a; /* preserves -0.0 */
    const uint32_t sign = (uint32_t)(a.se >> 15);
    if (ext80_is_inf(a)) {
        return sign ? ivp_ext80_from_bits(0xbfffu, EXT80_IBIT) : a;
    }

    int exp_n;
    uint64_t sig;
    ext80_norm_finite(a, &exp_n, &sig);
    const int e_unb = exp_n - 0x3fff;

    /* Exact endpoints +-1.0 */
    if (e_unb == 0 && sig == EXT80_IBIT) {
        return sign ? ivp_ext80_from_bits(0xbffeu, EXT80_IBIT)
                    : ivp_ext80_from_bits(0x3fffu, EXT80_IBIT);
    }
    /* Very small |x| < 2^-65: 2^x - 1 ~= x * ln(2). */
    if (e_unb < -65) {
        ivp_ext80_ctx_t full_ctx = ivp_ext80_ctx_make(IVP_EXT80_PREC_64, ctx.round);
        return ivp_ext80_mul(full_ctx, a, ivp_ext80_ln2(full_ctx));
    }

    const u128_t ax = ext80_mag_to_q126(e_unb, sig);
    const u128_t u = q126_mul(ax, Q126_LN2);
    const u128_t u2 = q126_mul(u, u);
    /* 2-way Estrin pairing + q126_mul_small for tail terms (n >= 9 -> < 2^-18). */
    u128_t acc;
    if (sign == 0u) {
        acc = u128_add(Q126_INV_FACT[19], q126_mul_small(u, Q126_INV_FACT[20]));
        for (int n = 17; n >= 9; n -= 2) {
            const u128_t pair = u128_add(Q126_INV_FACT[n], q126_mul_small(u, Q126_INV_FACT[n + 1]));
            acc = u128_add(pair, q126_mul_small(u2, acc));
        }
        for (int n = 7; n >= 1; n -= 2) {
            const u128_t pair = u128_add(Q126_INV_FACT[n], q126_mul(u, Q126_INV_FACT[n + 1]));
            acc = u128_add(pair, q126_mul(u2, acc));
        }
    } else {
        acc = u128_sub(Q126_INV_FACT[19], q126_mul_small(u, Q126_INV_FACT[20]));
        for (int n = 17; n >= 9; n -= 2) {
            const u128_t pair = u128_sub(Q126_INV_FACT[n], q126_mul_small(u, Q126_INV_FACT[n + 1]));
            acc = u128_add(pair, q126_mul_small(u2, acc));
        }
        for (int n = 7; n >= 1; n -= 2) {
            const u128_t pair = u128_sub(Q126_INV_FACT[n], q126_mul(u, Q126_INV_FACT[n + 1]));
            acc = u128_add(pair, q126_mul(u2, acc));
        }
    }
    const u128_t mag = q126_mul(u, acc);
    return q126_to_ext80(ctx, sign, mag);
}

ivp_ext80_t ivp_ext80_exp(ivp_ext80_ctx_t ctx, ivp_ext80_t a)
{
    if (ext80_is_nan(a)) return ext80_quiet_nan(a);
    if (ext80_is_inf(a)) {
        return (a.se & 0x8000u) ? ivp_ext80_from_bits(0u, 0u) : a;
    }
    const ivp_ext80_t t = ivp_ext80_mul(ctx, a, ivp_ext80_log2e(ctx));
    const ivp_ext80_t k = ivp_ext80_round_to_int(ctx, t);
    const ivp_ext80_t frac = ivp_ext80_sub(ctx, t, k);
    const ivp_ext80_t one = ivp_ext80_from_bits(0x3fffu, EXT80_IBIT);
    const ivp_ext80_t y = ivp_ext80_add(ctx, ivp_ext80_f2xm1(ctx, frac), one);
    return ivp_ext80_scale(ctx, y, k);
}
