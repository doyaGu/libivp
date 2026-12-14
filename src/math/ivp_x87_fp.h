/* ivp_x87_fp.h -- x87 register arithmetic on top of the ivp_ext80 soft-float.
 *
 * An x87_t holds one 80-bit register value; an x87_fp_t is the control word's
 * precision and rounding, which every rounding operation takes as its first
 * argument. x87_load converts any float, double or int32_t exactly, by the
 * type of its argument, so code written against ivp_real_t keeps the
 * reference's per-expression types in both the float and the double build.
 */
#ifndef IVP_X87_FP_H
#define IVP_X87_FP_H

#include "math/ivp_ext80.h"

#include <stdbool.h>
#include <stdint.h>

typedef ivp_ext80_t x87_t;
typedef ivp_ext80_ctx_t x87_fp_t;

/* Three register values, e.g. a vector loaded with x87_load3. */
typedef struct x87_vec3 {
    x87_t k[3];
} x87_vec3_t;

static inline x87_fp_t x87_fp_make(ivp_ext80_prec_t precision, ivp_ext80_round_t rounding)
{
    return ivp_ext80_ctx_make((uint8_t)precision, (uint8_t)rounding);
}

/* Exact conversion into a register (FLD), by the argument's type. */
#define x87_load(value) _Generic((value), \
    float: ivp_ext80_from_f32,            \
    double: ivp_ext80_from_f64,           \
    int32_t: ivp_ext80_from_i32)(value)

/* p[0], p[1] and p[2] loaded by their element type. */
#define x87_load3(p) \
    ((x87_vec3_t){{x87_load((p)[0]), x87_load((p)[1]), x87_load((p)[2])}})

/* Rounding store to memory (FSTP m32 / m64). */
static inline float x87_to_f32(x87_fp_t fp, x87_t a) { return ivp_ext80_to_f32(fp, a); }
static inline double x87_to_f64(x87_fp_t fp, x87_t a) { return ivp_ext80_to_f64(fp, a); }

/* *out = value rounded to *out's type (float * or double *). */
#define x87_store(fp, out, value) \
    ((void)(*(out) = _Generic((out), float *: x87_to_f32, double *: x87_to_f64)((fp), (value))))

static inline x87_t x87_add(x87_fp_t fp, x87_t a, x87_t b) { return ivp_ext80_add(fp, a, b); }
static inline x87_t x87_sub(x87_fp_t fp, x87_t a, x87_t b) { return ivp_ext80_sub(fp, a, b); }
static inline x87_t x87_mul(x87_fp_t fp, x87_t a, x87_t b) { return ivp_ext80_mul(fp, a, b); }
static inline x87_t x87_div(x87_fp_t fp, x87_t a, x87_t b) { return ivp_ext80_div(fp, a, b); }
static inline x87_t x87_sqrt(x87_fp_t fp, x87_t a) { return ivp_ext80_sqrt(fp, a); }
static inline x87_t x87_abs(x87_t a) { return ivp_ext80_abs(a); }
static inline x87_t x87_neg(x87_t a) { return ivp_ext80_neg(a); }
static inline ivp_ext80_rel_t x87_compare(x87_t a, x87_t b) { return ivp_ext80_compare(a, b); }

static inline x87_t x87_sin(x87_fp_t fp, x87_t a) { return ivp_ext80_sin(fp, a); }
static inline x87_t x87_cos(x87_fp_t fp, x87_t a) { return ivp_ext80_cos(fp, a); }
static inline x87_t x87_atan2(x87_fp_t fp, x87_t y, x87_t x) { return ivp_ext80_atan2(fp, y, x); }
static inline x87_t x87_asin(x87_fp_t fp, x87_t a) { return ivp_ext80_asin(fp, a); }
static inline x87_t x87_acos(x87_fp_t fp, x87_t a) { return ivp_ext80_acos(fp, a); }
static inline x87_t x87_exp(x87_fp_t fp, x87_t a) { return ivp_ext80_exp(fp, a); }

/* The value after a round trip through a double in memory. */
static inline x87_t x87_round_f64(x87_fp_t fp, x87_t a) { return x87_load(x87_to_f64(fp, a)); }
/* The value after a round trip through a float in memory. */
static inline x87_t x87_round_f32(x87_fp_t fp, x87_t a) { return x87_load(x87_to_f32(fp, a)); }

#endif /* IVP_X87_FP_H */
