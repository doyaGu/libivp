/* ivp_x87.c -- x87 arithmetic of the reference engine's 32-bit x86 builds.
 *
 * Each function evaluates its expression the way the reference's x87 code
 * does: 80-bit registers rounded to the control word's precision, and
 * rounding to float or double only where the reference stores to memory.
 * The arithmetic runs on libx87 (<libx87/x87.h>). With
 * IVP_X87_ARITHMETIC == IVP_X87_SOFT most functions first try a certified
 * hardware double-double path (<libx87/cert.h>), which returns the soft-float
 * result bit for bit or declines, and fall back to the soft-float otherwise.
 */
#include "math/ivp_x87.h"
#include <libx87/x87.h>

#include <ivp/base/ivp_assert.h>
#include <ivp/math/ivp_fast_math.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

#if IVP_X87_ARITHMETIC == IVP_X87_SOFT
#include <libx87/cert.h>
#define IVP_X87_CERT_FAST 1
#else
#define IVP_X87_CERT_FAST 0
#endif

typedef x87_float80_t x87_t;
typedef x87_ctx_t x87_fp_t;

/* ── Control word ───────────────────────────────────────────────────────── */

uint16_t ivp_x87_enter_step(void)
{
    return x87_hw_enter_extended();
}

void ivp_x87_leave_step(uint16_t saved_precision)
{
    x87_hw_leave_extended(saved_precision);
}

/* The arithmetic state of mode IVP_X87_SOFT or IVP_X87_HARD: HARD follows the
 * FPU's own control word, SOFT the floating-point environment. */
static inline x87_fp_t ivp_x87_fp_for_mode(int mode)
{
    return mode == IVP_X87_HARD ? x87_ctx_from_cw(x87_hw_read_cw())
                                : x87_ctx_from_fenv();
}

#if IVP_X87_ARITHMETIC_TRANSCENDENTAL
/* The state for IVP_X87_ARITHMETIC_TRANSCENDENTAL. */
static inline x87_fp_t ivp_x87_transcendental_fp(void)
{
    return ivp_x87_fp_for_mode(IVP_X87_ARITHMETIC_TRANSCENDENTAL);
}
#endif

#if IVP_X87_ARITHMETIC

/* The state for IVP_X87_ARITHMETIC. */
static inline x87_fp_t ivp_x87_arithmetic_fp(void) { return ivp_x87_fp_for_mode(IVP_X87_ARITHMETIC); }

/* ── Shared register helpers ────────────────────────────────────────────── */

/* Transcendentals in the arithmetic's registers: from the soft-float when
 * IVP_X87_ARITHMETIC_TRANSCENDENTAL is on, else through the double libm. */
static inline x87_t ivp_x87_sine(x87_fp_t fp, x87_t angle)
{
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_ARITHMETIC
    return x87_sin(fp, angle);
#elif IVP_X87_ARITHMETIC_TRANSCENDENTAL
    (void)fp;
    return x87_sin(ivp_x87_transcendental_fp(), angle);
#else
    return x87_load(ivp_sind(x87_to_f64(fp, angle)));
#endif
}

static inline x87_t ivp_x87_arctangent(x87_fp_t fp, x87_t value)
{
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_ARITHMETIC
    return x87_atan2(fp, value, x87_load(1.0));
#elif IVP_X87_ARITHMETIC_TRANSCENDENTAL
    return x87_atan2(ivp_x87_transcendental_fp(), value, x87_load(1.0));
#else
    return x87_load(ivp_atand(x87_to_f64(fp, value)));
#endif
}

/* e^-value. */
static inline x87_t ivp_x87_damping_exponential(x87_fp_t fp, x87_t value)
{
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL
    (void)fp;
    return x87_exp(ivp_x87_transcendental_fp(), x87_neg(value));
#else
    return x87_load(ivp_expd(-x87_to_f64(fp, value)));
#endif
}

/* 1 / sqrt(square) by the reference's seed and Newton corrections: keep the
 * corrections in registers and narrow only the seed input. */
static inline x87_t ivp_x87_isqrt(x87_fp_t fp, x87_t square, int steps)
{
    const double stored_square = x87_to_f64(fp, square);
    uint64_t bits;
    memcpy(&bits, &stored_square, sizeof(bits));
    const uint32_t high = (uint32_t)(bits >> 32);
    const uint64_t seed = (uint64_t)(((0x7ff00000u - high) >> 1) + 0x1ff00000u) << 32;
    double initial;
    memcpy(&initial, &seed, sizeof(initial));

    const x87_t half = x87_load(0.5);
    const x87_t one = x87_load(1.0);
    const x87_t square_half = x87_mul(fp, square, half);
    x87_t inverse = x87_load(initial);
    x87_t correction = x87_sub(fp, half, x87_mul(fp, x87_mul(fp, square_half, inverse), inverse));
    inverse = x87_mul(fp, inverse, x87_add(fp, one, correction));
    const int corrections = 1 + (steps > 0) + (steps > 1) + (steps > 2);
    for (int i = 0; i < corrections; ++i)
    {
        correction = x87_sub(fp, half, x87_mul(fp, x87_mul(fp, inverse, inverse), square_half));
        inverse = x87_mul(fp, inverse, x87_add(fp, one, correction));
    }
    return inverse;
}

static inline x87_t ivp_x87_square(x87_fp_t fp, x87_t value)
{
    return x87_mul(fp, value, value);
}

/* x*x + y*y + z*z, summed from x. */
static inline x87_t ivp_x87_point_square(x87_fp_t fp, x87_vec3_t p)
{
    return x87_add(fp, x87_add(fp, ivp_x87_square(fp, p.k[0]), ivp_x87_square(fp, p.k[1])),
                   ivp_x87_square(fp, p.k[2]));
}

/* left . right, summed from z. */
static inline x87_t ivp_x87_point_dot(x87_fp_t fp, x87_vec3_t left, x87_vec3_t right)
{
    return x87_add(fp, x87_add(fp, x87_mul(fp, left.k[2], right.k[2]),
                               x87_mul(fp, left.k[1], right.k[1])),
                   x87_mul(fp, left.k[0], right.k[0]));
}

/* left x right in registers; with store_z the z component goes through a
 * float in memory, as the reference spills it. */
static inline void ivp_x87_cross_extended(x87_fp_t fp, x87_vec3_t left, x87_vec3_t right,
                                          bool store_z, x87_t cross[3])
{
    for (int axis = 0; axis < 3; ++axis)
    {
        const int y = (axis + 1) % 3, z = (axis + 2) % 3;
        cross[axis] = x87_sub(fp, x87_mul(fp, left.k[y], right.k[z]),
                              x87_mul(fp, right.k[y], left.k[z]));
    }
    if (store_z) cross[2] = x87_round_f32(fp, cross[2]);
}

static x87_t ivp_x87_rotation_difference(x87_fp_t fp, const ivp_quatr_t *a, const ivp_quatf_t *b)
{
    x87_t dot = x87_mul(fp, x87_load(a->x), x87_load(b->x));
    dot = x87_add(fp, dot, x87_mul(fp, x87_load(a->y), x87_load(b->y)));
    dot = x87_add(fp, dot, x87_mul(fp, x87_load(a->z), x87_load(b->z)));
    dot = x87_add(fp, dot, x87_mul(fp, x87_load(a->w), x87_load(b->w)));
    const x87_t sin2 = x87_sub(fp, x87_load(1.0), ivp_x87_square(fp, dot));
    return x87_add(fp, sin2, sin2);
}

ivp_real_t ivp_quat_estimate_qdiff(const ivp_quatr_t *a, const ivp_quatf_t *ref)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    ivp_real_t result;
    x87_store(fp, &result, ivp_x87_rotation_difference(fp, a, ref));
    return result;
}

bool ivp_x87_calm_reference_exceeded(const ivp_vec3r_t *position, const ivp_vec3f_t *reference,
                                      const ivp_quatr_t *rotation, const ivp_quatf_t *orientation,
                                      float radius, float translation_limit, float rotation_limit)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_vec3_t delta;
    for (int i = 0; i < 3; ++i)
        delta.k[i] = x87_sub(fp, x87_load(position->k[i]), x87_load(reference->k[i]));
    if (x87_compare(ivp_x87_point_square(fp, delta), ivp_x87_square(fp, x87_load(translation_limit))) == X87_GREATER)
        return true;

    const x87_t angle = ivp_x87_rotation_difference(fp, rotation, orientation);
    const x87_t r = x87_load(radius);
    const x87_t displacement = x87_mul(fp, x87_mul(fp, angle, r), r);
    return x87_compare(displacement, ivp_x87_square(fp, x87_load(rotation_limit))) == X87_GREATER;
}

void ivp_x87_gyroscopic_coefficients(const ivp_vec3f_t *inertia, const ivp_vec3f_t *inverse_inertia,
                                     double coefficients[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    for (int axis = 0; axis < 3; ++axis)
    {
        const int first = (axis + 1) % 3;
        const int second = (axis + 2) % 3;
        const x87_t difference = x87_sub(fp, x87_load(inertia->k[first]), x87_load(inertia->k[second]));
        const x87_t coefficient = x87_mul(fp, difference, x87_load(inverse_inertia->k[axis]));
#ifdef IVP_REAL_DOUBLE
        coefficients[axis] = x87_to_f64(fp, coefficient);
#else
        coefficients[axis] = (double)x87_to_f32(fp, coefficient);
#endif
    }
}

void ivp_x87_add_gyroscopic_velocity(ivp_vec3f_t *angular_velocity, const double coefficients[3],
                                     double step)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(step) &&
        x87_cert_input_safe_f32(angular_velocity->k[0]) &&
        x87_cert_input_safe_f32(angular_velocity->k[1]) &&
        x87_cert_input_safe_f32(angular_velocity->k[2]) &&
        x87_cert_input_safe(coefficients[0]) &&
        x87_cert_input_safe(coefficients[1]) &&
        x87_cert_input_safe(coefficients[2])) {
        const double v[3] = {
            (double)angular_velocity->k[0],
            (double)angular_velocity->k[1],
            (double)angular_velocity->k[2]
        };
        float out[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const int first = (axis + 1) % 3;
            const int second = (axis + 2) % 3;
            const double prod_v = v[first] * v[second]; /* float * float is exact in double */
            const x87_cert_dd_t accel = x87_cert_dd_mul_f64(prod_v, coefficients[axis]);
            float stored_accel;
            if (!x87_cert_dd_to_float(accel, &stored_accel)) { ok = false; break; }
            const x87_cert_dd_t updated = x87_cert_dd_add_f64(
                x87_cert_dd_mul_f64((double)stored_accel, step), v[axis]);
            if (axis == 2) {
                double upd_d;
                if (!x87_cert_dd_to_double(updated, &upd_d)) { ok = false; break; }
                out[2] = (float)upd_d;
            } else {
                if (!x87_cert_dd_to_float(updated, &out[axis])) { ok = false; break; }
            }
        }
        if (ok) {
            angular_velocity->k[0] = out[0];
            angular_velocity->k[1] = out[1];
            angular_velocity->k[2] = out[2];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t velocity[3] = {
        x87_load(angular_velocity->k[0]), x87_load(angular_velocity->k[1]), x87_load(angular_velocity->k[2])
    };
    const x87_t dt = x87_load(step);
    for (int axis = 0; axis < 3; ++axis)
    {
        const int first = (axis + 1) % 3;
        const int second = (axis + 2) % 3;
        const x87_t acceleration = x87_mul(fp, x87_mul(fp, velocity[first], velocity[second]),
                                           x87_load(coefficients[axis]));
        const float stored_acceleration = x87_to_f32(fp, acceleration);
        x87_t updated = x87_add(fp, x87_mul(fp, x87_load(stored_acceleration), dt), velocity[axis]);
        /* The last component spills to binary64 before the angular velocity is written. */
        if (axis == 2)
            updated = x87_round_f64(fp, updated);
        angular_velocity->k[axis] = x87_to_f32(fp, updated);
    }
}

void ivp_x87_damp_velocity(ivp_vec3f_t *linear, ivp_vec3f_t *angular,
                           const ivp_vec3f_t *angular_damping,
                           double linear_damping, double step)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(step) && x87_cert_input_safe(linear_damping) &&
        x87_cert_input_safe_f32(angular_damping->k[0]) &&
        x87_cert_input_safe_f32(angular_damping->k[1]) &&
        x87_cert_input_safe_f32(angular_damping->k[2]) &&
        x87_cert_input_safe_f32(angular->k[0]) &&
        x87_cert_input_safe_f32(angular->k[1]) &&
        x87_cert_input_safe_f32(angular->k[2]) &&
        x87_cert_input_safe_f32(linear->k[0]) &&
        x87_cert_input_safe_f32(linear->k[1]) &&
        x87_cert_input_safe_f32(linear->k[2])) {
        /* Certified-f64: outputs are binary32 (29 extra guard bits in double). */
        const double a0 = (double)angular_damping->k[0] * step;
        const double a1 = (double)angular_damping->k[1] * step;
        const double a2 = (double)angular_damping->k[2] * step;
        const double sq = (a2 * a2 + a1 * a1) + a0 * a0;
        const double dist = step * linear_damping;
        if (sq < 0.5 - 1.0e-12 && dist < 0.25 - 1.0e-12) {
            float a1_f, a2_f;
            if (x87_cert_to_float(a1, (2.0 * X87_CERT_U53_GUARD) * fabs(a1), &a1_f) &&
                x87_cert_to_float(a2, (2.0 * X87_CERT_U53_GUARD) * fabs(a2), &a2_f)) {
                const double ang_val[3] = {a0, (double)a1_f, (double)a2_f};
                const double lin_scale = 1.0 - dist;
                const double lin_scale_err = (3.0 * X87_CERT_U53_GUARD) * (1.0 + fabs(dist));
                float out_ang[3], out_lin[3];
                bool ok = true;
                for (int axis = 0; axis < 3; ++axis) {
                    const double scale = 1.0 - ang_val[axis];
                    const double s_err = (axis == 0 ? 3.0 : 2.0) * X87_CERT_U53_GUARD * (1.0 + fabs(ang_val[axis]));
                    float factor;
                    if (!x87_cert_to_float(scale, s_err, &factor)) { ok = false; break; }
                    out_ang[axis] = (float)((double)angular->k[axis] * (double)factor);
                    const double lv = (double)linear->k[axis];
                    const double lres = lv * lin_scale;
                    const double lerr = (lv == 0.0) ? 0.0
                        : fabs(lv) * lin_scale_err + (2.0 * X87_CERT_U53_GUARD) * fabs(lres);
                    if (!x87_cert_to_float(lres, lerr, &out_lin[axis])) { ok = false; break; }
                }
                if (ok) {
                    for (int axis = 0; axis < 3; ++axis) {
                        angular->k[axis] = out_ang[axis];
                        linear->k[axis] = out_lin[axis];
                    }
                    return;
                }
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t dt = x87_load(step);
    const x87_t one = x87_load(1.0);
    x87_t angle[3];
    for (int axis = 0; axis < 3; ++axis)
        angle[axis] = x87_mul(fp, x87_load(angular_damping->k[axis]), dt);
    const x87_t square = x87_add(fp, x87_add(fp, x87_mul(fp, angle[2], angle[2]),
        x87_mul(fp, angle[1], angle[1])), x87_mul(fp, angle[0], angle[0]));
    /* The squared angle uses the unrounded factors. The Y and Z factors
     * have float write-backs before they are used to damp angular velocity. */
    angle[1] = x87_round_f32(fp, angle[1]);
    angle[2] = x87_round_f32(fp, angle[2]);
    const x87_rel_t angle_relation = x87_compare(square, x87_load(0.5));
    const bool linear_angle = angle_relation == X87_LESS || angle_relation == X87_UNORDERED;
    const x87_t distance = x87_mul(fp, dt, x87_load(linear_damping));
    const x87_rel_t distance_relation = x87_compare(distance, x87_load(0.25));
    const bool linear_distance = distance_relation == X87_LESS ||
                                 distance_relation == X87_UNORDERED;
    const x87_t linear_scale = linear_distance ? x87_sub(fp, one, distance) :
        ivp_x87_damping_exponential(fp, distance);
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t scale = linear_angle ? x87_sub(fp, one, angle[axis]) :
            ivp_x87_damping_exponential(fp, angle[axis]);
        const x87_t factor = x87_round_f32(fp, scale);
        angular->k[axis] = x87_to_f32(fp, x87_mul(fp, x87_load(angular->k[axis]), factor));
        linear->k[axis] = x87_to_f32(fp, x87_mul(fp, x87_load(linear->k[axis]), linear_scale));
    }
}

double ivp_isqrt_double(double square, int resolution_steps)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, ivp_x87_isqrt(fp, x87_load(square), resolution_steps));
}


void ivp_x87_penetration_direction(const ivp_vec3r_t *first, const ivp_vec3r_t *second,
                                   double epsilon, ivp_vec3f_t *direction)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    for (int axis = 0; axis < 3; ++axis)
    {
        x87_t difference = x87_sub(fp, x87_load(second->k[axis]), x87_load(first->k[axis]));
        if (axis == 2)
            difference = x87_round_f64(fp, difference);
        direction->k[axis] = x87_to_f32(fp, difference);
    }
    ivp_x87_normalize3f(direction->k, 2, epsilon, NULL);
}

static x87_t ivp_x87_gravity_penetration_speed(x87_fp_t fp, const ivp_vec3r_t *gravity, double step)
{
    const x87_t acceleration = x87_sqrt(fp, ivp_x87_point_square(fp, x87_load3(gravity->k)));
    return x87_mul(fp, x87_add(fp, acceleration, acceleration), x87_load(step));
}

double ivp_x87_penetration_speed(const ivp_vec3r_t *gravity, double step)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, ivp_x87_gravity_penetration_speed(fp, gravity, step));
}

void ivp_x87_penetration_impulse(const ivp_vec3f_t *direction, float mass, double speed,
                                 ivp_vec3f_t *impulse)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t factor = x87_mul(fp, x87_load(mass), x87_load(speed));
    for (int axis = 0; axis < 3; ++axis)
        impulse->k[axis] = x87_to_f32(fp, x87_mul(fp, x87_load(direction->k[axis]), factor));
}

void ivp_x87_penetration_velocity(const ivp_vec3r_t *gravity, double step, ivp_vec3f_t *direction)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t speed = ivp_x87_gravity_penetration_speed(fp, gravity, step);
    for (int axis = 0; axis < 3; ++axis)
    {
        x87_t velocity = x87_mul(fp, x87_load(direction->k[axis]), speed);
        if (axis == 2)
            velocity = x87_round_f64(fp, velocity);
        direction->k[axis] = x87_to_f32(fp, velocity);
    }
}

/* Scales point to unit length with `steps` Newton corrections of the inverse
 * square root. False if the squared length is below epsilon or NaN.
 * Otherwise normalized holds the scaled components and length the extended
 * length; the caller stores the components first, then the length. */
static bool ivp_x87_normalize_point(x87_fp_t fp, x87_vec3_t point, int steps, double epsilon,
                                    x87_t normalized[3], x87_t *length)
{
    const x87_t square = ivp_x87_point_square(fp, point);
    const x87_rel_t relation = x87_compare(square, x87_load(epsilon));
    if (relation == X87_LESS || relation == X87_UNORDERED)
        return false;
    const x87_t factor = ivp_x87_isqrt(fp, square, steps);
    for (int i = 0; i < 3; ++i)
        normalized[i] = x87_mul(fp, point.k[i], factor);
    *length = x87_mul(fp, factor, square);
    return true;
}

double ivp_x87_collision_speed_bound(float first_linear, float second_linear,
                                     float first_surface, float second_surface)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(first_linear) && x87_cert_input_safe_f32(second_linear) &&
        x87_cert_input_safe_f32(first_surface) && x87_cert_input_safe_f32(second_surface)) {
        const x87_cert_dd_t s = x87_cert_dd_add(
            x87_cert_dd_add_f64(x87_cert_dd_exact((double)second_linear), (double)first_linear),
            x87_cert_dd_add_f64(x87_cert_dd_exact((double)first_surface), (double)second_surface));
        double res;
        if (x87_cert_dd_to_double(s, &res)) return res;
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t surface_speed = x87_add(fp, x87_load(first_surface), x87_load(second_surface));
    const x87_t linear_speed = x87_add(fp, x87_load(second_linear), x87_load(first_linear));
    return x87_to_f64(fp, x87_add(fp, linear_speed, surface_speed));
}

double ivp_x87_collision_time(double first, double last, double target,
                              double first_distance, double last_distance, bool adjust_midpoint)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t start = x87_load(first);
    const x87_t end = x87_load(last);
    const x87_t distance = x87_load(first_distance);
    const x87_t time_offset = x87_div(fp,
        x87_mul(fp, x87_sub(fp, end, start), x87_sub(fp, x87_load(target), distance)),
        x87_sub(fp, x87_load(last_distance), distance));
    double selected = x87_to_f64(fp, x87_add(fp, time_offset, start));
    if (adjust_midpoint) {
        const x87_t estimate = x87_load(selected);
        const x87_t offset = x87_add(fp, x87_sub(fp, start, estimate), x87_sub(fp, end, estimate));
        selected = x87_to_f64(fp, x87_add(fp, x87_mul(fp, offset, x87_load(0.375)), estimate));
    }
    return selected;
}


/* Compare each neighboring face's normalized slope before the gradient is
 * stored. The edge and normal squared lengths enter the reciprocal square
 * root as binary32 values. */
bool ivp_x87_better_edge_face_gradient(const ivp_vec3r_t *edge, const ivp_vec3r_t *face_normal,
                                       ivp_real_t minimum, ivp_real_t *gradient)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_load(edge->k[0]), y = x87_load(edge->k[1]), z = x87_load(edge->k[2]);
    const x87_t nx = x87_load(face_normal->k[0]);
    const x87_t ny = x87_load(face_normal->k[1]);
    const x87_t nz = x87_load(face_normal->k[2]);
    const x87_t delta = x87_add(fp, x87_add(fp, x87_mul(fp, y, ny), x87_mul(fp, z, nz)), x87_mul(fp, x, nx));
    if (x87_compare(delta, x87_load(0.0)) != X87_LESS)
        return false;

    const float normal_square = x87_to_f32(fp, x87_add(fp, x87_add(fp, x87_mul(fp, nx, nx), x87_mul(fp, nz, nz)),
                                                       x87_mul(fp, ny, ny)));
    const float edge_square = x87_to_f32(fp, x87_add(fp, x87_add(fp, x87_mul(fp, z, z), x87_mul(fp, y, y)),
                                                     x87_mul(fp, x, x)));
    const double inverse_normal = x87_to_f64(fp, ivp_x87_isqrt(fp, x87_load(normal_square), 2));
    const x87_t inverse_edge = ivp_x87_isqrt(fp, x87_load(edge_square), 2);
    const x87_t value = x87_mul(fp, x87_mul(fp, inverse_edge, x87_round_f64(fp, delta)),
                                x87_load(inverse_normal));
    if (x87_compare(value, x87_load(minimum)) != X87_LESS)
        return false;
    x87_store(fp, gradient, value);
    return true;
}

#ifdef IVP_REAL_DOUBLE
double ivp_x87_vertex_walk_projection(const ivp_vec3r_t *offset, const ivp_vec3f_t *vertex)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot3(
                (double)offset->k[0], (double)vertex->k[0],
                (double)offset->k[1], (double)vertex->k[1],
                (double)offset->k[2], (double)vertex->k[2],
                &sum)) {
            double res;
            if (x87_cert_dd_to_double(sum, &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_mul(fp, x87_load(offset->k[0]), x87_load(vertex->k[0]));
    const x87_t y = x87_mul(fp, x87_load(offset->k[1]), x87_load(vertex->k[1]));
    const x87_t z = x87_mul(fp, x87_load(offset->k[2]), x87_load(vertex->k[2]));
    return x87_to_f64(fp, x87_add(fp, x87_add(fp, x, y), z));
}

bool ivp_x87_better_vertex_walk_gradient(const ivp_vec3r_t *offset, const ivp_vec3f_t *vertex,
                                         const ivp_vec3f_t *neighbor, double projection,
                                         double best_gradient, double *gradient)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_mul(fp, x87_load(offset->k[0]), x87_load(neighbor->k[0]));
    const x87_t y = x87_mul(fp, x87_load(offset->k[1]), x87_load(neighbor->k[1]));
    const x87_t z = x87_mul(fp, x87_load(offset->k[2]), x87_load(neighbor->k[2]));
    const x87_t difference = x87_sub(fp, x87_add(fp, x87_add(fp, x, y), z), x87_load(projection));
    if (x87_compare(difference, x87_load(0.0)) != X87_GREATER)
        return false;

    const x87_t dx = x87_sub(fp, x87_load(neighbor->k[0]), x87_load(vertex->k[0]));
    const x87_t dy = x87_sub(fp, x87_load(neighbor->k[1]), x87_load(vertex->k[1]));
    const x87_t dz = x87_sub(fp, x87_load(neighbor->k[2]), x87_load(vertex->k[2]));
    const float edge_square = x87_to_f32(fp, x87_add(fp, x87_add(fp, x87_mul(fp, dx, dx), x87_mul(fp, dy, dy)),
                                                     x87_mul(fp, dz, dz)));
    const x87_t inverse_length = ivp_x87_isqrt(fp, x87_load(edge_square), 2);
    const x87_t scaled = x87_mul(fp, inverse_length, difference);
    /* The selected gradient is stored as a double. The candidate stays extended for the comparison. */
    if (x87_compare(scaled, x87_load(best_gradient)) != X87_GREATER)
        return false;
    *gradient = x87_to_f64(fp, scaled);
    return true;
}
#endif


float ivp_x87_hull_at(float base, float gradient, float dt)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t advance = x87_mul(fp, x87_load(gradient), x87_load(dt));
    return x87_to_f32(fp, x87_add(fp, x87_load(base), advance));
}

float ivp_x87_angular_hull_time(float hull, float center, float gradient, float center_gradient,
                                double elapsed)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t base = x87_sub(fp, x87_load(hull), x87_load(center));
    const x87_t rate = x87_sub(fp, x87_load(gradient), x87_load(center_gradient));
    return x87_to_f32(fp, x87_add(fp, base, x87_mul(fp, rate, x87_load(elapsed))));
}

static x87_t ivp_x87_determinant2(x87_fp_t fp, double a, double b, double c, double d)
{
    return x87_sub(fp, x87_mul(fp, x87_load(a), x87_load(d)), x87_mul(fp, x87_load(b), x87_load(c)));
}

static x87_t ivp_x87_hull_determinant_extended(x87_fp_t fp, double *const rows[], int dimension)
{
    const double *a = rows[0];
    const double *b = rows[1];
    if (dimension == 2)
        return ivp_x87_determinant2(fp, a[0], a[1], b[0], b[1]);

    const double *c = rows[2];
    const x87_t x = x87_mul(fp, x87_load(a[0]), ivp_x87_determinant2(fp, b[1], b[2], c[1], c[2]));
    const x87_t y = x87_mul(fp, x87_load(b[0]), ivp_x87_determinant2(fp, a[1], a[2], c[1], c[2]));
    const x87_t z = x87_mul(fp, x87_load(c[0]), ivp_x87_determinant2(fp, a[1], a[2], b[1], b[2]));
    return x87_add(fp, x87_sub(fp, x, y), z);
}

double ivp_x87_hull_determinant(double *const rows[], int dimension)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, ivp_x87_hull_determinant_extended(fp, rows, dimension));
}

int ivp_x87_hull_determinant_exceeds(double *const rows[], int dimension, double maximum)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t determinant = x87_abs(ivp_x87_hull_determinant_extended(fp, rows, dimension));
    return x87_compare(determinant, x87_load(maximum)) == X87_GREATER;
}

static x87_t ivp_x87_dot_xyz(x87_fp_t fp, const double point[3], const double normal[3])
{
    const x87_t x = x87_mul(fp, x87_load(point[0]), x87_load(normal[0]));
    const x87_t y = x87_mul(fp, x87_load(point[1]), x87_load(normal[1]));
    const x87_t z = x87_mul(fp, x87_load(point[2]), x87_load(normal[2]));
    return x87_add(fp, x87_add(fp, x, y), z);
}

bool ivp_x87_set_hull_plane_offset(double *const vertices[3], const double origin[3],
                                   const double normal[3], double tolerance, double *offset)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t plane_offset = x87_neg(ivp_x87_dot_xyz(fp, origin, normal));
    const x87_t maximum = x87_load(tolerance);
    *offset = x87_to_f64(fp, plane_offset);

    /* Keep the unrounded offset while checking that the three vertices lie on the plane. */
    for (int vertex = 2; vertex >= 0; --vertex)
    {
        if (vertices[vertex] == origin)
            continue;
        const x87_t projection = ivp_x87_dot_xyz(fp, vertices[vertex], normal);
        const x87_t distance = x87_abs(x87_add(fp, plane_offset, projection));
        if (x87_compare(distance, maximum) == X87_GREATER)
            return true;
    }
    return false;
}

void ivp_x87_hull_eliminate_row(double *row, const double *tail, double pivot, int count)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t factor = x87_div(fp, x87_load(row[0]), x87_load(pivot));
    for (int j = 0; j < count; ++j) {
        const x87_t product = x87_mul(fp, factor, x87_load(tail[j]));
        row[j + 1] = x87_to_f64(fp, x87_sub(fp, x87_load(row[j + 1]), product));
    }
}

double ivp_x87_hull_plane_gauss_offset(const double *point, const double *normal, int dimension)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    double offset = x87_to_f64(fp, x87_neg(x87_mul(fp, x87_load(point[0]), x87_load(normal[0]))));
    for (int i = 1; i < dimension; ++i)
    {
        const x87_t product = x87_mul(fp, x87_load(point[i]), x87_load(normal[i]));
        offset = x87_to_f64(fp, x87_sub(fp, x87_load(offset), product));
    }
    return offset;
}

double ivp_x87_hull_plane_distance(const double point[3], const double normal[3], double offset)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && x87_cert_input_safe(offset)) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot3(point[0], normal[0], point[1], normal[1], point[2], normal[2], &sum)) {
            double res;
            if (x87_cert_dd_to_double(x87_cert_dd_add_f64(sum, offset), &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_mul(fp, x87_load(point[0]), x87_load(normal[0]));
    const x87_t y = x87_mul(fp, x87_load(point[1]), x87_load(normal[1]));
    const x87_t z = x87_mul(fp, x87_load(point[2]), x87_load(normal[2]));
    return x87_to_f64(fp, x87_add(fp, x87_add(fp, x87_add(fp, z, y), x), x87_load(offset)));
}

int ivp_x87_normalize_hull_plane(double normal[3], unsigned orientation,
                                 double min_denominator, const double *minimum,
                                 unsigned *below_minimum, double *length)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_load(normal[0]);
    const x87_t y = x87_load(normal[1]);
    const x87_t z = x87_load(normal[2]);
    const x87_t magnitude = x87_sqrt(fp,
        x87_add(fp, x87_add(fp, x87_mul(fp, z, z), x87_mul(fp, y, y)), x87_mul(fp, x, x)));
    if (x87_compare(magnitude, x87_load(min_denominator)) != X87_GREATER)
        return 0;

    if (minimum && below_minimum)
    {
        const x87_rel_t relation = x87_compare(magnitude, x87_load(*minimum));
        *below_minimum = relation == X87_LESS || relation == X87_UNORDERED;
    }
    *length = x87_to_f64(fp, magnitude);
    const x87_t divisor = orientation ? magnitude : x87_neg(magnitude);
    for (int axis = 0; axis < 3; ++axis)
        normal[axis] = x87_to_f64(fp, x87_div(fp, x87_load(normal[axis]), divisor));
    return 1;
}


double ivp_x87_length_squared3f(const float point[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        x87_cert_dd_t sq;
        if (x87_cert_dd_dot3_f32(point[0], point[0], point[1], point[1], point[2], point[2], &sq)) {
            double res;
            if (x87_cert_dd_to_double(sq, &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, ivp_x87_point_square(fp, x87_load3(point)));
}

float ivp_x87_minimum_rotational_inertia(const ivp_vec3f_t *inertia, float factor)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t length = x87_sqrt(fp, ivp_x87_point_square(fp, x87_load3(inertia->k)));
    return x87_to_f32(fp, x87_mul(fp, length, x87_load(factor)));
}

double ivp_x87_length3f(const float point[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        x87_cert_dd_t sq, len;
        if (x87_cert_dd_dot3_f32(point[0], point[0], point[1], point[1], point[2], point[2], &sq) &&
            x87_cert_dd_sqrt(sq, &len)) {
            double res;
            if (x87_cert_dd_to_double(len, &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, x87_sqrt(fp, ivp_x87_point_square(fp, x87_load3(point))));
}

double ivp_x87_length3d(const double point[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        x87_cert_dd_t sq, len;
        if (x87_cert_dd_dot3(point[0], point[0], point[1], point[1], point[2], point[2], &sq) &&
            x87_cert_dd_sqrt(sq, &len)) {
            double res;
            if (x87_cert_dd_to_double(len, &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, x87_sqrt(fp, ivp_x87_point_square(fp, x87_load3(point))));
}

bool ivp_x87_normalize3f(float point[3], int steps, double epsilon, double *length)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t normalized[3], extended_length;
    if (!ivp_x87_normalize_point(fp, x87_load3(point), steps, epsilon, normalized, &extended_length))
        return false;
    for (int i = 0; i < 3; ++i)
        x87_store(fp, &point[i], normalized[i]);
    if (length)
        *length = x87_to_f64(fp, extended_length);
    return true;
}

bool ivp_x87_normalize3d(double point[3], int steps, double epsilon, double *length)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t normalized[3], extended_length;
    if (!ivp_x87_normalize_point(fp, x87_load3(point), steps, epsilon, normalized, &extended_length))
        return false;
    for (int i = 0; i < 3; ++i)
        x87_store(fp, &point[i], normalized[i]);
    if (length)
        *length = x87_to_f64(fp, extended_length);
    return true;
}


#ifdef IVP_REAL_DOUBLE
void ivp_x87_quat_interpolate(ivp_quatr_t *out, const ivp_quatr_t *from,
                              const ivp_quatr_t *to, ivp_real_t time)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t a[4] = {x87_load(from->x), x87_load(from->y), x87_load(from->z), x87_load(from->w)};
    const x87_t b[4] = {x87_load(to->x), x87_load(to->y), x87_load(to->z), x87_load(to->w)};
    const x87_t one = x87_load(1.0);
    const x87_t step = x87_load(time);
    x87_t cosine = x87_add(fp, x87_add(fp, x87_add(fp, x87_mul(fp, a[2], b[2]), x87_mul(fp, a[1], b[1])),
                                       x87_mul(fp, b[3], a[3])), x87_mul(fp, a[0], b[0]));
    const bool same_hemisphere = x87_compare(cosine, x87_load(0.0)) == X87_GREATER;
    const x87_t sign = x87_load(same_hemisphere ? 1.0 : -1.0);
    if (!same_hemisphere)
        cosine = x87_neg(cosine);
    const x87_rel_t relation = x87_compare(cosine, x87_load(1.0 - (double)0.001f));
    ivp_real_t result[4];
    if (relation == X87_LESS || relation == X87_UNORDERED) {
        const double stored_cosine = x87_to_f64(fp, cosine);
        const x87_t cos_angle = x87_load(stored_cosine);
        const x87_t angle = x87_load(ivp_acosd(stored_cosine));
        const x87_t inverse_sine = x87_div(fp, one,
            x87_sqrt(fp, x87_sub(fp, one, x87_mul(fp, cos_angle, cos_angle))));
        const x87_t first = x87_mul(fp, inverse_sine, ivp_x87_sine(fp, x87_mul(fp, x87_sub(fp, one, step), angle)));
        const x87_t second = x87_mul(fp, x87_mul(fp, ivp_x87_sine(fp, x87_mul(fp, angle, step)), sign),
                                     x87_round_f64(fp, inverse_sine));
        for (int component = 0; component < 4; ++component)
            x87_store(fp, &result[component],
                      x87_add(fp, x87_mul(fp, first, a[component]), x87_mul(fp, second, b[component])));
    } else {
        x87_t interpolated[4];
        for (int component = 0; component < 4; ++component) {
            const x87_t difference = x87_sub(fp, x87_mul(fp, sign, b[component]), a[component]);
            interpolated[component] = x87_add(fp, x87_mul(fp, difference, step), a[component]);
            x87_store(fp, &result[component], interpolated[component]);
        }
        const x87_t half = x87_load(0.5);
        const x87_t w = interpolated[3];
        const x87_t square_half = x87_mul(fp, x87_add(fp, ivp_x87_point_square(fp, x87_load3(result)),
                                                      x87_mul(fp, w, w)), half);
        x87_t factor = x87_sub(fp, x87_load(1.5), square_half);
        for (int i = 0; i < 2; ++i)
            factor = x87_add(fp, factor, x87_sub(fp, half, x87_mul(fp, x87_mul(fp, factor, factor), square_half)));
        for (int component = 0; component < 4; ++component)
            x87_store(fp, &result[component], x87_mul(fp, factor, x87_load(result[component])));
    }
    *out = (ivp_quatr_t){result[0], result[1], result[2], result[3]};
}
#endif

#if IVP_X87_CERT_FAST
/* Stores the four certified quaternion components to out if all four
 * certify; out is unchanged otherwise. */
static inline bool ivp_x87_cert_store_quat(ivp_real_t out[4], x87_cert_dd_t cx, x87_cert_dd_t cy,
                                           x87_cert_dd_t cz, x87_cert_dd_t cw)
{
#ifdef IVP_REAL_DOUBLE
    double r[4];
    if (x87_cert_dd_to_double(cx, &r[0]) && x87_cert_dd_to_double(cy, &r[1]) &&
        x87_cert_dd_to_double(cz, &r[2]) && x87_cert_dd_to_double(cw, &r[3])) {
        out[0] = r[0]; out[1] = r[1]; out[2] = r[2]; out[3] = r[3];
        return true;
    }
#else
    float r[4];
    if (x87_cert_dd_to_float(cx, &r[0]) && x87_cert_dd_to_float(cy, &r[1]) &&
        x87_cert_dd_to_float(cz, &r[2]) && x87_cert_dd_to_float(cw, &r[3])) {
        out[0] = r[0]; out[1] = r[1]; out[2] = r[2]; out[3] = r[3];
        return true;
    }
#endif
    return false;
}
#endif

void ivp_x87_quat_invert_mult(ivp_real_t out[4], const ivp_real_t left[4],
                              const ivp_real_t right[4])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        const double ax = -(double)left[0], ay = -(double)left[1];
        const double az = -(double)left[2], aw = (double)left[3];
        const double bx = (double)right[0], by = (double)right[1];
        const double bz = (double)right[2], bw = (double)right[3];
        x87_cert_dd_t cx, cy, cz, cw;
        if (x87_cert_dd_dot4(ay, bz, aw, bx, ax, bw, -az, by, &cx) &&
            x87_cert_dd_dot4(az, bx, ay, bw, aw, by, -ax, bz, &cy) &&
            x87_cert_dd_dot4(aw, bz, az, bw, ax, by, -ay, bx, &cz) &&
            x87_cert_dd_dot4(aw, bw, -ax, bx, -ay, by, -az, bz, &cw) &&
            ivp_x87_cert_store_quat(out, cx, cy, cz, cw))
            return;
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t ax = x87_load(-left[0]), ay = x87_load(-left[1]);
    const x87_t az = x87_load(-left[2]), aw = x87_load(left[3]);
    const x87_t bx = x87_load(right[0]), by = x87_load(right[1]);
    const x87_t bz = x87_load(right[2]), bw = x87_load(right[3]);
    const x87_t x = x87_sub(fp, x87_add(fp, x87_add(fp,
        x87_mul(fp, ay, bz), x87_mul(fp, aw, bx)), x87_mul(fp, ax, bw)), x87_mul(fp, az, by));
    const x87_t y = x87_sub(fp, x87_add(fp, x87_add(fp,
        x87_mul(fp, az, bx), x87_mul(fp, ay, bw)), x87_mul(fp, aw, by)), x87_mul(fp, ax, bz));
    const x87_t z = x87_sub(fp, x87_add(fp, x87_add(fp,
        x87_mul(fp, aw, bz), x87_mul(fp, az, bw)), x87_mul(fp, ax, by)), x87_mul(fp, ay, bx));
    const x87_t w = x87_sub(fp, x87_sub(fp, x87_sub(fp,
        x87_mul(fp, aw, bw), x87_mul(fp, ax, bx)), x87_mul(fp, ay, by)), x87_mul(fp, az, bz));
    x87_store(fp, &out[0], x);
    x87_store(fp, &out[1], y);
    x87_store(fp, &out[2], z);
    x87_store(fp, &out[3], w);
}

void ivp_x87_quat_mult(ivp_real_t out[4], const ivp_real_t left[4],
                       const ivp_real_t right[4])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        const double ax = (double)left[0], ay = (double)left[1];
        const double az = (double)left[2], aw = (double)left[3];
        const double bx = (double)right[0], by = (double)right[1];
        const double bz = (double)right[2], bw = (double)right[3];
        x87_cert_dd_t cx, cy, cz, cw;
        if (x87_cert_dd_dot4(ax, bw, bz, ay, aw, bx, -az, by, &cx) &&
            x87_cert_dd_dot4(aw, by, bw, ay, az, bx, -bz, ax, &cy) &&
            x87_cert_dd_dot4(aw, bz, ax, by, az, bw, -bx, ay, &cz) &&
            x87_cert_dd_dot4(aw, bw, -ax, bx, -ay, by, -az, bz, &cw) &&
            ivp_x87_cert_store_quat(out, cx, cy, cz, cw))
            return;
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t ax = x87_load(left[0]), ay = x87_load(left[1]);
    const x87_t az = x87_load(left[2]), aw = x87_load(left[3]);
    const x87_t bx = x87_load(right[0]), by = x87_load(right[1]);
    const x87_t bz = x87_load(right[2]), bw = x87_load(right[3]);

    const x87_t x = x87_sub(fp, x87_add(fp, x87_add(fp, x87_mul(fp, ax, bw),
        x87_mul(fp, bz, ay)), x87_mul(fp, aw, bx)), x87_mul(fp, az, by));
    const x87_t y = x87_sub(fp, x87_add(fp, x87_add(fp, x87_mul(fp, aw, by),
        x87_mul(fp, bw, ay)), x87_mul(fp, az, bx)), x87_mul(fp, bz, ax));
    const x87_t z = x87_sub(fp, x87_add(fp, x87_add(fp, x87_mul(fp, aw, bz),
        x87_mul(fp, ax, by)), x87_mul(fp, az, bw)), x87_mul(fp, bx, ay));
    const x87_t w = x87_sub(fp, x87_sub(fp, x87_sub(fp, x87_mul(fp, aw, bw),
        x87_mul(fp, ax, bx)), x87_mul(fp, ay, by)), x87_mul(fp, az, bz));

    x87_store(fp, &out[0], x);
    x87_store(fp, &out[1], y);
    x87_store(fp, &out[2], z);
    x87_store(fp, &out[3], w);
}


void ivp_x87_add_scaled3f(const ivp_vec3f_t *base, const ivp_vec3f_t *delta, double factor,
                           ivp_vec3f_t *out)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t scale = x87_load(factor);
    for (int i = 0; i < 3; ++i) {
        const x87_t product = x87_mul(fp, x87_load(delta->k[i]), scale);
        out->k[i] = x87_to_f32(fp, x87_add(fp, x87_load(base->k[i]), product));
    }
}

void ivp_x87_cross3f(const ivp_vec3f_t *left, const ivp_vec3f_t *right, ivp_vec3f_t *cross)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(left->k[0]) && x87_cert_input_safe_f32(left->k[1]) && x87_cert_input_safe_f32(left->k[2]) &&
        x87_cert_input_safe_f32(right->k[0]) && x87_cert_input_safe_f32(right->k[1]) && x87_cert_input_safe_f32(right->k[2])) {
        /* float * float is exact in double (48 <= 53 bits) and exact in x87. */
        float res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const int y = (axis + 1) % 3, z = (axis + 2) % 3;
            const double p0 = (double)left->k[y] * (double)right->k[z];
            const double p1 = (double)right->k[y] * (double)left->k[z];
            const double d = p0 - p1;
            if (d == 0.0) {
                res[axis] = (float)d;
            } else if (!x87_cert_to_float(d, (X87_CERT_U53_GUARD + X87_CERT_U64_GUARD) * fabs(d), &res[axis])) {
                ok = false;
                break;
            }
        }
        if (ok) {
            cross->k[0] = res[0];
            cross->k[1] = res[1];
            cross->k[2] = res[2];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t components[3];
    ivp_x87_cross_extended(fp, x87_load3(left->k), x87_load3(right->k), true, components);
    for (int axis = 0; axis < 3; ++axis)
        cross->k[axis] = x87_to_f32(fp, components[axis]);
}

void ivp_x87_accumulate_world_impulse(const ivp_transform_r_t *transform, const ivp_vec3r_t *point,
                                      const ivp_vec3f_t *impulse, float inverse_mass,
                                      const ivp_vec3f_t *inverse_inertia,
                                      ivp_vec3f_t *linear, ivp_vec3f_t *angular)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    ivp_vec3f_t offset;
    for (int axis = 0; axis < 3; ++axis)
        offset.k[axis] = x87_to_f32(fp, x87_sub(fp, x87_load(point->k[axis]), x87_load(transform->pos.k[axis])));

    x87_t cross[3];
    ivp_x87_cross_extended(fp, x87_load3(offset.k), x87_load3(impulse->k), false, cross);
    for (int axis = 0; axis < 3; ++axis)
        cross[axis] = x87_round_f32(fp, cross[axis]);

    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t x = x87_mul(fp, x87_load(transform->rot.rows[0].k[axis]), cross[0]);
        const x87_t y = x87_mul(fp, x87_load(transform->rot.rows[1].k[axis]), cross[1]);
        const x87_t z = x87_mul(fp, x87_load(transform->rot.rows[2].k[axis]), cross[2]);
        x87_t projected = x87_add(fp, x87_add(fp, z, y), x);
        /* The last torque component stays wide through the inertia product and accumulation. */
        projected = axis == 2 ? x87_round_f64(fp, projected) : x87_round_f32(fp, projected);
        x87_t rotation = x87_mul(fp, projected, x87_load(inverse_inertia->k[axis]));
        if (axis != 2)
            rotation = x87_round_f32(fp, rotation);
        angular->k[axis] = x87_to_f32(fp, x87_add(fp, x87_load(angular->k[axis]), rotation));

        x87_t speed = x87_add(fp, x87_load(linear->k[axis]),
                              x87_mul(fp, x87_load(impulse->k[axis]), x87_load(inverse_mass)));
        if (axis != 0)
            speed = x87_round_f64(fp, speed);
        linear->k[axis] = x87_to_f32(fp, speed);
    }
}

double ivp_x87_spring_impulse(const ivp_vec3f_t *direction, const ivp_vec3f_t *relative_speed,
                              float length, float rest_length, float stiffness, float axial_damping,
                              float lateral_damping, double step, double maximum_force, ivp_vec3f_t *impulse)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t stretch = x87_sub(fp, x87_load(length), x87_load(rest_length));
    const double elastic = x87_to_f64(fp, x87_mul(fp, stretch, x87_load(stiffness)));
    const x87_t speed_x = x87_mul(fp, x87_load(direction->k[0]), x87_load(relative_speed->k[0]));
    const x87_t speed_y = x87_mul(fp, x87_load(direction->k[1]), x87_load(relative_speed->k[1]));
    const x87_t speed_z = x87_mul(fp, x87_load(direction->k[2]), x87_load(relative_speed->k[2]));
    const x87_t axial_speed = x87_add(fp, x87_add(fp, speed_z, speed_y), speed_x);
    x87_t force = x87_sub(fp, x87_load(elastic), x87_mul(fp, axial_speed, x87_load(axial_damping)));
    if (maximum_force > 0.0)
    {
        const x87_t limit = x87_load(maximum_force);
        const x87_t lower_limit = x87_neg(limit);
        if (x87_compare(force, limit) == X87_GREATER)
            force = limit;
        else if (x87_compare(force, lower_limit) == X87_LESS)
            force = lower_limit;
    }
    const x87_t axial = x87_mul(fp, force, x87_load(step));
    const x87_t lateral = x87_neg(x87_mul(fp, x87_load(lateral_damping), x87_load(step)));
    for (int axis = 0; axis < 3; ++axis)
    {
        x87_t component = x87_mul(fp, x87_load(direction->k[axis]), axial);
        /* The Z component stays wide until the lateral damping term is added. */
        if (axis != 2)
            component = x87_round_f32(fp, component);
        component = x87_add(fp, x87_mul(fp, x87_load(relative_speed->k[axis]), lateral), component);
        if (axis != 0)
            component = x87_round_f64(fp, component);
        impulse->k[axis] = x87_to_f32(fp, component);
    }
    return x87_to_f64(fp, force);
}

double ivp_x87_intersect_ray_edge(const double origin[3], const double direction[3], const double start[3],
                                  const double end[3], int axis, double point[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const int first = (axis + 1) % 3;
    const int second = (axis + 2) % 3;
    const x87_t edge_first = x87_sub(fp, x87_load(start[first]), x87_load(end[first]));
    const x87_t edge_second = x87_sub(fp, x87_load(start[second]), x87_load(end[second]));
    const x87_t offset_first = x87_sub(fp, x87_load(start[first]), x87_load(origin[first]));
    const x87_t offset_second = x87_sub(fp, x87_load(start[second]), x87_load(origin[second]));
    const x87_t numerator = x87_sub(fp, x87_mul(fp, offset_first, edge_second),
                                    x87_mul(fp, offset_second, edge_first));
    const x87_t denominator = x87_sub(fp, x87_mul(fp, x87_load(direction[first]), edge_second),
                                      x87_mul(fp, x87_load(direction[second]), edge_first));
    /* Write the coordinates before narrowing the ray parameter. */
    const x87_t distance = x87_div(fp, numerator, denominator);
    for (int component = 0; component < 3; ++component)
    {
        point[component] = x87_to_f64(fp, x87_add(fp, x87_load(origin[component]),
            x87_mul(fp, distance, x87_load(direction[component]))));
    }
    return x87_to_f64(fp, distance);
}

float ivp_x87_reduced_inverse_mass(double first, double second, double epsilon)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t a = x87_load(first);
    const x87_t b = x87_load(second);
    const x87_t sum = x87_add(fp, a, b);
    if (x87_compare(sum, x87_load(epsilon)) != X87_GREATER)
        return 0.0f;
    const x87_t mass = x87_div(fp, x87_mul(fp, a, b), sum);
    IVP_ASSERT(x87_compare(mass, x87_load((double)1e30f)) == X87_LESS);
    if (x87_compare(mass, x87_load(epsilon)) != X87_GREATER)
        return 0.0f;

    /* The cached inverse mass is written directly to binary32. */
    return x87_to_f32(fp, x87_div(fp, x87_load(1.0), mass));
}

double ivp_x87_contact_gap_velocity(float friction_distance, float gap, double closing_speed,
                                    double descending_speedup)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(friction_distance) && x87_cert_input_safe_f32(gap) &&
        x87_cert_input_safe(closing_speed) && x87_cert_input_safe(descending_speedup)) {
        const x87_cert_dd_t offset = x87_cert_dd_sub_f64(x87_cert_dd_exact((double)friction_distance), (double)gap);
        const double speedup = friction_distance < gap ? descending_speedup : 1.0;
        const x87_cert_dd_t correction = x87_cert_dd_mul_by_f64(offset, speedup);
        const x87_cert_dd_t total = x87_cert_dd_add_f64(correction, closing_speed);
        double res;
        if (x87_cert_dd_to_double(total, &res)) return res;
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t offset = x87_sub(fp, x87_load(friction_distance), x87_load(gap));
    const double speedup = friction_distance < gap ? descending_speedup : 1.0;
    const x87_t correction = x87_mul(fp, offset, x87_load(speedup));
    return x87_to_f64(fp, x87_add(fp, correction, x87_load(closing_speed)));
}

float ivp_x87_accumulate_contact_gap_energy(float energy, float pressure, float previous_gap,
                                            float current_gap)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(energy) && x87_cert_input_safe_f32(pressure) &&
        x87_cert_input_safe_f32(previous_gap) && x87_cert_input_safe_f32(current_gap)) {
        const x87_cert_dd_t diff = x87_cert_dd_sub_f64(x87_cert_dd_exact((double)previous_gap), (double)current_gap);
        const x87_cert_dd_t work = x87_cert_dd_mul_by_f64(diff, (double)pressure);
        const x87_cert_dd_t total = x87_cert_dd_add_f64(work, (double)energy);
        float res;
        if (x87_cert_dd_to_float(total, &res)) return res;
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t gap_change = x87_sub(fp, x87_load(previous_gap), x87_load(current_gap));
    const x87_t work = x87_mul(fp, x87_load(pressure), gap_change);
    return x87_to_f32(fp, x87_add(fp, x87_load(energy), work));
}

static x87_t ivp_x87_energy_potential(x87_fp_t fp, double relative_speed,
                                      const double inertia[2], const double inverse[2])
{
    const x87_t speed = x87_load(relative_speed);
    const x87_t first_inverse = x87_load(inverse[0]);
    const x87_t second_inverse = x87_load(inverse[1]);
    const x87_t impulse = x87_div(fp, speed, x87_add(fp, first_inverse, second_inverse));
    const x87_t second_speed = x87_sub(fp, speed, x87_mul(fp, impulse, second_inverse));
    /* The second body's energy is written to binary64 before the subtraction. */
    const x87_t second_inertia = x87_load(inertia[1]);
    const double second_energy = x87_to_f64(fp, x87_mul(fp, x87_mul(fp, second_speed, second_speed), second_inertia));
    const x87_t first_speed = x87_mul(fp, impulse, first_inverse);
    const x87_t first_energy = x87_mul(fp, x87_mul(fp, first_speed, first_speed), x87_load(inertia[0]));
    const x87_t initial_energy = x87_mul(fp, x87_mul(fp, speed, speed), second_inertia);
    return x87_mul(fp, x87_sub(fp, x87_sub(fp, initial_energy, first_energy), x87_load(second_energy)),
                   x87_load(0.5));
}

double ivp_x87_contact_decay(double step)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t logarithm = x87_fyl2x(fp, x87_load(0.9f), x87_ln2(fp));
    return x87_to_f64(fp, x87_exp(fp, x87_mul(fp, logarithm, x87_load(step))));
}

double ivp_x87_decay_contact_energy(float *energy, double damp)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t value = x87_mul(fp, x87_load(damp), x87_load(*energy));
    *energy = x87_to_f32(fp, value);
    return x87_to_f64(fp, value);
}

double ivp_x87_mutual_energy(double angular_speed, const double inertia[2], const double inverse_inertia[2],
                             double linear_speed, const double mass[2], const double inverse_mass[2],
                             double *rotational_energy, double *translational_energy)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    *rotational_energy = x87_to_f64(fp, ivp_x87_energy_potential(fp, angular_speed, inertia, inverse_inertia));
    const x87_t translation = ivp_x87_energy_potential(fp, linear_speed, mass, inverse_mass);
    *translational_energy = x87_to_f64(fp, translation);
    /* The translational energy is still extended when added to the stored rotational energy. */
    return x87_to_f64(fp, x87_add(fp, translation, x87_load(*rotational_energy)));
}

double ivp_x87_mutual_energy_impulse(double relative_speed, double first_inverse,
                                     double second_inverse, double energy)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t inverse_sum = x87_add(fp, x87_load(first_inverse), x87_load(second_inverse));
    const x87_t speed = x87_load(relative_speed);
    const x87_t removed = x87_load(energy);
    const x87_t discriminant = x87_sub(fp, x87_mul(fp, speed, speed),
        x87_mul(fp, x87_add(fp, removed, removed), inverse_sum));
    const x87_t root = x87_sqrt(fp, x87_abs(discriminant));
    return x87_to_f64(fp, x87_mul(fp, x87_sub(fp, speed, root), x87_div(fp, x87_load(1.0), inverse_sum)));
}

void ivp_x87_apply_single_contact_impulse(const ivp_vec3f_t *normal, const ivp_vec3f_t *jacobian,
    float inverse_mass, const ivp_vec3f_t *inverse_inertia, double impulse, bool first_body,
    ivp_vec3r_t *linear_speed, ivp_vec3f_t *angular_speed)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(inverse_mass) && x87_cert_input_safe(impulse) &&
        x87_cert_input_safe_f32(normal->k[0]) && x87_cert_input_safe_f32(normal->k[1]) && x87_cert_input_safe_f32(normal->k[2]) &&
        x87_cert_input_safe_f32(jacobian->k[0]) && x87_cert_input_safe_f32(jacobian->k[1]) && x87_cert_input_safe_f32(jacobian->k[2]) &&
        x87_cert_input_safe_f32(inverse_inertia->k[0]) && x87_cert_input_safe_f32(inverse_inertia->k[1]) &&
        x87_cert_input_safe_f32(inverse_inertia->k[2]) &&
        x87_cert_input_safe_f32(angular_speed->k[0]) && x87_cert_input_safe_f32(angular_speed->k[1]) &&
        x87_cert_input_safe_f32(angular_speed->k[2]) &&
        x87_cert_input_safe((double)linear_speed->k[0]) &&
        x87_cert_input_safe((double)linear_speed->k[1]) &&
        x87_cert_input_safe((double)linear_speed->k[2])) {
        const double ang_imp = first_body ? -impulse : impulse;
        x87_cert_dd_t lin_imp = x87_cert_dd_mul_f64(ang_imp, (double)inverse_mass);
        bool ok = true;
        if (first_body) {
            double lin_d;
            if (x87_cert_dd_to_double(lin_imp, &lin_d)) {
                lin_imp = x87_cert_dd_exact(lin_d);
            } else {
                ok = false;
            }
        }
        if (ok && x87_cert_input_safe(lin_imp.hi)) {
            float out_ang[3], out_lin[3];
            for (int axis = 0; axis < 3; ++axis) {
                const float lever = (float)((double)jacobian->k[axis] * (double)inverse_inertia->k[axis]);
                const x87_cert_dd_t rot = x87_cert_dd_add_f64(
                    x87_cert_dd_mul_f64((double)lever, ang_imp),
                    (double)angular_speed->k[axis]);
                const x87_cert_dd_t trans = x87_cert_dd_add_f64(
                    x87_cert_dd_mul_by_f64(lin_imp, (double)normal->k[axis]),
                    (double)linear_speed->k[axis]);
                if (axis == 2) {
                    double rot_d;
                    if (!x87_cert_dd_to_double(rot, &rot_d)) { ok = false; break; }
                    out_ang[2] = (float)rot_d;
                } else {
                    if (!x87_cert_dd_to_float(rot, &out_ang[axis])) { ok = false; break; }
                }
                if (axis == 2 || (!first_body && axis == 1)) {
                    double trans_d;
                    if (!x87_cert_dd_to_double(trans, &trans_d)) { ok = false; break; }
                    out_lin[axis] = (float)trans_d;
                } else {
                    if (!x87_cert_dd_to_float(trans, &out_lin[axis])) { ok = false; break; }
                }
            }
            if (ok) {
                for (int axis = 0; axis < 3; ++axis) {
                    angular_speed->k[axis] = out_ang[axis];
                    linear_speed->k[axis] = (ivp_real_t)out_lin[axis];
                }
                return;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t angular_impulse = x87_load(first_body ? -impulse : impulse);
    x87_t linear_impulse = x87_mul(fp, angular_impulse, x87_load(inverse_mass));

    /* The first body passes its linear impulse to the vector method as a double. */
    if (first_body)
        linear_impulse = x87_round_f64(fp, linear_impulse);

    for (int axis = 0; axis < 3; ++axis)
    {
        const float lever = x87_to_f32(fp, x87_mul(fp, x87_load(jacobian->k[axis]),
                                                   x87_load(inverse_inertia->k[axis])));
        x87_t rotation = x87_add(fp, x87_load(angular_speed->k[axis]), x87_mul(fp, x87_load(lever), angular_impulse));
        x87_t translation = x87_add(fp, x87_load(linear_speed->k[axis]),
                                    x87_mul(fp, x87_load(normal->k[axis]), linear_impulse));

        /* The vector method spills Z. The inlined second body's linear update spills Y and Z. */
        if (axis == 2)
            rotation = x87_round_f64(fp, rotation);
        if (axis == 2 || (!first_body && axis == 1))
            translation = x87_round_f64(fp, translation);
        angular_speed->k[axis] = x87_to_f32(fp, rotation);
        linear_speed->k[axis] = (ivp_real_t)x87_to_f32(fp, translation);
    }
}

void ivp_x87_accumulate_friction_normal_impulse(const ivp_vec3f_t *normal,
    const ivp_vec3f_t *angular_jacobian, float inverse_mass, const ivp_vec3f_t *inverse_inertia,
    double impulse, bool keep_first_inertia_extended, ivp_vec3r_t *linear, ivp_vec3r_t *angular)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(inverse_mass) && x87_cert_input_safe(impulse) &&
        x87_cert_input_safe_f32(normal->k[0]) && x87_cert_input_safe_f32(normal->k[1]) && x87_cert_input_safe_f32(normal->k[2]) &&
        x87_cert_input_safe_f32(angular_jacobian->k[0]) && x87_cert_input_safe_f32(angular_jacobian->k[1]) &&
        x87_cert_input_safe_f32(angular_jacobian->k[2]) &&
        x87_cert_input_safe_f32(inverse_inertia->k[0]) && x87_cert_input_safe_f32(inverse_inertia->k[1]) &&
        x87_cert_input_safe_f32(inverse_inertia->k[2]) &&
        x87_cert_input_safe((double)linear->k[0]) &&
        x87_cert_input_safe((double)linear->k[1]) &&
        x87_cert_input_safe((double)linear->k[2]) &&
        x87_cert_input_safe((double)angular->k[0]) &&
        x87_cert_input_safe((double)angular->k[1]) &&
        x87_cert_input_safe((double)angular->k[2])) {
        const x87_cert_dd_t lin_imp = x87_cert_dd_mul_f64(impulse, (double)inverse_mass);
        if (x87_cert_input_safe(lin_imp.hi)) {
            float out_ang[3], out_lin[3];
            bool ok = true;
            for (int axis = 0; axis < 3; ++axis) {
                double lever = (double)angular_jacobian->k[axis] *
                               (double)inverse_inertia->k[axis]; /* exact in double */
                if (axis != 0 || !keep_first_inertia_extended) {
                    lever = (double)(float)lever;
                }
                const x87_cert_dd_t rot = x87_cert_dd_add_f64(
                    x87_cert_dd_mul_f64(lever, impulse),
                    (double)angular->k[axis]);
                const x87_cert_dd_t trans = x87_cert_dd_add_f64(
                    x87_cert_dd_mul_by_f64(lin_imp, (double)normal->k[axis]),
                    (double)linear->k[axis]);
                if (!x87_cert_dd_to_float(rot, &out_ang[axis]) ||
                    !x87_cert_dd_to_float(trans, &out_lin[axis])) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                for (int axis = 0; axis < 3; ++axis) {
                    angular->k[axis] = (ivp_real_t)out_ang[axis];
                    linear->k[axis] = (ivp_real_t)out_lin[axis];
                }
                return;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t normal_impulse = x87_load(impulse);
    const x87_t linear_impulse = x87_mul(fp, normal_impulse, x87_load(inverse_mass));
    for (int axis = 0; axis < 3; ++axis)
    {
        x87_t lever_arm = x87_mul(fp, x87_load(angular_jacobian->k[axis]),
                                  x87_load(inverse_inertia->k[axis]));
        if (axis != 0 || !keep_first_inertia_extended)
            lever_arm = x87_round_f32(fp, lever_arm);
        const x87_t rotation = x87_add(fp, x87_load(angular->k[axis]),
                                       x87_mul(fp, lever_arm, normal_impulse));
        angular->k[axis] = (ivp_real_t)x87_to_f32(fp, rotation);

        /* Opposing contact impulses may cancel to a small residual. */
        const x87_t translation = x87_add(fp, x87_load(linear->k[axis]),
                                          x87_mul(fp, x87_load(normal->k[axis]), linear_impulse));
        linear->k[axis] = (ivp_real_t)x87_to_f32(fp, translation);
    }
}

void ivp_x87_directional_inertia(const float weighted_axis[3], double epsilon,
                                 double *inertia, double *inverse_inertia)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t length = x87_sqrt(fp, ivp_x87_point_square(fp, x87_load3(weighted_axis)));
    const x87_rel_t relation = x87_compare(length, x87_load(epsilon));
    if (relation == X87_LESS || relation == X87_UNORDERED)
    {
        *inertia = *inverse_inertia = 1.0;
        return;
    }

    *inertia = x87_to_f64(fp, length);
    *inverse_inertia = x87_to_f64(fp, x87_div(fp, x87_load(1.0), length));
}

static x87_t ivp_x87_worst_case_effective_mass_extended(x87_fp_t fp,
    const ivp_vec3f_t *point, const ivp_vec3f_t *inverse_inertia, float inverse_mass)
{
    const x87_t x = x87_load(point->k[0]);
    const x87_t y = x87_load(point->k[1]);
    const x87_t z = x87_load(point->k[2]);
    const x87_t square_x = x87_round_f32(fp, x87_mul(fp, x, x));
    const x87_t square_y = x87_round_f32(fp, x87_mul(fp, y, y));
    const x87_t square_z = x87_mul(fp, z, z);
    /* The Z square stays wide until the other two components have been summed. */
    const x87_t squares[3] = {
        x87_round_f32(fp, x87_add(fp, square_y, square_z)),
        x87_round_f32(fp, x87_add(fp, square_x, square_z)),
        x87_add(fp, square_x, square_y)
    };
    float maximum = x87_to_f32(fp, x87_mul(fp, squares[0], x87_load(inverse_inertia->k[0])));
    for (int axis = 1; axis < 3; ++axis) {
        const float component = x87_to_f32(fp, x87_mul(fp, squares[axis], x87_load(inverse_inertia->k[axis])));
        if (component > maximum)
            maximum = component;
    }
    return x87_div(fp, x87_load(1.0), x87_add(fp, x87_load(maximum), x87_load(inverse_mass)));
}

double ivp_x87_worst_case_effective_mass(const ivp_vec3f_t *point,
                                         const ivp_vec3f_t *inverse_inertia, float inverse_mass)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, ivp_x87_worst_case_effective_mass_extended(fp, point, inverse_inertia, inverse_mass));
}

float ivp_x87_worst_case_inverse_mass(const ivp_vec3f_t *point, const ivp_vec3f_t *inverse_inertia,
                                      float inverse_mass, double epsilon)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t mass = ivp_x87_worst_case_effective_mass_extended(fp, point, inverse_inertia, inverse_mass);
    IVP_ASSERT(x87_compare(mass, x87_load((double)1e30f)) == X87_LESS);
    if (x87_compare(mass, x87_load(epsilon)) != X87_GREATER)
        return 0.0f;

    /* Keep the effective mass in extended precision until the inverse is stored. */
    return x87_to_f32(fp, x87_div(fp, x87_load(1.0), mass));
}
double ivp_x87_single_contact_impulse(const ivp_vec3f_t *normal, const ivp_vec3f_t jacobian[2],
    const ivp_vec3f_t linear_speed[2], const ivp_vec3f_t *const angular_speed[2],
    float desired_gap, float gap, float speedup, float descending_speedup, float effective_mass,
    double inverse_step, float *pressure)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(desired_gap) && x87_cert_input_safe_f32(gap) &&
        x87_cert_input_safe_f32(speedup) && x87_cert_input_safe_f32(descending_speedup) &&
        x87_cert_input_safe_f32(effective_mass) && x87_cert_input_safe(inverse_step)) {
        x87_cert_dd_t closing = x87_cert_dd_exact(0.0);
        bool ok = true;
        if (angular_speed[0]) {
            x87_cert_dd_t d_lin, d_ang;
            if (x87_cert_dd_dot3(
                    (double)linear_speed[0].k[0], (double)normal->k[0],
                    (double)linear_speed[0].k[1], (double)normal->k[1],
                    (double)linear_speed[0].k[2], (double)normal->k[2], &d_lin) &&
                x87_cert_dd_dot3(
                    (double)angular_speed[0]->k[0], (double)jacobian[0].k[0],
                    (double)angular_speed[0]->k[1], (double)jacobian[0].k[1],
                    (double)angular_speed[0]->k[2], (double)jacobian[0].k[2], &d_ang)) {
                closing = x87_cert_dd_add(d_lin, d_ang);
            } else {
                ok = false;
            }
        }
        if (ok && angular_speed[1]) {
            x87_cert_dd_t d_lin, d_ang;
            if (x87_cert_dd_dot3(
                    (double)linear_speed[1].k[0], (double)normal->k[0],
                    (double)linear_speed[1].k[1], (double)normal->k[1],
                    (double)linear_speed[1].k[2], (double)normal->k[2], &d_lin) &&
                x87_cert_dd_dot3(
                    (double)angular_speed[1]->k[0], (double)jacobian[1].k[0],
                    (double)angular_speed[1]->k[1], (double)jacobian[1].k[1],
                    (double)angular_speed[1]->k[2], (double)jacobian[1].k[2], &d_ang)) {
                closing = x87_cert_dd_sub(closing, x87_cert_dd_add(d_lin, d_ang));
            } else {
                ok = false;
            }
        }
        if (ok) {
            const x87_cert_dd_t offset = x87_cert_dd_sub_f64(x87_cert_dd_exact((double)desired_gap), (double)gap);
            const x87_cert_dd_t gain = (desired_gap < gap)
                ? x87_cert_dd_mul_f64((double)speedup, (double)descending_speedup)
                : x87_cert_dd_exact((double)speedup);
            if (x87_cert_input_safe(offset.hi) && x87_cert_input_safe(gain.hi)) {
                const x87_cert_dd_t target = x87_cert_dd_add(x87_cert_dd_mul(offset, gain), closing);
                if (x87_cert_input_safe(target.hi)) {
                    double impulse;
                    if (x87_cert_dd_to_double(x87_cert_dd_mul_by_f64(target, (double)effective_mass), &impulse)) {
                        if (impulse <= 0.0) {
                            *pressure = 0.0f;
                            return impulse;
                        }
                        float p_out;
                        if (x87_cert_input_safe(impulse) &&
                            x87_cert_dd_to_float(x87_cert_dd_mul_f64(impulse, inverse_step), &p_out)) {
                            *pressure = p_out;
                            return impulse;
                        }
                    }
                }
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t closing_speed = x87_load(0.0);
    if (angular_speed[0])
        closing_speed = x87_add(fp, ivp_x87_point_dot(fp, x87_load3(linear_speed[0].k), x87_load3(normal->k)),
                                ivp_x87_point_dot(fp, x87_load3(angular_speed[0]->k), x87_load3(jacobian[0].k)));
    if (angular_speed[1])
    {
        const x87_t second = x87_add(fp, ivp_x87_point_dot(fp, x87_load3(linear_speed[1].k), x87_load3(normal->k)),
                                     ivp_x87_point_dot(fp, x87_load3(angular_speed[1]->k), x87_load3(jacobian[1].k)));
        closing_speed = x87_sub(fp, closing_speed, second);
    }

    const x87_t offset = x87_sub(fp, x87_load(desired_gap), x87_load(gap));
    x87_t gain = x87_load(speedup);
    if (desired_gap < gap)
        gain = x87_mul(fp, gain, x87_load(descending_speedup));
    const x87_t target = x87_add(fp, x87_mul(fp, offset, gain), closing_speed);
    const double impulse = x87_to_f64(fp, x87_mul(fp, target, x87_load(effective_mass)));
    *pressure = impulse > 0.0 ? x87_to_f32(fp, x87_mul(fp, x87_load(impulse), x87_load(inverse_step))) : 0.0f;
    return impulse;
}

double ivp_x87_contact_normal_velocity(double previous, bool first_body,
                                       const ivp_vec3f_t *linear_speed, const ivp_vec3f_t *angular_speed,
                                       const ivp_vec3f_t *normal, const ivp_vec3f_t *angular_jacobian)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && (first_body || x87_cert_input_safe(previous))) {
        x87_cert_dd_t rot_dd, lin_dd;
        double rot_d;
        if (x87_cert_dd_dot3_f32(
                angular_speed->k[0], angular_jacobian->k[0],
                angular_speed->k[1], angular_jacobian->k[1],
                angular_speed->k[2], angular_jacobian->k[2], &rot_dd) &&
            x87_cert_dd_to_double(rot_dd, &rot_d) &&
            x87_cert_dd_dot3_f32(
                linear_speed->k[0], normal->k[0],
                linear_speed->k[1], normal->k[1],
                linear_speed->k[2], normal->k[2], &lin_dd)) {
            const x87_cert_dd_t closing = x87_cert_dd_add_f64(lin_dd, rot_d);
            const x87_cert_dd_t out = first_body ? closing
                : x87_cert_dd_sub(x87_cert_dd_exact(previous), closing);
            double res;
            if (x87_cert_dd_to_double(out, &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t rotation = x87_round_f64(fp, ivp_x87_point_dot(fp, x87_load3(angular_speed->k),
                                                                x87_load3(angular_jacobian->k)));
    const x87_t closing = x87_add(fp, ivp_x87_point_dot(fp, x87_load3(linear_speed->k), x87_load3(normal->k)),
                                  rotation);
    return x87_to_f64(fp, first_body ? closing : x87_sub(fp, x87_load(previous), closing));
}

double ivp_x87_accumulate_contact_response(double previous, bool store_angular_response, double sign,
                                           const ivp_vec3f_t *linear_delta, const ivp_vec3f_t *angular_delta,
                                           const ivp_vec3f_t *normal, const ivp_vec3f_t *angular_jacobian)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(previous) && x87_cert_input_safe(sign)) {
        x87_cert_dd_t ang_dd, lin_dd;
        if (x87_cert_dd_dot3_f32(
                angular_delta->k[0], angular_jacobian->k[0],
                angular_delta->k[1], angular_jacobian->k[1],
                angular_delta->k[2], angular_jacobian->k[2], &ang_dd)) {
            bool ang_ok = true;
            if (store_angular_response) {
                double ang_d;
                if (x87_cert_dd_to_double(ang_dd, &ang_d)) {
                    ang_dd = x87_cert_dd_exact(ang_d);
                } else {
                    ang_ok = false;
                }
            }
            if (ang_ok && x87_cert_dd_dot3_f32(
                    linear_delta->k[0], normal->k[0],
                    linear_delta->k[1], normal->k[1],
                    linear_delta->k[2], normal->k[2], &lin_dd)) {
                const x87_cert_dd_t projected = x87_cert_dd_add(lin_dd, ang_dd);
                const x87_cert_dd_t scaled = x87_cert_dd_mul_by_f64(projected, sign);
                const x87_cert_dd_t total = x87_cert_dd_add_f64(scaled, previous);
                double res;
                if (x87_cert_dd_to_double(total, &res)) return res;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t angular = ivp_x87_point_dot(fp, x87_load3(angular_delta->k), x87_load3(angular_jacobian->k));
    if (store_angular_response)
        angular = x87_round_f64(fp, angular);
    const x87_t projected = x87_add(fp, ivp_x87_point_dot(fp, x87_load3(linear_delta->k), x87_load3(normal->k)),
                                    angular);
    return x87_to_f64(fp, x87_add(fp, x87_load(previous), x87_mul(fp, x87_load(sign), projected)));
}

#if IVP_X87_CERT_FAST
static X87_CERT_COLD_NOINLINE void ivp_x87_add_scaled_row_x87(
    double *target, const double *source, double factor, int count)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t scale = x87_load(factor);
    for (int i = 0; i < count; ++i)
        target[i] = x87_to_f64(fp, x87_add(fp, x87_mul(fp, x87_load(source[i]), scale), x87_load(target[i])));
}

/* Not cold: without NEON it carries every row of ivp_x87_add_scaled_row. */
static void ivp_x87_add_scaled_scalar_range(
    double *target, const double *source, double factor, int count)
{
    for (int i = 0; i < count; ++i) {
        const double s = source[i];
        const double t = target[i];
        if (s == 0.0 && isfinite(t)) {
            target[i] = s * factor + t;
            continue;
        }
        if (x87_cert_input_safe(s) && x87_cert_input_safe(t)) {
            const x87_cert_pair_t p = x87_cert_two_prod(s, factor);
            const x87_cert_pair_t sum = x87_cert_two_sum(p.hi, t);
            const double lo = sum.lo + p.lo;
            const double err = ((2.0 * X87_CERT_U64_GUARD) * (fabs(p.hi) + fabs(sum.hi))
                              + X87_CERT_U53_GUARD * (fabs(sum.lo) + fabs(p.lo)))
                              * (1.0 + 1.0e-12);
            double res;
            if (x87_cert_to_double(sum.hi, lo, err, &res)) {
                target[i] = res;
                continue;
            }
        }
        ivp_x87_add_scaled_row_x87(target + i, source + i, factor, 1);
    }
}
#endif

void ivp_x87_add_scaled_row(double *target, const double *source, double factor, int count)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && x87_cert_input_safe(factor)) {
        if (factor == 0.0) {
            bool all_finite = true;
            for (int i = 0; i < count; ++i) {
                if (!isfinite(source[i]) || !isfinite(target[i])) {
                    all_finite = false;
                    break;
                }
            }
            if (all_finite) {
                for (int i = 0; i < count; ++i) {
                    target[i] = source[i] * factor + target[i];
                }
                return;
            }
        } else {
            int i = 0;
#if X87_CERT_NEON
            const float64x2_t fv = vdupq_n_f64(factor);
            for (; i + 1 < count; i += 2) {
                if (!x87_cert_neon_add_scaled_pair(target + i, source + i, fv)) {
                    ivp_x87_add_scaled_scalar_range(target + i, source + i, factor, 2);
                }
            }
#elif X87_CERT_SSE2
            const __m128d fv = _mm_set1_pd(factor);
            for (; i + 1 < count; i += 2) {
                if (!x87_cert_sse2_add_scaled_pair(target + i, source + i, fv)) {
                    ivp_x87_add_scaled_scalar_range(target + i, source + i, factor, 2);
                }
            }
#endif
            /* Everything the pair loop left: the odd last element with SIMD,
             * the whole row without it. */
            if (i < count) {
                ivp_x87_add_scaled_scalar_range(target + i, source + i, factor, count - i);
            }
            return;
        }
    }
    ivp_x87_add_scaled_row_x87(target, source, factor, count);
    return;
#else
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t scale = x87_load(factor);
    for (int i = 0; i < count; ++i)
        target[i] = x87_to_f64(fp, x87_add(fp, x87_mul(fp, x87_load(source[i]), scale), x87_load(target[i])));
#endif
}

double ivp_x87_dot_product_forward(const double *left, const double *right, int count)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot_forward(left, right, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return 0.0;
            double res;
            if (x87_cert_dd_to_double(sum, &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t sum = x87_load(0.0);
    for (int i = 0; i < count; ++i)
        sum = x87_add(fp, sum, x87_mul(fp, x87_load(left[i]), x87_load(right[i])));
    return x87_to_f64(fp, sum);
}

static x87_t ivp_x87_accumulate_dot_product_backward(x87_fp_t fp,
                                                     const double *left, const double *right, int count)
{
    x87_t sum = x87_load(0.0);
    for (int i = count - 1; i >= 0; --i)
        sum = x87_add(fp, sum, x87_mul(fp, x87_load(left[i]), x87_load(right[i])));
    return sum;
}

double ivp_x87_dot_product_backward(const double *left, const double *right, int count)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot_backward(left, right, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return 0.0;
            double res;
            if (x87_cert_dd_to_double(sum, &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, ivp_x87_accumulate_dot_product_backward(fp, left, right, count));
}

double ivp_x87_back_substitute_lu_row(double value, const double *upper, const double *solution, int count)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && x87_cert_input_safe(value)) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot_backward(upper, solution, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return value - 0.0;
            double res;
            if (x87_cert_dd_to_double(x87_cert_dd_sub(x87_cert_dd_exact(value), sum), &res)) {
                return res;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t sum = ivp_x87_accumulate_dot_product_backward(fp, upper, solution, count);
    return x87_to_f64(fp, x87_sub(fp, x87_load(value), sum));
}

static void ivp_x87_scale_row(x87_fp_t fp, double *row, int count, x87_t scale)
{
    for (int i = 0; i < count; ++i)
        row[i] = x87_to_f64(fp, x87_mul(fp, scale, x87_load(row[i])));
}

double ivp_x87_indexed_dot_product_with_bias(const double *left, const double *right,
                                             const int *indices, int count, double bias)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && x87_cert_input_safe(bias)) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot_indexed(left, right, indices, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return 0.0 + bias;
            double res;
            if (x87_cert_dd_to_double(x87_cert_dd_add_f64(sum, bias), &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t sum = x87_load(0.0);
    for (int i = 0; i < count; ++i)
    {
        const int index = indices[i];
        sum = x87_add(fp, sum, x87_mul(fp, x87_load(left[index]), x87_load(right[index])));
    }
    return x87_to_f64(fp, x87_add(fp, sum, x87_load(bias)));
}

double ivp_x87_dot_product_residual(const double *left, const double *right, int count, double desired)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && x87_cert_input_safe(desired)) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot_backward(left, right, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return 0.0 - desired;
            double res;
            if (x87_cert_dd_to_double(x87_cert_dd_sub_f64(sum, desired), &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t sum = ivp_x87_accumulate_dot_product_backward(fp, left, right, count);
    return x87_to_f64(fp, x87_sub(fp, sum, x87_load(desired)));
}

/* The sum, the tolerance and the comparison all stay extended. */
bool ivp_x87_dot_product_reaches(const double *left, const double *right, int count, double desired, double relative_eps)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t sum = x87_load(0.0);
    for (int i = 0; i < count; ++i)
        sum = x87_add(fp, sum, x87_mul(fp, x87_load(left[i]), x87_load(right[i])));
    const x87_t wanted = x87_load(desired);
    const x87_t eps = x87_abs(x87_mul(fp, wanted, x87_load(relative_eps)));
    const x87_rel_t relation = x87_compare(x87_add(fp, sum, eps), wanted);
    return relation == X87_GREATER || relation == X87_EQUAL;
}

double ivp_x87_divide_double(double numerator, double denominator)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(numerator) && x87_cert_input_safe(denominator) &&
        denominator != 0.0) {
        if (numerator == 0.0) return numerator / denominator;
        double res;
        if (x87_cert_dd_to_double(x87_cert_dd_div_f64(x87_cert_dd_exact(numerator), denominator), &res)) {
            return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, x87_div(fp, x87_load(numerator), x87_load(denominator)));
}

double ivp_x87_multiply_double(double left, double right)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(left) && x87_cert_input_safe(right)) {
        if (left == 0.0 || right == 0.0) return left * right;
        double res;
        if (x87_cert_dd_to_double(x87_cert_dd_mul_f64(left, right), &res)) return res;
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f64(fp, x87_mul(fp, x87_load(left), x87_load(right)));
}

bool ivp_x87_back_substitute_gauss_row(const double *upper, double *solution,
                                       int pivot, int count, double epsilon)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        pivot >= 0 && pivot < count &&
        x87_cert_input_safe(solution[pivot]) &&
        x87_cert_input_safe(upper[pivot]) &&
        x87_cert_input_safe(epsilon) && epsilon >= 0.0) {
        const int tail = count - pivot - 1;
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot_backward(upper + pivot + 1, solution + pivot + 1, tail, &sum)) {
            const double diag = upper[pivot];
            const double abs_diag = fabs(diag);
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) {
                /* All tail products are +-0.0; compute exact zero sign matching x87. */
                double res_d = solution[pivot];
                for (int i = count - 1; i > pivot; --i) {
                    res_d -= upper[i] * solution[i];
                }
                if (abs_diag < epsilon) {
                    const double thresh = epsilon * 1000.0;
                    const double abs_res = fabs(res_d);
                    const double margin = X87_CERT_U53_GUARD * (abs_res + thresh) * 4.0;
                    if (abs_res + margin < thresh) {
                        solution[pivot] = 0.0;
                        return true;
                    }
                    if (abs_res - margin > thresh) {
                        return false;
                    }
                } else if (diag != 0.0) {
                    if (res_d == 0.0) {
                        solution[pivot] = res_d / diag;
                        return true;
                    }
                    double q;
                    if (x87_cert_dd_to_double(x87_cert_dd_div_f64(x87_cert_dd_exact(res_d), diag), &q)) {
                        solution[pivot] = q;
                        return true;
                    }
                }
            } else {
                x87_cert_dd_t residual = x87_cert_dd_sub(x87_cert_dd_exact(solution[pivot]), sum);
                /* Sequential x87 subtraction accumulates up to tail * u64 * |solution[pivot]|. */
                residual.err += (double)(tail + 1) * X87_CERT_U64_GUARD * fabs(solution[pivot]);
                if (abs_diag < epsilon) {
                    const double thresh = epsilon * 1000.0;
                    const double abs_res = fabs(residual.hi + residual.lo);
                    const double margin = residual.err + X87_CERT_U53_GUARD * (abs_res + thresh) * 4.0;
                    if (abs_res + margin < thresh) {
                        solution[pivot] = 0.0;
                        return true;
                    }
                    if (abs_res - margin > thresh) {
                        return false;
                    }
                } else if (diag != 0.0 && x87_cert_input_safe(residual.hi)) {
                    double res;
                    if (x87_cert_dd_to_double(x87_cert_dd_div_f64(residual, diag), &res)) {
                        solution[pivot] = res;
                        return true;
                    }
                }
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t residual = x87_load(solution[pivot]);
    for (int i = count - 1; i > pivot; --i)
        residual = x87_sub(fp, residual, x87_mul(fp, x87_load(upper[i]), x87_load(solution[i])));
    const x87_t diagonal = x87_load(upper[pivot]);
    const x87_t eps = x87_load(epsilon);
    if (x87_compare(x87_abs(diagonal), eps) == X87_LESS)
    {
        if (x87_compare(x87_abs(residual), x87_mul(fp, eps, x87_load(1000.0))) != X87_LESS)
            return false;
        solution[pivot] = 0.0;
        return true;
    }
    solution[pivot] = x87_to_f64(fp, x87_div(fp, residual, diagonal));
    return true;
}

#if IVP_X87_CERT_FAST
/* The x87 path of the certified row scaling, set up on first use: the
 * arithmetic state and the register reciprocal 1 / divisor. */
typedef struct ivp_x87_lazy_reciprocal {
    bool ready;
    x87_fp_t fp;
    x87_t reciprocal;
} ivp_x87_lazy_reciprocal_t;

static inline void ivp_x87_lazy_reciprocal_prepare(ivp_x87_lazy_reciprocal_t *lazy, double divisor)
{
    if (!lazy->ready) {
        lazy->fp = ivp_x87_arithmetic_fp();
        lazy->reciprocal = x87_div(lazy->fp, x87_load(1.0), x87_load(divisor));
        lazy->ready = true;
    }
}

/* *element *= 1 / divisor: certified with recip, else on the x87 path. */
static inline void ivp_x87_cert_scale_element_by_dd(double *element, x87_cert_dd_t recip, double divisor,
                                                    ivp_x87_lazy_reciprocal_t *lazy)
{
    const double v = *element;
    if (v == 0.0) {
        *element = v * recip.hi;
        return;
    }
    if (x87_cert_input_safe(v)) {
        double res;
        if (x87_cert_dd_to_double(x87_cert_dd_mul_by_f64(recip, v), &res)) {
            *element = res;
            return;
        }
    }
    ivp_x87_lazy_reciprocal_prepare(lazy, divisor);
    *element = x87_to_f64(lazy->fp, x87_mul(lazy->fp, lazy->reciprocal, x87_load(v)));
}

static void ivp_x87_cert_scale_row_by_dd(double *row, int count, x87_cert_dd_t recip, double divisor,
                                         ivp_x87_lazy_reciprocal_t *lazy)
{
    int i = 0;
#if X87_CERT_NEON
    for (; i + 1 < count; i += 2) {
        if (x87_cert_neon_scale_pair_by_dd(row + i, recip)) {
            continue;
        }
        for (int k = 0; k < 2; ++k) {
            ivp_x87_cert_scale_element_by_dd(row + i + k, recip, divisor, lazy);
        }
    }
#elif X87_CERT_SSE2
    for (; i + 1 < count; i += 2) {
        if (x87_cert_sse2_scale_pair_by_dd(row + i, recip)) {
            continue;
        }
        for (int k = 0; k < 2; ++k) {
            ivp_x87_cert_scale_element_by_dd(row + i + k, recip, divisor, lazy);
        }
    }
#endif
    for (; i < count; ++i) {
        ivp_x87_cert_scale_element_by_dd(row + i, recip, divisor, lazy);
    }
}
#endif

void ivp_x87_scale_rows_by_reciprocal(double divisor,
                                       double *lower, int lower_count,
                                       double *upper, int upper_count)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && divisor != 0.0 && x87_cert_input_safe(divisor)) {
        const x87_cert_dd_t recip = x87_cert_dd_recip_f64(divisor);
        if (x87_cert_input_safe(recip.hi)) {
            ivp_x87_lazy_reciprocal_t lazy = {.ready = false};
            ivp_x87_cert_scale_row_by_dd(lower, lower_count, recip, divisor, &lazy);
            ivp_x87_cert_scale_row_by_dd(upper, upper_count, recip, divisor, &lazy);
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t reciprocal = x87_div(fp, x87_load(1.0), x87_load(divisor));
    ivp_x87_scale_row(fp, lower, lower_count, reciprocal);
    ivp_x87_scale_row(fp, upper, upper_count, reciprocal);
}

double ivp_x87_normalize_contact_equations(double *matrix, double *desired, int count, int row_stride,
                                           double max_diagonal, double max_desired)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        max_diagonal != 0.0 && max_desired != 0.0 &&
        x87_cert_input_safe(max_diagonal) && x87_cert_input_safe(max_desired)) {
        const x87_cert_dd_t mat_scale = x87_cert_dd_recip_f64(max_diagonal);
        double des_scale;
        if (x87_cert_dd_to_double(x87_cert_dd_recip_f64(max_desired), &des_scale) &&
            x87_cert_input_safe(mat_scale.hi) && x87_cert_input_safe(des_scale)) {
            /* The x87 path's reciprocal is the matrix scale 1 / max_diagonal. */
            ivp_x87_lazy_reciprocal_t lazy = {.ready = false};
            for (int i = 0; i < count; ++i) {
                ivp_x87_cert_scale_row_by_dd(matrix + i * row_stride, row_stride,
                                             mat_scale, max_diagonal, &lazy);
            }
            for (int i = count - 1; i >= 0; --i) {
                const double v = desired[i];
                if (v == 0.0) {
                    desired[i] = v * des_scale;
                    continue;
                }
                if (x87_cert_input_safe(v)) {
                    double res;
                    if (x87_cert_dd_to_double(x87_cert_dd_mul_f64(v, des_scale), &res)) {
                        desired[i] = res;
                        continue;
                    }
                }
                ivp_x87_lazy_reciprocal_prepare(&lazy, max_diagonal);
                desired[i] = x87_to_f64(lazy.fp, x87_mul(lazy.fp, x87_load(v), x87_load(des_scale)));
            }
            double ret_val;
            if (!x87_cert_dd_to_double(x87_cert_dd_mul_by_f64(mat_scale, max_desired), &ret_val)) {
                ivp_x87_lazy_reciprocal_prepare(&lazy, max_diagonal);
                ret_val = x87_to_f64(lazy.fp, x87_mul(lazy.fp, lazy.reciprocal, x87_load(max_desired)));
            }
            return ret_val;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t one = x87_load(1.0);
    const x87_t matrix_scale = x87_div(fp, one, x87_load(max_diagonal));
    const x87_t desired_maximum = x87_load(max_desired);
    const x87_t desired_scale = x87_round_f64(fp, x87_div(fp, one, desired_maximum));
    for (int i = 0; i < count; ++i)
    {
        double *row = matrix + i * row_stride;
        for (int j = 0; j < row_stride; ++j)
            row[j] = x87_to_f64(fp, x87_mul(fp, matrix_scale, x87_load(row[j])));
    }
    for (int i = count - 1; i >= 0; --i)
        desired[i] = x87_to_f64(fp, x87_mul(fp, x87_load(desired[i]), desired_scale));
    return x87_to_f64(fp, x87_mul(fp, matrix_scale, desired_maximum));
}

bool ivp_x87_solve_tangent_impulses(double m00_value, double m01_value, double m11_value, const float span[2],
                                    const ivp_vec3f_t *velocity, double inv_step, ivp_vec3f_t *impulses)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(m00_value) && x87_cert_input_safe(m01_value) &&
        x87_cert_input_safe(m11_value) && x87_cert_input_safe(inv_step) &&
        x87_cert_input_safe_f32(span[0]) && x87_cert_input_safe_f32(span[1]) &&
        x87_cert_input_safe_f32(velocity->k[0]) && x87_cert_input_safe_f32(velocity->k[1])) {
        const x87_cert_dd_t det = x87_cert_dd_sub(
            x87_cert_dd_mul_f64(m00_value, m11_value),
            x87_cert_dd_mul_f64(m01_value, m01_value));
        if (x87_cert_input_safe(det.hi)) {
            const x87_cert_dd_t det2 = x87_cert_dd_mul(det, det);
            if (det2.hi + fabs(det2.lo) + det2.err < 1.0e-38 * (1.0 - 1.0e-6)) {
                return false;
            }
            if (det2.hi - fabs(det2.lo) - det2.err > 1.0e-38 * (1.0 + 1.0e-6)) {
                x87_cert_dd_t recip;
                if (x87_cert_dd_div_scalar_by_dd(1.0, det, &recip)) {
                    double inv00, inv01;
                    const x87_cert_dd_t inv11 = x87_cert_dd_mul_by_f64(recip, m00_value);
                    const x87_cert_dd_t a = x87_cert_dd_sub_f64(
                        x87_cert_dd_mul_f64((double)span[0], inv_step),
                        (double)velocity->k[0]);
                    const x87_cert_dd_t b = x87_cert_dd_sub_f64(
                        x87_cert_dd_mul_f64((double)span[1], inv_step),
                        (double)velocity->k[1]);
                    if (x87_cert_dd_to_double(x87_cert_dd_mul_by_f64(recip, m11_value), &inv00) &&
                        x87_cert_dd_to_double(x87_cert_dd_neg(x87_cert_dd_mul_by_f64(recip, m01_value)), &inv01) &&
                        x87_cert_input_safe(inv00) && x87_cert_input_safe(inv01) &&
                        x87_cert_input_safe(inv11.hi) &&
                        x87_cert_input_safe(a.hi) && x87_cert_input_safe(b.hi)) {
                        float imp0, imp1;
                        if (x87_cert_dd_to_float(
                                x87_cert_dd_add(x87_cert_dd_mul_by_f64(b, inv01),
                                            x87_cert_dd_mul_by_f64(a, inv00)), &imp0) &&
                            x87_cert_dd_to_float(
                                x87_cert_dd_add(x87_cert_dd_mul(inv11, b),
                                            x87_cert_dd_mul_by_f64(a, inv01)), &imp1)) {
                            impulses->k[0] = imp0;
                            impulses->k[1] = imp1;
                            return true;
                        }
                    }
                }
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t step = x87_load(inv_step);
    const x87_t a = x87_sub(fp, x87_mul(fp, x87_load(span[0]), step), x87_load(velocity->k[0]));
    const x87_t b = x87_sub(fp, x87_mul(fp, x87_load(span[1]), step), x87_load(velocity->k[1]));
    const x87_t m00 = x87_load(m00_value);
    const x87_t m01 = x87_load(m01_value);
    const x87_t m11 = x87_load(m11_value);
    const x87_t det = x87_sub(fp, x87_mul(fp, m00, m11), x87_mul(fp, m01, m01));
    const x87_rel_t relation = x87_compare(x87_mul(fp, det, det), x87_load(1e-38));
    if (relation == X87_LESS || relation == X87_UNORDERED)
        return false;

    const x87_t reciprocal = x87_div(fp, x87_load(1.0), det);
    const x87_t inv00 = x87_round_f64(fp, x87_mul(fp, m11, reciprocal));
    const x87_t inv01 = x87_round_f64(fp, x87_neg(x87_mul(fp, m01, reciprocal)));
    const x87_t inv11 = x87_mul(fp, reciprocal, m00);
    impulses->k[0] = x87_to_f32(fp, x87_add(fp, x87_mul(fp, inv01, b), x87_mul(fp, inv00, a)));
    impulses->k[1] = x87_to_f32(fp, x87_add(fp, x87_mul(fp, inv11, b), x87_mul(fp, inv01, a)));
    return true;
}

static x87_t ivp_x87_project_reaction_lever_arm(x87_fp_t fp,
                                                const ivp_mat3r_t *rotation,
                                                const ivp_vec3f_t *point,
                                                const ivp_vec3f_t *direction, float lever_arm[3])
{
    x87_t cross[3];
    ivp_x87_cross_extended(fp, x87_load3(point->k), x87_load3(direction->k), true, cross);
    x87_t projected;
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t z = x87_mul(fp, cross[2], x87_load(rotation->rows[2].k[axis]));
        const x87_t y = x87_mul(fp, cross[1], x87_load(rotation->rows[1].k[axis]));
        const x87_t x = x87_mul(fp, cross[0], x87_load(rotation->rows[0].k[axis]));
        projected = x87_add(fp, x87_add(fp, z, y), x);
        lever_arm[axis] = x87_to_f32(fp, projected);
    }
    return projected;
}

void ivp_x87_contact_normal_jacobian(const ivp_mat3r_t *rotation, const ivp_vec3f_t *normal,
    const ivp_vec3f_t *point, bool second_body, ivp_vec3f_t *jacobian)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(point->k[0]) && x87_cert_input_safe_f32(point->k[1]) && x87_cert_input_safe_f32(point->k[2])) {
        x87_cert_dd_t ln0, ln1_dd, ln2_dd;
        float ln1_f, ln2_f;
        if (x87_cert_dd_dot3(
                (double)rotation->rows[0].k[0], (double)normal->k[0],
                (double)rotation->rows[1].k[0], (double)normal->k[1],
                (double)rotation->rows[2].k[0], (double)normal->k[2], &ln0) &&
            x87_cert_dd_dot3(
                (double)rotation->rows[0].k[1], (double)normal->k[0],
                (double)rotation->rows[1].k[1], (double)normal->k[1],
                (double)rotation->rows[2].k[1], (double)normal->k[2], &ln1_dd) &&
            x87_cert_dd_dot3(
                (double)rotation->rows[0].k[2], (double)normal->k[0],
                (double)rotation->rows[1].k[2], (double)normal->k[1],
                (double)rotation->rows[2].k[2], (double)normal->k[2], &ln2_dd) &&
            x87_cert_dd_to_float(ln1_dd, &ln1_f) &&
            x87_cert_dd_to_float(ln2_dd, &ln2_f) &&
            x87_cert_input_safe(ln0.hi)) {
            const double px = (double)point->k[0];
            const double py = (double)point->k[1];
            const double pz = (double)point->k[2];
            const double ln1 = (double)ln1_f;
            const double ln2 = (double)ln2_f;
            const x87_cert_dd_t j0 = x87_cert_dd_sub(x87_cert_dd_mul_f64(ln2, py),
                                             x87_cert_dd_mul_f64(ln1, pz));
            const x87_cert_dd_t j1 = x87_cert_dd_sub(x87_cert_dd_mul_by_f64(ln0, pz),
                                             x87_cert_dd_mul_f64(ln2, px));
            const x87_cert_dd_t p2b_dd = x87_cert_dd_mul_by_f64(ln0, py);
            double p2b;
            const double p2a = ln1 * px; /* float * float is exact in double */
            float out[3];
            /* x87_cert_dd_to_double keeps the sign of an exact zero: x87 rounds
             * ln0 * (-0) to -0.0, and -0 - (-0) must give +0. */
            if (x87_cert_dd_to_double(p2b_dd, &p2b)) {
                const x87_cert_dd_t j2 = x87_cert_dd_sub_f64(x87_cert_dd_exact(p2a), p2b);
                if (x87_cert_dd_to_float(j0, &out[0]) &&
                    x87_cert_dd_to_float(j1, &out[1]) &&
                    x87_cert_dd_to_float(j2, &out[2])) {
                    jacobian->k[0] = out[0];
                    jacobian->k[1] = out[1];
                    jacobian->k[2] = out[2];
                    return;
                }
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t local_normal[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t x = x87_mul(fp, x87_load(rotation->rows[0].k[axis]), x87_load(normal->k[0]));
        const x87_t y = x87_mul(fp, x87_load(rotation->rows[1].k[axis]), x87_load(normal->k[1]));
        const x87_t z = x87_mul(fp, x87_load(rotation->rows[2].k[axis]), x87_load(normal->k[2]));
        if (axis == 0)
            local_normal[axis] = second_body ? x87_add(fp, x87_add(fp, x, y), z) : x87_add(fp, x87_add(fp, z, y), x);
        else
            local_normal[axis] = x87_round_f32(fp, x87_add(fp, x87_add(fp, y, x), z));
    }

    const x87_t x = x87_load(point->k[0]);
    const x87_t y = x87_load(point->k[1]);
    const x87_t z = x87_load(point->k[2]);
    /* X of the rotated normal stays extended through the Y moment. The two
     * products of the Z moment are spilled before the subtraction. */
    jacobian->k[0] = x87_to_f32(fp, x87_sub(fp, x87_mul(fp, local_normal[2], y), x87_mul(fp, local_normal[1], z)));
    jacobian->k[1] = x87_to_f32(fp, x87_sub(fp, x87_mul(fp, local_normal[0], z), x87_mul(fp, local_normal[2], x)));
    jacobian->k[2] = x87_to_f32(fp, x87_sub(fp, x87_round_f64(fp, x87_mul(fp, local_normal[1], x)),
                                            x87_round_f64(fp, x87_mul(fp, local_normal[0], y))));
}

void ivp_x87_inverse_transform_contact_point(const ivp_transform_r_t *transform,
                                             const ivp_vec3r_t *world, ivp_vec3f_t *local)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe((double)world->k[0]) &&
        x87_cert_input_safe((double)world->k[1]) &&
        x87_cert_input_safe((double)world->k[2]) &&
        x87_cert_input_safe((double)transform->pos.k[0]) &&
        x87_cert_input_safe((double)transform->pos.k[1]) &&
        x87_cert_input_safe((double)transform->pos.k[2])) {
        double off[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const double w = (double)world->k[axis];
            const double p = (double)transform->pos.k[axis];
            const x87_cert_dd_t d = x87_cert_dd_sub_f64(x87_cert_dd_exact(w), p);
            if (w == p) {
                off[axis] = w - p;
            } else if (d.lo != 0.0 || !x87_cert_dd_to_double(d, &off[axis])) {
                ok = false;
                break;
            }
        }
        if (ok) {
            float res[3];
            for (int axis = 0; axis < 3; ++axis) {
                x87_cert_dd_t sum;
                if (!x87_cert_dd_dot3(
                        off[1], (double)transform->rot.rows[1].k[axis],
                        off[2], (double)transform->rot.rows[2].k[axis],
                        off[0], (double)transform->rot.rows[0].k[axis], &sum) ||
                    !x87_cert_dd_to_float(sum, &res[axis])) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                local->k[0] = res[0];
                local->k[1] = res[1];
                local->k[2] = res[2];
                return;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t offset[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        offset[axis] = x87_sub(fp, x87_load(world->k[axis]), x87_load(transform->pos.k[axis]));
    }
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t y = x87_mul(fp, offset[1], x87_load(transform->rot.rows[1].k[axis]));
        const x87_t z = x87_mul(fp, offset[2], x87_load(transform->rot.rows[2].k[axis]));
        const x87_t x = x87_mul(fp, offset[0], x87_load(transform->rot.rows[0].k[axis]));
        local->k[axis] = x87_to_f32(fp, x87_add(fp, x87_add(fp, y, z), x));
    }
}

#if IVP_X87_CERT_FAST
static inline bool ivp_x87_cert_project_reaction_lever_arm(const ivp_mat3r_t *rotation,
                                                           const ivp_vec3f_t *point,
                                                           const ivp_vec3f_t *direction,
                                                           float lever_arm[3],
                                                           x87_cert_dd_t *projected_z)
{
    if (!x87_cert_input_safe_f32(point->k[0]) || !x87_cert_input_safe_f32(point->k[1]) || !x87_cert_input_safe_f32(point->k[2]) ||
        !x87_cert_input_safe_f32(direction->k[0]) || !x87_cert_input_safe_f32(direction->k[1]) || !x87_cert_input_safe_f32(direction->k[2])) {
        return false;
    }
    x87_cert_dd_t cross[3];
    for (int axis = 0; axis < 3; ++axis) {
        const int y = (axis + 1) % 3, z = (axis + 2) % 3;
        const double p0 = (double)point->k[y] * (double)direction->k[z];
        const double p1 = (double)direction->k[y] * (double)point->k[z];
        cross[axis] = x87_cert_dd_sub_f64(x87_cert_dd_exact(p0), p1);
    }
    float c2_f;
    if (!x87_cert_dd_to_float(cross[2], &c2_f)) return false;
    cross[2] = x87_cert_dd_exact((double)c2_f);
    if (!x87_cert_input_safe(cross[0].hi) || !x87_cert_input_safe(cross[1].hi) || !x87_cert_input_safe(cross[2].hi)) {
        return false;
    }
    float out[3];
    x87_cert_dd_t proj = x87_cert_dd_exact(0.0);
    for (int axis = 0; axis < 3; ++axis) {
        const double r0 = (double)rotation->rows[0].k[axis];
        const double r1 = (double)rotation->rows[1].k[axis];
        const double r2 = (double)rotation->rows[2].k[axis];
        if (!x87_cert_input_safe(r0) || !x87_cert_input_safe(r1) || !x87_cert_input_safe(r2)) {
            return false;
        }
        proj = x87_cert_dd_add(
            x87_cert_dd_add(x87_cert_dd_mul_by_f64(cross[2], r2),
                        x87_cert_dd_mul_by_f64(cross[1], r1)),
            x87_cert_dd_mul_by_f64(cross[0], r0));
        if (!x87_cert_dd_to_float(proj, &out[axis])) return false;
    }
    lever_arm[0] = out[0];
    lever_arm[1] = out[1];
    lever_arm[2] = out[2];
    if (projected_z) *projected_z = proj;
    return true;
}
#endif

void ivp_x87_reaction_lever_arm(const ivp_mat3r_t *rotation, const ivp_vec3f_t *point,
                                const ivp_vec3f_t *direction, float lever_arm[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        ivp_x87_cert_project_reaction_lever_arm(rotation, point, direction, lever_arm, NULL)) {
        return;
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    ivp_x87_project_reaction_lever_arm(fp, rotation, point, direction, lever_arm);
}

double ivp_x87_reaction_normal_diagonal(const ivp_mat3r_t *rotation, const ivp_vec3f_t *point,
                                        const ivp_vec3f_t *direction, const float inverse_inertia[3],
                                        float inverse_mass, float lever_arm[3],
                                        float weighted_lever_arm[3], double previous)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(inverse_inertia[0]) &&
        x87_cert_input_safe_f32(inverse_inertia[1]) &&
        x87_cert_input_safe_f32(inverse_inertia[2]) &&
        x87_cert_input_safe_f32(inverse_mass) &&
        x87_cert_input_safe(previous)) {
        float tmp_lever[3];
        x87_cert_dd_t proj_z;
        if (ivp_x87_cert_project_reaction_lever_arm(rotation, point, direction, tmp_lever, &proj_z) &&
            x87_cert_input_safe(proj_z.hi)) {
            const double x = (double)tmp_lever[0];
            const double y = (double)tmp_lever[1];
            const double z = (double)tmp_lever[2];
            const double wx_exact = x * (double)inverse_inertia[0];
            const double wy_exact = y * (double)inverse_inertia[1];
            const float wx_f = (float)wx_exact;
            const float wy_f = (float)wy_exact;
            const x87_cert_dd_t wz_dd = x87_cert_dd_mul_by_f64(proj_z, (double)inverse_inertia[2]);
            float wz_f;
            if (x87_cert_dd_to_float(wz_dd, &wz_f) && x87_cert_input_safe(wz_dd.hi)) {
                x87_cert_dd_t diag = x87_cert_dd_add_f64(x87_cert_dd_mul_f64(wy_exact, y), (double)inverse_mass);
                diag = x87_cert_dd_add(diag, x87_cert_dd_mul_by_f64(wz_dd, z));
                diag = x87_cert_dd_add(diag, x87_cert_dd_mul_f64((double)wx_f, x));
                diag = x87_cert_dd_add_f64(diag, previous);
                double res;
                if (x87_cert_dd_to_double(diag, &res)) {
                    lever_arm[0] = tmp_lever[0];
                    lever_arm[1] = tmp_lever[1];
                    lever_arm[2] = tmp_lever[2];
                    weighted_lever_arm[0] = wx_f;
                    weighted_lever_arm[1] = wy_f;
                    weighted_lever_arm[2] = wz_f;
                    return res;
                }
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t projected_z = ivp_x87_project_reaction_lever_arm(fp, rotation, point, direction, lever_arm);
    const x87_t x = x87_load(lever_arm[0]);
    const x87_t y = x87_load(lever_arm[1]);
    const x87_t z = x87_load(lever_arm[2]);
    const x87_t weighted_x = x87_mul(fp, x, x87_load(inverse_inertia[0]));
    const x87_t weighted_y = x87_mul(fp, y, x87_load(inverse_inertia[1]));
    const x87_t weighted_z = x87_mul(fp, projected_z, x87_load(inverse_inertia[2]));
    weighted_lever_arm[0] = x87_to_f32(fp, weighted_x);
    weighted_lever_arm[1] = x87_to_f32(fp, weighted_y);
    weighted_lever_arm[2] = x87_to_f32(fp, weighted_z);

    /* The normal diagonal uses the retained projected Z and the stored X weight. */
    x87_t diagonal = x87_add(fp, x87_mul(fp, weighted_y, y), x87_load(inverse_mass));
    diagonal = x87_add(fp, diagonal, x87_mul(fp, weighted_z, z));
    diagonal = x87_add(fp, diagonal, x87_mul(fp, x87_load(weighted_lever_arm[0]), x));
    return x87_to_f64(fp, x87_add(fp, diagonal, x87_load(previous)));
}

double ivp_x87_reaction_tangent_diagonal(const float lever_arm[3], const float weighted_lever_arm[3],
                                         float inverse_mass, double previous)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(inverse_mass) && x87_cert_input_safe(previous)) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot3_f32(
                lever_arm[0], weighted_lever_arm[0],
                lever_arm[1], weighted_lever_arm[1],
                lever_arm[2], weighted_lever_arm[2], &sum)) {
            const x87_cert_dd_t d = x87_cert_dd_add_f64(x87_cert_dd_add_f64(sum, (double)inverse_mass), previous);
            double res;
            if (x87_cert_dd_to_double(d, &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_mul(fp, x87_load(lever_arm[0]), x87_load(weighted_lever_arm[0]));
    const x87_t y = x87_mul(fp, x87_load(lever_arm[1]), x87_load(weighted_lever_arm[1]));
    const x87_t z = x87_mul(fp, x87_load(lever_arm[2]), x87_load(weighted_lever_arm[2]));
    const x87_t diagonal = x87_add(fp, x87_add(fp, x87_add(fp, x87_load(inverse_mass), z), y), x);
    return x87_to_f64(fp, x87_add(fp, diagonal, x87_load(previous)));
}

double ivp_x87_reaction_tangent_coupling(const float lever_arm[3], const float weighted_lever_arm[3],
                                         double previous)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && x87_cert_input_safe(previous)) {
        x87_cert_dd_t sum;
        if (x87_cert_dd_dot3_f32(
                lever_arm[0], weighted_lever_arm[0],
                lever_arm[1], weighted_lever_arm[1],
                lever_arm[2], weighted_lever_arm[2], &sum)) {
            double res;
            if (x87_cert_dd_to_double(x87_cert_dd_add_f64(sum, previous), &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_mul(fp, x87_load(lever_arm[0]), x87_load(weighted_lever_arm[0]));
    const x87_t y = x87_mul(fp, x87_load(lever_arm[1]), x87_load(weighted_lever_arm[1]));
    const x87_t z = x87_mul(fp, x87_load(lever_arm[2]), x87_load(weighted_lever_arm[2]));
    return x87_to_f64(fp, x87_add(fp, x87_add(fp, x87_add(fp, z, y), x), x87_load(previous)));
}

void ivp_x87_surface_speed(const ivp_mat3r_t *rotation, const ivp_vec3f_t *point,
                           const ivp_vec3f_t *linear_speed, const ivp_vec3f_t *angular_speed,
                           ivp_vec3f_t *velocity)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(point->k[0]) && x87_cert_input_safe_f32(point->k[1]) && x87_cert_input_safe_f32(point->k[2]) &&
        x87_cert_input_safe_f32(angular_speed->k[0]) && x87_cert_input_safe_f32(angular_speed->k[1]) && x87_cert_input_safe_f32(angular_speed->k[2]) &&
        x87_cert_input_safe_f32(linear_speed->k[0]) && x87_cert_input_safe_f32(linear_speed->k[1]) && x87_cert_input_safe_f32(linear_speed->k[2])) {
        /* Certified-f64: outputs are binary32 (29 guard bits in hardware double). */
        const double ax = (double)angular_speed->k[0];
        const double ay = (double)angular_speed->k[1];
        const double az = (double)angular_speed->k[2];
        const double px = (double)point->k[0];
        const double py = (double)point->k[1];
        const double pz = (double)point->k[2];
        const double c0_p0 = ay * pz, c0_p1 = py * az;
        const double c1_p0 = az * px, c1_p1 = pz * ax;
        const double c2_p0 = ax * py, c2_p1 = px * ay;
        const double c0 = c0_p0 - c0_p1;
        const double c1 = c1_p0 - c1_p1;
        const double c2_raw = c2_p0 - c2_p1;
        const double c0_err = (c0_p0 == c0_p1) ? 0.0 : (2.0 * X87_CERT_U53_GUARD) * (fabs(c0_p0) + fabs(c0_p1));
        const double c1_err = (c1_p0 == c1_p1) ? 0.0 : (2.0 * X87_CERT_U53_GUARD) * (fabs(c1_p0) + fabs(c1_p1));
        const double c2_err = (c2_p0 == c2_p1) ? 0.0 : (2.0 * X87_CERT_U53_GUARD) * (fabs(c2_p0) + fabs(c2_p1));
        float c2_f;
        if (x87_cert_to_float(c2_raw, c2_err, &c2_f)) {
            const double c2 = (double)c2_f;
            float res[3];
            bool ok = true;
            for (int axis = 0; axis < 3; ++axis) {
                const ivp_real_t *row = rotation->rows[axis].k;
                const double r0 = (double)row[0];
                const double r1 = (double)row[1];
                const double r2 = (double)row[2];
                if (!x87_cert_input_safe(r0) || !x87_cert_input_safe(r1) || !x87_cert_input_safe(r2)) {
                    ok = false;
                    break;
                }
                const double t0 = c0 * r0;
                const double t1 = c1 * r1;
                const double t2 = c2 * r2;
                const double w = (t2 + t1) + t0;
                const double w_mag = fabs(t0) + fabs(t1) + fabs(t2);
                const double w_err = c0_err * fabs(r0) + c1_err * fabs(r1)
                                   + (6.0 * X87_CERT_U53_GUARD) * w_mag;
                const double lv = (double)linear_speed->k[axis];
                if (axis != 2) {
                    float wf;
                    if (!x87_cert_to_float(w, w_err, &wf)) { ok = false; break; }
                    const double s = (double)wf + lv;
                    const double s_err = (s == 0.0 && (wf == 0.0f || (double)wf == -lv))
                        ? 0.0 : (2.0 * X87_CERT_U53_GUARD) * fabs(s);
                    if (!x87_cert_to_float(s, s_err, &res[axis])) { ok = false; break; }
                } else {
                    const double s = w + lv;
                    const double s_err = (w_err == 0.0 && s == 0.0)
                        ? 0.0 : w_err + (4.0 * X87_CERT_U53_GUARD) * (fabs(w) + fabs(lv) + fabs(s));
                    if (!x87_cert_to_float(s, s_err, &res[2])) { ok = false; break; }
                }
            }
            if (ok) {
                velocity->k[0] = res[0];
                velocity->k[1] = res[1];
                velocity->k[2] = res[2];
                return;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t cross[3];
    ivp_x87_cross_extended(fp, x87_load3(angular_speed->k), x87_load3(point->k), true, cross);

    x87_t world[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const ivp_real_t *row = rotation->rows[axis].k;
        world[axis] = x87_add(fp, x87_add(fp, x87_mul(fp, cross[2], x87_load(row[2])),
                                          x87_mul(fp, cross[1], x87_load(row[1]))),
                              x87_mul(fp, cross[0], x87_load(row[0])));
        if (axis != 2)
            world[axis] = x87_round_f32(fp, world[axis]);
        world[axis] = x87_add(fp, world[axis], x87_load(linear_speed->k[axis]));
        if (axis == 2)
            world[axis] = x87_round_f64(fp, world[axis]);
    }
    for (int axis = 0; axis < 3; ++axis)
        velocity->k[axis] = x87_to_f32(fp, world[axis]);
}

void ivp_x87_test_push(const ivp_vec3f_t *point, const ivp_vec3f_t *local_impulse,
                       const ivp_vec3f_t *world_impulse, float inverse_mass,
                       const ivp_vec3f_t *inverse_inertia, ivp_vec3f_t *linear_speed,
                       ivp_vec3f_t *angular_speed)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(point->k[0]) && x87_cert_input_safe_f32(point->k[1]) && x87_cert_input_safe_f32(point->k[2]) &&
        x87_cert_input_safe_f32(local_impulse->k[0]) && x87_cert_input_safe_f32(local_impulse->k[1]) && x87_cert_input_safe_f32(local_impulse->k[2]) &&
        x87_cert_input_safe_f32(world_impulse->k[0]) && x87_cert_input_safe_f32(world_impulse->k[1]) && x87_cert_input_safe_f32(world_impulse->k[2]) &&
        x87_cert_input_safe_f32(inverse_mass) &&
        x87_cert_input_safe_f32(inverse_inertia->k[0]) && x87_cert_input_safe_f32(inverse_inertia->k[1]) && x87_cert_input_safe_f32(inverse_inertia->k[2])) {
        /* Certified-f64: outputs are binary32 and float*float products are exact in double. */
        float ang[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const int y = (axis + 1) % 3, z = (axis + 2) % 3;
            const double p0 = (double)point->k[y] * (double)local_impulse->k[z];
            const double p1 = (double)local_impulse->k[y] * (double)point->k[z];
            const double c = p0 - p1;
            const double c_err = (p0 == p1) ? 0.0 : (2.0 * X87_CERT_U53_GUARD) * (fabs(p0) + fabs(p1));
            const double inv_i = (double)inverse_inertia->k[axis];
            if (axis == 2) {
                float c2_f;
                if (!x87_cert_to_float(c, c_err, &c2_f)) { ok = false; break; }
                ang[2] = (float)((double)c2_f * inv_i);
            } else {
                const double a = c * inv_i;
                const double a_err = (p0 == p1 || inv_i == 0.0) ? 0.0
                    : c_err * fabs(inv_i) + (2.0 * X87_CERT_U53_GUARD) * fabs(a);
                if (!x87_cert_to_float(a, a_err, &ang[axis])) { ok = false; break; }
            }
        }
        if (ok) {
            const double inv_m = (double)inverse_mass;
            for (int axis = 0; axis < 3; ++axis) {
                linear_speed->k[axis] = (float)((double)world_impulse->k[axis] * inv_m);
                angular_speed->k[axis] = ang[axis];
            }
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t cross[3];
    ivp_x87_cross_extended(fp, x87_load3(point->k), x87_load3(local_impulse->k), true, cross);
    for (int axis = 0; axis < 3; ++axis)
    {
        x87_t angular = x87_mul(fp, cross[axis], x87_load(inverse_inertia->k[axis]));
        if (axis == 2)
            angular = x87_round_f64(fp, angular);
        angular_speed->k[axis] = x87_to_f32(fp, angular);
    }
    const x87_t inverse = x87_load(inverse_mass);
    x87_t linear[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        linear[axis] = x87_mul(fp, x87_load(world_impulse->k[axis]), inverse);
        if (axis != 0)
            linear[axis] = x87_round_f64(fp, linear[axis]);
    }
    for (int axis = 0; axis < 3; ++axis)
        linear_speed->k[axis] = x87_to_f32(fp, linear[axis]);
}

void ivp_x87_accumulate_friction_easing(float span[2], const ivp_vec3f_t tangent[2],
                                        const ivp_vec3f_t *delta)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(span[0]) && x87_cert_input_safe_f32(span[1])) {
        float res[2];
        bool ok = true;
        for (int i = 0; i < 2; ++i) {
            x87_cert_dd_t proj;
            if (!x87_cert_dd_dot3(
                    (double)tangent[i].k[0], (double)delta->k[0],
                    (double)tangent[i].k[1], (double)delta->k[1],
                    (double)tangent[i].k[2], (double)delta->k[2],
                    &proj) ||
                !x87_cert_dd_to_float(x87_cert_dd_add_f64(proj, (double)span[i]), &res[i])) {
                ok = false;
                break;
            }
        }
        if (ok) {
            span[0] = res[0];
            span[1] = res[1];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    for (int i = 0; i < 2; ++i)
    {
        /* Retain the projected displacement through the final spring update. */
        const x87_t projection = ivp_x87_point_dot(fp, x87_load3(tangent[i].k), x87_load3(delta->k));
        span[i] = x87_to_f32(fp, x87_add(fp, projection, x87_load(span[i])));
    }
}

void ivp_x87_friction_easing_delta(const ivp_vec3f_t *connection, const ivp_vec3f_t *first,
                                   const ivp_vec3f_t *second, double factor, float direction,
                                   ivp_vec3f_t *first_delta, ivp_vec3f_t *second_delta)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_vec3_t normal = x87_load3(connection->k);
    const x87_t projection0 = ivp_x87_point_dot(fp, normal, x87_load3(first->k));
    const x87_t projection1 = x87_mul(fp, ivp_x87_point_dot(fp, normal, x87_load3(second->k)),
                                      x87_load(direction));
    const x87_t factor0 = x87_load(factor);
    const x87_t factor1 = x87_mul(fp, x87_load(direction), factor0);
    const x87_t half = x87_load(0.5);
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t coordinate = x87_load(connection->k[axis]);
        x87_t part0 = x87_mul(fp, coordinate, projection0);
        if (axis != 2)
            part0 = x87_round_f32(fp, part0);
        const x87_t part1 = x87_round_f32(fp, x87_mul(fp, coordinate, projection1));
        x87_t average = x87_add(fp, part1, part0);
        if (axis != 1)
            average = x87_round_f32(fp, average);
        average = x87_mul(fp, average, half);
        if (axis == 2)
            average = x87_round_f64(fp, average);
        average = x87_round_f32(fp, average);
        first_delta->k[axis] = x87_to_f32(fp, x87_mul(fp, x87_sub(fp, average, part0), factor0));
        second_delta->k[axis] = x87_to_f32(fp, x87_mul(fp, x87_sub(fp, average, part1), factor1));
    }
}

float ivp_x87_point_face_distance(const ivp_vec3r_t *normal, const ivp_vec3r_t *point,
                                  const ivp_vec3f_t *face_point)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        x87_cert_dd_t pp, fp_dd;
        if (x87_cert_dd_dot3(
                (double)normal->k[0], (double)point->k[0],
                (double)normal->k[1], (double)point->k[1],
                (double)normal->k[2], (double)point->k[2], &pp) &&
            x87_cert_dd_dot3(
                (double)normal->k[0], (double)face_point->k[0],
                (double)normal->k[1], (double)face_point->k[1],
                (double)normal->k[2], (double)face_point->k[2], &fp_dd)) {
            float res;
            if (x87_cert_dd_to_float(x87_cert_dd_sub(pp, fp_dd), &res)) return res;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_load(normal->k[0]);
    const x87_t y = x87_load(normal->k[1]);
    const x87_t z = x87_load(normal->k[2]);
    const x87_t point_projection = x87_add(fp,
        x87_add(fp, x87_mul(fp, z, x87_load(point->k[2])), x87_mul(fp, x, x87_load(point->k[0]))),
        x87_mul(fp, y, x87_load(point->k[1])));
    const x87_t face_projection = x87_add(fp,
        x87_add(fp, x87_mul(fp, y, x87_load(face_point->k[1])), x87_mul(fp, z, x87_load(face_point->k[2]))),
        x87_mul(fp, x, x87_load(face_point->k[0])));
    return x87_to_f32(fp, x87_sub(fp, point_projection, face_projection));
}

double ivp_x87_rotational_separation_speed(const ivp_vec3f_t *angular_speed,
                                           double radius, double inverse_step)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t square = x87_mul(fp, ivp_x87_point_square(fp, x87_load3(angular_speed->k)), x87_load(0.000025));
    if (x87_compare(square, x87_load(0.25)) == X87_GREATER)
        square = x87_load(0.25);

    const x87_t angle = x87_sqrt(fp, square);
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL
    const x87_fp_t transcendental = ivp_x87_transcendental_fp();
    const x87_t cosine = x87_cos(transcendental, angle);
#else
    const x87_t cosine = x87_load(ivp_cosd(x87_to_f64(fp, angle)));
#endif
    const x87_t displacement = x87_mul(fp, x87_sub(fp, x87_load(1.0), cosine), x87_load(radius));
    return x87_to_f64(fp, x87_mul(fp, displacement, x87_load(inverse_step)));
}

double ivp_x87_rescue_velocity(const ivp_vec3f_t *first, const ivp_vec3f_t *second,
                               const ivp_vec3f_t *direction, float target, bool panic)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_vec3_t delta;
    for (int i = 0; i < 3; ++i)
        delta.k[i] = x87_sub(fp, x87_load(second->k[i]), x87_load(first->k[i]));
    const x87_t velocity = ivp_x87_point_dot(fp, delta, x87_load3(direction->k));
    if (panic && x87_compare(velocity, x87_load(0.0)) == X87_GREATER)
        return (double)target;
    return x87_to_f64(fp, x87_sub(fp, x87_load(target), velocity));
}

double ivp_x87_impact_iteration_impulse(const double masses[2], double speed)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t m0 = x87_load(masses[0]);
    const x87_t m1 = x87_load(masses[1]);
    const x87_t inverse_mass = x87_div(fp, x87_load(1.0), x87_add(fp, m0, m1));
    const x87_t momentum = x87_mul(fp, x87_mul(fp, x87_load(2.0), m1), x87_load(speed));
    const x87_t impulse = x87_mul(fp, x87_mul(fp, momentum, inverse_mass), m0);
    return x87_to_f64(fp, x87_mul(fp, impulse, x87_load(0.1f)));
}

void ivp_x87_impact_friction(float friction, float energy_conservation,
                             float *cosine, float *sine)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t one = x87_load(1.0f);
    const x87_t impact_friction = x87_mul(fp,
        x87_add(fp, x87_sqrt(fp, x87_load(energy_conservation)), one), x87_load(friction));
    const x87_t angle = ivp_x87_arctangent(fp, impact_friction);
    const x87_t square = x87_mul(fp, angle, angle);
    const x87_t cosine_value = x87_add(fp,
        x87_sub(fp, one, x87_mul(fp, square, x87_load(0.5f))),
        x87_mul(fp, x87_mul(fp, square, square), x87_load(1.0f / 24.0f)));
    *cosine = x87_to_f32(fp, cosine_value);
    *sine = x87_to_f32(fp, x87_mul(fp, cosine_value, impact_friction));
}

static void ivp_x87_rotate3d_impl(x87_fp_t fp, const double rotation[3][3], bool transpose,
                                  x87_vec3_t input, double output[3])
{
    const x87_t vx = input.k[0];
    const x87_t vy = input.k[1];
    const x87_t vz = input.k[2];
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t x = x87_mul(fp, x87_load(transpose ? rotation[0][axis] : rotation[axis][0]), vx);
        const x87_t y = x87_mul(fp, x87_load(transpose ? rotation[1][axis] : rotation[axis][1]), vy);
        const x87_t z = x87_mul(fp, x87_load(transpose ? rotation[2][axis] : rotation[axis][2]), vz);
        output[axis] = x87_to_f64(fp, axis == 0 ? x87_add(fp, x87_add(fp, z, y), x)
                                                : x87_add(fp, x87_add(fp, x, z), y));
    }
}

void ivp_x87_rotate_direction3f(const double rotation[3][3], bool transpose,
                                 const double input[3], double output[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_vec3_t v = x87_load3(input);
    for (int axis = 0; axis < 3; ++axis) {
        const x87_t x = x87_mul(fp, x87_load(transpose ? rotation[0][axis] : rotation[axis][0]), v.k[0]);
        const x87_t y = x87_mul(fp, x87_load(transpose ? rotation[1][axis] : rotation[axis][1]), v.k[1]);
        const x87_t z = x87_mul(fp, x87_load(transpose ? rotation[2][axis] : rotation[axis][2]), v.k[2]);
        /* IVP_U_Float_Point spills the third projection to double before storing it. */
        const x87_t sum = axis == 0 ? x87_add(fp, x87_add(fp, y, z), x)
                                    : x87_add(fp, x87_add(fp, x, y), z);
        output[axis] = (double)x87_to_f32(fp, axis == 2 ? x87_round_f64(fp, sum) : sum);
    }
}

void ivp_x87_rotate3d(const double rotation[3][3], const double local[3], double world[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        double res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            x87_cert_dd_t sum;
            if (!x87_cert_dd_dot3(rotation[axis][0], local[0],
                              rotation[axis][1], local[1],
                              rotation[axis][2], local[2], &sum)) {
                ok = false;
                break;
            }
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) {
                /* Exact zero only when all 3 products are 0; verify sign matches x87. */
                const double p0 = rotation[axis][0] * local[0];
                const double p1 = rotation[axis][1] * local[1];
                const double p2 = rotation[axis][2] * local[2];
                res[axis] = (axis == 0) ? ((p2 + p1) + p0) : ((p0 + p2) + p1);
            } else if (!x87_cert_dd_to_double(sum, &res[axis])) {
                ok = false;
                break;
            }
        }
        if (ok) {
            world[0] = res[0];
            world[1] = res[1];
            world[2] = res[2];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    ivp_x87_rotate3d_impl(fp, rotation, false, x87_load3(local), world);
}

void ivp_x87_inverse_rotate3d(const double rotation[3][3], const double world[3], double local[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        double res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            x87_cert_dd_t sum;
            if (!x87_cert_dd_dot3(rotation[0][axis], world[0],
                              rotation[1][axis], world[1],
                              rotation[2][axis], world[2], &sum)) {
                ok = false;
                break;
            }
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) {
                const double p0 = rotation[0][axis] * world[0];
                const double p1 = rotation[1][axis] * world[1];
                const double p2 = rotation[2][axis] * world[2];
                res[axis] = (axis == 0) ? ((p2 + p1) + p0) : ((p0 + p2) + p1);
            } else if (!x87_cert_dd_to_double(sum, &res[axis])) {
                ok = false;
                break;
            }
        }
        if (ok) {
            local[0] = res[0];
            local[1] = res[1];
            local[2] = res[2];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    ivp_x87_rotate3d_impl(fp, rotation, true, x87_load3(world), local);
}

void ivp_x87_inverse_transform_point3d(const double rotation[3][3], const double origin[3],
                                       const double world[3], double local[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(world[0]) && x87_cert_input_safe(world[1]) && x87_cert_input_safe(world[2]) &&
        x87_cert_input_safe(origin[0]) && x87_cert_input_safe(origin[1]) && x87_cert_input_safe(origin[2])) {
        const x87_cert_dd_t off[3] = {
            x87_cert_dd_sub_f64(x87_cert_dd_exact(world[0]), origin[0]),
            x87_cert_dd_sub_f64(x87_cert_dd_exact(world[1]), origin[1]),
            x87_cert_dd_sub_f64(x87_cert_dd_exact(world[2]), origin[2])
        };
        if (x87_cert_input_safe(off[0].hi) && x87_cert_input_safe(off[1].hi) && x87_cert_input_safe(off[2].hi)) {
            double res[3];
            bool ok = true;
            for (int axis = 0; axis < 3; ++axis) {
                const double r0 = rotation[0][axis], r1 = rotation[1][axis], r2 = rotation[2][axis];
                if (!x87_cert_input_safe(r0) || !x87_cert_input_safe(r1) || !x87_cert_input_safe(r2)) {
                    ok = false;
                    break;
                }
                const x87_cert_dd_t sum = x87_cert_dd_add(
                    x87_cert_dd_add(x87_cert_dd_mul_by_f64(off[2], r2),
                                x87_cert_dd_mul_by_f64(off[1], r1)),
                    x87_cert_dd_mul_by_f64(off[0], r0));
                if (!x87_cert_dd_to_double(sum, &res[axis])) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                local[0] = res[0];
                local[1] = res[1];
                local[2] = res[2];
                return;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_vec3_t offset = {{
        x87_sub(fp, x87_load(world[0]), x87_load(origin[0])),
        x87_sub(fp, x87_load(world[1]), x87_load(origin[1])),
        x87_sub(fp, x87_load(world[2]), x87_load(origin[2]))
    }};
    /* vimult4 accumulates Z, Y, X on every axis, unlike vimult3. */
    for (int i = 0; i < 3; ++i) {
        const x87_vec3_t column = {{x87_load(rotation[0][i]), x87_load(rotation[1][i]), x87_load(rotation[2][i])}};
        local[i] = x87_to_f64(fp, ivp_x87_point_dot(fp, column, offset));
    }
}

static void ivp_x87_rotation_product(const double left[3][3], const double right[3][3], bool transpose,
                                     double output[3][3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        double result[3][3];
        bool ok = true;
        for (int row = 0; row < 3 && ok; ++row) {
            const double lx = left[row][0], ly = left[row][1], lz = left[row][2];
            for (int col = 0; col < 3; ++col) {
                const double rx = transpose ? right[col][0] : right[0][col];
                const double ry = transpose ? right[col][1] : right[1][col];
                const double rz = transpose ? right[col][2] : right[2][col];
                x87_cert_dd_t sum;
                if (!x87_cert_dd_dot3(lx, rx, ly, ry, lz, rz, &sum)) {
                    ok = false;
                    break;
                }
                if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) {
                    const double px = lx * rx, py = ly * ry, pz = lz * rz;
                    result[row][col] = (col == 0) ? ((py + px) + pz) : ((pz + py) + px);
                } else if (!x87_cert_dd_to_double(sum, &result[row][col])) {
                    ok = false;
                    break;
                }
            }
        }
        if (ok) {
            for (int row = 0; row < 3; ++row)
                for (int col = 0; col < 3; ++col)
                    output[row][col] = result[row][col];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    double result[3][3];
    for (int row = 0; row < 3; ++row)
    {
        const x87_t vx = x87_load(left[row][0]);
        const x87_t vy = x87_load(left[row][1]);
        const x87_t vz = x87_load(left[row][2]);
        for (int col = 0; col < 3; ++col)
        {
            const x87_t x = x87_mul(fp, vx, x87_load(transpose ? right[col][0] : right[0][col]));
            const x87_t y = x87_mul(fp, vy, x87_load(transpose ? right[col][1] : right[1][col]));
            const x87_t z = x87_mul(fp, vz, x87_load(transpose ? right[col][2] : right[2][col]));
            const x87_t sum = col == 0 ? x87_add(fp, x87_add(fp, y, x), z) : x87_add(fp, x87_add(fp, z, y), x);
            result[row][col] = x87_to_f64(fp, sum);
        }
    }
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            output[row][col] = result[row][col];
}

void ivp_x87_multiply_rotation3d(const double left[3][3], const double right[3][3], double output[3][3])
{
    ivp_x87_rotation_product(left, right, false, output);
}

void ivp_x87_multiply_transposed_rotation3d(const double left[3][3], const double right[3][3],
                                            double output[3][3])
{
    ivp_x87_rotation_product(left, right, true, output);
}

bool ivp_x87_invert_transform3d(double matrix[3][3], double origin[3], double epsilon)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && x87_cert_input_safe(epsilon) && epsilon >= 0.0) {
        bool safe = true;
        for (int r = 0; r < 3 && safe; ++r)
            for (int c = 0; c < 3; ++c)
                if (!x87_cert_input_safe(matrix[r][c])) { safe = false; break; }
        if (safe) {
            x87_cert_dd_t cof[3][3];
            bool ok = true;
            for (int row = 0; row < 3 && ok; ++row) {
                const int next = (row + 1) % 3, last = (row + 2) % 3;
                for (int col = 0; col < 3; ++col) {
                    const int y = (col + 1) % 3, z = (col + 2) % 3;
                    x87_cert_dd_t c = x87_cert_dd_sub(
                        x87_cert_dd_mul_f64(matrix[next][y], matrix[last][z]),
                        x87_cert_dd_mul_f64(matrix[last][y], matrix[next][z]));
                    if (row != 2 || col != 0) {
                        double cd;
                        if (!x87_cert_dd_to_double(c, &cd)) { ok = false; break; }
                        c = x87_cert_dd_exact(cd);
                    }
                    if (!x87_cert_input_safe(c.hi)) { ok = false; break; }
                    cof[row][col] = c;
                }
            }
            if (ok) {
                x87_cert_dd_t det;
                if (x87_cert_dd_dot3(cof[0][2].hi, matrix[0][2],
                                 cof[0][1].hi, matrix[0][1],
                                 cof[0][0].hi, matrix[0][0], &det)) {
                    const double abs_det = fabs(det.hi + det.lo);
                    const double margin = det.err + X87_CERT_U53_GUARD * (abs_det + epsilon) * 4.0;
                    if (abs_det + margin < epsilon) {
                        return false;
                    }
                    if (abs_det - margin > epsilon) {
                        x87_cert_dd_t inv;
                        if (x87_cert_dd_div_scalar_by_dd(1.0, det, &inv)) {
                            double out_m[3][3];
                            for (int row = 0; row < 3 && ok; ++row) {
                                for (int col = 0; col < 3; ++col) {
                                    const x87_cert_dd_t prod = (row == 2 && col == 0)
                                        ? x87_cert_dd_mul(cof[row][col], inv)
                                        : x87_cert_dd_mul_by_f64(inv, cof[row][col].hi);
                                    if (!x87_cert_dd_to_double(prod, &out_m[col][row])) {
                                        ok = false;
                                        break;
                                    }
                                }
                            }
                            if (ok) {
                                for (int r = 0; r < 3; ++r)
                                    for (int c = 0; c < 3; ++c)
                                        matrix[r][c] = out_m[r][c];
                                double translation[3];
                                ivp_x87_rotate3d((const double (*)[3])matrix, origin, translation);
                                for (int axis = 0; axis < 3; ++axis)
                                    origin[axis] = -translation[axis];
                                return true;
                            }
                        }
                    }
                }
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t cofactors[3][3];
    for (int row = 0; row < 3; ++row)
    {
        const int next = (row + 1) % 3, last = (row + 2) % 3;
        for (int col = 0; col < 3; ++col)
        {
            const int y = (col + 1) % 3, z = (col + 2) % 3;
            x87_t cofactor = x87_sub(fp,
                x87_mul(fp, x87_load(matrix[next][y]), x87_load(matrix[last][z])),
                x87_mul(fp, x87_load(matrix[last][y]), x87_load(matrix[next][z])));
            /* The last row's X cofactor stays extended until the inverse is written. */
            if (row != 2 || col != 0)
                cofactor = x87_round_f64(fp, cofactor);
            cofactors[row][col] = cofactor;
        }
    }
    const x87_t determinant = x87_add(fp, x87_add(fp,
        x87_mul(fp, cofactors[0][2], x87_load(matrix[0][2])),
        x87_mul(fp, cofactors[0][1], x87_load(matrix[0][1]))),
        x87_mul(fp, cofactors[0][0], x87_load(matrix[0][0])));
    const x87_rel_t relation = x87_compare(x87_abs(determinant), x87_load(epsilon));
    if (relation == X87_LESS || relation == X87_UNORDERED)
        return false;

    const x87_t inverse = x87_div(fp, x87_load(1.0), determinant);
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            matrix[col][row] = x87_to_f64(fp, x87_mul(fp, cofactors[row][col], inverse));

    double translation[3];
    ivp_x87_rotate3d((const double (*)[3])matrix, origin, translation);
    for (int axis = 0; axis < 3; ++axis)
        origin[axis] = -translation[axis];
    return true;
}

/* One component of row . point + origin, with the reference's spills; row and
 * origin are loaded by the caller from their element type. */
static x87_t ivp_x87_position_component(x87_fp_t fp, x87_vec3_t row, x87_t origin,
                                        x87_vec3_t point, int axis, bool store_x)
{
    x87_t sum = x87_mul(fp, row.k[0], point.k[0]);
    if (axis != 2)
        sum = x87_round_f64(fp, sum);
    sum = x87_add(fp, x87_mul(fp, row.k[1], point.k[1]), sum);
    if (axis != 2)
        sum = x87_round_f64(fp, sum);
    sum = x87_add(fp, x87_mul(fp, row.k[2], point.k[2]), sum);
    if (store_x && axis == 0)
        sum = x87_round_f64(fp, sum);
    return x87_add(fp, sum, origin);
}

void ivp_x87_cross3r(const ivp_vec3r_t *left, const ivp_vec3r_t *right, ivp_vec3r_t *cross)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe((double)left->k[0]) &&
        x87_cert_input_safe((double)left->k[1]) &&
        x87_cert_input_safe((double)left->k[2]) &&
        x87_cert_input_safe((double)right->k[0]) &&
        x87_cert_input_safe((double)right->k[1]) &&
        x87_cert_input_safe((double)right->k[2])) {
        ivp_real_t res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const int y = (axis + 1) % 3, z = (axis + 2) % 3;
            const x87_cert_dd_t d = x87_cert_dd_sub(
                x87_cert_dd_mul_f64((double)left->k[y], (double)right->k[z]),
                x87_cert_dd_mul_f64((double)right->k[y], (double)left->k[z]));
#ifdef IVP_REAL_DOUBLE
            if (!x87_cert_dd_to_double(d, &res[axis])) { ok = false; break; }
#else
            if (!x87_cert_dd_to_float(d, &res[axis])) { ok = false; break; }
#endif
        }
        if (ok) {
            cross->k[0] = res[0];
            cross->k[1] = res[1];
            cross->k[2] = res[2];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t values[3];
    ivp_x87_cross_extended(fp, x87_load3(left->k), x87_load3(right->k), false, values);
    for (int axis = 0; axis < 3; ++axis)
        x87_store(fp, &cross->k[axis], values[axis]);
}

ivp_real_t ivp_x87_edge_contact_fraction(const ivp_vec3r_t *normal, const ivp_vec3r_t *first,
                                         const ivp_vec3r_t *last, const ivp_vec3r_t *point)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_vec3_t n = x87_load3(normal->k);
    const x87_t a = ivp_x87_point_dot(fp, n, x87_load3(first->k));
    const x87_t b = ivp_x87_point_dot(fp, n, x87_load3(last->k));
    const x87_t position = ivp_x87_point_dot(fp, n, x87_load3(point->k));
    const x87_t inv_span = x87_div(fp, x87_load(1.0), x87_sub(fp, a, b));
    ivp_real_t fraction;
    x87_store(fp, &fraction, x87_mul(fp, x87_sub(fp, a, position), inv_span));
    return fraction;
}

void ivp_x87_advance_position(const ivp_vec3r_t *position, const ivp_vec3r_t *velocity,
                              double elapsed, ivp_vec3r_t *out)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && x87_cert_input_safe(elapsed)) {
        ivp_real_t res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const double p = (double)position->k[axis];
            const double v = (double)velocity->k[axis];
            if (!x87_cert_input_safe(p) || !x87_cert_input_safe(v)) { ok = false; break; }
            if (v == 0.0 || elapsed == 0.0) {
                res[axis] = (ivp_real_t)(p + v * elapsed);
                continue;
            }
            const x87_cert_dd_t sum = x87_cert_dd_add_f64(x87_cert_dd_mul_f64(v, elapsed), p);
#ifdef IVP_REAL_DOUBLE
            if (!x87_cert_dd_to_double(sum, &res[axis])) { ok = false; break; }
#else
            if (!x87_cert_dd_to_float(sum, &res[axis])) { ok = false; break; }
#endif
        }
        if (ok) {
            out->k[0] = res[0];
            out->k[1] = res[1];
            out->k[2] = res[2];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t dt = x87_load(elapsed);
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t displacement = x87_mul(fp, x87_load(velocity->k[axis]), dt);
        x87_store(fp, &out->k[axis], x87_add(fp, x87_load(position->k[axis]), displacement));
    }
}

void ivp_x87_interpolate_point(const ivp_vec3r_t *first, const ivp_vec3r_t *last, ivp_real_t fraction,
                               ivp_vec3r_t *out)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t t = x87_load(fraction);
    const x87_t s = x87_sub(fp, x87_load(1.0), t);
    for (int axis = 0; axis < 3; ++axis)
    {
        x87_t a = x87_mul(fp, s, x87_load(first->k[axis]));
        x87_t b = x87_mul(fp, t, x87_load(last->k[axis]));
        if (axis == 2)
        {
            a = x87_round_f64(fp, a);
            b = x87_round_f64(fp, b);
        }
        x87_store(fp, &out->k[axis], x87_add(fp, a, b));
    }
}

#if IVP_X87_CERT_FAST
static inline bool ivp_x87_cert_pos_component(const double row[3], double origin,
                                              const double p[3], int axis, bool store_x, double *out)
{
    if (!x87_cert_input_safe(row[0]) || !x87_cert_input_safe(row[1]) ||
        !x87_cert_input_safe(row[2]) || !x87_cert_input_safe(origin)) {
        return false;
    }
    if (axis == 2) {
        x87_cert_dd_t sum;
        if (!x87_cert_dd_dot3(row[0], p[0], row[1], p[1], row[2], p[2], &sum)) return false;
        return x87_cert_dd_to_double(x87_cert_dd_add_f64(sum, origin), out);
    }
    const x87_cert_dd_t m0 = x87_cert_dd_mul_f64(row[0], p[0]);
    double s0;
    if (row[0] == 0.0 || p[0] == 0.0) {
        s0 = row[0] * p[0];
    } else if (!x87_cert_dd_to_double(m0, &s0)) {
        return false;
    }
    const x87_cert_dd_t m1 = x87_cert_dd_mul_f64(row[1], p[1]);
    const x87_cert_dd_t a1 = x87_cert_dd_add_f64(m1, s0);
    double s1;
    if (row[1] == 0.0 || p[1] == 0.0) {
        s1 = (row[1] * p[1]) + s0;
    } else if (!x87_cert_dd_to_double(a1, &s1)) {
        return false;
    }
    const x87_cert_dd_t m2 = x87_cert_dd_mul_f64(row[2], p[2]);
    x87_cert_dd_t a2 = x87_cert_dd_add_f64(m2, s1);
    if (store_x && axis == 0) {
        double s2;
        if (row[2] == 0.0 || p[2] == 0.0) {
            s2 = (row[2] * p[2]) + s1;
        } else if (!x87_cert_dd_to_double(a2, &s2)) {
            return false;
        }
        a2 = x87_cert_dd_exact(s2);
    }
    return x87_cert_dd_to_double(x87_cert_dd_add_f64(a2, origin), out);
}
#endif

void ivp_x87_transform_point3d(const double rotation[3][3], const double origin[3],
                               const double point[3], double out[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(point[0]) && x87_cert_input_safe(point[1]) && x87_cert_input_safe(point[2])) {
        double res[3];
        if (ivp_x87_cert_pos_component(rotation[0], origin[0], point, 0, true, &res[0]) &&
            ivp_x87_cert_pos_component(rotation[1], origin[1], point, 1, true, &res[1]) &&
            ivp_x87_cert_pos_component(rotation[2], origin[2], point, 2, true, &res[2])) {
            out[0] = res[0];
            out[1] = res[1];
            out[2] = res[2];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_vec3_t local = x87_load3(point);
    for (int axis = 0; axis < 3; ++axis)
        out[axis] = x87_to_f64(fp, ivp_x87_position_component(fp, x87_load3(rotation[axis]),
                                                             x87_load(origin[axis]), local, axis, true));
}

#ifdef IVP_REAL_DOUBLE
static void ivp_x87_rotate_direction(x87_fp_t fp, const ivp_mat3r_t *rotation,
                                     const ivp_vec3r_t *direction, ivp_vec3r_t *world)
{
    const x87_vec3_t local = x87_load3(direction->k);
    for (int axis = 0; axis < 3; ++axis)
    {
        const double *row = rotation->rows[axis].k;
        const x87_t x = x87_mul(fp, local.k[0], x87_load(row[0]));
        const x87_t y = x87_mul(fp, local.k[1], x87_load(row[1]));
        const x87_t z = x87_mul(fp, local.k[2], x87_load(row[2]));
        world->k[axis] = x87_to_f64(fp, axis == 0 ? x87_add(fp, x87_add(fp, z, y), x) :
                                                    x87_add(fp, x87_add(fp, x, z), y));
    }
}

double ivp_x87_edge_face_projection(const ivp_mat3r_t *edge_rotation, const ivp_vec3r_t *edge,
                                    const ivp_mat3r_t *face_rotation, const ivp_vec3r_t *normal)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    ivp_vec3r_t world_edge, world_normal;
    ivp_x87_rotate_direction(fp, edge_rotation, edge, &world_edge);
    ivp_x87_rotate_direction(fp, face_rotation, normal, &world_normal);
    return x87_to_f64(fp, ivp_x87_point_dot(fp, x87_load3(world_edge.k), x87_load3(world_normal.k)));
}

static void ivp_x87_transform_edge(x87_fp_t fp, const ivp_transform_r_t *transform,
                                   const ivp_vec3r_t edge[2], ivp_vec3r_t *point, ivp_vec3r_t *direction)
{
    const x87_vec3_t local = x87_load3(edge[0].k);
    for (int axis = 0; axis < 3; ++axis)
        point->k[axis] = x87_to_f64(fp, ivp_x87_position_component(
            fp, x87_load3(transform->rot.rows[axis].k), x87_load(transform->pos.k[axis]), local, axis, true));
    ivp_x87_rotate_direction(fp, &transform->rot, &edge[1], direction);
}

void ivp_x87_edge_interval(const double normal[3], const double a[3], const double b[3],
                            const double point[3], float checks[2])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t start = ivp_x87_dot_xyz(fp, normal, a);
    const x87_t end = ivp_x87_dot_xyz(fp, normal, b);
    const x87_t position = ivp_x87_dot_xyz(fp, normal, point);
    const x87_t span = x87_sub(fp, start, end);
    checks[0] = (float)x87_to_f64(fp, x87_mul(fp, x87_sub(fp, start, position), span));
    checks[1] = (float)x87_to_f64(fp, x87_mul(fp, x87_sub(fp, position, end), span));
}

bool ivp_x87_improve_edge_gradient(const double edge[3], const double normal[3],
                                    bool maximize, double *best)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t projection = ivp_x87_dot_xyz(fp, edge, normal);
    const x87_rel_t better = maximize ? X87_GREATER : X87_LESS;
    if (x87_compare(projection, x87_load(0.0)) != better)
        return false;
    const float square = x87_to_f32(fp, ivp_x87_point_square(fp, x87_load3(edge)));
    const x87_t gradient = x87_mul(fp, projection, ivp_x87_isqrt(fp, x87_load(square), 2));
    if (x87_compare(gradient, x87_load(*best)) != better)
        return false;
    *best = x87_to_f64(fp, gradient);
    return true;
}

float ivp_x87_edge_side(const double direction[3], const double normal[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return x87_to_f32(fp, ivp_x87_dot_xyz(fp, direction, normal));
}

double ivp_x87_point_distance(const double a[3], const double b[3], const double direction[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t delta[3], projection[3];
    for (int i = 0; i < 3; ++i) {
        delta[i] = x87_sub(fp, x87_load(b[i]), x87_load(a[i]));
        projection[i] = x87_mul(fp, delta[i], x87_load(direction[i]));
    }
    const x87_t square = x87_round_f64(fp, x87_add(fp, x87_add(fp,
        ivp_x87_square(fp, delta[1]), ivp_x87_square(fp, delta[2])), ivp_x87_square(fp, delta[0])));
    const x87_t linear = x87_mul(fp, x87_add(fp, x87_add(fp, projection[1], projection[2]),
                                             projection[0]), x87_load(1.2f));
    return x87_to_f64(fp, x87_compare(x87_mul(fp, x87_abs(linear), linear), square) == X87_LESS
        ? linear : x87_sqrt(fp, square));
}

double ivp_x87_edge_projection(const double p[3], const double k[3], const double direction[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t projection[3];
    for (int i = 0; i < 3; ++i)
        projection[i] = x87_mul(fp, x87_sub(fp, x87_load(k[i]), x87_load(p[i])), x87_load(direction[i]));
    return x87_to_f64(fp, x87_add(fp, x87_add(fp, projection[0], projection[1]), projection[2]));
}

void ivp_x87_edge_perpendicular(const double p[3], const double k[3], const double direction[3],
                                 double normal[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_round_f64(fp, x87_sub(fp, x87_load(p[0]), x87_load(k[0])));
    const x87_t y = x87_round_f64(fp, x87_sub(fp, x87_load(p[1]), x87_load(k[1])));
    const x87_t dz = x87_sub(fp, x87_load(p[2]), x87_load(k[2]));
    const x87_t z = x87_round_f64(fp, dz);
    const x87_t vx = x87_load(direction[0]), vy = x87_load(direction[1]), vz = x87_load(direction[2]);
    /* Only the first component uses the unrounded Z difference. */
    const x87_t cx = x87_sub(fp, x87_mul(fp, dz, vy), x87_mul(fp, vz, y));
    const x87_t cy = x87_round_f64(fp, x87_sub(fp, x87_mul(fp, vz, x), x87_mul(fp, z, vx)));
    const x87_t cz = x87_round_f64(fp, x87_sub(fp, x87_mul(fp, y, vx), x87_mul(fp, vy, x)));
    normal[0] = x87_to_f64(fp, x87_sub(fp, x87_mul(fp, cy, vz), x87_mul(fp, cz, vy)));
    normal[1] = x87_to_f64(fp, x87_sub(fp, x87_mul(fp, cz, vx), x87_round_f64(fp, x87_mul(fp, vz, cx))));
    normal[2] = x87_to_f64(fp, x87_sub(fp, x87_mul(fp, cx, vy), x87_mul(fp, cy, vx)));
}

double ivp_x87_point_edge_distance(const double cross[3], const double normal[3], double offset)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t distance = x87_sqrt(fp, ivp_x87_point_square(fp, x87_load3(cross)));
    const x87_t plane = x87_add(fp, ivp_x87_dot_xyz(fp, cross, normal), x87_load(offset));
    return x87_to_f64(fp, x87_compare(plane, distance) == X87_LESS ? plane : distance);
}

double ivp_x87_edge_edge_separation(const ivp_transform_r_t *first_transform, const ivp_vec3r_t first_edge[2],
                                    const ivp_transform_r_t *second_transform, const ivp_vec3r_t second_edge[2],
                                    double orientation)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    ivp_vec3r_t first_point, first_direction, second_point, second_direction;
    ivp_x87_transform_edge(fp, first_transform, first_edge, &first_point, &first_direction);
    ivp_x87_transform_edge(fp, second_transform, second_edge, &second_point, &second_direction);
    x87_t cross[3];
    ivp_x87_cross_extended(fp, x87_load3(first_direction.k), x87_load3(second_direction.k), false, cross);
    ivp_vec3r_t normal;
    for (int axis = 0; axis < 3; ++axis)
        normal.k[axis] = x87_to_f64(fp, cross[axis]);

    const x87_vec3_t n = x87_load3(normal.k);
    const x87_t first_projection = ivp_x87_dot_xyz(fp, normal.k, first_point.k);
    const x87_t second_projection = ivp_x87_dot_xyz(fp, normal.k, second_point.k);
    const x87_t gap = x87_sub(fp, first_projection, second_projection);
    const float square = x87_to_f32(fp, ivp_x87_point_square(fp, n));
    const x87_t inverse_length = x87_round_f64(fp, ivp_x87_isqrt(fp, x87_load(square), 2));
    return x87_to_f64(fp, x87_mul(fp, x87_mul(fp, gap, inverse_length), x87_load(orientation)));
}

double ivp_x87_point_plane_separation(const ivp_transform_r_t *point_transform,
                                      const ivp_vec3r_t *point, const ivp_transform_r_t *plane_transform,
                                      const ivp_vec3r_t *plane_point, const ivp_vec3r_t *plane_normal)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_vec3_t local_point = x87_load3(point->k);
    const x87_vec3_t local_plane = x87_load3(plane_point->k);
    x87_t projection[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t world_point = x87_round_f64(fp, ivp_x87_position_component(
            fp, x87_load3(point_transform->rot.rows[axis].k), x87_load(point_transform->pos.k[axis]),
            local_point, axis, true));
        const double *row = plane_transform->rot.rows[axis].k;
        x87_t world_plane = ivp_x87_position_component(
            fp, x87_load3(row), x87_load(plane_transform->pos.k[axis]), local_plane, axis, false);
        if (axis != 2)
            world_plane = x87_round_f64(fp, world_plane);
        x87_t difference = x87_sub(fp, world_point, world_plane);
        /* The Z projection uses the unrounded plane coordinate and displacement. */
        if (axis != 2)
            difference = x87_round_f64(fp, difference);
        const x87_t x = x87_mul(fp, x87_load(row[0]), x87_load(plane_normal->k[0]));
        const x87_t y = x87_mul(fp, x87_load(row[1]), x87_load(plane_normal->k[1]));
        const x87_t z = x87_mul(fp, x87_load(row[2]), x87_load(plane_normal->k[2]));
        const x87_t normal = x87_round_f64(
            fp, axis == 2 ? x87_add(fp, x87_add(fp, y, x), z) : x87_add(fp, x87_add(fp, x, z), y));
        projection[axis] = x87_mul(fp, difference, normal);
    }
    return x87_to_f64(fp, x87_add(fp, x87_add(fp, projection[2], projection[1]), projection[0]));
}
#endif

void ivp_x87_transform_mesh_vertex(const ivp_transform_r_t *transform, const ivp_vec3f_t *vertex,
                                   ivp_vec3r_t *out)
{
#if IVP_X87_CERT_FAST && defined(IVP_REAL_DOUBLE)
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(vertex->k[0]) && x87_cert_input_safe_f32(vertex->k[1]) && x87_cert_input_safe_f32(vertex->k[2])) {
        const double p[3] = {
            (double)vertex->k[0],
            (double)vertex->k[1],
            (double)vertex->k[2]
        };
        double res[3];
        if (ivp_x87_cert_pos_component(transform->rot.rows[0].k, transform->pos.k[0], p, 0, true, &res[0]) &&
            ivp_x87_cert_pos_component(transform->rot.rows[1].k, transform->pos.k[1], p, 1, true, &res[1]) &&
            ivp_x87_cert_pos_component(transform->rot.rows[2].k, transform->pos.k[2], p, 2, true, &res[2])) {
            out->k[0] = res[0];
            out->k[1] = res[1];
            out->k[2] = res[2];
            return;
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_vec3_t local = x87_load3(vertex->k);
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t value = ivp_x87_position_component(
            fp, x87_load3(transform->rot.rows[axis].k), x87_load(transform->pos.k[axis]), local, axis, true);
        x87_store(fp, &out->k[axis], value);
    }
}

/* The world position is stored before subtracting the target origin. Keep the
 * translated direction wide through the inverse rotation. */
void ivp_x87_transform_collision_point(const ivp_vec3f_t *point,
                                       const ivp_transform_r_t *source, const ivp_transform_r_t *target,
                                       ivp_vec3r_t *out)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_vec3_t local = x87_load3(point->k);
    x87_t translated[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t world = ivp_x87_position_component(
            fp, x87_load3(source->rot.rows[axis].k), x87_load(source->pos.k[axis]), local, axis, false);
        translated[axis] = x87_sub(fp, x87_round_f64(fp, world), x87_load(target->pos.k[axis]));
    }
    for (int axis = 0; axis < 3; ++axis)
    {
        const x87_t x = x87_mul(fp, x87_load(target->rot.rows[0].k[axis]), translated[0]);
        const x87_t y = x87_mul(fp, x87_load(target->rot.rows[1].k[axis]), translated[1]);
        const x87_t z = x87_mul(fp, x87_load(target->rot.rows[2].k[axis]), translated[2]);
        out->k[axis] = (ivp_real_t)x87_to_f64(fp, x87_add(fp, x87_add(fp, z, y), x));
    }
}

float ivp_x87_quat_rotation_axis(const ivp_vec3r_t *rotation, const ivp_mat3r_t *to_world,
                                 float inverse_step, ivp_vec3f_t *world_axis)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe_f32(inverse_step) &&
        x87_cert_input_safe((double)rotation->k[0]) &&
        x87_cert_input_safe((double)rotation->k[1]) &&
        x87_cert_input_safe((double)rotation->k[2])) {
        /* Certified-f64: outputs are binary32 and isqrt(steps=3) has full 64-bit accuracy. */
        const double x = (double)rotation->k[0];
        const double y = (double)rotation->k[1];
        const double z = (double)rotation->k[2];
        const double sq = (x * x + y * y) + z * z;
        const double sq_err = (6.0 * X87_CERT_U53_GUARD) * sq;
        if (sq + sq_err < IVP_REF_DOUBLE_EPS * (1.0 - 1.0e-6)) {
            world_axis->k[0] = 1.0f;
            world_axis->k[1] = 0.0f;
            world_axis->k[2] = 0.0f;
            return 0.0f;
        }
        if (sq - sq_err > IVP_REF_DOUBLE_EPS * (1.0 + 1.0e-6) &&
            sq >= X87_CERT_F64_IN_MIN && sq <= X87_CERT_F64_IN_MAX) {
            const double inv = 1.0 / sqrt(sq);
            const double inv_rel = 12.0 * X87_CERT_U53_GUARD;
            const double angle = inv * sq; /* >= 0 */
            const double a2 = angle * angle;
            const double a3 = a2 * angle;
            const double poly = ((a3 * a2) * (double)0.40414f
                              + a3 * (double)(1.0f / 6.0f)) + angle;
            const double omega2 = (poly * (double)inverse_step) * 2.0;
            /* Conservative bound on polynomial + inv_step error (< 1e-13 * |omega2| << ulp32). */
            const double omega_err = (fabs(omega2) + 1.0e-30) * (128.0 * X87_CERT_U53_GUARD * (1.0 + a2 * a2));
            float out_omega, out_axis[3];
            bool ok = x87_cert_to_float(omega2, omega_err, &out_omega);
            for (int axis = 0; axis < 3 && ok; ++axis) {
                const ivp_vec3r_t *row = &to_world->rows[axis];
                const double r0 = (double)row->k[0];
                const double r1 = (double)row->k[1];
                const double r2 = (double)row->k[2];
                if (!x87_cert_input_safe(r0) || !x87_cert_input_safe(r1) || !x87_cert_input_safe(r2)) {
                    ok = false;
                    break;
                }
                const double px = r0 * x, py = r1 * y, pz = r2 * z;
                const double comp = (axis == 0) ? ((pz + py) + px) : ((px + pz) + py);
                const double cmag = fabs(px) + fabs(py) + fabs(pz);
                const double val = comp * inv;
                const double val_err = (cmag == 0.0) ? 0.0
                    : (16.0 * X87_CERT_U53_GUARD * cmag + inv_rel * fabs(comp)) * inv
                      + (2.0 * X87_CERT_U53_GUARD) * fabs(val);
                if (!x87_cert_to_float(val, val_err, &out_axis[axis])) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                world_axis->k[0] = out_axis[0];
                world_axis->k[1] = out_axis[1];
                world_axis->k[2] = out_axis[2];
                return out_omega;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_load(rotation->k[0]), y = x87_load(rotation->k[1]), z = x87_load(rotation->k[2]);
    const x87_t square = x87_add(fp, x87_add(fp, ivp_x87_square(fp, x), ivp_x87_square(fp, y)),
                                 ivp_x87_square(fp, z));
    if (x87_compare(square, x87_load(IVP_REF_DOUBLE_EPS)) != X87_GREATER)
    {
        world_axis->k[0] = 1.0f;
        world_axis->k[1] = 0.0f;
        world_axis->k[2] = 0.0f;
        return 0.0f;
    }

    const x87_t inverse = ivp_x87_isqrt(fp, square, 3);
    const x87_t angle = x87_mul(fp, inverse, x87_round_f64(fp, square));
    const x87_t angle_squared = ivp_x87_square(fp, angle);
    const x87_t angle_cubed = x87_mul(fp, angle_squared, angle);
    const x87_t polynomial = x87_add(fp, x87_add(fp,
        x87_mul(fp, x87_mul(fp, angle_cubed, angle_squared), x87_load(0.40414f)),
        x87_mul(fp, angle_cubed, x87_load(1.0f / 6.0f))), angle);
    const x87_t omega = x87_mul(fp, polynomial, x87_load(inverse_step));

    for (int axis = 0; axis < 3; ++axis)
    {
        const ivp_vec3r_t *row = &to_world->rows[axis];
        const x87_t px = x87_mul(fp, x87_load(row->k[0]), x);
        const x87_t py = x87_mul(fp, x87_load(row->k[1]), y);
        const x87_t pz = x87_mul(fp, x87_load(row->k[2]), z);
        const x87_t component = axis == 0 ? x87_add(fp, x87_add(fp, pz, py), px)
            : x87_round_f64(fp, x87_add(fp, x87_add(fp, px, pz), py));
        world_axis->k[axis] = x87_to_f32(fp, x87_mul(fp, component, inverse));
    }

    return x87_to_f32(fp, x87_add(fp, omega, omega));
}

/* ivp_x87_quat_normalize in the given arithmetic, without the certified path. */
static bool ivp_x87_quat_normalize_fp(x87_fp_t fp, double rotation[4])
{
    const x87_t x = ivp_x87_square(fp, x87_load(rotation[0]));
    const x87_t y = ivp_x87_square(fp, x87_load(rotation[1]));
    const x87_t z = ivp_x87_square(fp, x87_load(rotation[2]));
    const x87_t w = ivp_x87_square(fp, x87_load(rotation[3]));
    const x87_t square = x87_add(fp, x87_add(fp, x87_add(fp, x, y), z), w);
    if (x87_compare(square, x87_load(IVP_REF_DOUBLE_EPS)) != X87_GREATER)
        return false;

    const x87_t inverse = x87_div(fp, x87_load(1.0), x87_sqrt(fp, square));
    for (int i = 0; i < 4; ++i)
        rotation[i] = x87_to_f64(fp, x87_mul(fp, x87_load(rotation[i]), inverse));
    return true;
}

void ivp_x87_quat_fast_normalize(double rotation[4])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t one = x87_load(1.0), half = x87_load(0.5);
    const x87_t tolerance = x87_load(IVP_REF_DOUBLE_RES);
    const x87_t square = x87_round_f64(fp, x87_add(fp, ivp_x87_point_square(fp, x87_load3(rotation)),
                                                   ivp_x87_square(fp, x87_load(rotation[3]))));
    if (x87_compare(x87_abs(x87_sub(fp, one, square)), tolerance) != X87_GREATER)
        return;
    x87_t factor = x87_sub(fp, x87_load(1.5), x87_mul(fp, half, square));
    x87_t previous = factor;
    for (int i = 0; i < 200; ++i) {
        const x87_t residual = x87_sub(fp, one, x87_mul(fp, ivp_x87_square(fp, factor), square));
        if (i && x87_compare(x87_abs(residual), tolerance) != X87_GREATER)
            break;
        const x87_t next = x87_add(fp, factor, x87_mul(fp, half, residual));
        /* Reduced precision can repeat a factor or alternate between two. */
        if (x87_compare(next, factor) == X87_EQUAL || x87_compare(next, previous) == X87_EQUAL)
            break;
        previous = factor;
        factor = next;
    }
    for (int i = 0; i < 4; ++i)
        rotation[i] = x87_to_f64(fp, x87_mul(fp, x87_load(rotation[i]), factor));
}

bool ivp_x87_quat_normalize(double rotation[4])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        x87_cert_dd_t sq, root;
        if (x87_cert_dd_dot4(rotation[0], rotation[0], rotation[1], rotation[1],
                         rotation[2], rotation[2], rotation[3], rotation[3], &sq)) {
            if (sq.hi - sq.err > IVP_REF_DOUBLE_EPS && x87_cert_dd_sqrt(sq, &root)) {
                x87_cert_dd_t inv_dd;
                if (x87_cert_dd_div_scalar_by_dd(1.0, root, &inv_dd) &&
                    x87_cert_input_safe(inv_dd.hi)) {
                    double out[4];
                    bool ok = true;
                    for (int i = 0; i < 4; ++i) {
                        if (rotation[i] == 0.0) {
                            out[i] = rotation[i] * inv_dd.hi;
                        } else if (!x87_cert_dd_to_double(x87_cert_dd_mul_by_f64(inv_dd, rotation[i]), &out[i])) {
                            ok = false;
                            break;
                        }
                    }
                    if (ok) {
                        rotation[0] = out[0];
                        rotation[1] = out[1];
                        rotation[2] = out[2];
                        rotation[3] = out[3];
                        return true;
                    }
                }
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    return ivp_x87_quat_normalize_fp(fp, rotation);
}

#if IVP_X87_CERT_FAST && defined(IVP_REAL_DOUBLE)
/* a * b; a zero factor gives the hardware product (and its sign). */
static inline bool ivp_x87_cert_prod_d(double a, double b, double *out)
{
    if (a == 0.0 || b == 0.0) { *out = a * b; return true; }
    return x87_cert_dd_to_double(x87_cert_dd_mul_f64(a, b), out);
}

/* 1 - (a + b). */
static inline bool ivp_x87_cert_1_sub_sum(double a, double b, double *out)
{
    const x87_cert_dd_t s = x87_cert_dd_add_f64(x87_cert_dd_exact(a), b);
    return x87_cert_dd_to_double(x87_cert_dd_sub(x87_cert_dd_exact(1.0), s), out);
}

/* a - b; equal operands give the hardware difference (and its sign). */
static inline bool ivp_x87_cert_sub(double a, double b, double *out)
{
    if (a == b) { *out = a - b; return true; }
    return x87_cert_dd_to_double(x87_cert_dd_sub_f64(x87_cert_dd_exact(a), b), out);
}

/* a + b; two zeros give the hardware sum (and its sign). */
static inline bool ivp_x87_cert_add(double a, double b, double *out)
{
    if (a == 0.0 && b == 0.0) { *out = a + b; return true; }
    return x87_cert_dd_to_double(x87_cert_dd_add_f64(x87_cert_dd_exact(a), b), out);
}
#endif

void ivp_x87_quat_to_mat3(const double rotation[4], ivp_mat3r_t *matrix)
{
#if IVP_X87_CERT_FAST && defined(IVP_REAL_DOUBLE)
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(rotation[0]) && x87_cert_input_safe(rotation[1]) &&
        x87_cert_input_safe(rotation[2]) && x87_cert_input_safe(rotation[3])) {
        const double x = rotation[0], y = rotation[1], z = rotation[2], w = rotation[3];
        const double x2 = x + x, y2 = y + y, z2 = z + z; /* exact exponent +1 */
        double xx, xy, xz, yy, yz, zz, wx, wy;
        if (ivp_x87_cert_prod_d(x2, x, &xx) && ivp_x87_cert_prod_d(y2, x, &xy) &&
            ivp_x87_cert_prod_d(z2, x, &xz) && ivp_x87_cert_prod_d(y2, y, &yy) &&
            ivp_x87_cert_prod_d(z2, y, &yz) && ivp_x87_cert_prod_d(z2, z, &zz) &&
            ivp_x87_cert_prod_d(x2, w, &wx) && ivp_x87_cert_prod_d(y2, w, &wy)) {
            const x87_cert_dd_t wz = x87_cert_dd_mul_f64(z2, w);
            double m[9];
            if (ivp_x87_cert_1_sub_sum(zz, yy, &m[0]) &&
                x87_cert_dd_to_double(x87_cert_dd_sub(x87_cert_dd_exact(xy), wz), &m[1]) &&
                ivp_x87_cert_add(wy, xz, &m[2]) &&
                x87_cert_dd_to_double(x87_cert_dd_add_f64(wz, xy), &m[3]) &&
                ivp_x87_cert_1_sub_sum(zz, xx, &m[4]) &&
                ivp_x87_cert_sub(yz, wx, &m[5]) &&
                ivp_x87_cert_sub(xz, wy, &m[6]) &&
                ivp_x87_cert_add(wx, yz, &m[7]) &&
                ivp_x87_cert_1_sub_sum(yy, xx, &m[8])) {
                matrix->rows[0].k[0] = m[0]; matrix->rows[0].k[1] = m[1]; matrix->rows[0].k[2] = m[2];
                matrix->rows[1].k[0] = m[3]; matrix->rows[1].k[1] = m[4]; matrix->rows[1].k[2] = m[5];
                matrix->rows[2].k[0] = m[6]; matrix->rows[2].k[1] = m[7]; matrix->rows[2].k[2] = m[8];
                return;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x = x87_load(rotation[0]), y = x87_load(rotation[1]);
    const x87_t z = x87_load(rotation[2]), w = x87_load(rotation[3]);
    const x87_t one = x87_load(1.0);
    const x87_t x2 = x87_round_f64(fp, x87_add(fp, x, x));
    const x87_t y2 = x87_round_f64(fp, x87_add(fp, y, y));
    const x87_t z2 = x87_add(fp, z, z);
    const x87_t xx = x87_round_f64(fp, x87_mul(fp, x2, x));
    const x87_t xy = x87_round_f64(fp, x87_mul(fp, y2, x));
    const x87_t xz = x87_round_f64(fp, x87_mul(fp, z2, x));
    const x87_t yy = x87_round_f64(fp, x87_mul(fp, y2, y));
    const x87_t yz = x87_round_f64(fp, x87_mul(fp, z2, y));
    const x87_t zz = x87_round_f64(fp, x87_mul(fp, z2, z));
    const x87_t wx = x87_round_f64(fp, x87_mul(fp, x2, w));
    const x87_t wy = x87_round_f64(fp, x87_mul(fp, y2, w));
    const x87_t wz = x87_mul(fp, z2, w);
    matrix->rows[0].k[0] = (ivp_real_t)x87_to_f64(fp, x87_sub(fp, one, x87_add(fp, zz, yy)));
    matrix->rows[0].k[1] = (ivp_real_t)x87_to_f64(fp, x87_sub(fp, xy, wz));
    matrix->rows[0].k[2] = (ivp_real_t)x87_to_f64(fp, x87_add(fp, wy, xz));
    matrix->rows[1].k[0] = (ivp_real_t)x87_to_f64(fp, x87_add(fp, wz, xy));
    matrix->rows[1].k[1] = (ivp_real_t)x87_to_f64(fp, x87_sub(fp, one, x87_add(fp, zz, xx)));
    matrix->rows[1].k[2] = (ivp_real_t)x87_to_f64(fp, x87_sub(fp, yz, wx));
    matrix->rows[2].k[0] = (ivp_real_t)x87_to_f64(fp, x87_sub(fp, xz, wy));
    matrix->rows[2].k[1] = (ivp_real_t)x87_to_f64(fp, x87_add(fp, wx, yz));
    matrix->rows[2].k[2] = (ivp_real_t)x87_to_f64(fp, x87_sub(fp, one, x87_add(fp, yy, xx)));
}

/* The quaternion of a rotation matrix. The elements are only loaded into
 * registers and compared with each other, so a binary32 matrix may be passed
 * as an exact double copy. */
static void ivp_x87_quat_from_rotation(x87_fp_t fp, const double m[3][3], double rotation[4])
{
    const x87_t zero = x87_load(0.0), one = x87_load(1.0), half = x87_load(0.5);
    x87_t element[3][3];
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            element[row][column] = x87_load(m[row][column]);
    const x87_t trace = x87_add(fp, x87_add(fp, element[2][2], element[0][0]), element[1][1]);
    if (x87_compare(trace, zero) == X87_GREATER)
    {
        const x87_t root = x87_sqrt(fp, x87_add(fp, trace, one));
        const x87_t scale = x87_div(fp, half, root);
        rotation[3] = x87_to_f64(fp, x87_mul(fp, root, half));
        rotation[0] = x87_to_f64(fp, x87_mul(fp, x87_sub(fp, element[2][1], element[1][2]), scale));
        rotation[1] = x87_to_f64(fp, x87_mul(fp, x87_sub(fp, element[0][2], element[2][0]), scale));
        rotation[2] = x87_to_f64(fp, x87_mul(fp, x87_sub(fp, element[1][0], element[0][1]), scale));
    }
    else
    {
        const int next[3] = {1, 2, 0};
        int i = m[1][1] > m[0][0] ? 1 : 0;
        if (m[2][2] > m[i][i])
            i = 2;
        const int j = next[i], k = next[j];
        const x87_t root = x87_sqrt(fp, x87_add(fp,
            x87_sub(fp, element[i][i], x87_add(fp, element[k][k], element[j][j])), one));
        const x87_rel_t relation = x87_compare(root, zero);
        const x87_t scale = relation == X87_EQUAL ||
            relation == X87_UNORDERED ? root : x87_div(fp, half, root);
        rotation[i] = x87_to_f64(fp, x87_mul(fp, root, half));
        rotation[3] = x87_to_f64(fp, x87_mul(fp, x87_sub(fp, element[k][j], element[j][k]), scale));
        rotation[j] = x87_to_f64(fp, x87_mul(fp, x87_add(fp, element[j][i], element[i][j]), scale));
        rotation[k] = x87_to_f64(fp, x87_mul(fp, x87_add(fp, element[k][i], element[i][k]), scale));
    }
    ivp_x87_quat_normalize_fp(fp, rotation);
}

#if IVP_X87_CERT_FAST
static bool ivp_x87_cert_quat_from_rotation(const double m[3][3], double rotation[4])
{
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            if (!x87_cert_input_safe(m[r][c])) return false;
        }
    }
    const x87_cert_dd_t trace = x87_cert_dd_add_f64(
        x87_cert_dd_add_f64(x87_cert_dd_exact(m[2][2]), m[0][0]), m[1][1]);
    double raw[4];
    if (trace.hi - fabs(trace.lo) - trace.err > 0.0) {
        x87_cert_dd_t root, scale;
        if (!x87_cert_dd_sqrt(x87_cert_dd_add_f64(trace, 1.0), &root) ||
            !x87_cert_dd_div_scalar_by_dd(0.5, root, &scale)) {
            return false;
        }
        const x87_cert_dd_t d0 = x87_cert_dd_sub_f64(x87_cert_dd_exact(m[2][1]), m[1][2]);
        const x87_cert_dd_t d1 = x87_cert_dd_sub_f64(x87_cert_dd_exact(m[0][2]), m[2][0]);
        const x87_cert_dd_t d2 = x87_cert_dd_sub_f64(x87_cert_dd_exact(m[1][0]), m[0][1]);
        if (!x87_cert_input_safe(d0.hi) || !x87_cert_input_safe(d1.hi) || !x87_cert_input_safe(d2.hi)) {
            return false;
        }
        if (!x87_cert_dd_to_double(x87_cert_dd_mul_by_f64(root, 0.5), &raw[3]) ||
            !x87_cert_dd_to_double(x87_cert_dd_mul(d0, scale), &raw[0]) ||
            !x87_cert_dd_to_double(x87_cert_dd_mul(d1, scale), &raw[1]) ||
            !x87_cert_dd_to_double(x87_cert_dd_mul(d2, scale), &raw[2])) {
            return false;
        }
    } else if (trace.hi + fabs(trace.lo) + trace.err < 0.0) {
        const int next[3] = {1, 2, 0};
        int i = m[1][1] > m[0][0] ? 1 : 0;
        if (m[2][2] > m[i][i]) i = 2;
        const int j = next[i], k = next[j];
        const x87_cert_dd_t rad = x87_cert_dd_add_f64(
            x87_cert_dd_sub(x87_cert_dd_exact(m[i][i]),
                        x87_cert_dd_add_f64(x87_cert_dd_exact(m[k][k]), m[j][j])),
            1.0);
        x87_cert_dd_t root, scale;
        if (!x87_cert_dd_sqrt(rad, &root) ||
            !(root.hi - fabs(root.lo) - root.err > 0.0) ||
            !x87_cert_dd_div_scalar_by_dd(0.5, root, &scale)) {
            return false;
        }
        const x87_cert_dd_t d3 = x87_cert_dd_sub_f64(x87_cert_dd_exact(m[k][j]), m[j][k]);
        const x87_cert_dd_t dj = x87_cert_dd_add_f64(x87_cert_dd_exact(m[j][i]), m[i][j]);
        const x87_cert_dd_t dk = x87_cert_dd_add_f64(x87_cert_dd_exact(m[k][i]), m[i][k]);
        if (!x87_cert_input_safe(d3.hi) || !x87_cert_input_safe(dj.hi) || !x87_cert_input_safe(dk.hi)) {
            return false;
        }
        if (!x87_cert_dd_to_double(x87_cert_dd_mul_by_f64(root, 0.5), &raw[i]) ||
            !x87_cert_dd_to_double(x87_cert_dd_mul(d3, scale), &raw[3]) ||
            !x87_cert_dd_to_double(x87_cert_dd_mul(dj, scale), &raw[j]) ||
            !x87_cert_dd_to_double(x87_cert_dd_mul(dk, scale), &raw[k])) {
            return false;
        }
    } else {
        return false;
    }
    ivp_x87_quat_normalize(raw);
    rotation[0] = raw[0];
    rotation[1] = raw[1];
    rotation[2] = raw[2];
    rotation[3] = raw[3];
    return true;
}
#endif

void ivp_x87_quat_from_mat3(double rotation[4], const ivp_mat3r_t *matrix)
{
    double m[3][3];
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            m[row][col] = (double)matrix->rows[row].k[col];
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() && ivp_x87_cert_quat_from_rotation((const double (*)[3])m, rotation)) {
        return;
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    ivp_x87_quat_from_rotation(fp, (const double (*)[3])m, rotation);
}

void ivp_x87_constraint_rotation_error(const double relative_rotation[3][3], double error[3])
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest()) {
        double rotation[4];
        if (ivp_x87_cert_quat_from_rotation(relative_rotation, rotation) &&
            x87_cert_input_safe(rotation[0]) &&
            x87_cert_input_safe(rotation[1]) &&
            x87_cert_input_safe(rotation[2])) {
            const double cubic = (double)0.24f;
            const double quintic = (double)0.58f;
            double res[3];
            bool ok = true;
            float xf;
            if (x87_cert_to_float(rotation[0], 0.0, &xf)) {
                const double x = (double)xf;
                const x87_cert_dd_t sq_x = x87_cert_dd_mul_f64(rotation[0], x);
                float sq_xf, cube_xf;
                if (x87_cert_input_safe(sq_x.hi) &&
                    x87_cert_dd_to_float(sq_x, &sq_xf)) {
                    const x87_cert_dd_t cube_x = x87_cert_dd_mul_by_f64(sq_x, x);
                    if (x87_cert_input_safe(cube_x.hi) &&
                        x87_cert_dd_to_float(cube_x, &cube_xf)) {
                        const x87_cert_dd_t fifth_x = x87_cert_dd_mul_by_f64(
                            x87_cert_dd_mul_by_f64(cube_x, (double)sq_xf), quintic);
                        const x87_cert_dd_t term3 = x87_cert_dd_mul_f64((double)cube_xf, cubic);
                        const x87_cert_dd_t e0 = x87_cert_dd_add_f64(
                            x87_cert_dd_add(fifth_x, term3), x + x);
                        if (!x87_cert_dd_to_double(e0, &res[0])) ok = false;
                    } else {
                        ok = false;
                    }
                } else {
                    ok = false;
                }
            } else {
                ok = false;
            }
            for (int axis = 1; axis < 3 && ok; ++axis) {
                const double v = rotation[axis];
                const x87_cert_dd_t sq = x87_cert_dd_mul_f64(v, v);
                if (!x87_cert_input_safe(sq.hi)) { ok = false; break; }
                const x87_cert_dd_t cube = x87_cert_dd_mul_by_f64(sq, v);
                if (!x87_cert_input_safe(cube.hi)) { ok = false; break; }
                const x87_cert_dd_t fifth = x87_cert_dd_mul_by_f64(x87_cert_dd_mul(cube, sq), quintic);
                const x87_cert_dd_t corr = x87_cert_dd_add(fifth, x87_cert_dd_mul_by_f64(cube, cubic));
                const x87_cert_dd_t e = x87_cert_dd_add_f64(corr, v + v);
                if (!x87_cert_dd_to_double(e, &res[axis])) ok = false;
            }
            if (ok) {
                if (rotation[3] < 0.0) {
                    error[0] = -res[0];
                    error[1] = -res[1];
                    error[2] = -res[2];
                } else {
                    error[0] = res[0];
                    error[1] = res[1];
                    error[2] = res[2];
                }
                return;
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    double rotation[4];
    ivp_x87_quat_from_rotation(fp, relative_rotation, rotation);
    const x87_t cubic = x87_load(0.24f), quintic = x87_load(0.58f);
    /* The X polynomial writes its linear term and intermediate powers to binary32. */
    const x87_t x = x87_round_f32(fp, x87_load(rotation[0]));
    const x87_t square_x = x87_mul(fp, x87_load(rotation[0]), x);
    const x87_t cube_x = x87_mul(fp, square_x, x);
    const x87_t fifth_x = x87_mul(fp, x87_mul(fp, cube_x, x87_round_f32(fp, square_x)),
                                  quintic);
    error[0] = x87_to_f64(fp, x87_add(fp, x87_add(fp, fifth_x,
        x87_mul(fp, x87_round_f32(fp, cube_x), cubic)), x87_add(fp, x, x)));
    for (int axis = 1; axis < 3; ++axis)
    {
        const x87_t value = x87_load(rotation[axis]);
        const x87_t square = x87_mul(fp, value, value);
        const x87_t cube = x87_mul(fp, square, value);
        const x87_t correction = x87_add(fp, x87_mul(fp, x87_mul(fp, cube, square), quintic),
                                         x87_mul(fp, cube, cubic));
        error[axis] = x87_to_f64(fp, x87_add(fp, x87_add(fp, value, value), correction));
    }

    if (rotation[3] < 0.0)
        for (int axis = 0; axis < 3; ++axis)
            error[axis] = -error[axis];
}

void ivp_x87_quat_set_fast_multiple_with_clip(ivp_real_t out[4], const float angles[3],
                                              double factor)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t one = x87_load(1.0);
    const x87_t half_factor = x87_mul(fp, x87_load(factor), x87_load(0.5));
    x87_t x = x87_round_f64(fp, ivp_x87_sine(fp, x87_mul(fp, x87_load(angles[0]), half_factor)));
    x87_t y = x87_round_f64(fp, ivp_x87_sine(fp, x87_mul(fp, x87_load(angles[1]), half_factor)));
    x87_t z = ivp_x87_sine(fp, x87_mul(fp, half_factor, x87_load(angles[2])));
    x87_t square = x87_add(fp, x87_add(fp, ivp_x87_square(fp, x), ivp_x87_square(fp, y)), ivp_x87_square(fp, z));
    if (x87_compare(square, one) == X87_GREATER)
    {
        const x87_t scale = x87_div(fp, x87_load(1.0 - IVP_REF_RES_EPS), x87_sqrt(fp, square));
        x = x87_round_f64(fp, x87_mul(fp, scale, x));
        y = x87_round_f64(fp, x87_mul(fp, scale, y));
        z = x87_mul(fp, scale, x87_round_f64(fp, z));
        square = x87_add(fp, x87_add(fp, ivp_x87_square(fp, z), ivp_x87_square(fp, y)), ivp_x87_square(fp, x));
    }
    out[0] = (ivp_real_t)x87_to_f64(fp, x);
    out[1] = (ivp_real_t)x87_to_f64(fp, y);
    out[2] = (ivp_real_t)x87_to_f64(fp, z);
    out[3] = (ivp_real_t)x87_to_f64(fp, x87_sqrt(fp, x87_sub(fp, one, square)));
}

void ivp_x87_surface_radius_and_deviation(const float mass_center[3], const float center[3],
                                          float radius, int deviation, float step,
                                          float *out_radius, float *out_deviation)
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t offset[3];
    for (int axis = 0; axis < 3; ++axis)
        offset[axis] = x87_sub(fp, x87_load(mass_center[axis]), x87_load(center[axis]));

    const x87_t squared_shift = x87_add(fp, x87_add(fp, ivp_x87_square(fp, offset[0]),
                                                    ivp_x87_square(fp, offset[1])),
                                        ivp_x87_square(fp, offset[2]));
    const x87_t shift = x87_sqrt(fp, squared_shift);
    const x87_t bound = x87_load(radius);
    const x87_t scaled_deviation = x87_mul(fp,
        x87_mul(fp, x87_load((float)deviation), x87_load(step)), bound);
    *out_radius = x87_to_f32(fp, x87_add(fp, bound, shift));
    *out_deviation = x87_to_f32(fp, x87_add(fp, scaled_deviation, shift));
}

/* Preserve the triangle normal's extended Z component for the signed volume
 * and squared area. X and Y are rounded to float before either product. */
void ivp_x87_inertia_mass_triangle(const float p0[3], const float p1[3], const float p2[3],
                                   double *sum_det, double *sum_squared_area, float sum_mass[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    x87_t a[3], b[3];
    for (int i = 0; i < 3; ++i)
    {
        a[i] = x87_round_f64(fp, x87_sub(fp, x87_load(p2[i]), x87_load(p0[i])));
        b[i] = x87_round_f64(fp, x87_sub(fp, x87_load(p1[i]), x87_load(p0[i])));
    }
    const x87_t x = x87_round_f32(fp, x87_sub(fp, x87_mul(fp, b[1], a[2]), x87_mul(fp, b[2], a[1])));
    const x87_t y = x87_round_f32(fp, x87_sub(fp, x87_mul(fp, b[2], a[0]), x87_mul(fp, b[0], a[2])));
    const x87_t z = x87_sub(fp, x87_mul(fp, b[0], a[1]), x87_mul(fp, b[1], a[0]));
    const x87_t det = x87_add(fp, x87_add(fp, x87_mul(fp, x, x87_load(p0[0])),
        x87_mul(fp, z, x87_load(p0[2]))), x87_mul(fp, y, x87_load(p0[1])));
    const x87_t squared_area = x87_add(fp, x87_add(fp, ivp_x87_square(fp, z), ivp_x87_square(fp, y)),
                                       ivp_x87_square(fp, x));
    *sum_squared_area = x87_to_f64(fp, x87_add(fp, squared_area, x87_load(*sum_squared_area)));
    *sum_det = x87_to_f64(fp, x87_add(fp, det, x87_load(*sum_det)));

    const x87_t mass_factor = x87_mul(fp, det, x87_load(0.25));
    const float *vertices[3] = {p0, p1, p2};
    double previous_y = 0.0;
    for (int vertex = 0; vertex < 3; ++vertex)
    {
        x87_t mass[3];
        for (int axis = 0; axis < 3; ++axis)
        {
            const x87_t previous = axis == 1 && vertex == 1 ?
                x87_load(previous_y) : x87_load(sum_mass[axis]);
            mass[axis] = x87_add(fp, x87_mul(fp, x87_load(vertices[vertex][axis]), mass_factor), previous);
            if (axis != 0)
                mass[axis] = x87_round_f64(fp, mass[axis]);
        }
        previous_y = x87_to_f64(fp, mass[1]);
        for (int axis = 0; axis < 3; ++axis)
            sum_mass[axis] = x87_to_f32(fp, mass[axis]);
    }
}

/* Binary64 endpoint powers are kept separate from the extended cubic integral
 * to reproduce cancellation along edges close to the integration axis. */
void ivp_x87_inertia_edge_integral(float p0_x, float p0_y, float p0_z,
    float p1_x, double vector_x, double vector_y, double vector_z,
    bool triangle_area, double fzdy, double fydz, double area[3])
{
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t x0 = x87_load(p0_x), x1 = x87_load(p1_x);
    const x87_t slope_y = x87_round_f64(fp, x87_div(fp, x87_load(vector_y), x87_load(vector_x)));
    const x87_t offset_y = x87_sub(fp, x87_load(p0_y), x87_mul(fp, x0, slope_y));
    const x87_t stored_y = x87_round_f64(fp, offset_y);
    x87_t a, b, c;
    if (triangle_area)
    {
        a = x87_mul(fp, x87_mul(fp, offset_y, offset_y), x87_load(fzdy));
        b = x87_mul(fp, x87_mul(fp, stored_y, slope_y), x87_load(fzdy));
        b = x87_add(fp, b, b);
        c = x87_mul(fp, x87_mul(fp, slope_y, slope_y), x87_load(fzdy));
    }
    else
    {
        const x87_t slope_z = x87_round_f64(fp, x87_div(fp, x87_load(vector_z), x87_load(vector_x)));
        const x87_t offset_z = x87_sub(fp, x87_load(p0_z), x87_mul(fp, x0, slope_z));
        const x87_t stored_z = x87_round_f64(fp, offset_z);
        a = x87_mul(fp, x87_add(fp, offset_y, x87_mul(fp, offset_z, x87_load(fydz))), offset_z);
        b = x87_mul(fp, x87_mul(fp, stored_z, slope_z), x87_load(fydz));
        b = x87_add(fp, x87_add(fp, x87_add(fp, b, b), x87_mul(fp, slope_z, stored_y)), x87_mul(fp, stored_z, slope_y));
        c = x87_mul(fp, x87_add(fp, x87_mul(fp, slope_z, x87_load(fydz)), slope_y), slope_z);
    }
    const x87_t square1 = x87_mul(fp, x1, x1);
    const x87_t square0 = x87_round_f64(fp, x87_mul(fp, x0, x0));
    const x87_t integral2 = x87_round_f64(fp, x87_mul(fp, x87_sub(fp, square1, square0), x87_load(0.5)));
    const x87_t cube1 = x87_round_f64(fp, x87_mul(fp, square1, x1));
    const x87_t cube0 = x87_round_f64(fp, x87_mul(fp, square0, x0));
    const x87_t integral3 = x87_mul(fp, x87_sub(fp, cube1, cube0), x87_load(1.0 / 3.0));
    const x87_t fourth1 = x87_round_f64(fp, x87_mul(fp, cube1, x1));
    const x87_t fourth0 = x87_round_f64(fp, x87_mul(fp, cube0, x0));
    const x87_t integral4 = x87_round_f64(fp, x87_mul(fp, x87_sub(fp, fourth1, fourth0), x87_load(0.25)));
    const x87_t integral5 = x87_mul(fp, x87_sub(fp, x87_mul(fp, fourth1, x1), x87_mul(fp, fourth0, x0)), x87_load(0.2f));
    area[0] = x87_to_f64(fp, x87_add(fp, x87_add(fp, x87_add(fp, x87_mul(fp, x87_sub(fp, x1, x0), a),
        x87_mul(fp, integral3, c)), x87_mul(fp, integral2, b)), x87_load(area[0])));
    area[1] = x87_to_f64(fp, x87_add(fp, x87_add(fp, x87_add(fp, x87_mul(fp, integral4, c),
        x87_mul(fp, integral3, b)), x87_mul(fp, integral2, a)), x87_load(area[1])));
    area[2] = x87_to_f64(fp, x87_add(fp, x87_add(fp, x87_add(fp, x87_mul(fp, integral5, c),
        x87_mul(fp, integral4, b)), x87_mul(fp, integral3, a)), x87_load(area[2])));
}

static x87_t ivp_x87_quat_sine(x87_fp_t fp, x87_t angle)
{
    const x87_t cube = x87_mul(fp, x87_mul(fp, angle, angle), angle);
    return x87_sub(fp, angle, x87_mul(fp, cube, x87_load(1.0f / 6.0f)));
}

#if IVP_X87_CERT_FAST
/* a - a^3 * inv6 (ivp_x87_quat_sine), certified; false if a term leaves the safe range. */
static inline bool ivp_x87_cert_qsin(x87_cert_dd_t a, double inv6, x87_cert_dd_t *qout)
{
    if (!x87_cert_input_safe(a.hi)) return false;
    const x87_cert_dd_t a2 = x87_cert_dd_mul(a, a);
    if (!x87_cert_input_safe(a2.hi)) return false;
    const x87_cert_dd_t a3 = x87_cert_dd_mul(a2, a);
    if (!x87_cert_input_safe(a3.hi)) return false;
    *qout = x87_cert_dd_sub(a, x87_cert_dd_mul_by_f64(a3, inv6));
    return x87_cert_input_safe(qout->hi);
}
#endif

void ivp_x87_quat_set_very_fast_multiple(ivp_real_t out[4], const float angles[3],
                                        double factor)
{
#if IVP_X87_CERT_FAST
    if (x87_cert_round_nearest() &&
        x87_cert_input_safe(factor) &&
        x87_cert_input_safe_f32(angles[0]) &&
        x87_cert_input_safe_f32(angles[1]) &&
        x87_cert_input_safe_f32(angles[2])) {
        const double half_factor = factor * 0.5; /* exact exponent -1 */
        const double inv6 = (double)(1.0f / 6.0f);
        x87_cert_dd_t qx_dd, qy_dd, qz_dd;
        double x, y;
        if (ivp_x87_cert_qsin(x87_cert_dd_mul_f64((double)angles[0], half_factor), inv6, &qx_dd) &&
            ivp_x87_cert_qsin(x87_cert_dd_mul_f64((double)angles[1], half_factor), inv6, &qy_dd) &&
            ivp_x87_cert_qsin(x87_cert_dd_mul_f64(half_factor, (double)angles[2]), inv6, &qz_dd) &&
            x87_cert_dd_to_double(qx_dd, &x) &&
            x87_cert_dd_to_double(qy_dd, &y) &&
            x87_cert_input_safe(x) && x87_cert_input_safe(y)) {
            const x87_cert_dd_t sq = x87_cert_dd_add(
                x87_cert_dd_add(x87_cert_dd_mul(qz_dd, qz_dd),
                            x87_cert_dd_mul_f64(y, y)),
                x87_cert_dd_mul_f64(x, x));
            x87_cert_dd_t w_dd;
            if (x87_cert_dd_sqrt(x87_cert_dd_sub(x87_cert_dd_exact(1.0), sq), &w_dd)) {
#ifdef IVP_REAL_DOUBLE
                double rz, rw;
                if (x87_cert_dd_to_double(qz_dd, &rz) && x87_cert_dd_to_double(w_dd, &rw)) {
                    out[0] = x; out[1] = y; out[2] = rz; out[3] = rw;
                    return;
                }
#else
                float rz, rw;
                if (x87_cert_dd_to_float(qz_dd, &rz) && x87_cert_dd_to_float(w_dd, &rw)) {
                    out[0] = (float)x;
                    out[1] = (float)y;
                    out[2] = rz;
                    out[3] = rw;
                    return;
                }
#endif
            }
        }
    }
#endif
    const x87_fp_t fp = ivp_x87_arithmetic_fp();
    const x87_t half_factor = x87_mul(fp, x87_load(factor), x87_load(0.5));
    const double x = x87_to_f64(fp, ivp_x87_quat_sine(fp, x87_mul(fp, x87_load(angles[0]), half_factor)));
    const double y = x87_to_f64(fp, ivp_x87_quat_sine(fp, x87_mul(fp, x87_load(angles[1]), half_factor)));
    const x87_t z = ivp_x87_quat_sine(fp, x87_mul(fp, half_factor, x87_load(angles[2])));
    const x87_t stored_x = x87_load(x), stored_y = x87_load(y);
    const x87_t square = x87_add(fp, x87_add(fp, x87_mul(fp, z, z), x87_mul(fp, stored_y, stored_y)),
                                 x87_mul(fp, stored_x, stored_x));
    x87_store(fp, &out[0], stored_x);
    x87_store(fp, &out[1], stored_y);
    x87_store(fp, &out[2], z);
    x87_store(fp, &out[3], x87_sqrt(fp, x87_sub(fp, x87_load(1.0), square)));
}

#endif /* IVP_X87_ARITHMETIC */

/* ── Transcendentals ────────────────────────────────────────────────────── */

#if IVP_X87_ARITHMETIC_TRANSCENDENTAL
double ivp_sind(double value)
{
    const x87_fp_t fp = ivp_x87_transcendental_fp();
    return x87_to_f64(fp, x87_sin(fp, x87_load(value)));
}

double ivp_cosd(double value)
{
    const x87_fp_t fp = ivp_x87_transcendental_fp();
    return x87_to_f64(fp, x87_cos(fp, x87_load(value)));
}

double ivp_acosd(double value)
{
    const x87_fp_t fp = ivp_x87_transcendental_fp();
    return x87_to_f64(fp, x87_acos(fp, x87_load(value)));
}

double ivp_asind(double value)
{
    const x87_fp_t fp = ivp_x87_transcendental_fp();
    return x87_to_f64(fp, x87_asin(fp, x87_load(value)));
}

double ivp_atand(double value)
{
    const x87_fp_t fp = ivp_x87_transcendental_fp();
    return x87_to_f64(fp, x87_atan2(fp, x87_load(value), x87_load(1.0)));
}

double ivp_expd(double value)
{
    const x87_fp_t fp = ivp_x87_transcendental_fp();
    return x87_to_f64(fp, x87_exp(fp, x87_load(value)));
}

double ivp_atan2d(double y, double x)
{
    const x87_fp_t fp = ivp_x87_transcendental_fp();
    return x87_to_f64(fp, x87_atan2(fp, x87_load(y), x87_load(x)));
}
#endif
