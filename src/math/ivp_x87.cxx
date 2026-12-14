#include "math/ivp_x87.h"
#include "math/ivp_ext80.h"

#include <ivp/base/ivp_assert.h>
#include <ivp/math/ivp_fast_math.h>
#include <fenv.h>
#include <string.h>

#if IVP_X87_ARITHMETIC == IVP_X87_SOFT
#include "math/ivp_x87_cert.hxx"
#define IVP_X87_CERT_FAST 1
#else
#define IVP_X87_CERT_FAST 0
#endif

typedef ivp_ext80_t X87_Float80;

struct X87_Arithmetic
{
    enum Precision { PRECISION_24 = 24, PRECISION_53 = 53, PRECISION_64 = 64 };
    enum Rounding { ROUND_NEAREST = 0, ROUND_DOWN = 1, ROUND_UP = 2, ROUND_TO_ZERO = 3 };
    enum Relation { LESS = -1, EQUAL = 0, GREATER = 1, UNORDERED = 2 };

    ivp_ext80_ctx_t ctx;

    explicit X87_Arithmetic(Precision precision = PRECISION_64,
                            Rounding rounding = ROUND_NEAREST,
                            bool /*native_arithmetic*/ = false,
                            bool /*native_transcendental*/ = false)
        : ctx(ivp_ext80_ctx_make(static_cast<uint8_t>(precision),
                                 static_cast<uint8_t>(rounding)))
    {}

    X87_Float80 load(float v) const { return ivp_ext80_from_f32(v); }
    X87_Float80 load(double v) const { return ivp_ext80_from_f64(v); }
    X87_Float80 load(int32_t v) const { return ivp_ext80_from_i32(v); }
    float store_float(const X87_Float80 &v) const { return ivp_ext80_to_f32(ctx, v); }
    double store_double(const X87_Float80 &v) const { return ivp_ext80_to_f64(ctx, v); }
    double return_double(const X87_Float80 &v) const { return ivp_ext80_to_f64(ctx, v); }

    X87_Float80 add(const X87_Float80 &a, const X87_Float80 &b) const { return ivp_ext80_add(ctx, a, b); }
    X87_Float80 subtract(const X87_Float80 &a, const X87_Float80 &b) const { return ivp_ext80_sub(ctx, a, b); }
    X87_Float80 multiply(const X87_Float80 &a, const X87_Float80 &b) const { return ivp_ext80_mul(ctx, a, b); }
    X87_Float80 divide(const X87_Float80 &a, const X87_Float80 &b) const { return ivp_ext80_div(ctx, a, b); }
    X87_Float80 square_root(const X87_Float80 &a) const { return ivp_ext80_sqrt(ctx, a); }
    X87_Float80 absolute(const X87_Float80 &a) const { return ivp_ext80_abs(a); }
    X87_Float80 negate(const X87_Float80 &a) const { return ivp_ext80_neg(a); }
    Relation compare(const X87_Float80 &a, const X87_Float80 &b) const {
        return static_cast<Relation>(ivp_ext80_compare(a, b));
    }

    X87_Float80 sine(const X87_Float80 &a) const { return ivp_ext80_sin(ctx, a); }
    X87_Float80 cosine(const X87_Float80 &a) const { return ivp_ext80_cos(ctx, a); }
    X87_Float80 arctangent(const X87_Float80 &y, const X87_Float80 &x) const { return ivp_ext80_atan2(ctx, y, x); }
    X87_Float80 arcsine(const X87_Float80 &a) const { return ivp_ext80_asin(ctx, a); }
    X87_Float80 arccosine(const X87_Float80 &a) const { return ivp_ext80_acos(ctx, a); }
    X87_Float80 exponential(const X87_Float80 &a) const { return ivp_ext80_exp(ctx, a); }
};

static uint16_t ivp_x87_soft_control_word()
{
    unsigned rounding = 0;
    switch (fegetround())
    {
#ifdef FE_DOWNWARD
        case FE_DOWNWARD: rounding = 1; break;
#endif
#ifdef FE_UPWARD
        case FE_UPWARD: rounding = 2; break;
#endif
#ifdef FE_TOWARDZERO
        case FE_TOWARDZERO: rounding = 3; break;
#endif
        default: break;
    }
    return static_cast<uint16_t>((rounding << 10) | 0x037f);
}

static uint16_t ivp_x87_native_control_word()
{
#if defined(_MSC_VER) && defined(_M_IX86)
    uint16_t control;
    __asm fnstcw control
    return control;
#elif defined(__i386__)
    uint16_t word;
    __asm__ __volatile__("fnstcw %0" : "=m"(word));
    return word;
#else
    return ivp_x87_soft_control_word();
#endif
}

static void ivp_x87_set_precision(uint16_t word, uint16_t precision)
{
    if ((word & 0x0300) == precision)
        return;
#if defined(_MSC_VER) && defined(_M_IX86)
    const uint16_t selected = static_cast<uint16_t>((word & 0xfcff) | precision);
    __asm fldcw selected
#elif defined(__i386__)
    const uint16_t selected = static_cast<uint16_t>((word & 0xfcff) | precision);
    __asm__ __volatile__("fldcw %0" : : "m"(selected));
#endif
}

uint16_t ivp_x87_enter_step(void)
{
    const uint16_t word = ivp_x87_native_control_word();
    ivp_x87_set_precision(word, 0x0300);
    return word & 0x0300;
}

void ivp_x87_leave_step(uint16_t saved_precision)
{
    ivp_x87_set_precision(ivp_x87_native_control_word(), saved_precision);
}

template<int Mode>
struct ivp_x87_arithmetic : X87_Arithmetic
{
    ivp_x87_arithmetic() : ivp_x87_arithmetic(
        Mode == IVP_X87_HARD ? ivp_x87_native_control_word() : ivp_x87_soft_control_word())
    {}

    double scalar_result(const X87_Float80 &value)
    {
        // A C double return is a binary64 write-back on all targets.
        // The hardware mode also supports the original Win32 ST0 convention.
        return Mode == IVP_X87_HARD ? return_double(value) : store_double(value);
    }

private:
    explicit ivp_x87_arithmetic(uint16_t control)
        : X87_Arithmetic(precision(control),
            static_cast<Rounding>((control >> 10) & 3),
            Mode == IVP_X87_HARD && IVP_X87_ARITHMETIC == IVP_X87_HARD,
            Mode == IVP_X87_HARD && IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_HARD)
    {}

    static Precision precision(uint16_t control)
    {
        const unsigned bits = control & 0x0300;
        return bits == 0 ? PRECISION_24 : bits == 0x0200 ? PRECISION_53 : PRECISION_64;
    }
};

#if IVP_X87_ARITHMETIC
static X87_Float80 ivp_x87_sine(X87_Arithmetic &fp, const X87_Float80 &angle)
{
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_ARITHMETIC
    return fp.sine(angle);
#elif IVP_X87_ARITHMETIC_TRANSCENDENTAL
    (void)fp;
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> transcendental;
    return transcendental.sine(angle);
#else
    return fp.load(ivp_sind(fp.store_double(angle)));
#endif
}

static X87_Float80 ivp_x87_arctangent(X87_Arithmetic &fp, const X87_Float80 &value)
{
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL == IVP_X87_ARITHMETIC
    return fp.arctangent(value, fp.load(1.0));
#elif IVP_X87_ARITHMETIC_TRANSCENDENTAL
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> transcendental;
    return transcendental.arctangent(value, fp.load(1.0));
#else
    return fp.load(ivp_atand(fp.store_double(value)));
#endif
}

static X87_Float80 ivp_x87_damping_exponential(X87_Arithmetic &fp, const X87_Float80 &value)
{
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> transcendental;
    return transcendental.exponential(fp.negate(value));
#else
    return fp.load(ivp_expd(-fp.store_double(value)));
#endif
}

void ivp_x87_gyroscopic_coefficients(const ivp_vec3f_t *inertia, const ivp_vec3f_t *inverse_inertia,
                                     double coefficients[3])
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    for (int axis = 0; axis < 3; ++axis)
    {
        const int first = (axis + 1) % 3;
        const int second = (axis + 2) % 3;
        const X87_Float80 difference = fp.subtract(fp.load(inertia->k[first]), fp.load(inertia->k[second]));
        const X87_Float80 coefficient = fp.multiply(difference, fp.load(inverse_inertia->k[axis]));
#ifdef IVP_REAL_DOUBLE
        coefficients[axis] = fp.store_double(coefficient);
#else
        coefficients[axis] = static_cast<double>(fp.store_float(coefficient));
#endif
    }
}

void ivp_x87_add_gyroscopic_velocity(ivp_vec3f_t *angular_velocity, const double coefficients[3],
                                     double step)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(step) &&
        ivp_x87_cert::f32_input_safe(angular_velocity->k[0]) &&
        ivp_x87_cert::f32_input_safe(angular_velocity->k[1]) &&
        ivp_x87_cert::f32_input_safe(angular_velocity->k[2]) &&
        ivp_x87_cert::input_safe(coefficients[0]) &&
        ivp_x87_cert::input_safe(coefficients[1]) &&
        ivp_x87_cert::input_safe(coefficients[2])) {
        const double v[3] = {
            static_cast<double>(angular_velocity->k[0]),
            static_cast<double>(angular_velocity->k[1]),
            static_cast<double>(angular_velocity->k[2])
        };
        float out[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const int first = (axis + 1) % 3;
            const int second = (axis + 2) % 3;
            const double prod_v = v[first] * v[second]; /* float * float is exact in double */
            const auto accel = ivp_x87_cert::dd_mul_f64(prod_v, coefficients[axis]);
            float stored_accel;
            if (!ivp_x87_cert::to_float(accel, &stored_accel)) { ok = false; break; }
            const auto updated = ivp_x87_cert::dd_add_f64(
                ivp_x87_cert::dd_mul_f64(static_cast<double>(stored_accel), step), v[axis]);
            if (axis == 2) {
                double upd_d;
                if (!ivp_x87_cert::to_double(updated, &upd_d)) { ok = false; break; }
                out[2] = static_cast<float>(upd_d);
            } else {
                if (!ivp_x87_cert::to_float(updated, &out[axis])) { ok = false; break; }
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 velocity[3] = {
        fp.load(angular_velocity->k[0]), fp.load(angular_velocity->k[1]), fp.load(angular_velocity->k[2])
    };
    const X87_Float80 dt = fp.load(step);
    for (int axis = 0; axis < 3; ++axis)
    {
        const int first = (axis + 1) % 3;
        const int second = (axis + 2) % 3;
        const X87_Float80 acceleration = fp.multiply(fp.multiply(velocity[first], velocity[second]),
                                                     fp.load(coefficients[axis]));
        const float stored_acceleration = fp.store_float(acceleration);
        X87_Float80 updated = fp.add(fp.multiply(fp.load(stored_acceleration), dt), velocity[axis]);
        // The last component spills to binary64 before the angular velocity is written.
        if (axis == 2)
            updated = fp.load(fp.store_double(updated));
        angular_velocity->k[axis] = fp.store_float(updated);
    }
}

void ivp_x87_damp_velocity(ivp_vec3f_t *linear, ivp_vec3f_t *angular,
                           const ivp_vec3f_t *angular_damping,
                           double linear_damping, double step)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(step) && ivp_x87_cert::input_safe(linear_damping) &&
        ivp_x87_cert::f32_input_safe(angular_damping->k[0]) &&
        ivp_x87_cert::f32_input_safe(angular_damping->k[1]) &&
        ivp_x87_cert::f32_input_safe(angular_damping->k[2]) &&
        ivp_x87_cert::f32_input_safe(angular->k[0]) &&
        ivp_x87_cert::f32_input_safe(angular->k[1]) &&
        ivp_x87_cert::f32_input_safe(angular->k[2]) &&
        ivp_x87_cert::f32_input_safe(linear->k[0]) &&
        ivp_x87_cert::f32_input_safe(linear->k[1]) &&
        ivp_x87_cert::f32_input_safe(linear->k[2])) {
        /* Certified-f64: outputs are binary32 (29 extra guard bits in double). */
        const double a0 = static_cast<double>(angular_damping->k[0]) * step;
        const double a1 = static_cast<double>(angular_damping->k[1]) * step;
        const double a2 = static_cast<double>(angular_damping->k[2]) * step;
        const double sq = (a2 * a2 + a1 * a1) + a0 * a0;
        const double dist = step * linear_damping;
        if (sq < 0.5 - 1.0e-12 && dist < 0.25 - 1.0e-12) {
            float a1_f, a2_f;
            if (ivp_x87_cert::to_float_f64(a1, (2.0 * ivp_x87_cert::U53_GUARD) * std::fabs(a1), &a1_f) &&
                ivp_x87_cert::to_float_f64(a2, (2.0 * ivp_x87_cert::U53_GUARD) * std::fabs(a2), &a2_f)) {
                const double ang_val[3] = {a0, static_cast<double>(a1_f), static_cast<double>(a2_f)};
                const double lin_scale = 1.0 - dist;
                const double lin_scale_err = (3.0 * ivp_x87_cert::U53_GUARD) * (1.0 + std::fabs(dist));
                float out_ang[3], out_lin[3];
                bool ok = true;
                for (int axis = 0; axis < 3; ++axis) {
                    const double scale = 1.0 - ang_val[axis];
                    const double s_err = (axis == 0 ? 3.0 : 2.0) * ivp_x87_cert::U53_GUARD * (1.0 + std::fabs(ang_val[axis]));
                    float factor;
                    if (!ivp_x87_cert::to_float_f64(scale, s_err, &factor)) { ok = false; break; }
                    out_ang[axis] = static_cast<float>(
                        static_cast<double>(angular->k[axis]) * static_cast<double>(factor));
                    const double lv = static_cast<double>(linear->k[axis]);
                    const double lres = lv * lin_scale;
                    const double lerr = (lv == 0.0) ? 0.0
                        : std::fabs(lv) * lin_scale_err + (2.0 * ivp_x87_cert::U53_GUARD) * std::fabs(lres);
                    if (!ivp_x87_cert::to_float_f64(lres, lerr, &out_lin[axis])) { ok = false; break; }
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 dt = fp.load(step);
    const X87_Float80 one = fp.load(1.0);
    X87_Float80 angle[3];
    for (int axis = 0; axis < 3; ++axis)
        angle[axis] = fp.multiply(fp.load(angular_damping->k[axis]), dt);
    const X87_Float80 square = fp.add(fp.add(fp.multiply(angle[2], angle[2]),
        fp.multiply(angle[1], angle[1])), fp.multiply(angle[0], angle[0]));
    // The squared angle uses the unrounded factors. The Y and Z factors
    // have float write-backs before they are used to damp angular velocity.
    angle[1] = fp.load(fp.store_float(angle[1]));
    angle[2] = fp.load(fp.store_float(angle[2]));
    const X87_Arithmetic::Relation angle_relation = fp.compare(square, fp.load(0.5));
    const bool linear_angle = angle_relation == X87_Arithmetic::LESS || angle_relation == X87_Arithmetic::UNORDERED;
    const X87_Float80 distance = fp.multiply(dt, fp.load(linear_damping));
    const X87_Arithmetic::Relation distance_relation = fp.compare(distance, fp.load(0.25));
    const bool linear_distance = distance_relation == X87_Arithmetic::LESS ||
                                 distance_relation == X87_Arithmetic::UNORDERED;
    const X87_Float80 linear_scale = linear_distance ? fp.subtract(one, distance) :
        ivp_x87_damping_exponential(fp, distance);
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 scale = linear_angle ? fp.subtract(one, angle[axis]) :
            ivp_x87_damping_exponential(fp, angle[axis]);
        const X87_Float80 factor = fp.load(fp.store_float(scale));
        angular->k[axis] = fp.store_float(fp.multiply(fp.load(angular->k[axis]), factor));
        linear->k[axis] = fp.store_float(fp.multiply(fp.load(linear->k[axis]), linear_scale));
    }
}

/* Keep the Newton corrections in registers and narrow only the seed input. */
static X87_Float80 ivp_x87_isqrt(X87_Arithmetic &fp, const X87_Float80 &square, int steps)
{
    const double stored_square = fp.store_double(square);
    uint64_t bits;
    memcpy(&bits, &stored_square, sizeof(bits));
    const uint32_t high = static_cast<uint32_t>(bits >> 32);
    const uint64_t seed = uint64_t(((0x7ff00000u - high) >> 1) + 0x1ff00000u) << 32;
    double initial;
    memcpy(&initial, &seed, sizeof(initial));

    const X87_Float80 half = fp.load(0.5);
    const X87_Float80 one = fp.load(1.0);
    const X87_Float80 square_half = fp.multiply(square, half);
    X87_Float80 inverse = fp.load(initial);
    X87_Float80 correction = fp.subtract(half,
        fp.multiply(fp.multiply(square_half, inverse), inverse));
    inverse = fp.multiply(inverse, fp.add(one, correction));
    const int corrections = 1 + (steps > 0) + (steps > 1) + (steps > 2);
    for (int i = 0; i < corrections; ++i)
    {
        correction = fp.subtract(half, fp.multiply(fp.multiply(inverse, inverse), square_half));
        inverse = fp.multiply(inverse, fp.add(one, correction));
    }
    return inverse;
}

double ivp_isqrt_double(double square, int resolution_steps)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.scalar_result(ivp_x87_isqrt(fp, fp.load(square), resolution_steps));
}

template<class Scalar>
static X87_Float80 ivp_x87_point_square(X87_Arithmetic &fp, const Scalar point[3])
{
    const X87_Float80 x = fp.load(point[0]);
    const X87_Float80 y = fp.load(point[1]);
    const X87_Float80 z = fp.load(point[2]);
    return fp.add(fp.add(fp.multiply(x, x), fp.multiply(y, y)), fp.multiply(z, z));
}

void ivp_x87_penetration_direction(const ivp_vec3r_t *first, const ivp_vec3r_t *second,
                                   double epsilon, ivp_vec3f_t *direction)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    for (int axis = 0; axis < 3; ++axis)
    {
        X87_Float80 difference = fp.subtract(fp.load(second->k[axis]), fp.load(first->k[axis]));
        if (axis == 2)
            difference = fp.load(fp.store_double(difference));
        direction->k[axis] = fp.store_float(difference);
    }
    ivp_x87_normalize3f(direction->k, 2, epsilon, NULL);
}

static X87_Float80 ivp_x87_gravity_penetration_speed(X87_Arithmetic &fp,
                                                     const ivp_vec3r_t *gravity, double step)
{
    const X87_Float80 acceleration = fp.square_root(ivp_x87_point_square(fp, gravity->k));
    return fp.multiply(fp.add(acceleration, acceleration), fp.load(step));
}

double ivp_x87_penetration_speed(const ivp_vec3r_t *gravity, double step)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.store_double(ivp_x87_gravity_penetration_speed(fp, gravity, step));
}

void ivp_x87_penetration_impulse(const ivp_vec3f_t *direction, float mass, double speed,
                                 ivp_vec3f_t *impulse)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 factor = fp.multiply(fp.load(mass), fp.load(speed));
    for (int axis = 0; axis < 3; ++axis)
        impulse->k[axis] = fp.store_float(fp.multiply(fp.load(direction->k[axis]), factor));
}

void ivp_x87_penetration_velocity(const ivp_vec3r_t *gravity, double step, ivp_vec3f_t *direction)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 speed = ivp_x87_gravity_penetration_speed(fp, gravity, step);
    for (int axis = 0; axis < 3; ++axis)
    {
        X87_Float80 velocity = fp.multiply(fp.load(direction->k[axis]), speed);
        if (axis == 2)
            velocity = fp.load(fp.store_double(velocity));
        direction->k[axis] = fp.store_float(velocity);
    }
}

static void ivp_x87_store(X87_Arithmetic &fp, float &out, const X87_Float80 &value)
{
    out = fp.store_float(value);
}

static void ivp_x87_store(X87_Arithmetic &fp, double &out, const X87_Float80 &value)
{
    out = fp.store_double(value);
}

template<class Scalar>
static bool ivp_x87_normalize_point(Scalar point[3], int steps, double epsilon, double *length)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 square = ivp_x87_point_square(fp, point);
    const X87_Arithmetic::Relation relation = fp.compare(square, fp.load(epsilon));
    if (relation == X87_Arithmetic::LESS || relation == X87_Arithmetic::UNORDERED)
        return false;
    const X87_Float80 factor = ivp_x87_isqrt(fp, square, steps);
    for (int i = 0; i < 3; ++i)
        ivp_x87_store(fp, point[i], fp.multiply(fp.load(point[i]), factor));
    if (length)
        *length = fp.store_double(fp.multiply(factor, square));
    return true;
}

double ivp_x87_collision_speed_bound(float first_linear, float second_linear,
                                     float first_surface, float second_surface)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(first_linear) && ivp_x87_cert::f32_input_safe(second_linear) &&
        ivp_x87_cert::f32_input_safe(first_surface) && ivp_x87_cert::f32_input_safe(second_surface)) {
        const auto s = ivp_x87_cert::dd_add(
            ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_exact(static_cast<double>(second_linear)),
                                     static_cast<double>(first_linear)),
            ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_exact(static_cast<double>(first_surface)),
                                     static_cast<double>(second_surface)));
        double res;
        if (ivp_x87_cert::to_double(s, &res)) return res;
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 surface_speed = fp.add(fp.load(first_surface), fp.load(second_surface));
    const X87_Float80 linear_speed = fp.add(fp.load(second_linear), fp.load(first_linear));
    return fp.store_double(fp.add(linear_speed, surface_speed));
}

double ivp_x87_collision_time(double first, double last, double target,
                              double first_distance, double last_distance, bool adjust_midpoint)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 start = fp.load(first);
    const X87_Float80 end = fp.load(last);
    const X87_Float80 distance = fp.load(first_distance);
    const X87_Float80 time_offset = fp.divide(
        fp.multiply(fp.subtract(end, start), fp.subtract(fp.load(target), distance)),
        fp.subtract(fp.load(last_distance), distance));
    double selected = fp.store_double(fp.add(time_offset, start));
    if (adjust_midpoint) {
        const X87_Float80 estimate = fp.load(selected);
        const X87_Float80 offset = fp.add(fp.subtract(start, estimate), fp.subtract(end, estimate));
        selected = fp.store_double(fp.add(fp.multiply(offset, fp.load(0.375)), estimate));
    }
    return selected;
}

/* Compare each neighboring face's normalized slope before the gradient is
 * stored. The edge and normal squared lengths enter the reciprocal square
 * root as binary32 values. */
bool ivp_x87_better_edge_face_gradient(const ivp_vec3r_t *edge, const ivp_vec3r_t *face_normal,
                                       ivp_real_t minimum, ivp_real_t *gradient)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.load(edge->k[0]), y = fp.load(edge->k[1]), z = fp.load(edge->k[2]);
    const X87_Float80 nx = fp.load(face_normal->k[0]);
    const X87_Float80 ny = fp.load(face_normal->k[1]);
    const X87_Float80 nz = fp.load(face_normal->k[2]);
    const X87_Float80 delta = fp.add(fp.add(fp.multiply(y, ny), fp.multiply(z, nz)), fp.multiply(x, nx));
    if (fp.compare(delta, fp.load(0.0)) != X87_Arithmetic::LESS)
        return false;

    const float normal_square = fp.store_float(fp.add(fp.add(fp.multiply(nx, nx), fp.multiply(nz, nz)),
                                                      fp.multiply(ny, ny)));
    const float edge_square = fp.store_float(fp.add(fp.add(fp.multiply(z, z), fp.multiply(y, y)),
                                                    fp.multiply(x, x)));
    const double inverse_normal = fp.store_double(ivp_x87_isqrt(fp, fp.load(normal_square), 2));
    const X87_Float80 inverse_edge = ivp_x87_isqrt(fp, fp.load(edge_square), 2);
    const X87_Float80 value = fp.multiply(fp.multiply(inverse_edge, fp.load(fp.store_double(delta))),
                                          fp.load(inverse_normal));
    if (fp.compare(value, fp.load(minimum)) != X87_Arithmetic::LESS)
        return false;
    ivp_x87_store(fp, *gradient, value);
    return true;
}

#ifdef IVP_REAL_DOUBLE
double ivp_x87_vertex_walk_projection(const ivp_vec3r_t *offset, const ivp_vec3f_t *vertex)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot3(
                static_cast<double>(offset->k[0]), static_cast<double>(vertex->k[0]),
                static_cast<double>(offset->k[1]), static_cast<double>(vertex->k[1]),
                static_cast<double>(offset->k[2]), static_cast<double>(vertex->k[2]),
                &sum)) {
            double res;
            if (ivp_x87_cert::to_double(sum, &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.multiply(fp.load(offset->k[0]), fp.load(vertex->k[0]));
    const X87_Float80 y = fp.multiply(fp.load(offset->k[1]), fp.load(vertex->k[1]));
    const X87_Float80 z = fp.multiply(fp.load(offset->k[2]), fp.load(vertex->k[2]));
    return fp.store_double(fp.add(fp.add(z, y), x));
}

bool ivp_x87_better_vertex_walk_gradient(const ivp_vec3r_t *offset, const ivp_vec3f_t *vertex,
                                         const ivp_vec3f_t *neighbor, double projection,
                                         double best_gradient, double *gradient)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.multiply(fp.load(offset->k[0]), fp.load(neighbor->k[0]));
    const X87_Float80 y = fp.multiply(fp.load(offset->k[1]), fp.load(neighbor->k[1]));
    const X87_Float80 z = fp.multiply(fp.load(offset->k[2]), fp.load(neighbor->k[2]));
    const X87_Float80 difference = fp.subtract(fp.add(fp.add(x, y), z), fp.load(projection));
    if (fp.compare(difference, fp.load(0.0)) != X87_Arithmetic::GREATER)
        return false;

    const X87_Float80 dx = fp.subtract(fp.load(neighbor->k[0]), fp.load(vertex->k[0]));
    const X87_Float80 dy = fp.subtract(fp.load(neighbor->k[1]), fp.load(vertex->k[1]));
    const X87_Float80 dz = fp.subtract(fp.load(neighbor->k[2]), fp.load(vertex->k[2]));
    const float edge_square = fp.store_float(fp.add(fp.add(fp.multiply(dz, dz), fp.multiply(dy, dy)),
                                                    fp.multiply(dx, dx)));
    const X87_Float80 inverse_length = ivp_x87_isqrt(fp, fp.load(edge_square), 2);
    const X87_Float80 scaled = fp.multiply(inverse_length, fp.load(fp.store_double(difference)));
    // The selected gradient is stored as a double. The candidate stays extended for the comparison.
    if (fp.compare(scaled, fp.load(best_gradient)) != X87_Arithmetic::GREATER)
        return false;
    *gradient = fp.store_double(scaled);
    return true;
}
#endif

static X87_Float80 ivp_x87_determinant2(X87_Arithmetic &fp,
                                        double a, double b, double c, double d)
{
    return fp.subtract(fp.multiply(fp.load(a), fp.load(d)), fp.multiply(fp.load(b), fp.load(c)));
}

static X87_Float80 ivp_x87_hull_determinant_extended(X87_Arithmetic &fp,
                                                     double *const rows[], int dimension)
{
    const double *a = rows[0];
    const double *b = rows[1];
    if (dimension == 2)
        return ivp_x87_determinant2(fp, a[0], a[1], b[0], b[1]);

    const double *c = rows[2];
    const X87_Float80 x = fp.multiply(fp.load(a[0]), ivp_x87_determinant2(fp, b[1], b[2], c[1], c[2]));
    const X87_Float80 y = fp.multiply(fp.load(b[0]), ivp_x87_determinant2(fp, a[1], a[2], c[1], c[2]));
    const X87_Float80 z = fp.multiply(fp.load(c[0]), ivp_x87_determinant2(fp, a[1], a[2], b[1], b[2]));
    return fp.add(fp.subtract(x, y), z);
}

double ivp_x87_hull_determinant(double *const rows[], int dimension)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.scalar_result(ivp_x87_hull_determinant_extended(fp, rows, dimension));
}

int ivp_x87_hull_determinant_exceeds(double *const rows[], int dimension, double maximum)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 determinant = fp.absolute(ivp_x87_hull_determinant_extended(fp, rows, dimension));
    return fp.compare(determinant, fp.load(maximum)) == X87_Arithmetic::GREATER;
}

static X87_Float80 ivp_x87_hull_plane_dot(X87_Arithmetic &fp, const double point[3],
                                          const double normal[3])
{
    const X87_Float80 x = fp.multiply(fp.load(point[0]), fp.load(normal[0]));
    const X87_Float80 y = fp.multiply(fp.load(point[1]), fp.load(normal[1]));
    const X87_Float80 z = fp.multiply(fp.load(point[2]), fp.load(normal[2]));
    return fp.add(fp.add(x, y), z);
}

bool ivp_x87_set_hull_plane_offset(double *const vertices[3], const double origin[3],
                                   const double normal[3], double tolerance, double *offset)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 plane_offset = fp.negate(ivp_x87_hull_plane_dot(fp, origin, normal));
    const X87_Float80 maximum = fp.load(tolerance);
    *offset = fp.store_double(plane_offset);

    // Keep the unrounded offset while checking that the three vertices lie on the plane.
    for (int vertex = 2; vertex >= 0; --vertex)
    {
        if (vertices[vertex] == origin)
            continue;
        const X87_Float80 projection = ivp_x87_hull_plane_dot(fp, vertices[vertex], normal);
        const X87_Float80 distance = fp.absolute(fp.add(plane_offset, projection));
        if (fp.compare(distance, maximum) == X87_Arithmetic::GREATER)
            return true;
    }
    return false;
}

double ivp_x87_hull_plane_gauss_offset(const double *point, const double *normal, int dimension)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    double offset = fp.store_double(fp.negate(fp.multiply(fp.load(point[0]), fp.load(normal[0]))));
    for (int i = 1; i < dimension; ++i)
    {
        const X87_Float80 product = fp.multiply(fp.load(point[i]), fp.load(normal[i]));
        offset = fp.store_double(fp.subtract(fp.load(offset), product));
    }
    return offset;
}

double ivp_x87_hull_plane_distance(const double point[3], const double normal[3], double offset)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && ivp_x87_cert::input_safe(offset)) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot3(point[0], normal[0], point[1], normal[1], point[2], normal[2], &sum)) {
            double res;
            if (ivp_x87_cert::to_double(ivp_x87_cert::dd_add_f64(sum, offset), &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.multiply(fp.load(point[0]), fp.load(normal[0]));
    const X87_Float80 y = fp.multiply(fp.load(point[1]), fp.load(normal[1]));
    const X87_Float80 z = fp.multiply(fp.load(point[2]), fp.load(normal[2]));
    return fp.store_double(fp.add(fp.add(fp.add(z, y), x), fp.load(offset)));
}

int ivp_x87_normalize_hull_plane(double normal[3], unsigned orientation,
                                 double min_denominator, const double *minimum,
                                 unsigned *below_minimum, double *length)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.load(normal[0]);
    const X87_Float80 y = fp.load(normal[1]);
    const X87_Float80 z = fp.load(normal[2]);
    const X87_Float80 magnitude = fp.square_root(
        fp.add(fp.add(fp.multiply(z, z), fp.multiply(y, y)), fp.multiply(x, x)));
    if (fp.compare(magnitude, fp.load(min_denominator)) != X87_Arithmetic::GREATER)
        return 0;

    if (minimum && below_minimum)
    {
        const X87_Arithmetic::Relation relation = fp.compare(magnitude, fp.load(*minimum));
        *below_minimum = relation == X87_Arithmetic::LESS || relation == X87_Arithmetic::UNORDERED;
    }
    *length = fp.store_double(magnitude);
    const X87_Float80 divisor = orientation ? magnitude : fp.negate(magnitude);
    for (int axis = 0; axis < 3; ++axis)
        normal[axis] = fp.store_double(fp.divide(fp.load(normal[axis]), divisor));
    return 1;
}

double ivp_x87_length_squared3f(const float point[3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        ivp_x87_cert::cert_dd sq;
        if (ivp_x87_cert::dd_dot3_f32(point[0], point[0], point[1], point[1], point[2], point[2], &sq)) {
            double res;
            if (ivp_x87_cert::to_double(sq, &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.scalar_result(ivp_x87_point_square(fp, point));
}

float ivp_x87_minimum_rotational_inertia(const ivp_vec3f_t *inertia, float factor)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 length = fp.square_root(ivp_x87_point_square(fp, inertia->k));
    return fp.store_float(fp.multiply(length, fp.load(factor)));
}

double ivp_x87_length3f(const float point[3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        ivp_x87_cert::cert_dd sq, len;
        if (ivp_x87_cert::dd_dot3_f32(point[0], point[0], point[1], point[1], point[2], point[2], &sq) &&
            ivp_x87_cert::dd_sqrt(sq, &len)) {
            double res;
            if (ivp_x87_cert::to_double(len, &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.scalar_result(fp.square_root(ivp_x87_point_square(fp, point)));
}

double ivp_x87_length3d(const double point[3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        ivp_x87_cert::cert_dd sq, len;
        if (ivp_x87_cert::dd_dot3(point[0], point[0], point[1], point[1], point[2], point[2], &sq) &&
            ivp_x87_cert::dd_sqrt(sq, &len)) {
            double res;
            if (ivp_x87_cert::to_double(len, &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.scalar_result(fp.square_root(ivp_x87_point_square(fp, point)));
}

bool ivp_x87_normalize3f(float point[3], int steps, double epsilon, double *length)
{
    return ivp_x87_normalize_point(point, steps, epsilon, length);
}

bool ivp_x87_normalize3d(double point[3], int steps, double epsilon, double *length)
{
    return ivp_x87_normalize_point(point, steps, epsilon, length);
}

#ifdef IVP_REAL_DOUBLE
void ivp_x87_quat_interpolate(ivp_quatr_t *out, const ivp_quatr_t *from,
                              const ivp_quatr_t *to, ivp_real_t time)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 a[4] = {fp.load(from->x), fp.load(from->y), fp.load(from->z), fp.load(from->w)};
    const X87_Float80 b[4] = {fp.load(to->x), fp.load(to->y), fp.load(to->z), fp.load(to->w)};
    const X87_Float80 one = fp.load(1.0);
    const X87_Float80 step = fp.load(time);
    X87_Float80 cosine = fp.add(fp.add(fp.add(fp.multiply(a[2], b[2]), fp.multiply(a[1], b[1])),
                                        fp.multiply(b[3], a[3])), fp.multiply(a[0], b[0]));
    const bool same_hemisphere = fp.compare(cosine, fp.load(0.0)) == X87_Arithmetic::GREATER;
    const X87_Float80 sign = fp.load(same_hemisphere ? 1.0 : -1.0);
    if (!same_hemisphere)
        cosine = fp.negate(cosine);
    const X87_Arithmetic::Relation relation = fp.compare(cosine, fp.load(1.0 - static_cast<double>(0.001f)));
    ivp_real_t result[4];
    if (relation == X87_Arithmetic::LESS || relation == X87_Arithmetic::UNORDERED) {
        const double stored_cosine = fp.store_double(cosine);
        const X87_Float80 cos_angle = fp.load(stored_cosine);
        const X87_Float80 angle = fp.load(ivp_acosd(stored_cosine));
        const X87_Float80 inverse_sine = fp.divide(one,
            fp.square_root(fp.subtract(one, fp.multiply(cos_angle, cos_angle))));
        const X87_Float80 first = fp.multiply(inverse_sine, ivp_x87_sine(fp, fp.multiply(fp.subtract(one, step), angle)));
        const X87_Float80 second = fp.multiply(fp.multiply(ivp_x87_sine(fp, fp.multiply(angle, step)), sign),
                                               fp.load(fp.store_double(inverse_sine)));
        for (int component = 0; component < 4; ++component)
            ivp_x87_store(fp, result[component],
                          fp.add(fp.multiply(first, a[component]), fp.multiply(second, b[component])));
    } else {
        X87_Float80 interpolated[4];
        for (int component = 0; component < 4; ++component) {
            const X87_Float80 difference = fp.subtract(fp.multiply(sign, b[component]), a[component]);
            interpolated[component] = fp.add(fp.multiply(difference, step), a[component]);
            ivp_x87_store(fp, result[component], interpolated[component]);
        }
        const X87_Float80 half = fp.load(0.5);
        const X87_Float80 w = interpolated[3];
        const X87_Float80 square_half = fp.multiply(fp.add(ivp_x87_point_square(fp, result),
                                                           fp.multiply(w, w)), half);
        X87_Float80 factor = fp.subtract(fp.load(1.5), square_half);
        for (int i = 0; i < 2; ++i)
            factor = fp.add(factor, fp.subtract(half, fp.multiply(fp.multiply(factor, factor), square_half)));
        for (int component = 0; component < 4; ++component)
            ivp_x87_store(fp, result[component], fp.multiply(factor, fp.load(result[component])));
    }
    *out = {result[0], result[1], result[2], result[3]};
}
#endif

void ivp_x87_quat_invert_mult(ivp_real_t out[4], const ivp_real_t left[4],
                              const ivp_real_t right[4])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        const double ax = -static_cast<double>(left[0]), ay = -static_cast<double>(left[1]);
        const double az = -static_cast<double>(left[2]), aw = static_cast<double>(left[3]);
        const double bx = static_cast<double>(right[0]), by = static_cast<double>(right[1]);
        const double bz = static_cast<double>(right[2]), bw = static_cast<double>(right[3]);
        ivp_x87_cert::cert_dd cx, cy, cz, cw;
        if (ivp_x87_cert::dd_dot4(ay, bz, aw, bx, ax, bw, -az, by, &cx) &&
            ivp_x87_cert::dd_dot4(az, bx, ay, bw, aw, by, -ax, bz, &cy) &&
            ivp_x87_cert::dd_dot4(aw, bz, az, bw, ax, by, -ay, bx, &cz) &&
            ivp_x87_cert::dd_dot4(aw, bw, -ax, bx, -ay, by, -az, bz, &cw)) {
#ifdef IVP_REAL_DOUBLE
            double r[4];
            if (ivp_x87_cert::to_double(cx, &r[0]) && ivp_x87_cert::to_double(cy, &r[1]) &&
                ivp_x87_cert::to_double(cz, &r[2]) && ivp_x87_cert::to_double(cw, &r[3])) {
                out[0] = r[0]; out[1] = r[1]; out[2] = r[2]; out[3] = r[3];
                return;
            }
#else
            float r[4];
            if (ivp_x87_cert::to_float(cx, &r[0]) && ivp_x87_cert::to_float(cy, &r[1]) &&
                ivp_x87_cert::to_float(cz, &r[2]) && ivp_x87_cert::to_float(cw, &r[3])) {
                out[0] = r[0]; out[1] = r[1]; out[2] = r[2]; out[3] = r[3];
                return;
            }
#endif
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 ax = fp.load(-left[0]), ay = fp.load(-left[1]);
    const X87_Float80 az = fp.load(-left[2]), aw = fp.load(left[3]);
    const X87_Float80 bx = fp.load(right[0]), by = fp.load(right[1]);
    const X87_Float80 bz = fp.load(right[2]), bw = fp.load(right[3]);
    const X87_Float80 x = fp.subtract(fp.add(fp.add(
        fp.multiply(ay, bz), fp.multiply(aw, bx)), fp.multiply(ax, bw)), fp.multiply(az, by));
    const X87_Float80 y = fp.subtract(fp.add(fp.add(
        fp.multiply(az, bx), fp.multiply(ay, bw)), fp.multiply(aw, by)), fp.multiply(ax, bz));
    const X87_Float80 z = fp.subtract(fp.add(fp.add(
        fp.multiply(aw, bz), fp.multiply(az, bw)), fp.multiply(ax, by)), fp.multiply(ay, bx));
    const X87_Float80 w = fp.subtract(fp.subtract(fp.subtract(
        fp.multiply(aw, bw), fp.multiply(ax, bx)), fp.multiply(ay, by)), fp.multiply(az, bz));
    ivp_x87_store(fp, out[0], x);
    ivp_x87_store(fp, out[1], y);
    ivp_x87_store(fp, out[2], z);
    ivp_x87_store(fp, out[3], w);
}

void ivp_x87_quat_mult(ivp_real_t out[4], const ivp_real_t left[4],
                       const ivp_real_t right[4])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        const double ax = static_cast<double>(left[0]), ay = static_cast<double>(left[1]);
        const double az = static_cast<double>(left[2]), aw = static_cast<double>(left[3]);
        const double bx = static_cast<double>(right[0]), by = static_cast<double>(right[1]);
        const double bz = static_cast<double>(right[2]), bw = static_cast<double>(right[3]);
        ivp_x87_cert::cert_dd cx, cy, cz, cw;
        if (ivp_x87_cert::dd_dot4(ax, bw, bz, ay, aw, bx, -az, by, &cx) &&
            ivp_x87_cert::dd_dot4(aw, by, bw, ay, az, bx, -bz, ax, &cy) &&
            ivp_x87_cert::dd_dot4(aw, bz, ax, by, az, bw, -bx, ay, &cz) &&
            ivp_x87_cert::dd_dot4(aw, bw, -ax, bx, -ay, by, -az, bz, &cw)) {
#ifdef IVP_REAL_DOUBLE
            double r[4];
            if (ivp_x87_cert::to_double(cx, &r[0]) && ivp_x87_cert::to_double(cy, &r[1]) &&
                ivp_x87_cert::to_double(cz, &r[2]) && ivp_x87_cert::to_double(cw, &r[3])) {
                out[0] = r[0]; out[1] = r[1]; out[2] = r[2]; out[3] = r[3];
                return;
            }
#else
            float r[4];
            if (ivp_x87_cert::to_float(cx, &r[0]) && ivp_x87_cert::to_float(cy, &r[1]) &&
                ivp_x87_cert::to_float(cz, &r[2]) && ivp_x87_cert::to_float(cw, &r[3])) {
                out[0] = r[0]; out[1] = r[1]; out[2] = r[2]; out[3] = r[3];
                return;
            }
#endif
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 ax = fp.load(left[0]), ay = fp.load(left[1]);
    const X87_Float80 az = fp.load(left[2]), aw = fp.load(left[3]);
    const X87_Float80 bx = fp.load(right[0]), by = fp.load(right[1]);
    const X87_Float80 bz = fp.load(right[2]), bw = fp.load(right[3]);

    const X87_Float80 x = fp.subtract(fp.add(fp.add(fp.multiply(ax, bw),
        fp.multiply(bz, ay)), fp.multiply(aw, bx)), fp.multiply(az, by));
    const X87_Float80 y = fp.subtract(fp.add(fp.add(fp.multiply(aw, by),
        fp.multiply(bw, ay)), fp.multiply(az, bx)), fp.multiply(bz, ax));
    const X87_Float80 z = fp.subtract(fp.add(fp.add(fp.multiply(aw, bz),
        fp.multiply(ax, by)), fp.multiply(az, bw)), fp.multiply(bx, ay));
    const X87_Float80 w = fp.subtract(fp.subtract(fp.subtract(fp.multiply(aw, bw),
        fp.multiply(ax, bx)), fp.multiply(ay, by)), fp.multiply(az, bz));

    ivp_x87_store(fp, out[0], x);
    ivp_x87_store(fp, out[1], y);
    ivp_x87_store(fp, out[2], z);
    ivp_x87_store(fp, out[3], w);
}

template<bool StoreZ = true, class Vector>
static void ivp_x87_cross_extended(X87_Arithmetic &fp, const Vector *left,
                                   const Vector *right, X87_Float80 cross[3])
{
    for (int axis = 0; axis < 3; ++axis)
    {
        const int y = (axis + 1) % 3, z = (axis + 2) % 3;
        cross[axis] = fp.subtract(fp.multiply(fp.load(left->k[y]), fp.load(right->k[z])),
                                 fp.multiply(fp.load(right->k[y]), fp.load(left->k[z])));
    }
    if (StoreZ) cross[2] = fp.load(fp.store_float(cross[2]));
}

void ivp_x87_cross3f(const ivp_vec3f_t *left, const ivp_vec3f_t *right, ivp_vec3f_t *cross)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(left->k[0]) && ivp_x87_cert::f32_input_safe(left->k[1]) && ivp_x87_cert::f32_input_safe(left->k[2]) &&
        ivp_x87_cert::f32_input_safe(right->k[0]) && ivp_x87_cert::f32_input_safe(right->k[1]) && ivp_x87_cert::f32_input_safe(right->k[2])) {
        /* float * float is exact in double (48 <= 53 bits) and exact in x87. */
        float res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const int y = (axis + 1) % 3, z = (axis + 2) % 3;
            const double p0 = static_cast<double>(left->k[y]) * static_cast<double>(right->k[z]);
            const double p1 = static_cast<double>(right->k[y]) * static_cast<double>(left->k[z]);
            const double d = p0 - p1;
            if (d == 0.0) {
                res[axis] = static_cast<float>(d);
            } else if (!ivp_x87_cert::to_float_f64(d, (ivp_x87_cert::U53_GUARD + ivp_x87_cert::U64_GUARD) * std::fabs(d), &res[axis])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 components[3];
    ivp_x87_cross_extended(fp, left, right, components);
    for (int axis = 0; axis < 3; ++axis)
        cross->k[axis] = fp.store_float(components[axis]);
}

void ivp_x87_accumulate_world_impulse(const ivp_transform_r_t *transform, const ivp_vec3r_t *point,
                                      const ivp_vec3f_t *impulse, float inverse_mass,
                                      const ivp_vec3f_t *inverse_inertia,
                                      ivp_vec3f_t *linear, ivp_vec3f_t *angular)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    ivp_vec3f_t offset;
    for (int axis = 0; axis < 3; ++axis)
        offset.k[axis] = fp.store_float(fp.subtract(fp.load(point->k[axis]), fp.load(transform->pos.k[axis])));

    X87_Float80 cross[3];
    ivp_x87_cross_extended<false>(fp, &offset, impulse, cross);
    for (int axis = 0; axis < 3; ++axis)
        cross[axis] = fp.load(fp.store_float(cross[axis]));

    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 x = fp.multiply(fp.load(transform->rot.rows[0].k[axis]), cross[0]);
        const X87_Float80 y = fp.multiply(fp.load(transform->rot.rows[1].k[axis]), cross[1]);
        const X87_Float80 z = fp.multiply(fp.load(transform->rot.rows[2].k[axis]), cross[2]);
        X87_Float80 projected = fp.add(fp.add(z, y), x);
        // The last torque component stays wide through the inertia product and accumulation.
        projected = axis == 2 ? fp.load(fp.store_double(projected)) : fp.load(fp.store_float(projected));
        X87_Float80 rotation = fp.multiply(projected, fp.load(inverse_inertia->k[axis]));
        if (axis != 2)
            rotation = fp.load(fp.store_float(rotation));
        angular->k[axis] = fp.store_float(fp.add(fp.load(angular->k[axis]), rotation));

        X87_Float80 speed = fp.add(fp.load(linear->k[axis]), fp.multiply(fp.load(impulse->k[axis]), fp.load(inverse_mass)));
        if (axis != 0)
            speed = fp.load(fp.store_double(speed));
        linear->k[axis] = fp.store_float(speed);
    }
}

double ivp_x87_spring_impulse(const ivp_vec3f_t *direction, const ivp_vec3f_t *relative_speed,
                              float length, float rest_length, float stiffness, float axial_damping,
                              float lateral_damping, double step, double maximum_force, ivp_vec3f_t *impulse)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 stretch = fp.subtract(fp.load(length), fp.load(rest_length));
    const double elastic = fp.store_double(fp.multiply(stretch, fp.load(stiffness)));
    const X87_Float80 speed_x = fp.multiply(fp.load(direction->k[0]), fp.load(relative_speed->k[0]));
    const X87_Float80 speed_y = fp.multiply(fp.load(direction->k[1]), fp.load(relative_speed->k[1]));
    const X87_Float80 speed_z = fp.multiply(fp.load(direction->k[2]), fp.load(relative_speed->k[2]));
    const X87_Float80 axial_speed = fp.add(fp.add(speed_z, speed_y), speed_x);
    X87_Float80 force = fp.subtract(fp.load(elastic), fp.multiply(axial_speed, fp.load(axial_damping)));
    if (maximum_force > 0.0)
    {
        const X87_Float80 limit = fp.load(maximum_force);
        const X87_Float80 lower_limit = fp.negate(limit);
        if (fp.compare(force, limit) == X87_Arithmetic::GREATER)
            force = limit;
        else if (fp.compare(force, lower_limit) == X87_Arithmetic::LESS)
            force = lower_limit;
    }
    const X87_Float80 axial = fp.multiply(force, fp.load(step));
    const X87_Float80 lateral = fp.negate(fp.multiply(fp.load(lateral_damping), fp.load(step)));
    for (int axis = 0; axis < 3; ++axis)
    {
        X87_Float80 component = fp.multiply(fp.load(direction->k[axis]), axial);
        // The Z component stays wide until the lateral damping term is added.
        if (axis != 2)
            component = fp.load(fp.store_float(component));
        component = fp.add(fp.multiply(fp.load(relative_speed->k[axis]), lateral), component);
        if (axis != 0)
            component = fp.load(fp.store_double(component));
        impulse->k[axis] = fp.store_float(component);
    }
    return fp.store_double(force);
}

double ivp_x87_intersect_ray_edge(const double origin[3], const double direction[3], const double start[3],
                                  const double end[3], int axis, double point[3])
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const int first = (axis + 1) % 3;
    const int second = (axis + 2) % 3;
    const X87_Float80 edge_first = fp.subtract(fp.load(start[first]), fp.load(end[first]));
    const X87_Float80 edge_second = fp.subtract(fp.load(start[second]), fp.load(end[second]));
    const X87_Float80 offset_first = fp.subtract(fp.load(start[first]), fp.load(origin[first]));
    const X87_Float80 offset_second = fp.subtract(fp.load(start[second]), fp.load(origin[second]));
    const X87_Float80 numerator = fp.subtract(fp.multiply(offset_first, edge_second),
                                               fp.multiply(offset_second, edge_first));
    const X87_Float80 denominator = fp.subtract(fp.multiply(fp.load(direction[first]), edge_second),
                                                 fp.multiply(fp.load(direction[second]), edge_first));
    // Write the coordinates before narrowing the ray parameter.
    const X87_Float80 distance = fp.divide(numerator, denominator);
    for (int component = 0; component < 3; ++component)
    {
        point[component] = fp.store_double(fp.add(fp.load(origin[component]),
            fp.multiply(distance, fp.load(direction[component]))));
    }
    return fp.store_double(distance);
}

float ivp_x87_reduced_inverse_mass(double first, double second, double epsilon)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 a = fp.load(first);
    const X87_Float80 b = fp.load(second);
    const X87_Float80 sum = fp.add(a, b);
    if (fp.compare(sum, fp.load(epsilon)) != X87_Arithmetic::GREATER)
        return 0.0f;
    const X87_Float80 mass = fp.divide(fp.multiply(a, b), sum);
    IVP_ASSERT(fp.compare(mass, fp.load(static_cast<double>(1e30f))) == X87_Arithmetic::LESS);
    if (fp.compare(mass, fp.load(epsilon)) != X87_Arithmetic::GREATER)
        return 0.0f;

    // The cached inverse mass is written directly to binary32.
    return fp.store_float(fp.divide(fp.load(1.0), mass));
}

double ivp_x87_contact_gap_velocity(float friction_distance, float gap, double closing_speed,
                                    double descending_speedup)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(friction_distance) && ivp_x87_cert::f32_input_safe(gap) &&
        ivp_x87_cert::input_safe(closing_speed) && ivp_x87_cert::input_safe(descending_speedup)) {
        const auto offset = ivp_x87_cert::dd_sub_f64(
            ivp_x87_cert::dd_exact(static_cast<double>(friction_distance)),
            static_cast<double>(gap));
        const double speedup = friction_distance < gap ? descending_speedup : 1.0;
        const auto correction = ivp_x87_cert::dd_mul_by_f64(offset, speedup);
        const auto total = ivp_x87_cert::dd_add_f64(correction, closing_speed);
        double res;
        if (ivp_x87_cert::to_double(total, &res)) return res;
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 offset = fp.subtract(fp.load(friction_distance), fp.load(gap));
    const double speedup = friction_distance < gap ? descending_speedup : 1.0;
    const X87_Float80 correction = fp.multiply(offset, fp.load(speedup));
    return fp.store_double(fp.add(correction, fp.load(closing_speed)));
}

float ivp_x87_accumulate_contact_gap_energy(float energy, float pressure, float previous_gap,
                                            float current_gap)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(energy) && ivp_x87_cert::f32_input_safe(pressure) &&
        ivp_x87_cert::f32_input_safe(previous_gap) && ivp_x87_cert::f32_input_safe(current_gap)) {
        const auto diff = ivp_x87_cert::dd_sub_f64(
            ivp_x87_cert::dd_exact(static_cast<double>(previous_gap)),
            static_cast<double>(current_gap));
        const auto work = ivp_x87_cert::dd_mul_by_f64(diff, static_cast<double>(pressure));
        const auto total = ivp_x87_cert::dd_add_f64(work, static_cast<double>(energy));
        float res;
        if (ivp_x87_cert::to_float(total, &res)) return res;
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 gap_change = fp.subtract(fp.load(previous_gap), fp.load(current_gap));
    const X87_Float80 work = fp.multiply(fp.load(pressure), gap_change);
    return fp.store_float(fp.add(fp.load(energy), work));
}

static X87_Float80 ivp_x87_energy_potential(X87_Arithmetic &fp, double relative_speed,
                                            const double inertia[2], const double inverse[2])
{
    const X87_Float80 speed = fp.load(relative_speed);
    const X87_Float80 first_inverse = fp.load(inverse[0]);
    const X87_Float80 second_inverse = fp.load(inverse[1]);
    const X87_Float80 impulse = fp.divide(speed, fp.add(first_inverse, second_inverse));
    const X87_Float80 second_speed = fp.subtract(speed, fp.multiply(impulse, second_inverse));
    // The second body's energy is written to binary64 before the subtraction.
    const X87_Float80 second_inertia = fp.load(inertia[1]);
    const double second_energy = fp.store_double(fp.multiply(fp.multiply(second_speed, second_speed), second_inertia));
    const X87_Float80 first_speed = fp.multiply(impulse, first_inverse);
    const X87_Float80 first_energy = fp.multiply(fp.multiply(first_speed, first_speed), fp.load(inertia[0]));
    const X87_Float80 initial_energy = fp.multiply(fp.multiply(speed, speed), second_inertia);
    return fp.multiply(fp.subtract(fp.subtract(initial_energy, first_energy), fp.load(second_energy)),
                       fp.load(0.5));
}

double ivp_x87_mutual_energy(double angular_speed, const double inertia[2], const double inverse_inertia[2],
                             double linear_speed, const double mass[2], const double inverse_mass[2],
                             double *rotational_energy, double *translational_energy)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    *rotational_energy = fp.store_double(ivp_x87_energy_potential(fp, angular_speed, inertia, inverse_inertia));
    const X87_Float80 translation = ivp_x87_energy_potential(fp, linear_speed, mass, inverse_mass);
    *translational_energy = fp.store_double(translation);
    // The translational energy is still extended when added to the stored rotational energy.
    return fp.store_double(fp.add(translation, fp.load(*rotational_energy)));
}

double ivp_x87_mutual_energy_impulse(double relative_speed, double first_inverse,
                                     double second_inverse, double energy)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 inverse_sum = fp.add(fp.load(first_inverse), fp.load(second_inverse));
    const X87_Float80 speed = fp.load(relative_speed);
    const X87_Float80 removed = fp.load(energy);
    const X87_Float80 discriminant = fp.subtract(fp.multiply(speed, speed),
        fp.multiply(fp.add(removed, removed), inverse_sum));
    const X87_Float80 root = fp.square_root(fp.absolute(discriminant));
    return fp.store_double(fp.multiply(fp.subtract(speed, root), fp.divide(fp.load(1.0), inverse_sum)));
}

void ivp_x87_apply_single_contact_impulse(const ivp_vec3f_t *normal, const ivp_vec3f_t *jacobian,
    float inverse_mass, const ivp_vec3f_t *inverse_inertia, double impulse, bool first_body,
    ivp_vec3r_t *linear_speed, ivp_vec3f_t *angular_speed)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(inverse_mass) && ivp_x87_cert::input_safe(impulse) &&
        ivp_x87_cert::f32_input_safe(normal->k[0]) && ivp_x87_cert::f32_input_safe(normal->k[1]) && ivp_x87_cert::f32_input_safe(normal->k[2]) &&
        ivp_x87_cert::f32_input_safe(jacobian->k[0]) && ivp_x87_cert::f32_input_safe(jacobian->k[1]) && ivp_x87_cert::f32_input_safe(jacobian->k[2]) &&
        ivp_x87_cert::f32_input_safe(inverse_inertia->k[0]) && ivp_x87_cert::f32_input_safe(inverse_inertia->k[1]) && ivp_x87_cert::f32_input_safe(inverse_inertia->k[2]) &&
        ivp_x87_cert::f32_input_safe(angular_speed->k[0]) && ivp_x87_cert::f32_input_safe(angular_speed->k[1]) && ivp_x87_cert::f32_input_safe(angular_speed->k[2]) &&
        ivp_x87_cert::input_safe(static_cast<double>(linear_speed->k[0])) &&
        ivp_x87_cert::input_safe(static_cast<double>(linear_speed->k[1])) &&
        ivp_x87_cert::input_safe(static_cast<double>(linear_speed->k[2]))) {
        const double ang_imp = first_body ? -impulse : impulse;
        auto lin_imp = ivp_x87_cert::dd_mul_f64(ang_imp, static_cast<double>(inverse_mass));
        bool ok = true;
        if (first_body) {
            double lin_d;
            if (ivp_x87_cert::to_double(lin_imp, &lin_d)) {
                lin_imp = ivp_x87_cert::dd_exact(lin_d);
            } else {
                ok = false;
            }
        }
        if (ok && ivp_x87_cert::input_safe(lin_imp.hi)) {
            float out_ang[3], out_lin[3];
            for (int axis = 0; axis < 3; ++axis) {
                const float lever = static_cast<float>(
                    static_cast<double>(jacobian->k[axis]) * static_cast<double>(inverse_inertia->k[axis]));
                const auto rot = ivp_x87_cert::dd_add_f64(
                    ivp_x87_cert::dd_mul_f64(static_cast<double>(lever), ang_imp),
                    static_cast<double>(angular_speed->k[axis]));
                const auto trans = ivp_x87_cert::dd_add_f64(
                    ivp_x87_cert::dd_mul_by_f64(lin_imp, static_cast<double>(normal->k[axis])),
                    static_cast<double>(linear_speed->k[axis]));
                if (axis == 2) {
                    double rot_d;
                    if (!ivp_x87_cert::to_double(rot, &rot_d)) { ok = false; break; }
                    out_ang[2] = static_cast<float>(rot_d);
                } else {
                    if (!ivp_x87_cert::to_float(rot, &out_ang[axis])) { ok = false; break; }
                }
                if (axis == 2 || (!first_body && axis == 1)) {
                    double trans_d;
                    if (!ivp_x87_cert::to_double(trans, &trans_d)) { ok = false; break; }
                    out_lin[axis] = static_cast<float>(trans_d);
                } else {
                    if (!ivp_x87_cert::to_float(trans, &out_lin[axis])) { ok = false; break; }
                }
            }
            if (ok) {
                for (int axis = 0; axis < 3; ++axis) {
                    angular_speed->k[axis] = out_ang[axis];
                    linear_speed->k[axis] = static_cast<ivp_real_t>(out_lin[axis]);
                }
                return;
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 angular_impulse = fp.load(first_body ? -impulse : impulse);
    X87_Float80 linear_impulse = fp.multiply(angular_impulse, fp.load(inverse_mass));

    // The first body passes its linear impulse to the vector method as a double.
    if (first_body)
        linear_impulse = fp.load(fp.store_double(linear_impulse));

    for (int axis = 0; axis < 3; ++axis)
    {
        const float lever = fp.store_float(fp.multiply(fp.load(jacobian->k[axis]),
                                                      fp.load(inverse_inertia->k[axis])));
        X87_Float80 rotation = fp.add(fp.load(angular_speed->k[axis]), fp.multiply(fp.load(lever), angular_impulse));
        X87_Float80 translation = fp.add(fp.load(linear_speed->k[axis]),
                                          fp.multiply(fp.load(normal->k[axis]), linear_impulse));

        // The vector method spills Z. The inlined second body's linear update spills Y and Z.
        if (axis == 2)
            rotation = fp.load(fp.store_double(rotation));
        if (axis == 2 || (!first_body && axis == 1))
            translation = fp.load(fp.store_double(translation));
        angular_speed->k[axis] = fp.store_float(rotation);
        linear_speed->k[axis] = static_cast<ivp_real_t>(fp.store_float(translation));
    }
}

void ivp_x87_accumulate_friction_normal_impulse(const ivp_vec3f_t *normal,
    const ivp_vec3f_t *angular_jacobian, float inverse_mass, const ivp_vec3f_t *inverse_inertia,
    double impulse, bool keep_first_inertia_extended, ivp_vec3r_t *linear, ivp_vec3r_t *angular)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(inverse_mass) && ivp_x87_cert::input_safe(impulse) &&
        ivp_x87_cert::f32_input_safe(normal->k[0]) && ivp_x87_cert::f32_input_safe(normal->k[1]) && ivp_x87_cert::f32_input_safe(normal->k[2]) &&
        ivp_x87_cert::f32_input_safe(angular_jacobian->k[0]) && ivp_x87_cert::f32_input_safe(angular_jacobian->k[1]) && ivp_x87_cert::f32_input_safe(angular_jacobian->k[2]) &&
        ivp_x87_cert::f32_input_safe(inverse_inertia->k[0]) && ivp_x87_cert::f32_input_safe(inverse_inertia->k[1]) && ivp_x87_cert::f32_input_safe(inverse_inertia->k[2]) &&
        ivp_x87_cert::input_safe(static_cast<double>(linear->k[0])) &&
        ivp_x87_cert::input_safe(static_cast<double>(linear->k[1])) &&
        ivp_x87_cert::input_safe(static_cast<double>(linear->k[2])) &&
        ivp_x87_cert::input_safe(static_cast<double>(angular->k[0])) &&
        ivp_x87_cert::input_safe(static_cast<double>(angular->k[1])) &&
        ivp_x87_cert::input_safe(static_cast<double>(angular->k[2]))) {
        const auto lin_imp = ivp_x87_cert::dd_mul_f64(impulse, static_cast<double>(inverse_mass));
        if (ivp_x87_cert::input_safe(lin_imp.hi)) {
            float out_ang[3], out_lin[3];
            bool ok = true;
            for (int axis = 0; axis < 3; ++axis) {
                double lever = static_cast<double>(angular_jacobian->k[axis]) *
                               static_cast<double>(inverse_inertia->k[axis]); /* exact in double */
                if (axis != 0 || !keep_first_inertia_extended) {
                    lever = static_cast<double>(static_cast<float>(lever));
                }
                const auto rot = ivp_x87_cert::dd_add_f64(
                    ivp_x87_cert::dd_mul_f64(lever, impulse),
                    static_cast<double>(angular->k[axis]));
                const auto trans = ivp_x87_cert::dd_add_f64(
                    ivp_x87_cert::dd_mul_by_f64(lin_imp, static_cast<double>(normal->k[axis])),
                    static_cast<double>(linear->k[axis]));
                if (!ivp_x87_cert::to_float(rot, &out_ang[axis]) ||
                    !ivp_x87_cert::to_float(trans, &out_lin[axis])) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                for (int axis = 0; axis < 3; ++axis) {
                    angular->k[axis] = static_cast<ivp_real_t>(out_ang[axis]);
                    linear->k[axis] = static_cast<ivp_real_t>(out_lin[axis]);
                }
                return;
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 normal_impulse = fp.load(impulse);
    const X87_Float80 linear_impulse = fp.multiply(normal_impulse, fp.load(inverse_mass));
    for (int axis = 0; axis < 3; ++axis)
    {
        X87_Float80 lever_arm = fp.multiply(fp.load(angular_jacobian->k[axis]),
                                            fp.load(inverse_inertia->k[axis]));
        if (axis != 0 || !keep_first_inertia_extended)
            lever_arm = fp.load(fp.store_float(lever_arm));
        const X87_Float80 rotation = fp.add(fp.load(angular->k[axis]),
                                            fp.multiply(lever_arm, normal_impulse));
        angular->k[axis] = static_cast<ivp_real_t>(fp.store_float(rotation));

        // Opposing contact impulses may cancel to a small residual.
        const X87_Float80 translation = fp.add(fp.load(linear->k[axis]),
                                               fp.multiply(fp.load(normal->k[axis]), linear_impulse));
        linear->k[axis] = static_cast<ivp_real_t>(fp.store_float(translation));
    }
}

void ivp_x87_directional_inertia(const float weighted_axis[3], double epsilon,
                                 double *inertia, double *inverse_inertia)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 length = fp.square_root(ivp_x87_point_square(fp, weighted_axis));
    const X87_Arithmetic::Relation relation = fp.compare(length, fp.load(epsilon));
    if (relation == X87_Arithmetic::LESS || relation == X87_Arithmetic::UNORDERED)
    {
        *inertia = *inverse_inertia = 1.0;
        return;
    }

    *inertia = fp.store_double(length);
    *inverse_inertia = fp.store_double(fp.divide(fp.load(1.0), length));
}

static X87_Float80 ivp_x87_worst_case_effective_mass_extended(X87_Arithmetic &fp,
    const ivp_vec3f_t *point, const ivp_vec3f_t *inverse_inertia, float inverse_mass)
{
    const X87_Float80 x = fp.load(point->k[0]);
    const X87_Float80 y = fp.load(point->k[1]);
    const X87_Float80 z = fp.load(point->k[2]);
    const X87_Float80 square_x = fp.load(fp.store_float(fp.multiply(x, x)));
    const X87_Float80 square_y = fp.load(fp.store_float(fp.multiply(y, y)));
    const X87_Float80 square_z = fp.multiply(z, z);
    // The Z square stays wide until the other two components have been summed.
    const X87_Float80 squares[3] = {
        fp.load(fp.store_float(fp.add(square_y, square_z))),
        fp.load(fp.store_float(fp.add(square_x, square_z))),
        fp.add(square_x, square_y)
    };
    float maximum = fp.store_float(fp.multiply(squares[0], fp.load(inverse_inertia->k[0])));
    for (int axis = 1; axis < 3; ++axis) {
        const float component = fp.store_float(fp.multiply(squares[axis], fp.load(inverse_inertia->k[axis])));
        if (component > maximum)
            maximum = component;
    }
    return fp.divide(fp.load(1.0), fp.add(fp.load(maximum), fp.load(inverse_mass)));
}

double ivp_x87_worst_case_effective_mass(const ivp_vec3f_t *point,
                                         const ivp_vec3f_t *inverse_inertia, float inverse_mass)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.scalar_result(ivp_x87_worst_case_effective_mass_extended(fp, point, inverse_inertia, inverse_mass));
}

float ivp_x87_worst_case_inverse_mass(const ivp_vec3f_t *point, const ivp_vec3f_t *inverse_inertia,
                                      float inverse_mass, double epsilon)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 mass = ivp_x87_worst_case_effective_mass_extended(fp, point, inverse_inertia, inverse_mass);
    IVP_ASSERT(fp.compare(mass, fp.load(static_cast<double>(1e30f))) == X87_Arithmetic::LESS);
    if (fp.compare(mass, fp.load(epsilon)) != X87_Arithmetic::GREATER)
        return 0.0f;

    // Keep the effective mass in extended precision until the inverse is stored.
    return fp.store_float(fp.divide(fp.load(1.0), mass));
}

static X87_Float80 ivp_x87_round_double(X87_Arithmetic &fp, const X87_Float80 &value)
{
    return fp.load(fp.store_double(value));
}

template<class Vector>
static X87_Float80 ivp_x87_point_dot(X87_Arithmetic &fp, const Vector *left, const Vector *right)
{
    return fp.add(fp.add(fp.multiply(fp.load(left->k[2]), fp.load(right->k[2])),
                         fp.multiply(fp.load(left->k[1]), fp.load(right->k[1]))),
                  fp.multiply(fp.load(left->k[0]), fp.load(right->k[0])));
}

double ivp_x87_single_contact_impulse(const ivp_vec3f_t *normal, const ivp_vec3f_t jacobian[2],
    const ivp_vec3f_t linear_speed[2], const ivp_vec3f_t *const angular_speed[2],
    float desired_gap, float gap, float speedup, float descending_speedup, float effective_mass,
    double inverse_step, float *pressure)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(desired_gap) && ivp_x87_cert::f32_input_safe(gap) &&
        ivp_x87_cert::f32_input_safe(speedup) && ivp_x87_cert::f32_input_safe(descending_speedup) &&
        ivp_x87_cert::f32_input_safe(effective_mass) && ivp_x87_cert::input_safe(inverse_step)) {
        ivp_x87_cert::cert_dd closing = ivp_x87_cert::dd_exact(0.0);
        bool ok = true;
        if (angular_speed[0]) {
            ivp_x87_cert::cert_dd d_lin, d_ang;
            if (ivp_x87_cert::dd_dot3(
                    static_cast<double>(linear_speed[0].k[0]), static_cast<double>(normal->k[0]),
                    static_cast<double>(linear_speed[0].k[1]), static_cast<double>(normal->k[1]),
                    static_cast<double>(linear_speed[0].k[2]), static_cast<double>(normal->k[2]), &d_lin) &&
                ivp_x87_cert::dd_dot3(
                    static_cast<double>(angular_speed[0]->k[0]), static_cast<double>(jacobian[0].k[0]),
                    static_cast<double>(angular_speed[0]->k[1]), static_cast<double>(jacobian[0].k[1]),
                    static_cast<double>(angular_speed[0]->k[2]), static_cast<double>(jacobian[0].k[2]), &d_ang)) {
                closing = ivp_x87_cert::dd_add(d_lin, d_ang);
            } else {
                ok = false;
            }
        }
        if (ok && angular_speed[1]) {
            double c0_d;
            ivp_x87_cert::cert_dd d_lin, d_ang;
            if (ivp_x87_cert::to_double(closing, &c0_d) &&
                ivp_x87_cert::dd_dot3(
                    static_cast<double>(linear_speed[1].k[0]), static_cast<double>(normal->k[0]),
                    static_cast<double>(linear_speed[1].k[1]), static_cast<double>(normal->k[1]),
                    static_cast<double>(linear_speed[1].k[2]), static_cast<double>(normal->k[2]), &d_lin) &&
                ivp_x87_cert::dd_dot3(
                    static_cast<double>(angular_speed[1]->k[0]), static_cast<double>(jacobian[1].k[0]),
                    static_cast<double>(angular_speed[1]->k[1]), static_cast<double>(jacobian[1].k[1]),
                    static_cast<double>(angular_speed[1]->k[2]), static_cast<double>(jacobian[1].k[2]), &d_ang)) {
                closing = ivp_x87_cert::dd_sub(ivp_x87_cert::dd_exact(c0_d), ivp_x87_cert::dd_add(d_lin, d_ang));
            } else {
                ok = false;
            }
        }
        if (ok) {
            const auto offset = ivp_x87_cert::dd_sub_f64(
                ivp_x87_cert::dd_exact(static_cast<double>(desired_gap)), static_cast<double>(gap));
            const auto gain = (desired_gap < gap)
                ? ivp_x87_cert::dd_mul_f64(static_cast<double>(speedup), static_cast<double>(descending_speedup))
                : ivp_x87_cert::dd_exact(static_cast<double>(speedup));
            if (ivp_x87_cert::input_safe(offset.hi) && ivp_x87_cert::input_safe(gain.hi)) {
                const auto target = ivp_x87_cert::dd_add(ivp_x87_cert::dd_mul(offset, gain), closing);
                if (ivp_x87_cert::input_safe(target.hi)) {
                    double impulse;
                    if (ivp_x87_cert::to_double(
                            ivp_x87_cert::dd_mul_by_f64(target, static_cast<double>(effective_mass)), &impulse)) {
                        if (impulse <= 0.0) {
                            *pressure = 0.0f;
                            return impulse;
                        }
                        float p_out;
                        if (ivp_x87_cert::input_safe(impulse) &&
                            ivp_x87_cert::to_float(ivp_x87_cert::dd_mul_f64(impulse, inverse_step), &p_out)) {
                            *pressure = p_out;
                            return impulse;
                        }
                    }
                }
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 closing_speed = fp.load(0.0);
    if (angular_speed[0])
        closing_speed = fp.add(ivp_x87_point_dot(fp, linear_speed, normal),
                               ivp_x87_point_dot(fp, angular_speed[0], jacobian));
    if (angular_speed[1])
    {
        // Only the two-body path reloads the first body's normal velocity from its spill slot.
        const X87_Float80 second = fp.add(ivp_x87_point_dot(fp, linear_speed + 1, normal),
                                         ivp_x87_point_dot(fp, angular_speed[1], jacobian + 1));
        closing_speed = fp.subtract(ivp_x87_round_double(fp, closing_speed), second);
    }

    const X87_Float80 offset = fp.subtract(fp.load(desired_gap), fp.load(gap));
    X87_Float80 gain = fp.load(speedup);
    if (desired_gap < gap)
        gain = fp.multiply(gain, fp.load(descending_speedup));
    const X87_Float80 target = fp.add(fp.multiply(offset, gain), closing_speed);
    const double impulse = fp.store_double(fp.multiply(target, fp.load(effective_mass)));
    *pressure = impulse > 0.0 ? fp.store_float(fp.multiply(fp.load(impulse), fp.load(inverse_step))) : 0.0f;
    return impulse;
}

double ivp_x87_contact_normal_velocity(double previous, bool first_body,
                                       const ivp_vec3f_t *linear_speed, const ivp_vec3f_t *angular_speed,
                                       const ivp_vec3f_t *normal, const ivp_vec3f_t *angular_jacobian)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && (first_body || ivp_x87_cert::input_safe(previous))) {
        ivp_x87_cert::cert_dd rot_dd, lin_dd;
        double rot_d;
        if (ivp_x87_cert::dd_dot3_f32(
                angular_speed->k[0], angular_jacobian->k[0],
                angular_speed->k[1], angular_jacobian->k[1],
                angular_speed->k[2], angular_jacobian->k[2], &rot_dd) &&
            ivp_x87_cert::to_double(rot_dd, &rot_d) &&
            ivp_x87_cert::dd_dot3_f32(
                linear_speed->k[0], normal->k[0],
                linear_speed->k[1], normal->k[1],
                linear_speed->k[2], normal->k[2], &lin_dd)) {
            const auto closing = ivp_x87_cert::dd_add_f64(lin_dd, rot_d);
            const auto out = first_body ? closing
                : ivp_x87_cert::dd_sub(ivp_x87_cert::dd_exact(previous), closing);
            double res;
            if (ivp_x87_cert::to_double(out, &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 rotation = ivp_x87_round_double(fp, ivp_x87_point_dot(fp, angular_speed, angular_jacobian));
    const X87_Float80 closing = fp.add(ivp_x87_point_dot(fp, linear_speed, normal), rotation);
    return fp.store_double(first_body ? closing : fp.subtract(fp.load(previous), closing));
}

double ivp_x87_accumulate_contact_response(double previous, bool store_angular_response, double sign,
                                           const ivp_vec3f_t *linear_delta, const ivp_vec3f_t *angular_delta,
                                           const ivp_vec3f_t *normal, const ivp_vec3f_t *angular_jacobian)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(previous) && ivp_x87_cert::input_safe(sign)) {
        ivp_x87_cert::cert_dd ang_dd, lin_dd;
        if (ivp_x87_cert::dd_dot3_f32(
                angular_delta->k[0], angular_jacobian->k[0],
                angular_delta->k[1], angular_jacobian->k[1],
                angular_delta->k[2], angular_jacobian->k[2], &ang_dd)) {
            bool ang_ok = true;
            if (store_angular_response) {
                double ang_d;
                if (ivp_x87_cert::to_double(ang_dd, &ang_d)) {
                    ang_dd = ivp_x87_cert::dd_exact(ang_d);
                } else {
                    ang_ok = false;
                }
            }
            if (ang_ok && ivp_x87_cert::dd_dot3_f32(
                    linear_delta->k[0], normal->k[0],
                    linear_delta->k[1], normal->k[1],
                    linear_delta->k[2], normal->k[2], &lin_dd)) {
                const auto projected = ivp_x87_cert::dd_add(lin_dd, ang_dd);
                const auto scaled = ivp_x87_cert::dd_mul_by_f64(projected, sign);
                const auto total = ivp_x87_cert::dd_add_f64(scaled, previous);
                double res;
                if (ivp_x87_cert::to_double(total, &res)) return res;
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 angular = ivp_x87_point_dot(fp, angular_delta, angular_jacobian);
    if (store_angular_response)
        angular = ivp_x87_round_double(fp, angular);
    const X87_Float80 projected = fp.add(ivp_x87_point_dot(fp, linear_delta, normal), angular);
    return fp.store_double(fp.add(fp.load(previous), fp.multiply(fp.load(sign), projected)));
}

#if IVP_X87_CERT_FAST
static IVP_CERT_COLD_NOINLINE void ivp_x87_add_scaled_row_x87(
    double *target, const double *source, double factor, int count)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 scale = fp.load(factor);
    for (int i = 0; i < count; ++i)
        target[i] = fp.store_double(fp.add(fp.multiply(fp.load(source[i]), scale), fp.load(target[i])));
}

static IVP_CERT_COLD_NOINLINE void ivp_x87_add_scaled_scalar_range(
    double *target, const double *source, double factor, int count)
{
    for (int i = 0; i < count; ++i) {
        const double s = source[i];
        const double t = target[i];
        if (s == 0.0 && std::isfinite(t)) {
            target[i] = s * factor + t;
            continue;
        }
        if (ivp_x87_cert::input_safe(s) && ivp_x87_cert::input_safe(t)) {
            const ivp_x87_cert::dd_t p = ivp_x87_cert::two_prod(s, factor);
            const ivp_x87_cert::dd_t sum = ivp_x87_cert::two_sum(p.hi, t);
            const double lo = sum.lo + p.lo;
            const double err = ((2.0 * ivp_x87_cert::U64_GUARD) * (std::fabs(p.hi) + std::fabs(sum.hi))
                              + ivp_x87_cert::U53_GUARD * (std::fabs(sum.lo) + std::fabs(p.lo)))
                              * (1.0 + 1.0e-12);
            double res;
            if (ivp_x87_cert::to_double(sum.hi, lo, err, &res)) {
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
    if (ivp_x87_cert::round_nearest() && ivp_x87_cert::input_safe(factor)) {
        if (factor == 0.0) {
            bool all_finite = true;
            for (int i = 0; i < count; ++i) {
                if (!std::isfinite(source[i]) || !std::isfinite(target[i])) {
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
#if IVP_X87_CERT_NEON
            const float64x2_t fv = vdupq_n_f64(factor);
            for (; i + 1 < count; i += 2) {
                if (!ivp_x87_cert::neon_add_scaled_pair(target + i, source + i, fv)) {
                    ivp_x87_add_scaled_scalar_range(target + i, source + i, factor, 2);
                }
            }
#endif
            if (i < count) {
                const double s = source[i];
                const double t = target[i];
                if (s == 0.0 && std::isfinite(t)) {
                    target[i] = s * factor + t;
                } else if (ivp_x87_cert::input_safe(s) && ivp_x87_cert::input_safe(t)) {
                    const ivp_x87_cert::dd_t p = ivp_x87_cert::two_prod(s, factor);
                    const ivp_x87_cert::dd_t sum = ivp_x87_cert::two_sum(p.hi, t);
                    const double lo = sum.lo + p.lo;
                    const double err = (2.01 * ivp_x87_cert::U64_GUARD) * (std::fabs(p.hi) + std::fabs(sum.hi))
                                     + (1.01 * ivp_x87_cert::U53_GUARD) * (std::fabs(sum.lo) + std::fabs(p.lo));
                    double res;
                    if (ivp_x87_cert::to_double(sum.hi, lo, err, &res)) {
                        target[i] = res;
                    } else {
                        ivp_x87_add_scaled_row_x87(target + i, source + i, factor, 1);
                    }
                } else {
                    ivp_x87_add_scaled_row_x87(target + i, source + i, factor, 1);
                }
            }
            return;
        }
    }
    ivp_x87_add_scaled_row_x87(target, source, factor, count);
    return;
#else
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 scale = fp.load(factor);
    for (int i = 0; i < count; ++i)
        target[i] = fp.store_double(fp.add(fp.multiply(fp.load(source[i]), scale), fp.load(target[i])));
#endif
}

double ivp_x87_dot_product_forward(const double *left, const double *right, int count)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot_forward(left, right, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return 0.0;
            double res;
            if (ivp_x87_cert::to_double(sum, &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 sum = fp.load(0.0);
    for (int i = 0; i < count; ++i)
        sum = fp.add(sum, fp.multiply(fp.load(left[i]), fp.load(right[i])));
    return fp.store_double(sum);
}

static X87_Float80 ivp_x87_accumulate_dot_product_backward(X87_Arithmetic &fp,
                                                           const double *left, const double *right, int count)
{
    X87_Float80 sum = fp.load(0.0);
    for (int i = count - 1; i >= 0; --i)
        sum = fp.add(sum, fp.multiply(fp.load(left[i]), fp.load(right[i])));
    return sum;
}

double ivp_x87_dot_product_backward(const double *left, const double *right, int count)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot_backward(left, right, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return 0.0;
            double res;
            if (ivp_x87_cert::to_double(sum, &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.store_double(ivp_x87_accumulate_dot_product_backward(fp, left, right, count));
}

double ivp_x87_back_substitute_lu_row(double value, const double *upper, const double *solution, int count)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && ivp_x87_cert::input_safe(value)) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot_backward(upper, solution, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return value - 0.0;
            double res;
            if (ivp_x87_cert::to_double(ivp_x87_cert::dd_sub(ivp_x87_cert::dd_exact(value), sum), &res)) {
                return res;
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 sum = ivp_x87_accumulate_dot_product_backward(fp, upper, solution, count);
    return fp.store_double(fp.subtract(fp.load(value), sum));
}

static void ivp_x87_scale_row(X87_Arithmetic &fp, double *row, int count, const X87_Float80 &scale)
{
    for (int i = 0; i < count; ++i)
        row[i] = fp.store_double(fp.multiply(scale, fp.load(row[i])));
}

double ivp_x87_indexed_dot_product_with_bias(const double *left, const double *right,
                                             const int *indices, int count, double bias)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && ivp_x87_cert::input_safe(bias)) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot_indexed(left, right, indices, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return 0.0 + bias;
            double res;
            if (ivp_x87_cert::to_double(ivp_x87_cert::dd_add_f64(sum, bias), &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 sum = fp.load(0.0);
    for (int i = 0; i < count; ++i)
    {
        const int index = indices[i];
        sum = fp.add(sum, fp.multiply(fp.load(left[index]), fp.load(right[index])));
    }
    return fp.store_double(fp.add(sum, fp.load(bias)));
}

double ivp_x87_dot_product_residual(const double *left, const double *right, int count, double desired)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && ivp_x87_cert::input_safe(desired)) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot_backward(left, right, count, &sum)) {
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) return 0.0 - desired;
            double res;
            if (ivp_x87_cert::to_double(ivp_x87_cert::dd_sub_f64(sum, desired), &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 sum = ivp_x87_accumulate_dot_product_backward(fp, left, right, count);
    return fp.store_double(fp.subtract(sum, fp.load(desired)));
}

double ivp_x87_divide_double(double numerator, double denominator)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(numerator) && ivp_x87_cert::input_safe(denominator) &&
        denominator != 0.0) {
        if (numerator == 0.0) return numerator / denominator;
        double res;
        if (ivp_x87_cert::to_double(
                ivp_x87_cert::dd_div_f64(ivp_x87_cert::dd_exact(numerator), denominator), &res)) {
            return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.store_double(fp.divide(fp.load(numerator), fp.load(denominator)));
}

double ivp_x87_multiply_double(double left, double right)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(left) && ivp_x87_cert::input_safe(right)) {
        if (left == 0.0 || right == 0.0) return left * right;
        double res;
        if (ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_f64(left, right), &res)) return res;
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return fp.store_double(fp.multiply(fp.load(left), fp.load(right)));
}

bool ivp_x87_back_substitute_gauss_row(const double *upper, double *solution,
                                       int pivot, int count, double epsilon)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        pivot >= 0 && pivot < count &&
        ivp_x87_cert::input_safe(solution[pivot]) &&
        ivp_x87_cert::input_safe(upper[pivot]) &&
        ivp_x87_cert::input_safe(epsilon) && epsilon >= 0.0) {
        const int tail = count - pivot - 1;
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot_backward(upper + pivot + 1, solution + pivot + 1, tail, &sum)) {
            const double diag = upper[pivot];
            const double abs_diag = std::fabs(diag);
            if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) {
                /* All tail products are +-0.0; compute exact zero sign matching x87. */
                double res_d = solution[pivot];
                for (int i = count - 1; i > pivot; --i) {
                    res_d -= upper[i] * solution[i];
                }
                if (abs_diag < epsilon) {
                    const double thresh = epsilon * 1000.0;
                    const double abs_res = std::fabs(res_d);
                    const double margin = ivp_x87_cert::U53_GUARD * (abs_res + thresh) * 4.0;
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
                    if (ivp_x87_cert::to_double(
                            ivp_x87_cert::dd_div_f64(ivp_x87_cert::dd_exact(res_d), diag), &q)) {
                        solution[pivot] = q;
                        return true;
                    }
                }
            } else {
                ivp_x87_cert::cert_dd residual = ivp_x87_cert::dd_sub(
                    ivp_x87_cert::dd_exact(solution[pivot]), sum);
                /* Sequential x87 subtraction accumulates up to tail * u64 * |solution[pivot]|. */
                residual.err += static_cast<double>(tail + 1) * ivp_x87_cert::U64_GUARD * std::fabs(solution[pivot]);
                if (abs_diag < epsilon) {
                    const double thresh = epsilon * 1000.0;
                    const double abs_res = std::fabs(residual.hi + residual.lo);
                    const double margin = residual.err + ivp_x87_cert::U53_GUARD * (abs_res + thresh) * 4.0;
                    if (abs_res + margin < thresh) {
                        solution[pivot] = 0.0;
                        return true;
                    }
                    if (abs_res - margin > thresh) {
                        return false;
                    }
                } else if (diag != 0.0 && ivp_x87_cert::input_safe(residual.hi)) {
                    double res;
                    if (ivp_x87_cert::to_double(ivp_x87_cert::dd_div_f64(residual, diag), &res)) {
                        solution[pivot] = res;
                        return true;
                    }
                }
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 residual = fp.load(solution[pivot]);
    for (int i = count - 1; i > pivot; --i)
        residual = fp.subtract(residual, fp.multiply(fp.load(upper[i]), fp.load(solution[i])));
    const X87_Float80 diagonal = fp.load(upper[pivot]);
    const X87_Float80 eps = fp.load(epsilon);
    if (fp.compare(fp.absolute(diagonal), eps) == X87_Arithmetic::LESS)
    {
        if (fp.compare(fp.absolute(residual), fp.multiply(eps, fp.load(1000.0))) != X87_Arithmetic::LESS)
            return false;
        solution[pivot] = 0.0;
        return true;
    }
    solution[pivot] = fp.store_double(fp.divide(residual, diagonal));
    return true;
}

#if IVP_X87_CERT_FAST
static void ivp_x87_cert_scale_row_by_dd(double *row, int count,
                                         const ivp_x87_cert::cert_dd &recip,
                                         double divisor,
                                         bool &fp_ready,
                                         unsigned char *fp_buf,
                                         ivp_x87_arithmetic<IVP_X87_ARITHMETIC> *&fp_ptr,
                                         X87_Float80 &x87_recip)
{
    int i = 0;
#if IVP_X87_CERT_NEON
    for (; i + 1 < count; i += 2) {
        if (ivp_x87_cert::neon_scale_pair_by_dd(row + i, recip)) {
            continue;
        }
        for (int k = 0; k < 2; ++k) {
            const int idx = i + k;
            const double v = row[idx];
            if (v == 0.0) {
                row[idx] = v * recip.hi;
                continue;
            }
            if (ivp_x87_cert::input_safe(v)) {
                double res;
                if (ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_by_f64(recip, v), &res)) {
                    row[idx] = res;
                    continue;
                }
            }
            if (!fp_ready) {
                fp_ptr = new (fp_buf) ivp_x87_arithmetic<IVP_X87_ARITHMETIC>();
                x87_recip = fp_ptr->divide(fp_ptr->load(1.0), fp_ptr->load(divisor));
                fp_ready = true;
            }
            row[idx] = fp_ptr->store_double(fp_ptr->multiply(x87_recip, fp_ptr->load(v)));
        }
    }
#endif
    for (; i < count; ++i) {
        const double v = row[i];
        if (v == 0.0) {
            row[i] = v * recip.hi;
            continue;
        }
        if (ivp_x87_cert::input_safe(v)) {
            double res;
            if (ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_by_f64(recip, v), &res)) {
                row[i] = res;
                continue;
            }
        }
        if (!fp_ready) {
            fp_ptr = new (fp_buf) ivp_x87_arithmetic<IVP_X87_ARITHMETIC>();
            x87_recip = fp_ptr->divide(fp_ptr->load(1.0), fp_ptr->load(divisor));
            fp_ready = true;
        }
        row[i] = fp_ptr->store_double(fp_ptr->multiply(x87_recip, fp_ptr->load(v)));
    }
}
#endif

void ivp_x87_scale_rows_by_reciprocal(double divisor,
                                       double *lower, int lower_count,
                                       double *upper, int upper_count)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && divisor != 0.0 && ivp_x87_cert::input_safe(divisor)) {
        const ivp_x87_cert::cert_dd recip = ivp_x87_cert::dd_recip_f64(divisor);
        if (ivp_x87_cert::input_safe(recip.hi)) {
            bool fp_ready = false;
            ivp_x87_arithmetic<IVP_X87_ARITHMETIC> *fp_ptr = NULL;
            alignas(ivp_x87_arithmetic<IVP_X87_ARITHMETIC>) unsigned char fp_buf[sizeof(ivp_x87_arithmetic<IVP_X87_ARITHMETIC>)];
            X87_Float80 x87_recip;
            ivp_x87_cert_scale_row_by_dd(lower, lower_count, recip, divisor, fp_ready, fp_buf, fp_ptr, x87_recip);
            ivp_x87_cert_scale_row_by_dd(upper, upper_count, recip, divisor, fp_ready, fp_buf, fp_ptr, x87_recip);
            if (fp_ready) {
                fp_ptr->~ivp_x87_arithmetic<IVP_X87_ARITHMETIC>();
            }
            return;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 reciprocal = fp.divide(fp.load(1.0), fp.load(divisor));
    ivp_x87_scale_row(fp, lower, lower_count, reciprocal);
    ivp_x87_scale_row(fp, upper, upper_count, reciprocal);
}

double ivp_x87_normalize_contact_equations(double *matrix, double *desired, int count, int row_stride,
                                           double max_diagonal, double max_desired)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        max_diagonal != 0.0 && max_desired != 0.0 &&
        ivp_x87_cert::input_safe(max_diagonal) && ivp_x87_cert::input_safe(max_desired)) {
        const ivp_x87_cert::cert_dd mat_scale = ivp_x87_cert::dd_recip_f64(max_diagonal);
        double des_scale;
        if (ivp_x87_cert::to_double(ivp_x87_cert::dd_recip_f64(max_desired), &des_scale) &&
            ivp_x87_cert::input_safe(mat_scale.hi) && ivp_x87_cert::input_safe(des_scale)) {
            bool fp_ready = false;
            ivp_x87_arithmetic<IVP_X87_ARITHMETIC> *fp_ptr = NULL;
            alignas(ivp_x87_arithmetic<IVP_X87_ARITHMETIC>) unsigned char fp_buf[sizeof(ivp_x87_arithmetic<IVP_X87_ARITHMETIC>)];
            X87_Float80 x87_mat_scale;
            for (int i = 0; i < count; ++i) {
                ivp_x87_cert_scale_row_by_dd(matrix + i * row_stride, row_stride,
                                             mat_scale, max_diagonal, fp_ready, fp_buf, fp_ptr, x87_mat_scale);
            }
            for (int i = count - 1; i >= 0; --i) {
                const double v = desired[i];
                if (v == 0.0) {
                    desired[i] = v * des_scale;
                    continue;
                }
                if (ivp_x87_cert::input_safe(v)) {
                    double res;
                    if (ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_f64(v, des_scale), &res)) {
                        desired[i] = res;
                        continue;
                    }
                }
                if (!fp_ready) {
                    fp_ptr = new (fp_buf) ivp_x87_arithmetic<IVP_X87_ARITHMETIC>();
                    x87_mat_scale = fp_ptr->divide(fp_ptr->load(1.0), fp_ptr->load(max_diagonal));
                    fp_ready = true;
                }
                desired[i] = fp_ptr->store_double(fp_ptr->multiply(fp_ptr->load(v), fp_ptr->load(des_scale)));
            }
            double ret_val;
            if (!ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_by_f64(mat_scale, max_desired), &ret_val)) {
                if (!fp_ready) {
                    fp_ptr = new (fp_buf) ivp_x87_arithmetic<IVP_X87_ARITHMETIC>();
                    x87_mat_scale = fp_ptr->divide(fp_ptr->load(1.0), fp_ptr->load(max_diagonal));
                    fp_ready = true;
                }
                ret_val = fp_ptr->store_double(fp_ptr->multiply(x87_mat_scale, fp_ptr->load(max_desired)));
            }
            if (fp_ready) {
                fp_ptr->~ivp_x87_arithmetic<IVP_X87_ARITHMETIC>();
            }
            return ret_val;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 one = fp.load(1.0);
    const X87_Float80 matrix_scale = fp.divide(one, fp.load(max_diagonal));
    const X87_Float80 desired_maximum = fp.load(max_desired);
    const X87_Float80 desired_scale = ivp_x87_round_double(fp, fp.divide(one, desired_maximum));
    for (int i = 0; i < count; ++i)
    {
        double *row = matrix + i * row_stride;
        for (int j = 0; j < row_stride; ++j)
            row[j] = fp.store_double(fp.multiply(matrix_scale, fp.load(row[j])));
    }
    for (int i = count - 1; i >= 0; --i)
        desired[i] = fp.store_double(fp.multiply(fp.load(desired[i]), desired_scale));
    return fp.store_double(fp.multiply(matrix_scale, desired_maximum));
}

bool ivp_x87_solve_tangent_impulses(double m00_value, double m01_value, double m11_value, const float span[2],
                                    const ivp_vec3f_t *velocity, double inv_step, ivp_vec3f_t *impulses)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(m00_value) && ivp_x87_cert::input_safe(m01_value) &&
        ivp_x87_cert::input_safe(m11_value) && ivp_x87_cert::input_safe(inv_step) &&
        ivp_x87_cert::f32_input_safe(span[0]) && ivp_x87_cert::f32_input_safe(span[1]) &&
        ivp_x87_cert::f32_input_safe(velocity->k[0]) && ivp_x87_cert::f32_input_safe(velocity->k[1])) {
        const auto det = ivp_x87_cert::dd_sub(
            ivp_x87_cert::dd_mul_f64(m00_value, m11_value),
            ivp_x87_cert::dd_mul_f64(m01_value, m01_value));
        if (ivp_x87_cert::input_safe(det.hi)) {
            const auto det2 = ivp_x87_cert::dd_mul(det, det);
            if (det2.hi + std::fabs(det2.lo) + det2.err < 1.0e-38 * (1.0 - 1.0e-6)) {
                return false;
            }
            if (det2.hi - std::fabs(det2.lo) - det2.err > 1.0e-38 * (1.0 + 1.0e-6)) {
                ivp_x87_cert::cert_dd recip;
                if (ivp_x87_cert::dd_div_scalar_by_dd(1.0, det, &recip)) {
                    double inv00, inv01;
                    const auto inv11 = ivp_x87_cert::dd_mul_by_f64(recip, m00_value);
                    const auto a = ivp_x87_cert::dd_sub_f64(
                        ivp_x87_cert::dd_mul_f64(static_cast<double>(span[0]), inv_step),
                        static_cast<double>(velocity->k[0]));
                    const auto b = ivp_x87_cert::dd_sub_f64(
                        ivp_x87_cert::dd_mul_f64(static_cast<double>(span[1]), inv_step),
                        static_cast<double>(velocity->k[1]));
                    if (ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_by_f64(recip, m11_value), &inv00) &&
                        ivp_x87_cert::to_double(ivp_x87_cert::dd_neg(ivp_x87_cert::dd_mul_by_f64(recip, m01_value)), &inv01) &&
                        ivp_x87_cert::input_safe(inv00) && ivp_x87_cert::input_safe(inv01) &&
                        ivp_x87_cert::input_safe(inv11.hi) &&
                        ivp_x87_cert::input_safe(a.hi) && ivp_x87_cert::input_safe(b.hi)) {
                        float imp0, imp1;
                        if (ivp_x87_cert::to_float(
                                ivp_x87_cert::dd_add(ivp_x87_cert::dd_mul_by_f64(b, inv01),
                                                     ivp_x87_cert::dd_mul_by_f64(a, inv00)), &imp0) &&
                            ivp_x87_cert::to_float(
                                ivp_x87_cert::dd_add(ivp_x87_cert::dd_mul(inv11, b),
                                                     ivp_x87_cert::dd_mul_by_f64(a, inv01)), &imp1)) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 step = fp.load(inv_step);
    const X87_Float80 a = fp.subtract(fp.multiply(fp.load(span[0]), step), fp.load(velocity->k[0]));
    const X87_Float80 b = fp.subtract(fp.multiply(fp.load(span[1]), step), fp.load(velocity->k[1]));
    const X87_Float80 m00 = fp.load(m00_value);
    const X87_Float80 m01 = fp.load(m01_value);
    const X87_Float80 m11 = fp.load(m11_value);
    const X87_Float80 det = fp.subtract(fp.multiply(m00, m11), fp.multiply(m01, m01));
    const X87_Arithmetic::Relation relation = fp.compare(fp.multiply(det, det), fp.load(1e-38));
    if (relation == X87_Arithmetic::LESS || relation == X87_Arithmetic::UNORDERED)
        return false;

    const X87_Float80 reciprocal = fp.divide(fp.load(1.0), det);
    const X87_Float80 inv00 = ivp_x87_round_double(fp, fp.multiply(m11, reciprocal));
    const X87_Float80 inv01 = ivp_x87_round_double(fp, fp.negate(fp.multiply(m01, reciprocal)));
    const X87_Float80 inv11 = fp.multiply(reciprocal, m00);
    impulses->k[0] = fp.store_float(fp.add(fp.multiply(inv01, b), fp.multiply(inv00, a)));
    impulses->k[1] = fp.store_float(fp.add(fp.multiply(inv11, b), fp.multiply(inv01, a)));
    return true;
}

static X87_Float80 ivp_x87_project_reaction_lever_arm(X87_Arithmetic &fp,
                                                      const ivp_mat3r_t *rotation,
                                                      const ivp_vec3f_t *point,
                                                      const ivp_vec3f_t *direction, float lever_arm[3])
{
    X87_Float80 cross[3];
    ivp_x87_cross_extended(fp, point, direction, cross);
    X87_Float80 projected;
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 z = fp.multiply(cross[2], fp.load(rotation->rows[2].k[axis]));
        const X87_Float80 y = fp.multiply(cross[1], fp.load(rotation->rows[1].k[axis]));
        const X87_Float80 x = fp.multiply(cross[0], fp.load(rotation->rows[0].k[axis]));
        projected = fp.add(fp.add(z, y), x);
        lever_arm[axis] = fp.store_float(projected);
    }
    return projected;
}

void ivp_x87_contact_normal_jacobian(const ivp_mat3r_t *rotation, const ivp_vec3f_t *normal,
    const ivp_vec3f_t *point, bool second_body, ivp_vec3f_t *jacobian)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(point->k[0]) && ivp_x87_cert::f32_input_safe(point->k[1]) && ivp_x87_cert::f32_input_safe(point->k[2])) {
        ivp_x87_cert::cert_dd ln0, ln1_dd, ln2_dd;
        float ln1_f, ln2_f;
        if (ivp_x87_cert::dd_dot3(
                static_cast<double>(rotation->rows[0].k[0]), static_cast<double>(normal->k[0]),
                static_cast<double>(rotation->rows[1].k[0]), static_cast<double>(normal->k[1]),
                static_cast<double>(rotation->rows[2].k[0]), static_cast<double>(normal->k[2]), &ln0) &&
            ivp_x87_cert::dd_dot3(
                static_cast<double>(rotation->rows[0].k[1]), static_cast<double>(normal->k[0]),
                static_cast<double>(rotation->rows[1].k[1]), static_cast<double>(normal->k[1]),
                static_cast<double>(rotation->rows[2].k[1]), static_cast<double>(normal->k[2]), &ln1_dd) &&
            ivp_x87_cert::dd_dot3(
                static_cast<double>(rotation->rows[0].k[2]), static_cast<double>(normal->k[0]),
                static_cast<double>(rotation->rows[1].k[2]), static_cast<double>(normal->k[1]),
                static_cast<double>(rotation->rows[2].k[2]), static_cast<double>(normal->k[2]), &ln2_dd) &&
            ivp_x87_cert::to_float(ln1_dd, &ln1_f) &&
            ivp_x87_cert::to_float(ln2_dd, &ln2_f) &&
            ivp_x87_cert::input_safe(ln0.hi)) {
            const double px = static_cast<double>(point->k[0]);
            const double py = static_cast<double>(point->k[1]);
            const double pz = static_cast<double>(point->k[2]);
            const double ln1 = static_cast<double>(ln1_f);
            const double ln2 = static_cast<double>(ln2_f);
            const auto j0 = ivp_x87_cert::dd_sub(ivp_x87_cert::dd_mul_f64(ln2, py),
                                                 ivp_x87_cert::dd_mul_f64(ln1, pz));
            const auto j1 = ivp_x87_cert::dd_sub(ivp_x87_cert::dd_mul_by_f64(ln0, pz),
                                                 ivp_x87_cert::dd_mul_f64(ln2, px));
            const auto p2b_dd = ivp_x87_cert::dd_mul_by_f64(ln0, py);
            double p2b;
            const double p2a = ln1 * px; /* float * float is exact in double */
            float out[3];
            /* to_double keeps the sign of an exact zero: x87 rounds
             * ln0 * (-0) to -0.0, and -0 - (-0) must give +0. */
            if (ivp_x87_cert::to_double(p2b_dd, &p2b)) {
                const auto j2 = ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(p2a), p2b);
                if (ivp_x87_cert::to_float(j0, &out[0]) &&
                    ivp_x87_cert::to_float(j1, &out[1]) &&
                    ivp_x87_cert::to_float(j2, &out[2])) {
                    jacobian->k[0] = out[0];
                    jacobian->k[1] = out[1];
                    jacobian->k[2] = out[2];
                    return;
                }
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 local_normal[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 x = fp.multiply(fp.load(rotation->rows[0].k[axis]), fp.load(normal->k[0]));
        const X87_Float80 y = fp.multiply(fp.load(rotation->rows[1].k[axis]), fp.load(normal->k[1]));
        const X87_Float80 z = fp.multiply(fp.load(rotation->rows[2].k[axis]), fp.load(normal->k[2]));
        if (axis == 0)
            local_normal[axis] = second_body ? fp.add(fp.add(x, y), z) : fp.add(fp.add(z, y), x);
        else
            local_normal[axis] = fp.load(fp.store_float(fp.add(fp.add(y, x), z)));
    }

    const X87_Float80 x = fp.load(point->k[0]);
    const X87_Float80 y = fp.load(point->k[1]);
    const X87_Float80 z = fp.load(point->k[2]);
    // X of the rotated normal stays extended through the Y moment. The two
    // products of the Z moment are spilled before the subtraction.
    jacobian->k[0] = fp.store_float(fp.subtract(fp.multiply(local_normal[2], y), fp.multiply(local_normal[1], z)));
    jacobian->k[1] = fp.store_float(fp.subtract(fp.multiply(local_normal[0], z), fp.multiply(local_normal[2], x)));
    jacobian->k[2] = fp.store_float(fp.subtract(ivp_x87_round_double(fp, fp.multiply(local_normal[1], x)),
                                              ivp_x87_round_double(fp, fp.multiply(local_normal[0], y))));
}

void ivp_x87_inverse_transform_contact_point(const ivp_transform_r_t *transform,
                                             const ivp_vec3r_t *world, ivp_vec3f_t *local)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(static_cast<double>(world->k[0])) &&
        ivp_x87_cert::input_safe(static_cast<double>(world->k[1])) &&
        ivp_x87_cert::input_safe(static_cast<double>(world->k[2])) &&
        ivp_x87_cert::input_safe(static_cast<double>(transform->pos.k[0])) &&
        ivp_x87_cert::input_safe(static_cast<double>(transform->pos.k[1])) &&
        ivp_x87_cert::input_safe(static_cast<double>(transform->pos.k[2]))) {
        double off[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const double w = static_cast<double>(world->k[axis]);
            const double p = static_cast<double>(transform->pos.k[axis]);
            const auto d = ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(w), p);
            if (w == p) {
                off[axis] = w - p;
            } else if (!ivp_x87_cert::to_double(d, &off[axis])) {
                ok = false;
                break;
            }
        }
        if (ok) {
            float res[3];
            for (int axis = 0; axis < 3; ++axis) {
                ivp_x87_cert::cert_dd sum;
                if (!ivp_x87_cert::dd_dot3(
                        off[0], static_cast<double>(transform->rot.rows[0].k[axis]),
                        off[1], static_cast<double>(transform->rot.rows[1].k[axis]),
                        off[2], static_cast<double>(transform->rot.rows[2].k[axis]), &sum) ||
                    !ivp_x87_cert::to_float(sum, &res[axis])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 offset[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 value = fp.subtract(fp.load(world->k[axis]), fp.load(transform->pos.k[axis]));
        offset[axis] = ivp_x87_round_double(fp, value);
    }
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 y = fp.multiply(offset[1], fp.load(transform->rot.rows[1].k[axis]));
        const X87_Float80 z = fp.multiply(offset[2], fp.load(transform->rot.rows[2].k[axis]));
        const X87_Float80 x = fp.multiply(offset[0], fp.load(transform->rot.rows[0].k[axis]));
        local->k[axis] = fp.store_float(fp.add(fp.add(y, z), x));
    }
}

#if IVP_X87_CERT_FAST
static inline bool ivp_x87_cert_project_reaction_lever_arm(const ivp_mat3r_t *rotation,
                                                           const ivp_vec3f_t *point,
                                                           const ivp_vec3f_t *direction,
                                                           float lever_arm[3],
                                                           ivp_x87_cert::cert_dd *projected_z)
{
    if (!ivp_x87_cert::f32_input_safe(point->k[0]) || !ivp_x87_cert::f32_input_safe(point->k[1]) || !ivp_x87_cert::f32_input_safe(point->k[2]) ||
        !ivp_x87_cert::f32_input_safe(direction->k[0]) || !ivp_x87_cert::f32_input_safe(direction->k[1]) || !ivp_x87_cert::f32_input_safe(direction->k[2])) {
        return false;
    }
    ivp_x87_cert::cert_dd cross[3];
    for (int axis = 0; axis < 3; ++axis) {
        const int y = (axis + 1) % 3, z = (axis + 2) % 3;
        const double p0 = static_cast<double>(point->k[y]) * static_cast<double>(direction->k[z]);
        const double p1 = static_cast<double>(direction->k[y]) * static_cast<double>(point->k[z]);
        cross[axis] = ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(p0), p1);
    }
    float c2_f;
    if (!ivp_x87_cert::to_float(cross[2], &c2_f)) return false;
    cross[2] = ivp_x87_cert::dd_exact(static_cast<double>(c2_f));
    if (!ivp_x87_cert::input_safe(cross[0].hi) || !ivp_x87_cert::input_safe(cross[1].hi) || !ivp_x87_cert::input_safe(cross[2].hi)) {
        return false;
    }
    float out[3];
    ivp_x87_cert::cert_dd proj = ivp_x87_cert::dd_exact(0.0);
    for (int axis = 0; axis < 3; ++axis) {
        const double r0 = static_cast<double>(rotation->rows[0].k[axis]);
        const double r1 = static_cast<double>(rotation->rows[1].k[axis]);
        const double r2 = static_cast<double>(rotation->rows[2].k[axis]);
        if (!ivp_x87_cert::input_safe(r0) || !ivp_x87_cert::input_safe(r1) || !ivp_x87_cert::input_safe(r2)) {
            return false;
        }
        proj = ivp_x87_cert::dd_add(
            ivp_x87_cert::dd_add(ivp_x87_cert::dd_mul_by_f64(cross[2], r2),
                                 ivp_x87_cert::dd_mul_by_f64(cross[1], r1)),
            ivp_x87_cert::dd_mul_by_f64(cross[0], r0));
        if (!ivp_x87_cert::to_float(proj, &out[axis])) return false;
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
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert_project_reaction_lever_arm(rotation, point, direction, lever_arm, NULL)) {
        return;
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    ivp_x87_project_reaction_lever_arm(fp, rotation, point, direction, lever_arm);
}

double ivp_x87_reaction_normal_diagonal(const ivp_mat3r_t *rotation, const ivp_vec3f_t *point,
                                        const ivp_vec3f_t *direction, const float inverse_inertia[3],
                                        float inverse_mass, float lever_arm[3],
                                        float weighted_lever_arm[3], double previous)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(inverse_inertia[0]) &&
        ivp_x87_cert::f32_input_safe(inverse_inertia[1]) &&
        ivp_x87_cert::f32_input_safe(inverse_inertia[2]) &&
        ivp_x87_cert::f32_input_safe(inverse_mass) &&
        ivp_x87_cert::input_safe(previous)) {
        float tmp_lever[3];
        ivp_x87_cert::cert_dd proj_z;
        if (ivp_x87_cert_project_reaction_lever_arm(rotation, point, direction, tmp_lever, &proj_z) &&
            ivp_x87_cert::input_safe(proj_z.hi)) {
            const double x = static_cast<double>(tmp_lever[0]);
            const double y = static_cast<double>(tmp_lever[1]);
            const double z = static_cast<double>(tmp_lever[2]);
            const double wx_exact = x * static_cast<double>(inverse_inertia[0]);
            const double wy_exact = y * static_cast<double>(inverse_inertia[1]);
            const float wx_f = static_cast<float>(wx_exact);
            const float wy_f = static_cast<float>(wy_exact);
            const auto wz_dd = ivp_x87_cert::dd_mul_by_f64(proj_z, static_cast<double>(inverse_inertia[2]));
            float wz_f;
            if (ivp_x87_cert::to_float(wz_dd, &wz_f) && ivp_x87_cert::input_safe(wz_dd.hi)) {
                auto diag = ivp_x87_cert::dd_add_f64(
                    ivp_x87_cert::dd_mul_f64(wy_exact, y), static_cast<double>(inverse_mass));
                diag = ivp_x87_cert::dd_add(diag, ivp_x87_cert::dd_mul_by_f64(wz_dd, z));
                diag = ivp_x87_cert::dd_add(diag, ivp_x87_cert::dd_mul_f64(static_cast<double>(wx_f), x));
                diag = ivp_x87_cert::dd_add_f64(diag, previous);
                double res;
                if (ivp_x87_cert::to_double(diag, &res)) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 projected_z = ivp_x87_project_reaction_lever_arm(fp, rotation, point, direction, lever_arm);
    const X87_Float80 x = fp.load(lever_arm[0]);
    const X87_Float80 y = fp.load(lever_arm[1]);
    const X87_Float80 z = fp.load(lever_arm[2]);
    const X87_Float80 weighted_x = fp.multiply(x, fp.load(inverse_inertia[0]));
    const X87_Float80 weighted_y = fp.multiply(y, fp.load(inverse_inertia[1]));
    const X87_Float80 weighted_z = fp.multiply(projected_z, fp.load(inverse_inertia[2]));
    weighted_lever_arm[0] = fp.store_float(weighted_x);
    weighted_lever_arm[1] = fp.store_float(weighted_y);
    weighted_lever_arm[2] = fp.store_float(weighted_z);

    // The normal diagonal uses the retained projected Z and the stored X weight.
    X87_Float80 diagonal = fp.add(fp.multiply(weighted_y, y), fp.load(inverse_mass));
    diagonal = fp.add(diagonal, fp.multiply(weighted_z, z));
    diagonal = fp.add(diagonal, fp.multiply(fp.load(weighted_lever_arm[0]), x));
    return fp.store_double(fp.add(diagonal, fp.load(previous)));
}

double ivp_x87_reaction_tangent_diagonal(const float lever_arm[3], const float weighted_lever_arm[3],
                                         float inverse_mass, double previous)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(inverse_mass) && ivp_x87_cert::input_safe(previous)) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot3_f32(
                lever_arm[0], weighted_lever_arm[0],
                lever_arm[1], weighted_lever_arm[1],
                lever_arm[2], weighted_lever_arm[2], &sum)) {
            const auto d = ivp_x87_cert::dd_add_f64(
                ivp_x87_cert::dd_add_f64(sum, static_cast<double>(inverse_mass)), previous);
            double res;
            if (ivp_x87_cert::to_double(d, &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.multiply(fp.load(lever_arm[0]), fp.load(weighted_lever_arm[0]));
    const X87_Float80 y = fp.multiply(fp.load(lever_arm[1]), fp.load(weighted_lever_arm[1]));
    const X87_Float80 z = fp.multiply(fp.load(lever_arm[2]), fp.load(weighted_lever_arm[2]));
    const X87_Float80 diagonal = fp.add(fp.add(fp.add(fp.load(inverse_mass), z), y), x);
    return fp.store_double(fp.add(diagonal, fp.load(previous)));
}

double ivp_x87_reaction_tangent_coupling(const float lever_arm[3], const float weighted_lever_arm[3],
                                         double previous)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && ivp_x87_cert::input_safe(previous)) {
        ivp_x87_cert::cert_dd sum;
        if (ivp_x87_cert::dd_dot3_f32(
                lever_arm[0], weighted_lever_arm[0],
                lever_arm[1], weighted_lever_arm[1],
                lever_arm[2], weighted_lever_arm[2], &sum)) {
            double res;
            if (ivp_x87_cert::to_double(ivp_x87_cert::dd_add_f64(sum, previous), &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.multiply(fp.load(lever_arm[0]), fp.load(weighted_lever_arm[0]));
    const X87_Float80 y = fp.multiply(fp.load(lever_arm[1]), fp.load(weighted_lever_arm[1]));
    const X87_Float80 z = fp.multiply(fp.load(lever_arm[2]), fp.load(weighted_lever_arm[2]));
    return fp.store_double(fp.add(fp.add(fp.add(z, y), x), fp.load(previous)));
}

void ivp_x87_surface_speed(const ivp_mat3r_t *rotation, const ivp_vec3f_t *point,
                           const ivp_vec3f_t *linear_speed, const ivp_vec3f_t *angular_speed,
                           ivp_vec3f_t *velocity)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(point->k[0]) && ivp_x87_cert::f32_input_safe(point->k[1]) && ivp_x87_cert::f32_input_safe(point->k[2]) &&
        ivp_x87_cert::f32_input_safe(angular_speed->k[0]) && ivp_x87_cert::f32_input_safe(angular_speed->k[1]) && ivp_x87_cert::f32_input_safe(angular_speed->k[2]) &&
        ivp_x87_cert::f32_input_safe(linear_speed->k[0]) && ivp_x87_cert::f32_input_safe(linear_speed->k[1]) && ivp_x87_cert::f32_input_safe(linear_speed->k[2])) {
        /* Certified-f64: outputs are binary32 (29 guard bits in hardware double). */
        const double ax = static_cast<double>(angular_speed->k[0]);
        const double ay = static_cast<double>(angular_speed->k[1]);
        const double az = static_cast<double>(angular_speed->k[2]);
        const double px = static_cast<double>(point->k[0]);
        const double py = static_cast<double>(point->k[1]);
        const double pz = static_cast<double>(point->k[2]);
        const double c0_p0 = ay * pz, c0_p1 = py * az;
        const double c1_p0 = az * px, c1_p1 = pz * ax;
        const double c2_p0 = ax * py, c2_p1 = px * ay;
        const double c0 = c0_p0 - c0_p1;
        const double c1 = c1_p0 - c1_p1;
        const double c2_raw = c2_p0 - c2_p1;
        const double c0_err = (c0_p0 == c0_p1) ? 0.0 : (2.0 * ivp_x87_cert::U53_GUARD) * (std::fabs(c0_p0) + std::fabs(c0_p1));
        const double c1_err = (c1_p0 == c1_p1) ? 0.0 : (2.0 * ivp_x87_cert::U53_GUARD) * (std::fabs(c1_p0) + std::fabs(c1_p1));
        const double c2_err = (c2_p0 == c2_p1) ? 0.0 : (2.0 * ivp_x87_cert::U53_GUARD) * (std::fabs(c2_p0) + std::fabs(c2_p1));
        float c2_f;
        if (ivp_x87_cert::to_float_f64(c2_raw, c2_err, &c2_f)) {
            const double c2 = static_cast<double>(c2_f);
            float res[3];
            bool ok = true;
            for (int axis = 0; axis < 3; ++axis) {
                const ivp_real_t *row = rotation->rows[axis].k;
                const double r0 = static_cast<double>(row[0]);
                const double r1 = static_cast<double>(row[1]);
                const double r2 = static_cast<double>(row[2]);
                if (!ivp_x87_cert::input_safe(r0) || !ivp_x87_cert::input_safe(r1) || !ivp_x87_cert::input_safe(r2)) {
                    ok = false;
                    break;
                }
                const double t0 = c0 * r0;
                const double t1 = c1 * r1;
                const double t2 = c2 * r2;
                const double w = (t2 + t1) + t0;
                const double w_mag = std::fabs(t0) + std::fabs(t1) + std::fabs(t2);
                const double w_err = c0_err * std::fabs(r0) + c1_err * std::fabs(r1)
                                   + (6.0 * ivp_x87_cert::U53_GUARD) * w_mag;
                const double lv = static_cast<double>(linear_speed->k[axis]);
                if (axis != 2) {
                    float wf;
                    if (!ivp_x87_cert::to_float_f64(w, w_err, &wf)) { ok = false; break; }
                    const double s = static_cast<double>(wf) + lv;
                    const double s_err = (s == 0.0 && (wf == 0.0f || static_cast<double>(wf) == -lv))
                        ? 0.0 : (2.0 * ivp_x87_cert::U53_GUARD) * std::fabs(s);
                    if (!ivp_x87_cert::to_float_f64(s, s_err, &res[axis])) { ok = false; break; }
                } else {
                    const double s = w + lv;
                    const double s_err = (w_err == 0.0 && s == 0.0)
                        ? 0.0 : w_err + (4.0 * ivp_x87_cert::U53_GUARD) * (std::fabs(w) + std::fabs(lv) + std::fabs(s));
                    if (!ivp_x87_cert::to_float_f64(s, s_err, &res[2])) { ok = false; break; }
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 cross[3];
    ivp_x87_cross_extended(fp, angular_speed, point, cross);

    X87_Float80 world[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const ivp_real_t *row = rotation->rows[axis].k;
        world[axis] = fp.add(fp.add(fp.multiply(cross[2], fp.load(row[2])),
                                    fp.multiply(cross[1], fp.load(row[1]))),
                             fp.multiply(cross[0], fp.load(row[0])));
        if (axis != 2)
            world[axis] = fp.load(fp.store_float(world[axis]));
        world[axis] = fp.add(world[axis], fp.load(linear_speed->k[axis]));
        if (axis == 2)
            world[axis] = fp.load(fp.store_double(world[axis]));
    }
    for (int axis = 0; axis < 3; ++axis)
        velocity->k[axis] = fp.store_float(world[axis]);
}

void ivp_x87_test_push(const ivp_vec3f_t *point, const ivp_vec3f_t *local_impulse,
                       const ivp_vec3f_t *world_impulse, float inverse_mass,
                       const ivp_vec3f_t *inverse_inertia, ivp_vec3f_t *linear_speed,
                       ivp_vec3f_t *angular_speed)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(point->k[0]) && ivp_x87_cert::f32_input_safe(point->k[1]) && ivp_x87_cert::f32_input_safe(point->k[2]) &&
        ivp_x87_cert::f32_input_safe(local_impulse->k[0]) && ivp_x87_cert::f32_input_safe(local_impulse->k[1]) && ivp_x87_cert::f32_input_safe(local_impulse->k[2]) &&
        ivp_x87_cert::f32_input_safe(world_impulse->k[0]) && ivp_x87_cert::f32_input_safe(world_impulse->k[1]) && ivp_x87_cert::f32_input_safe(world_impulse->k[2]) &&
        ivp_x87_cert::f32_input_safe(inverse_mass) &&
        ivp_x87_cert::f32_input_safe(inverse_inertia->k[0]) && ivp_x87_cert::f32_input_safe(inverse_inertia->k[1]) && ivp_x87_cert::f32_input_safe(inverse_inertia->k[2])) {
        /* Certified-f64: outputs are binary32 and float*float products are exact in double. */
        float ang[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const int y = (axis + 1) % 3, z = (axis + 2) % 3;
            const double p0 = static_cast<double>(point->k[y]) * static_cast<double>(local_impulse->k[z]);
            const double p1 = static_cast<double>(local_impulse->k[y]) * static_cast<double>(point->k[z]);
            const double c = p0 - p1;
            const double c_err = (p0 == p1) ? 0.0 : (2.0 * ivp_x87_cert::U53_GUARD) * (std::fabs(p0) + std::fabs(p1));
            const double inv_i = static_cast<double>(inverse_inertia->k[axis]);
            if (axis == 2) {
                float c2_f;
                if (!ivp_x87_cert::to_float_f64(c, c_err, &c2_f)) { ok = false; break; }
                ang[2] = static_cast<float>(static_cast<double>(c2_f) * inv_i);
            } else {
                const double a = c * inv_i;
                const double a_err = (p0 == p1 || inv_i == 0.0) ? 0.0
                    : c_err * std::fabs(inv_i) + (2.0 * ivp_x87_cert::U53_GUARD) * std::fabs(a);
                if (!ivp_x87_cert::to_float_f64(a, a_err, &ang[axis])) { ok = false; break; }
            }
        }
        if (ok) {
            const double inv_m = static_cast<double>(inverse_mass);
            for (int axis = 0; axis < 3; ++axis) {
                linear_speed->k[axis] = static_cast<float>(static_cast<double>(world_impulse->k[axis]) * inv_m);
                angular_speed->k[axis] = ang[axis];
            }
            return;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 cross[3];
    ivp_x87_cross_extended(fp, point, local_impulse, cross);
    for (int axis = 0; axis < 3; ++axis)
    {
        X87_Float80 angular = fp.multiply(cross[axis], fp.load(inverse_inertia->k[axis]));
        if (axis == 2)
            angular = fp.load(fp.store_double(angular));
        angular_speed->k[axis] = fp.store_float(angular);
    }
    const X87_Float80 inverse = fp.load(inverse_mass);
    X87_Float80 linear[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        linear[axis] = fp.multiply(fp.load(world_impulse->k[axis]), inverse);
        if (axis != 0)
            linear[axis] = fp.load(fp.store_double(linear[axis]));
    }
    for (int axis = 0; axis < 3; ++axis)
        linear_speed->k[axis] = fp.store_float(linear[axis]);
}

void ivp_x87_accumulate_friction_easing(float span[2], const ivp_vec3f_t tangent[2],
                                        const ivp_vec3f_t *delta)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(span[0]) && ivp_x87_cert::f32_input_safe(span[1])) {
        float res[2];
        bool ok = true;
        for (int i = 0; i < 2; ++i) {
            ivp_x87_cert::cert_dd proj;
            if (!ivp_x87_cert::dd_dot3(
                    static_cast<double>(tangent[i].k[0]), static_cast<double>(delta->k[0]),
                    static_cast<double>(tangent[i].k[1]), static_cast<double>(delta->k[1]),
                    static_cast<double>(tangent[i].k[2]), static_cast<double>(delta->k[2]),
                    &proj) ||
                !ivp_x87_cert::to_float(ivp_x87_cert::dd_add_f64(proj, static_cast<double>(span[i])), &res[i])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    for (int i = 0; i < 2; ++i)
    {
        // Retain the projected displacement through the final spring update.
        const X87_Float80 projection = ivp_x87_point_dot(fp, &tangent[i], delta);
        span[i] = fp.store_float(fp.add(projection, fp.load(span[i])));
    }
}

void ivp_x87_friction_easing_delta(const ivp_vec3f_t *connection, const ivp_vec3f_t *first,
                                   const ivp_vec3f_t *second, double factor, float direction,
                                   ivp_vec3f_t *first_delta, ivp_vec3f_t *second_delta)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const auto project = [&](const ivp_vec3f_t *point) {
        const X87_Float80 px = fp.multiply(fp.load(connection->k[0]), fp.load(point->k[0]));
        const X87_Float80 py = fp.multiply(fp.load(connection->k[1]), fp.load(point->k[1]));
        const X87_Float80 pz = fp.multiply(fp.load(connection->k[2]), fp.load(point->k[2]));
        return fp.add(fp.add(pz, py), px);
    };
    const X87_Float80 projection0 = project(first);
    const X87_Float80 projection1 = fp.multiply(project(second), fp.load(direction));
    const X87_Float80 factor0 = fp.load(factor);
    const X87_Float80 factor1 = fp.multiply(fp.load(direction), factor0);
    const X87_Float80 half = fp.load(0.5);
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 coordinate = fp.load(connection->k[axis]);
        X87_Float80 part0 = fp.multiply(coordinate, projection0);
        if (axis != 2)
            part0 = fp.load(fp.store_float(part0));
        const X87_Float80 part1 = fp.load(fp.store_float(fp.multiply(coordinate, projection1)));
        X87_Float80 average = fp.add(part1, part0);
        if (axis != 1)
            average = fp.load(fp.store_float(average));
        average = fp.multiply(average, half);
        if (axis == 2)
            average = fp.load(fp.store_double(average));
        average = fp.load(fp.store_float(average));
        first_delta->k[axis] = fp.store_float(fp.multiply(fp.subtract(average, part0), factor0));
        second_delta->k[axis] = fp.store_float(fp.multiply(fp.subtract(average, part1), factor1));
    }
}

float ivp_x87_point_face_distance(const ivp_vec3r_t *normal, const ivp_vec3r_t *point,
                                  const ivp_vec3f_t *face_point)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        ivp_x87_cert::cert_dd pp, fp_dd;
        if (ivp_x87_cert::dd_dot3(
                static_cast<double>(normal->k[0]), static_cast<double>(point->k[0]),
                static_cast<double>(normal->k[1]), static_cast<double>(point->k[1]),
                static_cast<double>(normal->k[2]), static_cast<double>(point->k[2]), &pp) &&
            ivp_x87_cert::dd_dot3(
                static_cast<double>(normal->k[0]), static_cast<double>(face_point->k[0]),
                static_cast<double>(normal->k[1]), static_cast<double>(face_point->k[1]),
                static_cast<double>(normal->k[2]), static_cast<double>(face_point->k[2]), &fp_dd)) {
            float res;
            if (ivp_x87_cert::to_float(ivp_x87_cert::dd_sub(pp, fp_dd), &res)) return res;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.load(normal->k[0]);
    const X87_Float80 y = fp.load(normal->k[1]);
    const X87_Float80 z = fp.load(normal->k[2]);
    const X87_Float80 point_projection = fp.add(
        fp.add(fp.multiply(z, fp.load(point->k[2])), fp.multiply(x, fp.load(point->k[0]))),
        fp.multiply(y, fp.load(point->k[1])));
    const X87_Float80 face_projection = fp.add(
        fp.add(fp.multiply(y, fp.load(face_point->k[1])), fp.multiply(z, fp.load(face_point->k[2]))),
        fp.multiply(x, fp.load(face_point->k[0])));
    return fp.store_float(fp.subtract(point_projection, face_projection));
}

double ivp_x87_rotational_separation_speed(const ivp_vec3f_t *angular_speed,
                                           double radius, double inverse_step)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 square = fp.multiply(ivp_x87_point_square(fp, angular_speed->k), fp.load(0.000025));
    if (fp.compare(square, fp.load(0.25)) == X87_Arithmetic::GREATER)
        square = fp.load(0.25);

    const X87_Float80 angle = fp.square_root(square);
#if IVP_X87_ARITHMETIC_TRANSCENDENTAL
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> transcendental;
    const X87_Float80 cosine = transcendental.cosine(angle);
#else
    const X87_Float80 cosine = fp.load(ivp_cosd(fp.store_double(angle)));
#endif
    const X87_Float80 displacement = fp.multiply(fp.subtract(fp.load(1.0), cosine), fp.load(radius));
    return fp.scalar_result(fp.multiply(displacement, fp.load(inverse_step)));
}

double ivp_x87_impact_iteration_impulse(const double masses[2], double speed)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 m0 = fp.load(masses[0]);
    const X87_Float80 m1 = fp.load(masses[1]);
    const X87_Float80 inverse_mass = fp.divide(fp.load(1.0), fp.add(m0, m1));
    const X87_Float80 momentum = fp.multiply(fp.multiply(fp.load(2.0), m1), fp.load(speed));
    const X87_Float80 impulse = fp.multiply(fp.multiply(momentum, inverse_mass), m0);
    return fp.store_double(fp.multiply(impulse, fp.load(0.1f)));
}

void ivp_x87_impact_friction(float friction, float energy_conservation,
                             float *cosine, float *sine)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 one = fp.load(1.0f);
    const X87_Float80 impact_friction = fp.multiply(
        fp.add(fp.square_root(fp.load(energy_conservation)), one), fp.load(friction));
    const X87_Float80 angle = ivp_x87_arctangent(fp, impact_friction);
    const X87_Float80 square = fp.multiply(angle, angle);
    const X87_Float80 cosine_value = fp.add(
        fp.subtract(one, fp.multiply(square, fp.load(0.5f))),
        fp.multiply(fp.multiply(square, square), fp.load(1.0f / 24.0f)));
    *cosine = fp.store_float(cosine_value);
    *sine = fp.store_float(fp.multiply(cosine_value, impact_friction));
}

static X87_Float80 ivp_x87_square(X87_Arithmetic &fp, const X87_Float80 &value)
{
    return fp.multiply(value, value);
}

template<bool Transpose>
static void ivp_x87_rotate3d_impl(X87_Arithmetic &fp, const double rotation[3][3],
                                  const X87_Float80 input[3], double output[3])
{
    const X87_Float80 &vx = input[0];
    const X87_Float80 &vy = input[1];
    const X87_Float80 &vz = input[2];
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 x = fp.multiply(fp.load(Transpose ? rotation[0][axis] : rotation[axis][0]), vx);
        const X87_Float80 y = fp.multiply(fp.load(Transpose ? rotation[1][axis] : rotation[axis][1]), vy);
        const X87_Float80 z = fp.multiply(fp.load(Transpose ? rotation[2][axis] : rotation[axis][2]), vz);
        output[axis] = fp.store_double(axis == 0 ? fp.add(fp.add(z, y), x) : fp.add(fp.add(x, z), y));
    }
}

void ivp_x87_rotate3d(const double rotation[3][3], const double local[3], double world[3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        double res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            ivp_x87_cert::cert_dd sum;
            if (!ivp_x87_cert::dd_dot3(rotation[axis][0], local[0],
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
            } else if (!ivp_x87_cert::to_double(sum, &res[axis])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 input[3] = {fp.load(local[0]), fp.load(local[1]), fp.load(local[2])};
    ivp_x87_rotate3d_impl<false>(fp, rotation, input, world);
}

void ivp_x87_inverse_rotate3d(const double rotation[3][3], const double world[3], double local[3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        double res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            ivp_x87_cert::cert_dd sum;
            if (!ivp_x87_cert::dd_dot3(rotation[0][axis], world[0],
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
            } else if (!ivp_x87_cert::to_double(sum, &res[axis])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 input[3] = {fp.load(world[0]), fp.load(world[1]), fp.load(world[2])};
    ivp_x87_rotate3d_impl<true>(fp, rotation, input, local);
}

void ivp_x87_inverse_transform_point3d(const double rotation[3][3], const double origin[3],
                                       const double world[3], double local[3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(world[0]) && ivp_x87_cert::input_safe(world[1]) && ivp_x87_cert::input_safe(world[2]) &&
        ivp_x87_cert::input_safe(origin[0]) && ivp_x87_cert::input_safe(origin[1]) && ivp_x87_cert::input_safe(origin[2])) {
        const ivp_x87_cert::cert_dd off[3] = {
            ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(world[0]), origin[0]),
            ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(world[1]), origin[1]),
            ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(world[2]), origin[2])
        };
        if (ivp_x87_cert::input_safe(off[0].hi) && ivp_x87_cert::input_safe(off[1].hi) && ivp_x87_cert::input_safe(off[2].hi)) {
            double res[3];
            bool ok = true;
            for (int axis = 0; axis < 3; ++axis) {
                const double r0 = rotation[0][axis], r1 = rotation[1][axis], r2 = rotation[2][axis];
                if (!ivp_x87_cert::input_safe(r0) || !ivp_x87_cert::input_safe(r1) || !ivp_x87_cert::input_safe(r2)) {
                    ok = false;
                    break;
                }
                const auto sum = ivp_x87_cert::dd_add(
                    ivp_x87_cert::dd_add(ivp_x87_cert::dd_mul_by_f64(off[2], r2),
                                         ivp_x87_cert::dd_mul_by_f64(off[1], r1)),
                    ivp_x87_cert::dd_mul_by_f64(off[0], r0));
                if (!ivp_x87_cert::to_double(sum, &res[axis])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 offset[3] = {
        fp.subtract(fp.load(world[0]), fp.load(origin[0])),
        fp.subtract(fp.load(world[1]), fp.load(origin[1])),
        fp.subtract(fp.load(world[2]), fp.load(origin[2]))
    };
    ivp_x87_rotate3d_impl<true>(fp, rotation, offset, local);
}

template<bool Transpose>
static void ivp_x87_rotation_product(const double left[3][3], const double right[3][3],
                                     double output[3][3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        double result[3][3];
        bool ok = true;
        for (int row = 0; row < 3 && ok; ++row) {
            const double lx = left[row][0], ly = left[row][1], lz = left[row][2];
            for (int col = 0; col < 3; ++col) {
                const double rx = Transpose ? right[col][0] : right[0][col];
                const double ry = Transpose ? right[col][1] : right[1][col];
                const double rz = Transpose ? right[col][2] : right[2][col];
                ivp_x87_cert::cert_dd sum;
                if (!ivp_x87_cert::dd_dot3(lx, rx, ly, ry, lz, rz, &sum)) {
                    ok = false;
                    break;
                }
                if (sum.hi == 0.0 && sum.lo == 0.0 && sum.err == 0.0) {
                    const double px = lx * rx, py = ly * ry, pz = lz * rz;
                    result[row][col] = (col == 0) ? ((py + px) + pz) : ((pz + py) + px);
                } else if (!ivp_x87_cert::to_double(sum, &result[row][col])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    double result[3][3];
    for (int row = 0; row < 3; ++row)
    {
        const X87_Float80 vx = fp.load(left[row][0]);
        const X87_Float80 vy = fp.load(left[row][1]);
        const X87_Float80 vz = fp.load(left[row][2]);
        for (int col = 0; col < 3; ++col)
        {
            const X87_Float80 x = fp.multiply(vx, fp.load(Transpose ? right[col][0] : right[0][col]));
            const X87_Float80 y = fp.multiply(vy, fp.load(Transpose ? right[col][1] : right[1][col]));
            const X87_Float80 z = fp.multiply(vz, fp.load(Transpose ? right[col][2] : right[2][col]));
            const X87_Float80 sum = col == 0 ? fp.add(fp.add(y, x), z) : fp.add(fp.add(z, y), x);
            result[row][col] = fp.store_double(sum);
        }
    }
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            output[row][col] = result[row][col];
}

void ivp_x87_multiply_rotation3d(const double left[3][3], const double right[3][3], double output[3][3])
{
    ivp_x87_rotation_product<false>(left, right, output);
}

void ivp_x87_multiply_transposed_rotation3d(const double left[3][3], const double right[3][3],
                                            double output[3][3])
{
    ivp_x87_rotation_product<true>(left, right, output);
}

bool ivp_x87_invert_transform3d(double matrix[3][3], double origin[3], double epsilon)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && ivp_x87_cert::input_safe(epsilon) && epsilon >= 0.0) {
        bool safe = true;
        for (int r = 0; r < 3 && safe; ++r)
            for (int c = 0; c < 3; ++c)
                if (!ivp_x87_cert::input_safe(matrix[r][c])) { safe = false; break; }
        if (safe) {
            ivp_x87_cert::cert_dd cof[3][3];
            bool ok = true;
            for (int row = 0; row < 3 && ok; ++row) {
                const int next = (row + 1) % 3, last = (row + 2) % 3;
                for (int col = 0; col < 3; ++col) {
                    const int y = (col + 1) % 3, z = (col + 2) % 3;
                    auto c = ivp_x87_cert::dd_sub(
                        ivp_x87_cert::dd_mul_f64(matrix[next][y], matrix[last][z]),
                        ivp_x87_cert::dd_mul_f64(matrix[last][y], matrix[next][z]));
                    if (row != 2 || col != 0) {
                        double cd;
                        if (!ivp_x87_cert::to_double(c, &cd)) { ok = false; break; }
                        c = ivp_x87_cert::dd_exact(cd);
                    }
                    if (!ivp_x87_cert::input_safe(c.hi)) { ok = false; break; }
                    cof[row][col] = c;
                }
            }
            if (ok) {
                ivp_x87_cert::cert_dd det;
                if (ivp_x87_cert::dd_dot3(cof[0][2].hi, matrix[0][2],
                                          cof[0][1].hi, matrix[0][1],
                                          cof[0][0].hi, matrix[0][0], &det)) {
                    const double abs_det = std::fabs(det.hi + det.lo);
                    const double margin = det.err + ivp_x87_cert::U53_GUARD * (abs_det + epsilon) * 4.0;
                    if (abs_det + margin < epsilon) {
                        return false;
                    }
                    if (abs_det - margin > epsilon) {
                        ivp_x87_cert::cert_dd inv;
                        if (ivp_x87_cert::dd_div_scalar_by_dd(1.0, det, &inv)) {
                            double out_m[3][3];
                            for (int row = 0; row < 3 && ok; ++row) {
                                for (int col = 0; col < 3; ++col) {
                                    const auto prod = (row == 2 && col == 0)
                                        ? ivp_x87_cert::dd_mul(cof[row][col], inv)
                                        : ivp_x87_cert::dd_mul_by_f64(inv, cof[row][col].hi);
                                    if (!ivp_x87_cert::to_double(prod, &out_m[col][row])) {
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
                                ivp_x87_rotate3d(matrix, origin, translation);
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 cofactors[3][3];
    for (int row = 0; row < 3; ++row)
    {
        const int next = (row + 1) % 3, last = (row + 2) % 3;
        for (int col = 0; col < 3; ++col)
        {
            const int y = (col + 1) % 3, z = (col + 2) % 3;
            X87_Float80 cofactor = fp.subtract(
                fp.multiply(fp.load(matrix[next][y]), fp.load(matrix[last][z])),
                fp.multiply(fp.load(matrix[last][y]), fp.load(matrix[next][z])));
            // The last row's X cofactor stays extended until the inverse is written.
            if (row != 2 || col != 0)
                cofactor = ivp_x87_round_double(fp, cofactor);
            cofactors[row][col] = cofactor;
        }
    }
    const X87_Float80 determinant = fp.add(fp.add(
        fp.multiply(cofactors[0][2], fp.load(matrix[0][2])),
        fp.multiply(cofactors[0][1], fp.load(matrix[0][1]))),
        fp.multiply(cofactors[0][0], fp.load(matrix[0][0])));
    const X87_Arithmetic::Relation relation = fp.compare(fp.absolute(determinant), fp.load(epsilon));
    if (relation == X87_Arithmetic::LESS || relation == X87_Arithmetic::UNORDERED)
        return false;

    const X87_Float80 inverse = fp.divide(fp.load(1.0), determinant);
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            matrix[col][row] = fp.store_double(fp.multiply(cofactors[row][col], inverse));

    double translation[3];
    ivp_x87_rotate3d(matrix, origin, translation);
    for (int axis = 0; axis < 3; ++axis)
        origin[axis] = -translation[axis];
    return true;
}

template<bool StoreX, class Scalar>
static X87_Float80 ivp_x87_position_component(X87_Arithmetic &fp, const Scalar row[3],
                                              Scalar origin, const X87_Float80 point[3], int axis)
{
    X87_Float80 sum = fp.multiply(fp.load(row[0]), point[0]);
    if (axis != 2)
        sum = ivp_x87_round_double(fp, sum);
    sum = fp.add(fp.multiply(fp.load(row[1]), point[1]), sum);
    if (axis != 2)
        sum = ivp_x87_round_double(fp, sum);
    sum = fp.add(fp.multiply(fp.load(row[2]), point[2]), sum);
    if (StoreX && axis == 0)
        sum = ivp_x87_round_double(fp, sum);
    return fp.add(sum, fp.load(origin));
}

void ivp_x87_cross3r(const ivp_vec3r_t *left, const ivp_vec3r_t *right, ivp_vec3r_t *cross)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(static_cast<double>(left->k[0])) &&
        ivp_x87_cert::input_safe(static_cast<double>(left->k[1])) &&
        ivp_x87_cert::input_safe(static_cast<double>(left->k[2])) &&
        ivp_x87_cert::input_safe(static_cast<double>(right->k[0])) &&
        ivp_x87_cert::input_safe(static_cast<double>(right->k[1])) &&
        ivp_x87_cert::input_safe(static_cast<double>(right->k[2]))) {
        ivp_real_t res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const int y = (axis + 1) % 3, z = (axis + 2) % 3;
            const auto d = ivp_x87_cert::dd_sub(
                ivp_x87_cert::dd_mul_f64(static_cast<double>(left->k[y]), static_cast<double>(right->k[z])),
                ivp_x87_cert::dd_mul_f64(static_cast<double>(right->k[y]), static_cast<double>(left->k[z])));
#ifdef IVP_REAL_DOUBLE
            if (!ivp_x87_cert::to_double(d, &res[axis])) { ok = false; break; }
#else
            if (!ivp_x87_cert::to_float(d, &res[axis])) { ok = false; break; }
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 values[3];
    ivp_x87_cross_extended<false>(fp, left, right, values);
    for (int axis = 0; axis < 3; ++axis)
        ivp_x87_store(fp, cross->k[axis], values[axis]);
}

ivp_real_t ivp_x87_edge_contact_fraction(const ivp_vec3r_t *normal, const ivp_vec3r_t *first,
                                         const ivp_vec3r_t *last, const ivp_vec3r_t *point)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 a = ivp_x87_point_dot(fp, normal, first);
    const X87_Float80 b = ivp_x87_point_dot(fp, normal, last);
    const X87_Float80 position = ivp_x87_point_dot(fp, normal, point);
    const X87_Float80 inv_span = fp.divide(fp.load(1.0), fp.subtract(a, b));
    ivp_real_t fraction;
    ivp_x87_store(fp, fraction, fp.multiply(fp.subtract(a, position), inv_span));
    return fraction;
}

void ivp_x87_advance_position(const ivp_vec3r_t *position, const ivp_vec3r_t *velocity,
                              double elapsed, ivp_vec3r_t *out)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() && ivp_x87_cert::input_safe(elapsed)) {
        ivp_real_t res[3];
        bool ok = true;
        for (int axis = 0; axis < 3; ++axis) {
            const double p = static_cast<double>(position->k[axis]);
            const double v = static_cast<double>(velocity->k[axis]);
            if (!ivp_x87_cert::input_safe(p) || !ivp_x87_cert::input_safe(v)) { ok = false; break; }
            if (v == 0.0 || elapsed == 0.0) {
                res[axis] = static_cast<ivp_real_t>(p + v * elapsed);
                continue;
            }
            const auto sum = ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_mul_f64(v, elapsed), p);
#ifdef IVP_REAL_DOUBLE
            if (!ivp_x87_cert::to_double(sum, &res[axis])) { ok = false; break; }
#else
            if (!ivp_x87_cert::to_float(sum, &res[axis])) { ok = false; break; }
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 dt = fp.load(elapsed);
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 displacement = fp.multiply(fp.load(velocity->k[axis]), dt);
        ivp_x87_store(fp, out->k[axis], fp.add(fp.load(position->k[axis]), displacement));
    }
}

void ivp_x87_interpolate_point(const ivp_vec3r_t *first, const ivp_vec3r_t *last, ivp_real_t fraction,
                               ivp_vec3r_t *out)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 t = fp.load(fraction);
    const X87_Float80 s = fp.subtract(fp.load(1.0), t);
    for (int axis = 0; axis < 3; ++axis)
    {
        X87_Float80 a = fp.multiply(s, fp.load(first->k[axis]));
        X87_Float80 b = fp.multiply(t, fp.load(last->k[axis]));
        if (axis == 2)
        {
            a = ivp_x87_round_double(fp, a);
            b = ivp_x87_round_double(fp, b);
        }
        ivp_x87_store(fp, out->k[axis], fp.add(a, b));
    }
}

#if IVP_X87_CERT_FAST
template<bool StoreX>
static inline bool ivp_x87_cert_pos_component(const double row[3], double origin,
                                              const double p[3], int axis, double *out)
{
    if (!ivp_x87_cert::input_safe(row[0]) || !ivp_x87_cert::input_safe(row[1]) ||
        !ivp_x87_cert::input_safe(row[2]) || !ivp_x87_cert::input_safe(origin)) {
        return false;
    }
    if (axis == 2) {
        ivp_x87_cert::cert_dd sum;
        if (!ivp_x87_cert::dd_dot3(row[0], p[0], row[1], p[1], row[2], p[2], &sum)) return false;
        return ivp_x87_cert::to_double(ivp_x87_cert::dd_add_f64(sum, origin), out);
    }
    const auto m0 = ivp_x87_cert::dd_mul_f64(row[0], p[0]);
    double s0;
    if (row[0] == 0.0 || p[0] == 0.0) {
        s0 = row[0] * p[0];
    } else if (!ivp_x87_cert::to_double(m0, &s0)) {
        return false;
    }
    const auto m1 = ivp_x87_cert::dd_mul_f64(row[1], p[1]);
    const auto a1 = ivp_x87_cert::dd_add_f64(m1, s0);
    double s1;
    if (row[1] == 0.0 || p[1] == 0.0) {
        s1 = (row[1] * p[1]) + s0;
    } else if (!ivp_x87_cert::to_double(a1, &s1)) {
        return false;
    }
    const auto m2 = ivp_x87_cert::dd_mul_f64(row[2], p[2]);
    auto a2 = ivp_x87_cert::dd_add_f64(m2, s1);
    if (StoreX && axis == 0) {
        double s2;
        if (row[2] == 0.0 || p[2] == 0.0) {
            s2 = (row[2] * p[2]) + s1;
        } else if (!ivp_x87_cert::to_double(a2, &s2)) {
            return false;
        }
        a2 = ivp_x87_cert::dd_exact(s2);
    }
    return ivp_x87_cert::to_double(ivp_x87_cert::dd_add_f64(a2, origin), out);
}
#endif

void ivp_x87_transform_point3d(const double rotation[3][3], const double origin[3],
                               const double point[3], double out[3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(point[0]) && ivp_x87_cert::input_safe(point[1]) && ivp_x87_cert::input_safe(point[2])) {
        double res[3];
        if (ivp_x87_cert_pos_component<true>(rotation[0], origin[0], point, 0, &res[0]) &&
            ivp_x87_cert_pos_component<true>(rotation[1], origin[1], point, 1, &res[1]) &&
            ivp_x87_cert_pos_component<true>(rotation[2], origin[2], point, 2, &res[2])) {
            out[0] = res[0];
            out[1] = res[1];
            out[2] = res[2];
            return;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 local[3] = {fp.load(point[0]), fp.load(point[1]), fp.load(point[2])};
    for (int axis = 0; axis < 3; ++axis)
        out[axis] = fp.store_double(ivp_x87_position_component<true>(fp, rotation[axis], origin[axis], local, axis));
}

#ifdef IVP_REAL_DOUBLE
static void ivp_x87_rotate_direction(X87_Arithmetic &fp, const ivp_mat3r_t *rotation,
                                     const ivp_vec3r_t *direction, ivp_vec3r_t *world)
{
    const X87_Float80 local[3] = {fp.load(direction->k[0]), fp.load(direction->k[1]),
                                 fp.load(direction->k[2])};
    for (int axis = 0; axis < 3; ++axis)
    {
        const double *row = rotation->rows[axis].k;
        const X87_Float80 x = fp.multiply(local[0], fp.load(row[0]));
        const X87_Float80 y = fp.multiply(local[1], fp.load(row[1]));
        const X87_Float80 z = fp.multiply(local[2], fp.load(row[2]));
        world->k[axis] = fp.store_double(axis == 0 ? fp.add(fp.add(z, y), x) :
                                                    fp.add(fp.add(x, z), y));
    }
}

double ivp_x87_edge_face_projection(const ivp_mat3r_t *edge_rotation, const ivp_vec3r_t *edge,
                                    const ivp_mat3r_t *face_rotation, const ivp_vec3r_t *normal)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    ivp_vec3r_t world_edge, world_normal;
    ivp_x87_rotate_direction(fp, edge_rotation, edge, &world_edge);
    ivp_x87_rotate_direction(fp, face_rotation, normal, &world_normal);
    return fp.store_double(ivp_x87_point_dot(fp, &world_edge, &world_normal));
}

static void ivp_x87_transform_edge(X87_Arithmetic &fp, const ivp_transform_r_t *transform,
                                   const ivp_vec3r_t edge[2], ivp_vec3r_t *point, ivp_vec3r_t *direction)
{
    const X87_Float80 local[3] = {fp.load(edge[0].k[0]), fp.load(edge[0].k[1]), fp.load(edge[0].k[2])};
    for (int axis = 0; axis < 3; ++axis)
        point->k[axis] = fp.store_double(ivp_x87_position_component<true>(
            fp, transform->rot.rows[axis].k, transform->pos.k[axis], local, axis));
    ivp_x87_rotate_direction(fp, &transform->rot, &edge[1], direction);
}

double ivp_x87_edge_edge_separation(const ivp_transform_r_t *first_transform, const ivp_vec3r_t first_edge[2],
                                    const ivp_transform_r_t *second_transform, const ivp_vec3r_t second_edge[2],
                                    double orientation)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    ivp_vec3r_t first_point, first_direction, second_point, second_direction;
    ivp_x87_transform_edge(fp, first_transform, first_edge, &first_point, &first_direction);
    ivp_x87_transform_edge(fp, second_transform, second_edge, &second_point, &second_direction);
    X87_Float80 cross[3];
    ivp_x87_cross_extended<false>(fp, &first_direction, &second_direction, cross);
    ivp_vec3r_t normal;
    for (int axis = 0; axis < 3; ++axis)
        normal.k[axis] = fp.store_double(cross[axis]);

    const X87_Float80 first_projection = ivp_x87_point_dot(fp, &normal, &first_point);
    const X87_Float80 second_projection = ivp_x87_point_dot(fp, &normal, &second_point);
    const X87_Float80 gap = fp.subtract(first_projection, second_projection);
    const float square = fp.store_float(ivp_x87_point_square(fp, normal.k));
    const X87_Float80 inverse_length = ivp_x87_isqrt(fp, fp.load(square), 2);
    return fp.store_double(fp.multiply(fp.multiply(gap, inverse_length), fp.load(orientation)));
}

double ivp_x87_point_plane_separation(const ivp_transform_r_t *point_transform,
                                      const ivp_vec3r_t *point, const ivp_transform_r_t *plane_transform,
                                      const ivp_vec3r_t *plane_point, const ivp_vec3r_t *plane_normal)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 local_point[3] = {fp.load(point->k[0]), fp.load(point->k[1]), fp.load(point->k[2])};
    const X87_Float80 local_plane[3] = {fp.load(plane_point->k[0]), fp.load(plane_point->k[1]),
                                      fp.load(plane_point->k[2])};
    X87_Float80 projection[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 world_point = ivp_x87_round_double(fp, ivp_x87_position_component<true>(
            fp, point_transform->rot.rows[axis].k, point_transform->pos.k[axis], local_point, axis));
        const double *row = plane_transform->rot.rows[axis].k;
        X87_Float80 world_plane = ivp_x87_position_component<false>(
            fp, row, plane_transform->pos.k[axis], local_plane, axis);
        if (axis != 2)
            world_plane = ivp_x87_round_double(fp, world_plane);
        X87_Float80 difference = fp.subtract(world_point, world_plane);
        // The Z projection uses the unrounded plane coordinate and displacement.
        if (axis != 2)
            difference = ivp_x87_round_double(fp, difference);
        const X87_Float80 x = fp.multiply(fp.load(row[0]), fp.load(plane_normal->k[0]));
        const X87_Float80 y = fp.multiply(fp.load(row[1]), fp.load(plane_normal->k[1]));
        const X87_Float80 z = fp.multiply(fp.load(row[2]), fp.load(plane_normal->k[2]));
        const X87_Float80 normal = ivp_x87_round_double(
            fp, axis == 2 ? fp.add(fp.add(y, x), z) : fp.add(fp.add(x, z), y));
        projection[axis] = fp.multiply(difference, normal);
    }
    return fp.store_double(fp.add(fp.add(projection[2], projection[1]), projection[0]));
}
#endif

void ivp_x87_transform_mesh_vertex(const ivp_transform_r_t *transform, const ivp_vec3f_t *vertex,
                                   ivp_vec3r_t *out)
{
#if IVP_X87_CERT_FAST && defined(IVP_REAL_DOUBLE)
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(vertex->k[0]) && ivp_x87_cert::f32_input_safe(vertex->k[1]) && ivp_x87_cert::f32_input_safe(vertex->k[2])) {
        const double p[3] = {
            static_cast<double>(vertex->k[0]),
            static_cast<double>(vertex->k[1]),
            static_cast<double>(vertex->k[2])
        };
        double res[3];
        if (ivp_x87_cert_pos_component<true>(transform->rot.rows[0].k, transform->pos.k[0], p, 0, &res[0]) &&
            ivp_x87_cert_pos_component<true>(transform->rot.rows[1].k, transform->pos.k[1], p, 1, &res[1]) &&
            ivp_x87_cert_pos_component<true>(transform->rot.rows[2].k, transform->pos.k[2], p, 2, &res[2])) {
            out->k[0] = res[0];
            out->k[1] = res[1];
            out->k[2] = res[2];
            return;
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 local[3] = {fp.load(vertex->k[0]), fp.load(vertex->k[1]), fp.load(vertex->k[2])};
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 value = ivp_x87_position_component<true>(
            fp, transform->rot.rows[axis].k, transform->pos.k[axis], local, axis);
        ivp_x87_store(fp, out->k[axis], value);
    }
}

/* The world position is stored before subtracting the target origin. Keep the
 * translated direction wide through the inverse rotation. */
void ivp_x87_transform_collision_point(const ivp_vec3f_t *point,
                                       const ivp_transform_r_t *source, const ivp_transform_r_t *target,
                                       ivp_vec3r_t *out)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 local[3] = {fp.load(point->k[0]), fp.load(point->k[1]), fp.load(point->k[2])};
    X87_Float80 translated[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 world = ivp_x87_position_component<false>(
            fp, source->rot.rows[axis].k, source->pos.k[axis], local, axis);
        translated[axis] = fp.subtract(ivp_x87_round_double(fp, world), fp.load(target->pos.k[axis]));
    }
    for (int axis = 0; axis < 3; ++axis)
    {
        const X87_Float80 x = fp.multiply(fp.load(target->rot.rows[0].k[axis]), translated[0]);
        const X87_Float80 y = fp.multiply(fp.load(target->rot.rows[1].k[axis]), translated[1]);
        const X87_Float80 z = fp.multiply(fp.load(target->rot.rows[2].k[axis]), translated[2]);
        out->k[axis] = static_cast<ivp_real_t>(fp.store_double(fp.add(fp.add(z, y), x)));
    }
}

float ivp_x87_quat_rotation_axis(const ivp_vec3r_t *rotation, const ivp_mat3r_t *to_world,
                                 float inverse_step, ivp_vec3f_t *world_axis)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::f32_input_safe(inverse_step) &&
        ivp_x87_cert::input_safe(static_cast<double>(rotation->k[0])) &&
        ivp_x87_cert::input_safe(static_cast<double>(rotation->k[1])) &&
        ivp_x87_cert::input_safe(static_cast<double>(rotation->k[2]))) {
        /* Certified-f64: outputs are binary32 and isqrt(steps=3) has full 64-bit accuracy. */
        const double x = static_cast<double>(rotation->k[0]);
        const double y = static_cast<double>(rotation->k[1]);
        const double z = static_cast<double>(rotation->k[2]);
        const double sq = (x * x + y * y) + z * z;
        const double sq_err = (6.0 * ivp_x87_cert::U53_GUARD) * sq;
        if (sq + sq_err < IVP_REF_DOUBLE_EPS * (1.0 - 1.0e-6)) {
            world_axis->k[0] = 1.0f;
            world_axis->k[1] = 0.0f;
            world_axis->k[2] = 0.0f;
            return 0.0f;
        }
        if (sq - sq_err > IVP_REF_DOUBLE_EPS * (1.0 + 1.0e-6) &&
            sq >= ivp_x87_cert::F64_IN_MIN && sq <= ivp_x87_cert::F64_IN_MAX) {
            const double inv = 1.0 / std::sqrt(sq);
            const double inv_rel = 12.0 * ivp_x87_cert::U53_GUARD;
            const double angle = inv * sq; /* >= 0 */
            const double a2 = angle * angle;
            const double a3 = a2 * angle;
            const double poly = ((a3 * a2) * static_cast<double>(0.40414f)
                              + a3 * static_cast<double>(1.0f / 6.0f)) + angle;
            const double omega2 = (poly * static_cast<double>(inverse_step)) * 2.0;
            /* Conservative bound on polynomial + inv_step error (< 1e-13 * |omega2| << ulp32). */
            const double omega_err = (std::fabs(omega2) + 1.0e-30) * (128.0 * ivp_x87_cert::U53_GUARD * (1.0 + a2 * a2));
            float out_omega, out_axis[3];
            bool ok = ivp_x87_cert::to_float_f64(omega2, omega_err, &out_omega);
            for (int axis = 0; axis < 3 && ok; ++axis) {
                const ivp_vec3r_t *row = &to_world->rows[axis];
                const double r0 = static_cast<double>(row->k[0]);
                const double r1 = static_cast<double>(row->k[1]);
                const double r2 = static_cast<double>(row->k[2]);
                if (!ivp_x87_cert::input_safe(r0) || !ivp_x87_cert::input_safe(r1) || !ivp_x87_cert::input_safe(r2)) {
                    ok = false;
                    break;
                }
                const double px = r0 * x, py = r1 * y, pz = r2 * z;
                const double comp = (axis == 0) ? ((pz + py) + px) : ((px + pz) + py);
                const double cmag = std::fabs(px) + std::fabs(py) + std::fabs(pz);
                const double val = comp * inv;
                const double val_err = (cmag == 0.0) ? 0.0
                    : (16.0 * ivp_x87_cert::U53_GUARD * cmag + inv_rel * std::fabs(comp)) * inv
                      + (2.0 * ivp_x87_cert::U53_GUARD) * std::fabs(val);
                if (!ivp_x87_cert::to_float_f64(val, val_err, &out_axis[axis])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.load(rotation->k[0]), y = fp.load(rotation->k[1]), z = fp.load(rotation->k[2]);
    const X87_Float80 square = fp.add(fp.add(ivp_x87_square(fp, x), ivp_x87_square(fp, y)),
                                     ivp_x87_square(fp, z));
    if (fp.compare(square, fp.load(IVP_REF_DOUBLE_EPS)) != X87_Arithmetic::GREATER)
    {
        world_axis->k[0] = 1.0f;
        world_axis->k[1] = 0.0f;
        world_axis->k[2] = 0.0f;
        return 0.0f;
    }

    const X87_Float80 inverse = ivp_x87_isqrt(fp, square, 3);
    const X87_Float80 angle = fp.multiply(inverse, ivp_x87_round_double(fp, square));
    const X87_Float80 angle_squared = ivp_x87_square(fp, angle);
    const X87_Float80 angle_cubed = fp.multiply(angle_squared, angle);
    const X87_Float80 polynomial = fp.add(fp.add(
        fp.multiply(fp.multiply(angle_cubed, angle_squared), fp.load(0.40414f)),
        fp.multiply(angle_cubed, fp.load(1.0f / 6.0f))), angle);
    const X87_Float80 omega = fp.multiply(polynomial, fp.load(inverse_step));

    for (int axis = 0; axis < 3; ++axis)
    {
        const ivp_vec3r_t *row = &to_world->rows[axis];
        const X87_Float80 px = fp.multiply(fp.load(row->k[0]), x);
        const X87_Float80 py = fp.multiply(fp.load(row->k[1]), y);
        const X87_Float80 pz = fp.multiply(fp.load(row->k[2]), z);
        const X87_Float80 component = axis == 0 ? fp.add(fp.add(pz, py), px)
            : ivp_x87_round_double(fp, fp.add(fp.add(px, pz), py));
        world_axis->k[axis] = fp.store_float(fp.multiply(component, inverse));
    }

    return fp.store_float(fp.add(omega, omega));
}

static bool ivp_x87_quat_normalize(X87_Arithmetic &fp, double rotation[4])
{
    const X87_Float80 x = ivp_x87_square(fp, fp.load(rotation[0]));
    const X87_Float80 y = ivp_x87_square(fp, fp.load(rotation[1]));
    const X87_Float80 z = ivp_x87_square(fp, fp.load(rotation[2]));
    const X87_Float80 w = ivp_x87_square(fp, fp.load(rotation[3]));
    const X87_Float80 square = fp.add(fp.add(fp.add(x, y), z), w);
    if (fp.compare(square, fp.load(IVP_REF_DOUBLE_EPS)) != X87_Arithmetic::GREATER)
        return false;

    const X87_Float80 inverse = fp.divide(fp.load(1.0), fp.square_root(square));
    for (int i = 0; i < 4; ++i)
        rotation[i] = fp.store_double(fp.multiply(fp.load(rotation[i]), inverse));
    return true;
}

bool ivp_x87_quat_normalize(double rotation[4])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        ivp_x87_cert::cert_dd sq, root;
        if (ivp_x87_cert::dd_dot4(rotation[0], rotation[0], rotation[1], rotation[1],
                                  rotation[2], rotation[2], rotation[3], rotation[3], &sq)) {
            if (sq.hi - sq.err > IVP_REF_DOUBLE_EPS && ivp_x87_cert::dd_sqrt(sq, &root)) {
                ivp_x87_cert::cert_dd inv_dd;
                if (ivp_x87_cert::dd_div_scalar_by_dd(1.0, root, &inv_dd) &&
                    ivp_x87_cert::input_safe(inv_dd.hi)) {
                    double out[4];
                    bool ok = true;
                    for (int i = 0; i < 4; ++i) {
                        if (rotation[i] == 0.0) {
                            out[i] = rotation[i] * inv_dd.hi;
                        } else if (!ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_by_f64(inv_dd, rotation[i]), &out[i])) {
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    return ivp_x87_quat_normalize(fp, rotation);
}

void ivp_x87_quat_to_mat3(const double rotation[4], ivp_mat3r_t *matrix)
{
#if IVP_X87_CERT_FAST && defined(IVP_REAL_DOUBLE)
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(rotation[0]) && ivp_x87_cert::input_safe(rotation[1]) &&
        ivp_x87_cert::input_safe(rotation[2]) && ivp_x87_cert::input_safe(rotation[3])) {
        const double x = rotation[0], y = rotation[1], z = rotation[2], w = rotation[3];
        const double x2 = x + x, y2 = y + y, z2 = z + z; /* exact exponent +1 */
        const auto cert_prod_d = [](double a, double b, double *out) -> bool {
            if (a == 0.0 || b == 0.0) { *out = a * b; return true; }
            return ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_f64(a, b), out);
        };
        double xx, xy, xz, yy, yz, zz, wx, wy;
        if (cert_prod_d(x2, x, &xx) && cert_prod_d(y2, x, &xy) &&
            cert_prod_d(z2, x, &xz) && cert_prod_d(y2, y, &yy) &&
            cert_prod_d(z2, y, &yz) && cert_prod_d(z2, z, &zz) &&
            cert_prod_d(x2, w, &wx) && cert_prod_d(y2, w, &wy)) {
            const auto wz = ivp_x87_cert::dd_mul_f64(z2, w);
            const auto cert_1_sub_sum = [](double a, double b, double *out) -> bool {
                const auto s = ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_exact(a), b);
                return ivp_x87_cert::to_double(ivp_x87_cert::dd_sub(ivp_x87_cert::dd_exact(1.0), s), out);
            };
            const auto cert_sub = [](double a, double b, double *out) -> bool {
                if (a == b) { *out = a - b; return true; }
                return ivp_x87_cert::to_double(ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(a), b), out);
            };
            const auto cert_add = [](double a, double b, double *out) -> bool {
                if (a == 0.0 && b == 0.0) { *out = a + b; return true; }
                return ivp_x87_cert::to_double(ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_exact(a), b), out);
            };
            double m[9];
            if (cert_1_sub_sum(zz, yy, &m[0]) &&
                ivp_x87_cert::to_double(ivp_x87_cert::dd_sub(ivp_x87_cert::dd_exact(xy), wz), &m[1]) &&
                cert_add(wy, xz, &m[2]) &&
                ivp_x87_cert::to_double(ivp_x87_cert::dd_add_f64(wz, xy), &m[3]) &&
                cert_1_sub_sum(zz, xx, &m[4]) &&
                cert_sub(yz, wx, &m[5]) &&
                cert_sub(xz, wy, &m[6]) &&
                cert_add(wx, yz, &m[7]) &&
                cert_1_sub_sum(yy, xx, &m[8])) {
                matrix->rows[0].k[0] = m[0]; matrix->rows[0].k[1] = m[1]; matrix->rows[0].k[2] = m[2];
                matrix->rows[1].k[0] = m[3]; matrix->rows[1].k[1] = m[4]; matrix->rows[1].k[2] = m[5];
                matrix->rows[2].k[0] = m[6]; matrix->rows[2].k[1] = m[7]; matrix->rows[2].k[2] = m[8];
                return;
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x = fp.load(rotation[0]), y = fp.load(rotation[1]);
    const X87_Float80 z = fp.load(rotation[2]), w = fp.load(rotation[3]);
    const X87_Float80 one = fp.load(1.0);
    const X87_Float80 x2 = ivp_x87_round_double(fp, fp.add(x, x));
    const X87_Float80 y2 = ivp_x87_round_double(fp, fp.add(y, y));
    const X87_Float80 z2 = fp.add(z, z);
    const X87_Float80 xx = ivp_x87_round_double(fp, fp.multiply(x2, x));
    const X87_Float80 xy = ivp_x87_round_double(fp, fp.multiply(y2, x));
    const X87_Float80 xz = ivp_x87_round_double(fp, fp.multiply(z2, x));
    const X87_Float80 yy = ivp_x87_round_double(fp, fp.multiply(y2, y));
    const X87_Float80 yz = ivp_x87_round_double(fp, fp.multiply(z2, y));
    const X87_Float80 zz = ivp_x87_round_double(fp, fp.multiply(z2, z));
    const X87_Float80 wx = ivp_x87_round_double(fp, fp.multiply(x2, w));
    const X87_Float80 wy = ivp_x87_round_double(fp, fp.multiply(y2, w));
    const X87_Float80 wz = fp.multiply(z2, w);
    matrix->rows[0].k[0] = static_cast<ivp_real_t>(fp.store_double(fp.subtract(one, fp.add(zz, yy))));
    matrix->rows[0].k[1] = static_cast<ivp_real_t>(fp.store_double(fp.subtract(xy, wz)));
    matrix->rows[0].k[2] = static_cast<ivp_real_t>(fp.store_double(fp.add(wy, xz)));
    matrix->rows[1].k[0] = static_cast<ivp_real_t>(fp.store_double(fp.add(wz, xy)));
    matrix->rows[1].k[1] = static_cast<ivp_real_t>(fp.store_double(fp.subtract(one, fp.add(zz, xx))));
    matrix->rows[1].k[2] = static_cast<ivp_real_t>(fp.store_double(fp.subtract(yz, wx)));
    matrix->rows[2].k[0] = static_cast<ivp_real_t>(fp.store_double(fp.subtract(xz, wy)));
    matrix->rows[2].k[1] = static_cast<ivp_real_t>(fp.store_double(fp.add(wx, yz)));
    matrix->rows[2].k[2] = static_cast<ivp_real_t>(fp.store_double(fp.subtract(one, fp.add(yy, xx))));
}

template<class MatrixElement>
static void ivp_x87_quat_from_rotation(X87_Arithmetic &fp, const MatrixElement &get, double rotation[4])
{
    const X87_Float80 zero = fp.load(0.0), one = fp.load(1.0), half = fp.load(0.5);
    const auto element = [&](int row, int column) { return fp.load(get(row, column)); };
    const X87_Float80 trace = fp.add(fp.add(element(2, 2), element(0, 0)), element(1, 1));
    if (fp.compare(trace, zero) == X87_Arithmetic::GREATER)
    {
        const X87_Float80 root = fp.square_root(fp.add(trace, one));
        const X87_Float80 scale = fp.divide(half, root);
        rotation[3] = fp.store_double(fp.multiply(root, half));
        rotation[0] = fp.store_double(fp.multiply(fp.subtract(element(2, 1), element(1, 2)), scale));
        rotation[1] = fp.store_double(fp.multiply(fp.subtract(element(0, 2), element(2, 0)), scale));
        rotation[2] = fp.store_double(fp.multiply(fp.subtract(element(1, 0), element(0, 1)), scale));
    }
    else
    {
        const int next[3] = {1, 2, 0};
        int i = get(1, 1) > get(0, 0) ? 1 : 0;
        if (get(2, 2) > get(i, i))
            i = 2;
        const int j = next[i], k = next[j];
        const X87_Float80 root = fp.square_root(fp.add(
            fp.subtract(element(i, i), fp.add(element(k, k), element(j, j))), one));
        const X87_Arithmetic::Relation relation = fp.compare(root, zero);
        const X87_Float80 scale = relation == X87_Arithmetic::EQUAL ||
            relation == X87_Arithmetic::UNORDERED ? root : fp.divide(half, root);
        rotation[i] = fp.store_double(fp.multiply(root, half));
        rotation[3] = fp.store_double(fp.multiply(fp.subtract(element(k, j), element(j, k)), scale));
        rotation[j] = fp.store_double(fp.multiply(fp.add(element(j, i), element(i, j)), scale));
        rotation[k] = fp.store_double(fp.multiply(fp.add(element(k, i), element(i, k)), scale));
    }
    ivp_x87_quat_normalize(fp, rotation);
}

#if IVP_X87_CERT_FAST
template<class MatrixElement>
static bool ivp_x87_cert_quat_from_rotation(const MatrixElement &get, double rotation[4])
{
    double m[3][3];
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            m[r][c] = static_cast<double>(get(r, c));
            if (!ivp_x87_cert::input_safe(m[r][c])) return false;
        }
    }
    const auto trace = ivp_x87_cert::dd_add_f64(
        ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_exact(m[2][2]), m[0][0]), m[1][1]);
    double raw[4];
    if (trace.hi - std::fabs(trace.lo) - trace.err > 0.0) {
        ivp_x87_cert::cert_dd root, scale;
        if (!ivp_x87_cert::dd_sqrt(ivp_x87_cert::dd_add_f64(trace, 1.0), &root) ||
            !ivp_x87_cert::dd_div_scalar_by_dd(0.5, root, &scale)) {
            return false;
        }
        const auto d0 = ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(m[2][1]), m[1][2]);
        const auto d1 = ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(m[0][2]), m[2][0]);
        const auto d2 = ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(m[1][0]), m[0][1]);
        if (!ivp_x87_cert::input_safe(d0.hi) || !ivp_x87_cert::input_safe(d1.hi) || !ivp_x87_cert::input_safe(d2.hi)) {
            return false;
        }
        if (!ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_by_f64(root, 0.5), &raw[3]) ||
            !ivp_x87_cert::to_double(ivp_x87_cert::dd_mul(d0, scale), &raw[0]) ||
            !ivp_x87_cert::to_double(ivp_x87_cert::dd_mul(d1, scale), &raw[1]) ||
            !ivp_x87_cert::to_double(ivp_x87_cert::dd_mul(d2, scale), &raw[2])) {
            return false;
        }
    } else if (trace.hi + std::fabs(trace.lo) + trace.err < 0.0) {
        const int next[3] = {1, 2, 0};
        int i = m[1][1] > m[0][0] ? 1 : 0;
        if (m[2][2] > m[i][i]) i = 2;
        const int j = next[i], k = next[j];
        const auto rad = ivp_x87_cert::dd_add_f64(
            ivp_x87_cert::dd_sub(ivp_x87_cert::dd_exact(m[i][i]),
                                 ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_exact(m[k][k]), m[j][j])),
            1.0);
        ivp_x87_cert::cert_dd root, scale;
        if (!ivp_x87_cert::dd_sqrt(rad, &root) ||
            !(root.hi - std::fabs(root.lo) - root.err > 0.0) ||
            !ivp_x87_cert::dd_div_scalar_by_dd(0.5, root, &scale)) {
            return false;
        }
        const auto d3 = ivp_x87_cert::dd_sub_f64(ivp_x87_cert::dd_exact(m[k][j]), m[j][k]);
        const auto dj = ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_exact(m[j][i]), m[i][j]);
        const auto dk = ivp_x87_cert::dd_add_f64(ivp_x87_cert::dd_exact(m[k][i]), m[i][k]);
        if (!ivp_x87_cert::input_safe(d3.hi) || !ivp_x87_cert::input_safe(dj.hi) || !ivp_x87_cert::input_safe(dk.hi)) {
            return false;
        }
        if (!ivp_x87_cert::to_double(ivp_x87_cert::dd_mul_by_f64(root, 0.5), &raw[i]) ||
            !ivp_x87_cert::to_double(ivp_x87_cert::dd_mul(d3, scale), &raw[3]) ||
            !ivp_x87_cert::to_double(ivp_x87_cert::dd_mul(dj, scale), &raw[j]) ||
            !ivp_x87_cert::to_double(ivp_x87_cert::dd_mul(dk, scale), &raw[k])) {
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
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert_quat_from_rotation([&](int row, int col) { return matrix->rows[row].k[col]; },
                                        rotation)) {
        return;
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    ivp_x87_quat_from_rotation(fp, [&](int row, int col) { return matrix->rows[row].k[col]; },
                               rotation);
}

void ivp_x87_constraint_rotation_error(const double relative_rotation[3][3], double error[3])
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest()) {
        double rotation[4];
        if (ivp_x87_cert_quat_from_rotation(
                [&](int row, int col) { return relative_rotation[row][col]; }, rotation) &&
            ivp_x87_cert::input_safe(rotation[0]) &&
            ivp_x87_cert::input_safe(rotation[1]) &&
            ivp_x87_cert::input_safe(rotation[2])) {
            const double cubic = static_cast<double>(0.24f);
            const double quintic = static_cast<double>(0.58f);
            double res[3];
            bool ok = true;
            float xf;
            if (ivp_x87_cert::to_float_f64(rotation[0], 0.0, &xf)) {
                const double x = static_cast<double>(xf);
                const auto sq_x = ivp_x87_cert::dd_mul_f64(rotation[0], x);
                float sq_xf, cube_xf;
                if (ivp_x87_cert::input_safe(sq_x.hi) &&
                    ivp_x87_cert::to_float(sq_x, &sq_xf)) {
                    const auto cube_x = ivp_x87_cert::dd_mul_by_f64(sq_x, x);
                    if (ivp_x87_cert::input_safe(cube_x.hi) &&
                        ivp_x87_cert::to_float(cube_x, &cube_xf)) {
                        const auto fifth_x = ivp_x87_cert::dd_mul_by_f64(
                            ivp_x87_cert::dd_mul_by_f64(cube_x, static_cast<double>(sq_xf)), quintic);
                        const auto term3 = ivp_x87_cert::dd_mul_f64(static_cast<double>(cube_xf), cubic);
                        const auto e0 = ivp_x87_cert::dd_add_f64(
                            ivp_x87_cert::dd_add(fifth_x, term3), x + x);
                        if (!ivp_x87_cert::to_double(e0, &res[0])) ok = false;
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
                const auto sq = ivp_x87_cert::dd_mul_f64(v, v);
                if (!ivp_x87_cert::input_safe(sq.hi)) { ok = false; break; }
                const auto cube = ivp_x87_cert::dd_mul_by_f64(sq, v);
                if (!ivp_x87_cert::input_safe(cube.hi)) { ok = false; break; }
                const auto fifth = ivp_x87_cert::dd_mul_by_f64(ivp_x87_cert::dd_mul(cube, sq), quintic);
                const auto corr = ivp_x87_cert::dd_add(fifth, ivp_x87_cert::dd_mul_by_f64(cube, cubic));
                const auto e = ivp_x87_cert::dd_add_f64(corr, v + v);
                if (!ivp_x87_cert::to_double(e, &res[axis])) ok = false;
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
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    double rotation[4];
    ivp_x87_quat_from_rotation(fp, [&](int row, int col) { return relative_rotation[row][col]; },
                               rotation);
    const X87_Float80 cubic = fp.load(0.24f), quintic = fp.load(0.58f);
    // The X polynomial writes its linear term and intermediate powers to binary32.
    const X87_Float80 x = fp.load(fp.store_float(fp.load(rotation[0])));
    const X87_Float80 square_x = fp.multiply(fp.load(rotation[0]), x);
    const X87_Float80 cube_x = fp.multiply(square_x, x);
    const X87_Float80 fifth_x = fp.multiply(fp.multiply(cube_x, fp.load(fp.store_float(square_x))),
                                            quintic);
    error[0] = fp.store_double(fp.add(fp.add(fifth_x,
        fp.multiply(fp.load(fp.store_float(cube_x)), cubic)), fp.add(x, x)));
    for (int axis = 1; axis < 3; ++axis)
    {
        const X87_Float80 value = fp.load(rotation[axis]);
        const X87_Float80 square = fp.multiply(value, value);
        const X87_Float80 cube = fp.multiply(square, value);
        const X87_Float80 correction = fp.add(fp.multiply(fp.multiply(cube, square), quintic),
                                              fp.multiply(cube, cubic));
        error[axis] = fp.store_double(fp.add(fp.add(value, value), correction));
    }

    if (rotation[3] < 0.0)
        for (int axis = 0; axis < 3; ++axis)
            error[axis] = -error[axis];
}

void ivp_x87_quat_set_fast_multiple_with_clip(ivp_real_t out[4], const float angles[3],
                                              double factor)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 one = fp.load(1.0);
    const X87_Float80 half_factor = fp.multiply(fp.load(factor), fp.load(0.5));
    X87_Float80 x = ivp_x87_round_double(fp, ivp_x87_sine(fp, fp.multiply(fp.load(angles[0]), half_factor)));
    X87_Float80 y = ivp_x87_round_double(fp, ivp_x87_sine(fp, fp.multiply(fp.load(angles[1]), half_factor)));
    X87_Float80 z = ivp_x87_sine(fp, fp.multiply(half_factor, fp.load(angles[2])));
    X87_Float80 square = fp.add(fp.add(ivp_x87_square(fp, x), ivp_x87_square(fp, y)), ivp_x87_square(fp, z));
    if (fp.compare(square, one) == X87_Arithmetic::GREATER)
    {
        const X87_Float80 scale = fp.divide(fp.load(1.0 - IVP_REF_RES_EPS), fp.square_root(square));
        x = ivp_x87_round_double(fp, fp.multiply(scale, x));
        y = ivp_x87_round_double(fp, fp.multiply(scale, y));
        z = fp.multiply(scale, ivp_x87_round_double(fp, z));
        square = fp.add(fp.add(ivp_x87_square(fp, z), ivp_x87_square(fp, y)), ivp_x87_square(fp, x));
    }
    out[0] = static_cast<ivp_real_t>(fp.store_double(x));
    out[1] = static_cast<ivp_real_t>(fp.store_double(y));
    out[2] = static_cast<ivp_real_t>(fp.store_double(z));
    out[3] = static_cast<ivp_real_t>(fp.store_double(fp.square_root(fp.subtract(one, square))));
}

void ivp_x87_surface_radius_and_deviation(const float mass_center[3], const float center[3],
                                          float radius, int deviation, float step,
                                          float *out_radius, float *out_deviation)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 offset[3];
    for (int axis = 0; axis < 3; ++axis)
        offset[axis] = fp.subtract(fp.load(mass_center[axis]), fp.load(center[axis]));

    const X87_Float80 squared_shift = fp.add(fp.add(ivp_x87_square(fp, offset[0]),
                                                     ivp_x87_square(fp, offset[1])),
                                              ivp_x87_square(fp, offset[2]));
    const X87_Float80 shift = fp.square_root(squared_shift);
    const X87_Float80 bound = fp.load(radius);
    const X87_Float80 scaled_deviation = fp.multiply(
        fp.multiply(fp.load(static_cast<float>(deviation)), fp.load(step)), bound);
    *out_radius = fp.store_float(fp.add(bound, shift));
    *out_deviation = fp.store_float(fp.add(scaled_deviation, shift));
}

/* Preserve the triangle normal's extended Z component for the signed volume
 * and squared area. X and Y are rounded to float before either product. */
void ivp_x87_inertia_mass_triangle(const float p0[3], const float p1[3], const float p2[3],
                                   double *sum_det, double *sum_squared_area, float sum_mass[3])
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    X87_Float80 a[3], b[3];
    for (int i = 0; i < 3; ++i)
    {
        a[i] = ivp_x87_round_double(fp, fp.subtract(fp.load(p2[i]), fp.load(p0[i])));
        b[i] = ivp_x87_round_double(fp, fp.subtract(fp.load(p1[i]), fp.load(p0[i])));
    }
    const X87_Float80 x = fp.load(fp.store_float(fp.subtract(fp.multiply(b[1], a[2]), fp.multiply(b[2], a[1]))));
    const X87_Float80 y = fp.load(fp.store_float(fp.subtract(fp.multiply(b[2], a[0]), fp.multiply(b[0], a[2]))));
    const X87_Float80 z = fp.subtract(fp.multiply(b[0], a[1]), fp.multiply(b[1], a[0]));
    const X87_Float80 det = fp.add(fp.add(fp.multiply(x, fp.load(p0[0])),
        fp.multiply(z, fp.load(p0[2]))), fp.multiply(y, fp.load(p0[1])));
    const X87_Float80 squared_area = fp.add(fp.add(ivp_x87_square(fp, z), ivp_x87_square(fp, y)),
                                          ivp_x87_square(fp, x));
    *sum_squared_area = fp.store_double(fp.add(squared_area, fp.load(*sum_squared_area)));
    *sum_det = fp.store_double(fp.add(det, fp.load(*sum_det)));

    const X87_Float80 mass_factor = fp.multiply(det, fp.load(0.25));
    const float *vertices[3] = {p0, p1, p2};
    double previous_y = 0.0;
    for (int vertex = 0; vertex < 3; ++vertex)
    {
        X87_Float80 mass[3];
        for (int axis = 0; axis < 3; ++axis)
        {
            const X87_Float80 previous = axis == 1 && vertex == 1 ?
                fp.load(previous_y) : fp.load(sum_mass[axis]);
            mass[axis] = fp.add(fp.multiply(fp.load(vertices[vertex][axis]), mass_factor), previous);
            if (axis != 0)
                mass[axis] = ivp_x87_round_double(fp, mass[axis]);
        }
        previous_y = fp.store_double(mass[1]);
        for (int axis = 0; axis < 3; ++axis)
            sum_mass[axis] = fp.store_float(mass[axis]);
    }
}

/* Binary64 endpoint powers are kept separate from the extended cubic integral
 * to reproduce cancellation along edges close to the integration axis. */
void ivp_x87_inertia_edge_integral(float p0_x, float p0_y, float p0_z,
    float p1_x, double vector_x, double vector_y, double vector_z,
    bool triangle_area, double fzdy, double fydz, double *area)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 x0 = fp.load(p0_x), x1 = fp.load(p1_x);
    const X87_Float80 slope_y = ivp_x87_round_double(fp, fp.divide(fp.load(vector_y), fp.load(vector_x)));
    const X87_Float80 offset_y = fp.subtract(fp.load(p0_y), fp.multiply(x0, slope_y));
    const X87_Float80 stored_y = ivp_x87_round_double(fp, offset_y);
    X87_Float80 a, b, c;
    if (triangle_area)
    {
        a = fp.multiply(fp.multiply(offset_y, offset_y), fp.load(fzdy));
        b = fp.multiply(fp.multiply(stored_y, slope_y), fp.load(fzdy));
        b = fp.add(b, b);
        c = fp.multiply(fp.multiply(slope_y, slope_y), fp.load(fzdy));
    }
    else
    {
        const X87_Float80 slope_z = ivp_x87_round_double(fp, fp.divide(fp.load(vector_z), fp.load(vector_x)));
        const X87_Float80 offset_z = fp.subtract(fp.load(p0_z), fp.multiply(x0, slope_z));
        const X87_Float80 stored_z = ivp_x87_round_double(fp, offset_z);
        a = fp.multiply(fp.add(offset_y, fp.multiply(offset_z, fp.load(fydz))), offset_z);
        b = fp.multiply(fp.multiply(stored_z, slope_z), fp.load(fydz));
        b = fp.add(fp.add(fp.add(b, b), fp.multiply(slope_z, stored_y)), fp.multiply(stored_z, slope_y));
        c = fp.multiply(fp.add(fp.multiply(slope_z, fp.load(fydz)), slope_y), slope_z);
    }
    const X87_Float80 square1 = fp.multiply(x1, x1);
    const X87_Float80 square0 = ivp_x87_round_double(fp, fp.multiply(x0, x0));
    const X87_Float80 integral2 = ivp_x87_round_double(fp, fp.multiply(fp.subtract(square1, square0), fp.load(0.5)));
    const X87_Float80 cube1 = ivp_x87_round_double(fp, fp.multiply(square1, x1));
    const X87_Float80 cube0 = ivp_x87_round_double(fp, fp.multiply(square0, x0));
    const X87_Float80 integral3 = fp.multiply(fp.subtract(cube1, cube0), fp.load(1.0 / 3.0));
    const X87_Float80 fourth1 = ivp_x87_round_double(fp, fp.multiply(cube1, x1));
    const X87_Float80 fourth0 = ivp_x87_round_double(fp, fp.multiply(cube0, x0));
    const X87_Float80 integral4 = ivp_x87_round_double(fp, fp.multiply(fp.subtract(fourth1, fourth0), fp.load(0.25)));
    const X87_Float80 integral5 = fp.multiply(fp.subtract(fp.multiply(fourth1, x1), fp.multiply(fourth0, x0)), fp.load(0.2f));
    area[0] = fp.store_double(fp.add(fp.add(fp.add(fp.multiply(fp.subtract(x1, x0), a),
        fp.multiply(integral3, c)), fp.multiply(integral2, b)), fp.load(area[0])));
    area[1] = fp.store_double(fp.add(fp.add(fp.add(fp.multiply(integral4, c),
        fp.multiply(integral3, b)), fp.multiply(integral2, a)), fp.load(area[1])));
    area[2] = fp.store_double(fp.add(fp.add(fp.add(fp.multiply(integral5, c),
        fp.multiply(integral4, b)), fp.multiply(integral3, a)), fp.load(area[2])));
}

static X87_Float80 ivp_x87_quat_sine(X87_Arithmetic &fp, const X87_Float80 &angle)
{
    const X87_Float80 cube = fp.multiply(fp.multiply(angle, angle), angle);
    return fp.subtract(angle, fp.multiply(cube, fp.load(1.0f / 6.0f)));
}

void ivp_x87_quat_set_very_fast_multiple(ivp_real_t out[4], const float angles[3],
                                        double factor)
{
#if IVP_X87_CERT_FAST
    if (ivp_x87_cert::round_nearest() &&
        ivp_x87_cert::input_safe(factor) &&
        ivp_x87_cert::f32_input_safe(angles[0]) &&
        ivp_x87_cert::f32_input_safe(angles[1]) &&
        ivp_x87_cert::f32_input_safe(angles[2])) {
        const double half_factor = factor * 0.5; /* exact exponent -1 */
        const double inv6 = static_cast<double>(1.0f / 6.0f);
        const auto cert_qsin = [&](const ivp_x87_cert::cert_dd &a, ivp_x87_cert::cert_dd *qout) -> bool {
            if (!ivp_x87_cert::input_safe(a.hi)) return false;
            const auto a2 = ivp_x87_cert::dd_mul(a, a);
            if (!ivp_x87_cert::input_safe(a2.hi)) return false;
            const auto a3 = ivp_x87_cert::dd_mul(a2, a);
            if (!ivp_x87_cert::input_safe(a3.hi)) return false;
            *qout = ivp_x87_cert::dd_sub(a, ivp_x87_cert::dd_mul_by_f64(a3, inv6));
            return ivp_x87_cert::input_safe(qout->hi);
        };
        ivp_x87_cert::cert_dd qx_dd, qy_dd, qz_dd;
        double x, y;
        if (cert_qsin(ivp_x87_cert::dd_mul_f64(static_cast<double>(angles[0]), half_factor), &qx_dd) &&
            cert_qsin(ivp_x87_cert::dd_mul_f64(static_cast<double>(angles[1]), half_factor), &qy_dd) &&
            cert_qsin(ivp_x87_cert::dd_mul_f64(half_factor, static_cast<double>(angles[2])), &qz_dd) &&
            ivp_x87_cert::to_double(qx_dd, &x) &&
            ivp_x87_cert::to_double(qy_dd, &y) &&
            ivp_x87_cert::input_safe(x) && ivp_x87_cert::input_safe(y)) {
            const auto sq = ivp_x87_cert::dd_add(
                ivp_x87_cert::dd_add(ivp_x87_cert::dd_mul(qz_dd, qz_dd),
                                     ivp_x87_cert::dd_mul_f64(y, y)),
                ivp_x87_cert::dd_mul_f64(x, x));
            ivp_x87_cert::cert_dd w_dd;
            if (ivp_x87_cert::dd_sqrt(ivp_x87_cert::dd_sub(ivp_x87_cert::dd_exact(1.0), sq), &w_dd)) {
#ifdef IVP_REAL_DOUBLE
                double rz, rw;
                if (ivp_x87_cert::to_double(qz_dd, &rz) && ivp_x87_cert::to_double(w_dd, &rw)) {
                    out[0] = x; out[1] = y; out[2] = rz; out[3] = rw;
                    return;
                }
#else
                float rz, rw;
                if (ivp_x87_cert::to_float(qz_dd, &rz) && ivp_x87_cert::to_float(w_dd, &rw)) {
                    out[0] = static_cast<float>(x);
                    out[1] = static_cast<float>(y);
                    out[2] = rz;
                    out[3] = rw;
                    return;
                }
#endif
            }
        }
    }
#endif
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC> fp;
    const X87_Float80 half_factor = fp.multiply(fp.load(factor), fp.load(0.5));
    const double x = fp.store_double(ivp_x87_quat_sine(fp, fp.multiply(fp.load(angles[0]), half_factor)));
    const double y = fp.store_double(ivp_x87_quat_sine(fp, fp.multiply(fp.load(angles[1]), half_factor)));
    const X87_Float80 z = ivp_x87_quat_sine(fp, fp.multiply(half_factor, fp.load(angles[2])));
    const X87_Float80 stored_x = fp.load(x), stored_y = fp.load(y);
    const X87_Float80 square = fp.add(fp.add(fp.multiply(z, z), fp.multiply(stored_y, stored_y)),
                                     fp.multiply(stored_x, stored_x));
    ivp_x87_store(fp, out[0], stored_x);
    ivp_x87_store(fp, out[1], stored_y);
    ivp_x87_store(fp, out[2], z);
    ivp_x87_store(fp, out[3], fp.square_root(fp.subtract(fp.load(1.0), square)));
}

#endif

#if IVP_X87_ARITHMETIC_TRANSCENDENTAL
double ivp_sind(double value)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> fp;
    return fp.scalar_result(fp.sine(fp.load(value)));
}

double ivp_cosd(double value)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> fp;
    return fp.scalar_result(fp.cosine(fp.load(value)));
}

double ivp_acosd(double value)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> fp;
    return fp.scalar_result(fp.arccosine(fp.load(value)));
}

double ivp_asind(double value)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> fp;
    return fp.scalar_result(fp.arcsine(fp.load(value)));
}

double ivp_atand(double value)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> fp;
    return fp.scalar_result(fp.arctangent(fp.load(value), fp.load(1.0)));
}

double ivp_expd(double value)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> fp;
    return fp.scalar_result(fp.exponential(fp.load(value)));
}

double ivp_atan2d(double y, double x)
{
    ivp_x87_arithmetic<IVP_X87_ARITHMETIC_TRANSCENDENTAL> fp;
    return fp.scalar_result(fp.arctangent(fp.load(y), fp.load(x)));
}
#endif
