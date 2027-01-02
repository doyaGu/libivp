/* ivp_vec3d_internal.h -- Private double-precision 3-vector inline helpers
 *
 * Shared across geometry, collision, and solver internal translation units to
 * avoid duplicating small dot/cross/normalize routines.
 */
#ifndef IVP_VEC3D_INTERNAL_H
#define IVP_VEC3D_INTERNAL_H

#include <math.h>
#include <stdbool.h>
#include "math/ivp_finite.h"

static inline double ivp_v3d_dot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void ivp_v3d_cross(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static inline bool ivp_v3d_norm(double v[3])
{
    const double l2 = ivp_v3d_dot(v, v);
    if (!(l2 > 1.0e-24) || !ivp_is_finite_double(l2)) return false;
    const double inv = 1.0 / sqrt(l2);
    v[0] *= inv;
    v[1] *= inv;
    v[2] *= inv;
    return true;
}

static inline float ivp_v3d_canon_f(float x)
{
    return x == 0.0f ? 0.0f : x;
}

#endif /* IVP_VEC3D_INTERNAL_H */
