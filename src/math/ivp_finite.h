#ifndef IVP_FINITE_H
#define IVP_FINITE_H

#include <float.h>
#include <math.h>
#include <stdbool.h>

/* Ordered comparison rejects NaNs and infinities without narrowing to float
 * in the type-generic math macros supplied by some Windows headers. */
static inline bool ivp_is_finite_double(double value)
{
    return islessequal(fabs(value), DBL_MAX);
}

static inline bool ivp_is_finite_float(float value)
{
    return islessequal(fabsf(value), FLT_MAX);
}

#endif
