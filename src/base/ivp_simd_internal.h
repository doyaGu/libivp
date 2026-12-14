/* ivp_simd_internal.h -- architecture-specific helpers for exact lane-wise
 * arithmetic.  These intrinsics only batch independent scalar expressions;
 * callers remain responsible for preserving each expression's operation and
 * rounding order.
 */
#ifndef IVP_SIMD_INTERNAL_H
#define IVP_SIMD_INTERNAL_H

#if defined(__aarch64__) && (defined(__clang__) || defined(__GNUC__))
#include <arm_neon.h>
#define IVP_ARM64_NEON 1
#else
#define IVP_ARM64_NEON 0
#endif

#if defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2)
#include <emmintrin.h>
#define IVP_X86_SSE2 1
#else
#define IVP_X86_SSE2 0
#endif

#if defined(__AVX2__)
#include <immintrin.h>
#define IVP_X86_AVX2 1
#else
#define IVP_X86_AVX2 0
#endif

#endif /* IVP_SIMD_INTERNAL_H */
