/*
 * math.h shim：固件仅用 fabsf / isfinite，内联实现（不依赖 libm）。
 */
#ifndef _MATH_H_
#define _MATH_H_

static inline float fabsf(float x)
{
    union { float f; unsigned int u; } v;
    v.f = x;
    v.u &= 0x7FFFFFFFu;
    return v.f;
}

static inline int isfinite(float x)
{
    union { float f; unsigned int u; } v;
    v.f = x;
    return (v.u & 0x7F800000u) != 0x7F800000u;
}

#define INFINITY (__builtin_inff())
#define NAN (__builtin_nanf(""))

#endif /* _MATH_H_ */
