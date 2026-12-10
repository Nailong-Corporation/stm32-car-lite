#ifndef FAST_MATH_H
#define FAST_MATH_H

#include <math.h>
#include <stdint.h>
#include <string.h>

float fast_sinf(float x);
float fast_cosf(float x);
float fast_atan2f(float y, float x);
float fast_sqrtf(float x);
float fast_fminf(float a, float b);
float fast_fmaxf(float a, float b);

/* IEEE-754 单精度有限值检查：2 条整数指令，避免软浮点 __aeabi_fcmpun + __aeabi_fcmpgt 双重调用。 */
static inline int fast_isfinitef(float x)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7F800000U) != 0x7F800000U;
}

#if defined(STM32F1)
float fast_inv_sqrtf(float x);
void fast_sincosf(float x, float *out_s, float *out_c);
float fast_wrap_rad(float a);
#else
static inline float fast_inv_sqrtf(float x)
{
    if (!isfinite(x) || x <= 0.0f) return NAN;
    return 1.0f / sqrtf(x);
}
static inline void fast_sincosf(float x, float *out_s, float *out_c)
{
    *out_s = sinf(x);
    *out_c = cosf(x);
}
static inline float fast_wrap_rad(float a)
{
    if (!isfinite(a)) return 0.0f;
    const float pi = 3.1415926536f;
    const float two_pi = 6.2831853072f;
    if (a > pi || a < -pi) {
        int32_t k = (int32_t)(a * 0.1591549431f + (a >= 0.0f ? 0.5f : -0.5f));
        a -= (float)k * two_pi;
        if (a > pi) a -= two_pi;
        else if (a < -pi) a += two_pi;
    }
    return a;
}
#endif

#if defined(STM32F1)
#undef sinf
#undef cosf
#undef atan2f
#undef sqrtf
#undef hypotf
#undef fminf
#undef fmaxf
#undef isfinite
#define sinf(x)     fast_sinf(x)
#define cosf(x)     fast_cosf(x)
#define atan2f(y,x) fast_atan2f((y), (x))
#define sqrtf(x)    fast_sqrtf(x)
#define hypotf(x,y) fast_sqrtf((x) * (x) + (y) * (y))
#define fminf(a,b)  fast_fminf((a), (b))
#define fmaxf(a,b)  fast_fmaxf((a), (b))
#define isfinite(x) fast_isfinitef((float)(x))
#endif

#endif
