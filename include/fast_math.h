#ifndef FAST_MATH_H
#define FAST_MATH_H

#include <math.h>
#include <stdint.h>

float fast_sinf(float x);
float fast_cosf(float x);
float fast_atan2f(float y, float x);
float fast_sqrtf(float x);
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
#define sinf(x)     fast_sinf(x)
#define cosf(x)     fast_cosf(x)
#define atan2f(y,x) fast_atan2f((y), (x))
#define sqrtf(x)    fast_sqrtf(x)
#define hypotf(x,y) fast_sqrtf((x) * (x) + (y) * (y))
#endif

#endif
