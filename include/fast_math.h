#ifndef FAST_MATH_H
#define FAST_MATH_H

#include <math.h>

float fast_sinf(float x);
float fast_cosf(float x);
float fast_atan2f(float y, float x);
float fast_sqrtf(float x);

#if defined(STM32F1)
#undef sinf
#undef cosf
#undef atan2f
#undef sqrtf
#define sinf(x)     fast_sinf(x)
#define cosf(x)     fast_cosf(x)
#define atan2f(y,x) fast_atan2f((y), (x))
#define sqrtf(x)    fast_sqrtf(x)
#endif

#endif
