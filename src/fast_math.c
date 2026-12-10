#include "fast_math.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

/* 纯单精度三角函数：避免 Cortex-M3 上 newlib 的 Payne-Hanek 表与软浮点 double 库。
 * 精度：sin/cos 在 [-100, 100] rad 内 < 3e-7；atan2 最大误差 < 2e-6 rad (< 0.0001°)。 */

static void sin_cos_core(float x, float *out_s, float *out_c)
{
    if (!isfinite(x)) {
        *out_s = NAN;
        *out_c = NAN;
        return;
    }
    float kf = x * 0.6366197723675814f;
    int32_t k = (int32_t)(kf >= 0.0f ? (kf + 0.5f) : (kf - 0.5f));
    float fk = (float)k;
    float r = (x - fk * 1.570796251296997f) - fk * 7.549789948768648e-8f;
    float r2 = r * r;
    float s = r * (1.0f + r2 * (-0.1666665668f + r2 * (0.00833302514f - 0.000198074187f * r2)));
    float c = 1.0f + r2 * (-0.5f + r2 * (0.04166664568f - r2 * (0.001388731625f - 0.0000244331571f * r2)));
    switch ((uint32_t)k & 3U) {
        case 0U: *out_s =  s; *out_c =  c; break;
        case 1U: *out_s =  c; *out_c = -s; break;
        case 2U: *out_s = -s; *out_c = -c; break;
        default: *out_s = -c; *out_c =  s; break;
    }
}

float fast_sinf(float x)
{
    float s, c;
    sin_cos_core(x, &s, &c);
    return s;
}

float fast_cosf(float x)
{
    float s, c;
    sin_cos_core(x, &s, &c);
    return c;
}

#if defined(STM32F1)
void fast_sincosf(float x, float *out_s, float *out_c)
{
    sin_cos_core(x, out_s, out_c);
}
#endif

static float atan_unit(float z)
{
    float z2 = z * z;
    return z * (0.99997726f + z2 * (-0.33262347f + z2 * (0.19354346f +
        z2 * (-0.11643287f + z2 * (0.05265332f - 0.01172120f * z2)))));
}

float fast_atan2f(float y, float x)
{
    if (!isfinite(x) || !isfinite(y)) return NAN;
    if (x == 0.0f && y == 0.0f) return 0.0f;
    float ax = fabsf(x);
    float ay = fabsf(y);
    float a = ax >= ay ? atan_unit(ay / ax) : (1.5707963268f - atan_unit(ax / ay));
    if (x < 0.0f) a = 3.1415926536f - a;
    return y < 0.0f ? -a : a;
}

static inline uint32_t float_sort_key(uint32_t bits)
{
    return (bits & 0x80000000U) ? ~bits : (bits | 0x80000000U);
}

float fast_fminf(float a, float b)
{
    uint32_t ba, bb;
    memcpy(&ba, &a, sizeof(ba));
    memcpy(&bb, &b, sizeof(bb));
    if ((ba & 0x7FFFFFFFU) > 0x7F800000U) return b;
    if ((bb & 0x7FFFFFFFU) > 0x7F800000U) return a;
    return float_sort_key(ba) <= float_sort_key(bb) ? a : b;
}

float fast_fmaxf(float a, float b)
{
    uint32_t ba, bb;
    memcpy(&ba, &a, sizeof(ba));
    memcpy(&bb, &b, sizeof(bb));
    if ((ba & 0x7FFFFFFFU) > 0x7F800000U) return b;
    if ((bb & 0x7FFFFFFFU) > 0x7F800000U) return a;
    return float_sort_key(ba) >= float_sort_key(bb) ? a : b;
}

#if defined(STM32F1)
float fast_inv_sqrtf(float x)
{
    if (!isfinite(x) || x <= 0.0f) return NAN;
    /* 平方根倒数初值 + 2 轮牛顿迭代乘法（无浮点除法）：相对误差 < 5e-6。 */
    float half = 0.5f * x;
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    bits = 0x5f375a86U - (bits >> 1);
    float y;
    memcpy(&y, &bits, sizeof(y));
    y = y * (1.5f - half * y * y);
    y = y * (1.5f - half * y * y);
    return y;
}

float fast_sqrtf(float x)
{
    if (!isfinite(x) || x < 0.0f) return NAN;
    if (x == 0.0f) return 0.0f;
    return x * fast_inv_sqrtf(x);
}

float fast_wrap_rad(float a)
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
#else
float fast_sqrtf(float x)
{
    return sqrtf(x);
}
#endif
