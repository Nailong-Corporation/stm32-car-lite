#include "gray_sensor.h"
#include "fast_math.h"
#include <math.h>
#include <string.h>

#if GRAY_MASK_DISABLED && defined(__GNUC__) && !defined(__clang__) && defined(__arm__)
#pragma GCC optimize ("Os")
#endif

/* 从低位取出首个连通区。最低亮位相加会进位越过该区，剩余高位不变。 */
static unsigned first_run(unsigned mask)
{
    return mask & ~(mask + (mask & -mask));
}

static unsigned run_width(unsigned run)
{
    return 32U - __builtin_clz(run) - __builtin_ctz(run);
}

/* 只在坏路两侧都亮时连接形状，连接位不进入观测掩码。 */
static unsigned connected_mask(unsigned mask)
{
    return mask | ((mask << 1U) & (mask >> 1U) & GRAY_MASK_DISABLED);
}

float gray_run_position(unsigned run)
{
    /* 等间距线性权重的平均值等于首尾中点，省去查表、累加及软浮点除法。 */
    int midpoint2 = __builtin_ctz(run) + 31 - __builtin_clz(run);
#if GRAY_MASK_DISABLED
    if (run & GRAY_MASK_DISABLED) {
        int count = (int)run_width(run) - 1;
        /* 从索引均值剔除 S9。只有跨越 S9 的带需要除以剩余采样数。 */
        return (float)((midpoint2 - 15) * count + midpoint2 - 18) *
               (7.0f / 15.0f) / (float)count;
    }
#endif
    return (midpoint2 - ((int)GRAY_CHANNEL_COUNT - 1)) * (7.0f / (GRAY_CHANNEL_COUNT - 1U));
}

/**
 * @brief 清空灰度传感器的滤波历史、写入位置和有效样本数量。
 */
void gray_sensor_init(GraySensor *sensor)
{
    memset(sensor, 0, sizeof(*sensor));
}

/**
 * @brief 按目标线掩码统计连续区域，并计算选中区域的加权横向位置。
 * line_mask 的 1 表示目标线；无目标线或歧义观测不提供普通 PID 位置。
 * 双区域只按最近可信位置的连续性选区，无法区分时保留歧义。
 */
GrayObservation gray_classify(uint16_t line_mask, bool have_previous, float previous)
{
    GrayObservation result = {0};
    result.line_mask = result.prefilter_mask = (uint16_t)(line_mask & GRAY_MASK_ACTIVE);
    unsigned shape = connected_mask(result.line_mask);
    unsigned rest = shape;
    result.kind = GRAY_NONE;
    if (!rest) return result;
    unsigned left = first_run(rest);
    bool wide = false;
    while (rest) {
        unsigned run = first_run(rest);
        unsigned width = run_width(run);
        ++result.region_count;
        result.white_count += width - ((run & GRAY_MASK_DISABLED) != 0U);
        if (width > SENSOR_MAX_REGION_WIDTH) wide = true;
        rest ^= run;
    }
    result.kind = GRAY_AMBIGUOUS;
    if (wide || result.region_count > 2U) return result;
    float position = gray_run_position(left);
    if (result.region_count == 2U) {
        if (!have_previous || !isfinite(previous)) return result;
        unsigned right = shape ^ left;
        float other = gray_run_position(right);
        float dl = fabsf(position - previous), dr = fabsf(other - previous);
        if ((dl > SENSOR_CONTINUITY_DISTANCE && dr > SENSOR_CONTINUITY_DISTANCE) ||
            fabsf(dl - dr) < SENSOR_CONTINUITY_MARGIN) return result;
        if (dl > dr) {
            left = right;
            position = other;
        }
    }
    result.kind = GRAY_VALID;
    result.selected_mask = (uint16_t)(left & GRAY_MASK_ACTIVE);
    result.position = position;
    return result;
}

/**
 * @brief 按开关转换原始 GPIO 极性、逐路多数滤波，再分类目标线观测。
 * raw_mask 中白色为 0、黑色为 1；have_previous/previous 用于多区域连续性选择。
 */
GrayObservation gray_sensor_update(GraySensor *sensor, uint16_t raw_mask,
                                   bool have_previous, float previous)
{
    raw_mask &= (uint16_t)GRAY_MASK_ALL;
    /* 极性只在此转换；后续滤波、分类和控制统一使用 1 = 目标线。 */
#if GRAY_INVERT_ENABLED
    sensor->history[sensor->next] = (uint16_t)((~raw_mask) & GRAY_MASK_ACTIVE);
#else
    sensor->history[sensor->next] = (uint16_t)(raw_mask & GRAY_MASK_ACTIVE);
#endif
    sensor->next = (uint8_t)((sensor->next + 1U) % SENSOR_FILTER_SAMPLES);
    if (sensor->count < SENSOR_FILTER_SAMPLES) ++sensor->count;
    uint16_t filtered = 0U;
#if SENSOR_FILTER_SAMPLES == 3U
    /* 暖机的第一帧按原值，第二帧须两次都亮，第三帧起逐位多数表决。 */
    if (sensor->count == 3U) {
        uint16_t a = sensor->history[0], b = sensor->history[1], c = sensor->history[2];
        filtered = (uint16_t)(((a & b) | (b & c) | (a & c)) & GRAY_MASK_ALL);
    } else {
        filtered = sensor->history[0];
        if (sensor->count == 2U) filtered &= sensor->history[1];
    }
#else
    for (unsigned bit = 0; bit < GRAY_CHANNEL_COUNT; ++bit) {
        unsigned votes = 0;
        for (unsigned j = 0; j < sensor->count; ++j)
            if (sensor->history[j] & (1U << bit)) ++votes;
        if (votes > sensor->count / 2U) filtered |= (uint16_t)(1U << bit);
    }
#endif
    uint16_t prefilter = filtered;
#if FLOOR_SEAM_FILTER_ENABLED
    unsigned shape = connected_mask(filtered);
    uint16_t neighbors = (uint16_t)((shape << 1U) | (shape >> 1U));
    filtered &= neighbors;
#endif
    GrayObservation result = gray_classify(filtered, have_previous, previous);
    result.raw_mask = raw_mask;
    result.prefilter_mask = prefilter;
    result.seam_mask = (uint16_t)(prefilter & (uint16_t)(~filtered) & GRAY_MASK_ALL);
    return result;
}

bool gray_select_fork_position(uint16_t line_mask, int side, float *position_out)
{
    line_mask = (uint16_t)connected_mask(line_mask & GRAY_MASK_ACTIVE);
    if (line_mask == 0U || side == 0 || !position_out) return false;
    unsigned run = first_run(line_mask);
    if (run == line_mask && run_width(run) > GRAY_FORK_NARROW_MAX_WIDTH) {
        /* 加宽单区取最外两路。 */
        unsigned bit = side < 0 ? __builtin_ctz(run) : 30 - __builtin_clz(run);
        run = 3U << bit;
#if GRAY_MASK_DISABLED
        if (run & GRAY_MASK_DISABLED)
            run |= side < 0 ? run << 1U : run >> 1U;
#endif
    } else if (side > 0) {
        unsigned rest = line_mask ^ run;
        while (rest) {
            run = first_run(rest);
            rest ^= run;
        }
    }
    *position_out = gray_run_position(run);
    return true;
}
