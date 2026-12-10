#include "gray_sensor.h"
#include "fast_math.h"
#include <math.h>
#include <string.h>

#define GRAY_MAX_REGIONS (GRAY_CHANNEL_COUNT / 2U)

#if GRAY_CHANNEL_COUNT == 16U
/* 归一化权重：保持位置范围严格在 [-7.0, +7.0]，直接复用外环 PD 与弯道减速标尺。 */
static const float weights[16] = {
    -7.0f,        -91.0f / 15.0f, -77.0f / 15.0f, -63.0f / 15.0f,
    -49.0f / 15.0f, -35.0f / 15.0f, -21.0f / 15.0f, -7.0f / 15.0f,
    7.0f / 15.0f, 21.0f / 15.0f,  35.0f / 15.0f,  49.0f / 15.0f,
    63.0f / 15.0f, 77.0f / 15.0f, 91.0f / 15.0f,  7.0f
};
#else
static const float weights[8] = {-7.0f, -5.0f, -3.0f, -1.0f, 1.0f, 3.0f, 5.0f, 7.0f};
#endif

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
 * 可信双线取两区域中心平均；其他两区域可按 previous 的连续性选区。
 */
GrayObservation gray_classify(uint16_t line_mask, bool have_previous, float previous)
{
    GrayObservation result = {0};
    uint16_t masks[GRAY_MAX_REGIONS] = {0};
    uint8_t widths[GRAY_MAX_REGIONS] = {0};
    float positions[GRAY_MAX_REGIONS] = {0};
    bool in_region = false, wide = false;
    line_mask &= (uint16_t)GRAY_MASK_ALL;
    result.line_mask = result.prefilter_mask = line_mask;
    result.kind = GRAY_NONE;
    for (unsigned i = 0; i < GRAY_CHANNEL_COUNT; ++i) {
        if ((line_mask & (1U << i)) == 0U) {
            in_region = false;
            continue;
        }
        if (!in_region) {
            ++result.region_count;
            in_region = true;
        }
        unsigned region = result.region_count - 1U;
        masks[region] |= (uint16_t)(1U << i);
        ++widths[region];
        ++result.white_count;
        positions[region] += weights[i];
    }
    if (result.white_count == 0) return result;
    for (unsigned i = 0; i < result.region_count; ++i) {
        positions[i] /= (float)widths[i];
        if (widths[i] > SENSOR_MAX_REGION_WIDTH) wide = true;
    }
    result.kind = GRAY_AMBIGUOUS;
    if (wide || result.region_count > 2U) return result;
    unsigned selected = 0;
    if (result.region_count > 1) {
        if (!have_previous || !isfinite(previous)) return result;
        float best = 100.0f, second = 100.0f;
        for (unsigned i = 0; i < result.region_count; ++i) {
            float distance = fabsf(positions[i] - previous);
            if (distance < best) {
                second = best;
                best = distance;
                selected = i;
            } else if (distance < second) second = distance;
        }
        if (best > SENSOR_CONTINUITY_DISTANCE ||
            second - best < SENSOR_CONTINUITY_MARGIN) return result;
    }
    result.kind = GRAY_VALID;
    result.selected_mask = masks[selected];
    result.position = positions[selected];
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
    sensor->history[sensor->next] = (uint16_t)((~raw_mask) & GRAY_MASK_ALL);
#else
    sensor->history[sensor->next] = raw_mask;
#endif
    sensor->next = (uint8_t)((sensor->next + 1U) % SENSOR_FILTER_SAMPLES);
    if (sensor->count < SENSOR_FILTER_SAMPLES) ++sensor->count;
    uint16_t filtered = 0U;
    if (sensor->count == 3U) {
        uint16_t a = sensor->history[0], b = sensor->history[1], c = sensor->history[2];
        filtered = (uint16_t)(((a & b) | (b & c) | (a & c)) & GRAY_MASK_ALL);
    } else {
        for (unsigned bit = 0; bit < GRAY_CHANNEL_COUNT; ++bit) {
            unsigned votes = 0;
            for (unsigned j = 0; j < sensor->count; ++j)
                if (sensor->history[j] & (1U << bit)) ++votes;
            if (votes > sensor->count / 2U) filtered |= (uint16_t)(1U << bit);
        }
    }
    uint16_t prefilter = filtered;
#if FLOOR_SEAM_FILTER_ENABLED
    uint16_t neighbors = (uint16_t)(((filtered << 1U) | (filtered >> 1U)) & GRAY_MASK_ALL);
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
    line_mask &= (uint16_t)GRAY_MASK_ALL;
    if (line_mask == 0U || side == 0 || !position_out) return false;
    unsigned starts[GRAY_MAX_REGIONS] = {0}, ends[GRAY_MAX_REGIONS] = {0}, widths[GRAY_MAX_REGIONS] = {0};
    float positions[GRAY_MAX_REGIONS] = {0};
    unsigned region_count = 0U;
    bool in_region = false;
    for (unsigned i = 0U; i < GRAY_CHANNEL_COUNT; ++i) {
        if ((line_mask & (1U << i)) == 0U) {
            in_region = false;
            continue;
        }
        if (!in_region) {
            starts[region_count] = i;
            ++region_count;
            in_region = true;
        }
        unsigned r = region_count - 1U;
        ends[r] = i;
        ++widths[r];
        positions[r] += weights[i];
    }
    if (region_count == 0U) return false;
    for (unsigned r = 0U; r < region_count; ++r) {
        positions[r] /= (float)widths[r];
    }
    if (region_count >= 2U) {
        *position_out = (side < 0) ? positions[0] : positions[region_count - 1U];
        return true;
    }
    if (widths[0] <= GRAY_FORK_NARROW_MAX_WIDTH) {
        *position_out = positions[0];
        return true;
    }
    /* 单区域加宽（分叉交汇过渡区）：取目标侧最外 2 路质心，提前将车头导入分支。 */
    if (side < 0) {
        unsigned b = starts[0];
        *position_out = 0.5f * (weights[b] + weights[b + 1U]);
    } else {
        unsigned b = ends[0];
        *position_out = 0.5f * (weights[b - 1U] + weights[b]);
    }
    return true;
}
