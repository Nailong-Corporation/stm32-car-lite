#ifndef GRAY_SENSOR_H
#define GRAY_SENSOR_H

#include <stdbool.h>
#include <stdint.h>
#include "control_config.h"

typedef enum { GRAY_VALID, GRAY_NONE, GRAY_AMBIGUOUS } GrayKind;
typedef struct {
    GrayKind kind;
    uint8_t raw_mask; /* bit i = S_i; 原始 GPIO：1 黑色、0 白色 */
    uint8_t line_mask; /* bit i = S_i; 极性转换与滤波后：1 目标线 */
    uint8_t selected_mask;
    uint8_t white_count; /* 保留字段名，实际统计目标线路数（白线或黑线） */
    uint8_t region_count;
    float position;
    uint8_t prefilter_mask; /* 极性转换/多数滤波后、地板细缝过滤前。 */
    uint8_t seam_mask; /* 本帧被地板模式剔除的独立单路区域；未开启为 0。 */
} GrayObservation;
typedef struct {
    uint8_t history[SENSOR_FILTER_SAMPLES];
    uint8_t next;
    uint8_t count;
} GraySensor;

/* 两条窄线组成的可信平行对：恰好两区，每区连续且至多两路；
 * 中心 S3/S4 全空，左区位于 S0..S2，右区位于 S5..S7。
 * 允许偏心及不同宽度，位置使用两区域中心等权平均；不将中心+支路视为平行。 */
bool gray_is_parallel_pair(GrayObservation observation);

/* 印刷元件图形特征（非平行对的空心图形、宽电阻边/电池极板）。
 * 可信平行对交给位置 PID 沿两线中间走，不进入元件航向保持。 */
static inline bool gray_is_component_pattern(GrayObservation o)
{
    if (gray_is_parallel_pair(o)) return false;
    if (o.region_count >= 2U && (o.line_mask & 0x18U) == 0U &&
        (o.line_mask & 0x03U) != 0U && (o.line_mask & 0xc0U) != 0U) return true;
    if (o.region_count == 1U && o.white_count >= 5U && o.white_count <= 7U &&
        (o.line_mask & 0x07U) != 0U && (o.line_mask & 0xe0U) != 0U) return true;
    return false;
}

void gray_sensor_init(GraySensor *sensor);
GrayObservation gray_classify(uint8_t line_mask, bool have_previous, float previous);
GrayObservation gray_sensor_update(GraySensor *sensor, uint8_t raw_mask,
                                   bool have_previous, float previous);

#endif
