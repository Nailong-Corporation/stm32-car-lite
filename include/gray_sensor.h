#ifndef GRAY_SENSOR_H
#define GRAY_SENSOR_H

#include <stdbool.h>
#include <stdint.h>
#include "gray_bus_config.h"
#include "control_config.h"

typedef enum { GRAY_VALID, GRAY_NONE, GRAY_AMBIGUOUS } GrayKind;
typedef struct {
    GrayKind kind;
    uint16_t raw_mask; /* bit i = S_i; 原始 GPIO：1 黑色、0 白色 */
    uint16_t line_mask; /* bit i = S_i; 极性转换与滤波后：1 目标线，屏蔽通道清零 */
    uint16_t selected_mask;
    uint8_t white_count; /* 保留字段名，实际统计目标线路数（白线或黑线） */
    uint8_t region_count;
    float position;
    uint16_t prefilter_mask; /* 极性转换/多数滤波后、地板细缝过滤前。 */
    uint16_t seam_mask; /* 本帧被地板模式剔除的独立单路区域；未开启为 0。 */
} GrayObservation;
typedef struct {
    uint16_t history[SENSOR_FILTER_SAMPLES];
    uint8_t next;
    uint8_t count;
} GraySensor;

void gray_sensor_init(GraySensor *sensor);
/* 连续带的实测质心。run 非零，允许在两条亮线之间连接已禁用通道。 */
float gray_run_position(unsigned run);
GrayObservation gray_classify(uint16_t line_mask, bool have_previous, float previous);
GrayObservation gray_sensor_update(GraySensor *sensor, uint16_t raw_mask,
                                   bool have_previous, float previous);
/* 分叉路口选边位置计算：side < 0 选最左分支/左边缘，side > 0 选最右分支/右边缘。 */
bool gray_select_fork_position(uint16_t line_mask, int side, float *position_out);

#endif
