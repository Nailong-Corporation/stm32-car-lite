#ifndef GRAY_TEST_INPUT_H
#define GRAY_TEST_INPUT_H

#include "gray_sensor.h"

/* 将测试场景中的目标线图案转换为对应 GPIO 电平，供两种极性共用。 */
static inline uint16_t raw_for_line(uint16_t line)
{
    line &= (uint16_t)GRAY_MASK_ALL;
#if GRAY_INVERT_ENABLED
    return (uint16_t)((~line) & GRAY_MASK_ALL);
#else
    return line;
#endif
}

#endif
