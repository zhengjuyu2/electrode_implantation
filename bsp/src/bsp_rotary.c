/**
 * @file    bsp_rotary.c
 * @brief   旋钮占位（主控板专用 ADC1_IN2/IN3，本次不实现）。
 */
#include "bsp_rotary.h"

int bsp_rotary_init(void)
{
    return BSP_ENOTSUP;
}

int bsp_rotary_delta(void)
{
    return 0;
}

int bsp_rotary_position(void)
{
    return 0;
}
