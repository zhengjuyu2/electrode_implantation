/**
 * @file    bsp_rotary.h
 * @brief   旋钮（主控板专用，ADC1_IN2 / ADC1_IN3；本次只冻结接口，G431 侧返回 BSP_ENOTSUP）。
 */
#ifndef BSP_ROTARY_H
#define BSP_ROTARY_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

int bsp_rotary_init(void);

/** 自上次读取以来的增量（可正可负）。 */
int bsp_rotary_delta(void);

/** 绝对位置。 */
int bsp_rotary_position(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ROTARY_H */
