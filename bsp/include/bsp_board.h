/**
 * @file    bsp_board.h
 * @brief   板级基础：一次性初始化与单调时间基准。任何其他 bsp_* 之前必须先调 bsp_board_init()。
 */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 时钟、总线、中断优先级一次性初始化。 */
int bsp_board_init(void);

/** 单调递增毫秒（32 位）。所有超时比较写成 (int32_t)(now - start) > timeout。 */
uint32_t bsp_millis(void);

/** 忙等延时，禁止在 ISR 中调用。 */
void bsp_delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BOARD_H */
