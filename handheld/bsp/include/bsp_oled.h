/**
 * @file    bsp_oled.h
 * @brief   OLED 显示（主控板专用，本次只冻结接口，G431 侧实现返回 BSP_ENOTSUP）。
 */
#ifndef BSP_OLED_H
#define BSP_OLED_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

int bsp_oled_init(void);
int bsp_oled_clear(void);

/** 在 (x, y) 以像素坐标绘制一行文本。 */
int bsp_oled_text(int x, int y, const char *text);

int bsp_oled_printf(int x, int y, const char *fmt, ...);

/** 把帧缓冲推到屏幕。 */
int bsp_oled_flush(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_OLED_H */
