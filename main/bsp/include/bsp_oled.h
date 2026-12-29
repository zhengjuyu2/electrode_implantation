#ifndef BSP_OLED_H
#define BSP_OLED_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_OLED_WIDTH  128u
#define BSP_OLED_HEIGHT 64u

int bsp_oled_init(void);
int bsp_oled_clear(void);
int bsp_oled_pixel(int x, int y, int on);
int bsp_oled_text(int x, int y, const char *text);
int bsp_oled_printf(int x, int y, const char *fmt, ...);
int bsp_oled_flush(void);
int bsp_oled_step(void);
int bsp_oled_is_busy(void);

#ifdef __cplusplus
}
#endif
#endif
