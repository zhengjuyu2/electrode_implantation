/**
 * @file    bsp_oled.c
 * @brief   OLED 占位（主控板专用，本次不实现）。
 */
#include "bsp_oled.h"

#include <stdarg.h>

int bsp_oled_init(void)
{
    return BSP_ENOTSUP;
}

int bsp_oled_clear(void)
{
    return BSP_ENOTSUP;
}

int bsp_oled_text(int x, int y, const char *text)
{
    (void)x;
    (void)y;
    (void)text;
    return BSP_ENOTSUP;
}

int bsp_oled_printf(int x, int y, const char *fmt, ...)
{
    va_list ap;
    (void)x;
    (void)y;
    (void)fmt;
    va_start(ap, fmt);
    va_end(ap);
    return BSP_ENOTSUP;
}

int bsp_oled_flush(void)
{
    return BSP_ENOTSUP;
}
