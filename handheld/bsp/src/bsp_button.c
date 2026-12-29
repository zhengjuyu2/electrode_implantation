/**
 * @file    bsp_button.c
 * @brief   按键占位（主控板专用，本次不实现）。
 */
#include "bsp_button.h"

int bsp_button_init(int id, int active_low)
{
    (void)id;
    (void)active_low;
    return BSP_ENOTSUP;
}

int bsp_button_poll(int id, bsp_btn_event_t *ev)
{
    (void)id;
    if (ev == 0) {
        return BSP_EINVAL;
    }
    return BSP_ENOTSUP;
}
