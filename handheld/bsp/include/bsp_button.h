/**
 * @file    bsp_button.h
 * @brief   按键（主控板专用，本次只冻结接口，G431 侧实现返回 BSP_ENOTSUP）。
 */
#ifndef BSP_BUTTON_H
#define BSP_BUTTON_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_BTN_SHORT = 0,
    BSP_BTN_LONG  = 1
} bsp_btn_event_t;

/** id 由板级引脚表决定；active_low 为 1 表示按下接地。 */
int bsp_button_init(int id, int active_low);

/** 无事件返回 BSP_ETIMEOUT。 */
int bsp_button_poll(int id, bsp_btn_event_t *ev);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BUTTON_H */
