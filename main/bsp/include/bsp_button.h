#ifndef BSP_BUTTON_H
#define BSP_BUTTON_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_BUTTON_MODE1 = 0,
    BSP_BUTTON_MODE2,
    BSP_BUTTON_PANEL,
    BSP_BUTTON_COUNT
} bsp_button_id_t;

typedef enum {
    BSP_BTN_SHORT = 0,
    BSP_BTN_LONG = 1,
    BSP_BTN_PRESS = 2
} bsp_btn_event_t;

int bsp_button_init(int id, int active_low);
void bsp_button_step(void);
int bsp_button_poll(int id, bsp_btn_event_t *event);
int bsp_button_is_pressed(int id);
uint32_t bsp_button_dropped(int id);

#ifdef __cplusplus
}
#endif
#endif
