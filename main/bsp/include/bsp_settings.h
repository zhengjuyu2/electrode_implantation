#ifndef BSP_SETTINGS_H
#define BSP_SETTINGS_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

int bsp_settings_load_speed(uint16_t *speed);
int bsp_settings_save_speed(uint16_t speed);

#ifdef __cplusplus
}
#endif

#endif
