#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

int bsp_board_init(void);
uint32_t bsp_millis(void);
void bsp_delay_ms(uint32_t ms);
int bsp_debug_write_chunk(const char *data, uint16_t length);

#ifdef __cplusplus
}
#endif
#endif
