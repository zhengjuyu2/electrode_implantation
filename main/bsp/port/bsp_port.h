#ifndef BSP_PORT_H
#define BSP_PORT_H

#include <stdint.h>

int bsp_port_init(void);
uint32_t bsp_port_millis(void);
void bsp_port_delay_ms(uint32_t ms);

#endif
