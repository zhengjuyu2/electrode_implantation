/**
 * @file    bsp_board.c
 * @brief   板级基础实现——转发到私有 port 层。
 */
#include "bsp_board.h"
#include "bsp_port.h"

int bsp_board_init(void)
{
    return bsp_port_init();
}

uint32_t bsp_millis(void)
{
    return bsp_port_millis();
}

void bsp_delay_ms(uint32_t ms)
{
    bsp_port_delay_ms(ms);
}
