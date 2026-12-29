#include <stdio.h>
#include "main.h"
#include "usart.h"
#include "bsp_err.h"
#include "bsp_board.h"
#include "bsp_port.h"

#if defined(__CC_ARM) && !defined(__MICROLIB)
#pragma import(__use_no_semihosting)
struct __FILE {
    int handle;
};
FILE __stdout;

void _sys_exit(int status)
{
    (void)status;
    for (;;) {
    }
}

void _ttywrch(int character)
{
    (void)fputc(character, stdout);
}
#endif

int fputc(int character, FILE *stream)
{
    uint8_t byte = (uint8_t)character;
    (void)stream;
    if (__get_IPSR() != 0u || huart1.Instance != USART1) {
        return EOF;
    }
    return HAL_UART_Transmit(&huart1, &byte, 1u, 10u) == HAL_OK ? byte : EOF;
}

int bsp_port_init(void)
{
    return BSP_OK;
}

int bsp_debug_write_chunk(const char *data, uint16_t length)
{
    if (data == NULL || length == 0u || length > 8u) {
        return BSP_EINVAL;
    }
    if (__get_IPSR() != 0u || huart1.Instance != USART1) {
        return BSP_ENODEV;
    }
    return HAL_UART_Transmit(&huart1, (uint8_t *)data, length, 2u) == HAL_OK
        ? BSP_OK : BSP_EBUS;
}

uint32_t bsp_port_millis(void)
{
    return HAL_GetTick();
}

void bsp_port_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}
