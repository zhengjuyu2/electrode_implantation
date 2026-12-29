/**
 * @file    bsp_port_stm32.c
 * @brief   G431 私有 port 层：时基、USART3 逐字节接收中断的分发。
 *
 * 总线（SPI1 / I2C1 / FDCAN1）由 CubeMX 在 main.c 里初始化，这里只登记与分发。
 */
#include "main.h"
#include "usart.h"
#include "bsp_err.h"
#include "bsp_port.h"

#include <stdio.h>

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

static bsp_port_rx_byte_fn s_uart3_rx_fn = NULL;
static uint8_t             s_uart3_rx_byte;
static volatile uint32_t   s_uart3_error_flags;

int fputc(int character, FILE *stream)
{
    uint8_t byte = (uint8_t)character;

    (void)stream;

    if (__get_IPSR() != 0u || huart1.Instance != USART1) {
        return EOF;
    }

    if (HAL_UART_Transmit(&huart1, &byte, 1u, 10u) != HAL_OK) {
        return EOF;
    }

    return (int)byte;
}

int bsp_port_init(void)
{
    return BSP_OK;
}

uint32_t bsp_port_millis(void)
{
    return HAL_GetTick();
}

void bsp_port_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

int bsp_port_uart3_rx_start(bsp_port_rx_byte_fn fn)
{
    s_uart3_rx_fn = fn;
    s_uart3_error_flags = HAL_UART_GetError(&huart3);
    return (HAL_UART_Receive_IT(&huart3, &s_uart3_rx_byte, 1) == HAL_OK)
               ? BSP_OK : BSP_EBUS;
}

uint32_t bsp_port_uart3_error_flags(void)
{
    return s_uart3_error_flags;
}

/* ADS1220 的 DRDY 是低有效（有数据时拉低）；这里只做电平读取，
   中断边沿（PC13 EXTI 上升）留给以后需要低延迟时再用。 */
int bsp_port_ads_drdy_level(void)
{
    return (HAL_GPIO_ReadPin(ADS_DRDY_GPIO_Port, ADS_DRDY_Pin) == GPIO_PIN_RESET)
               ? 1 : 0;
}

/* CubeMX 生成的 USART3 回调为空（__weak），这里接管并分发。
   若日后 USART1 也要用中断接收，在同一个回调里按 handle 分派即可。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3) {
        return;
    }

    s_uart3_error_flags |= HAL_UART_GetError(huart);
    (void)HAL_UART_Receive_IT(huart, &s_uart3_rx_byte, 1);

    if (s_uart3_rx_fn != NULL) {
        s_uart3_rx_fn(s_uart3_rx_byte);
    }
}

/* 溢出/帧错误后必须重新挂接收，否则接收永久停摆。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        s_uart3_error_flags |= HAL_UART_GetError(huart);
        (void)HAL_UART_Receive_IT(huart, &s_uart3_rx_byte, 1);
    }
}
