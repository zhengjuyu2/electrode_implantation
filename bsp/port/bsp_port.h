/**
 * @file    bsp_port.h
 * @brief   BSP 层内私有接口——仅供 bsp/src 下的实现文件使用，不进对外头文件目录。
 *
 * 承担 CubeMX 做不到的事：共享总线的一次性初始化、HAL 回调的注册与分发、
 * 以及毫秒时基。对外头文件（bsp/include/）里不出现任何 HAL 类型。
 */
#ifndef BSP_PORT_H
#define BSP_PORT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 总线、时钟、中断优先级的实际初始化。 */
int bsp_port_init(void);

uint32_t bsp_port_millis(void);
void     bsp_port_delay_ms(uint32_t ms);

/** USART3 收到一个字节时回调（在中断上下文执行，必须短）。 */
typedef void (*bsp_port_rx_byte_fn)(uint8_t byte);

/** 启动 USART3 的逐字节接收中断，并把收到的字节转给 fn。 */
int bsp_port_uart3_rx_start(bsp_port_rx_byte_fn fn);
uint32_t bsp_port_uart3_error_flags(void);

/** ADS1220 的 DRDY：返回 1 表示已有新数据（PC13 为低）。 */
int bsp_port_ads_drdy_level(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_PORT_H */
