/**
 * @file    bsp_motor.h
 * @brief   DRV8837 电机驱动（MOTOR_SLP / IN1 / IN2）。
 *
 * 注意：本模块只提供四种输出态。「松开后反向 40 ms 再停」这类控制序列属于 app 层。
 * 引脚：PA1 = nSLEEP，PB0 = IN1，PB1 = IN2（CubeMX 需由 TIM3_CH3/CH4 改回 GPIO_Output）。
 */
#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_MOTOR_COAST   = 0,  /* IN1=0 IN2=0，高阻滑行 */
    BSP_MOTOR_BRAKE   = 1,  /* IN1=1 IN2=1，慢衰减制动 */
    BSP_MOTOR_FORWARD = 2,  /* IN1=1 IN2=0 */
    BSP_MOTOR_REVERSE = 3   /* IN1=0 IN2=1 */
} bsp_motor_out_t;

/** 配置 nSLEEP / IN1 / IN2 为推挽输出，初始置滑行 + 休眠。 */
int bsp_motor_init(void);

/** nSLEEP：0 休眠（输出高阻），1 工作。 */
void bsp_motor_sleep(int enable);

/** 设置 H 桥输出态。 */
void bsp_motor_set_output(bsp_motor_out_t out);

#ifdef __cplusplus
}
#endif

#endif /* BSP_MOTOR_H */
