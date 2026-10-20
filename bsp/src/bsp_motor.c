/**
 * @file    bsp_motor.c
 * @brief   DRV8837 电机驱动实现。
 *
 * 引脚归属 CubeMX（见 Core/Inc/main.h）：
 *   MOTOR_IN1 = PB0、MOTOR_IN2 = PB1、MOTOR_SLP = PA1，均为推挽输出。
 *
 * 真值表（与 ESP32 旧固件 motor.c 一致）：
 *   IN1 IN2
 *    1   0  → 正转 FORWARD
 *    0   1  → 反转 REVERSE
 *    1   1  → 刹车 BRAKE（DRV8837 慢衰减制动）
 *    0   0  → 滑行 COAST
 */
#include "main.h"
#include "bsp_motor.h"

#define PIN_IN1_PORT  MOTOR_IN1_GPIO_Port
#define PIN_IN1       MOTOR_IN1_Pin
#define PIN_IN2_PORT  MOTOR_IN2_GPIO_Port
#define PIN_IN2       MOTOR_IN2_Pin
#define PIN_SLP_PORT  MOTOR_SLP_GPIO_Port
#define PIN_SLP       MOTOR_SLP_Pin

static int s_ready = 0;

static void write_pins(GPIO_PinState in1, GPIO_PinState in2)
{
    HAL_GPIO_WritePin(PIN_IN1_PORT, PIN_IN1, in1);
    HAL_GPIO_WritePin(PIN_IN2_PORT, PIN_IN2, in2);
}

int bsp_motor_init(void)
{
    /* 上电安全态：nSLEEP=0（休眠），输出 COAST */
    HAL_GPIO_WritePin(PIN_SLP_PORT, PIN_SLP, GPIO_PIN_RESET);
    write_pins(GPIO_PIN_RESET, GPIO_PIN_RESET);

    s_ready = 1;
    return BSP_OK;
}

void bsp_motor_sleep(int enable)
{
    HAL_GPIO_WritePin(PIN_SLP_PORT, PIN_SLP,
                      enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void bsp_motor_set_output(bsp_motor_out_t out)
{
    if (!s_ready) {
        (void)bsp_motor_init();
    }

    switch (out) {
    case BSP_MOTOR_FORWARD:
        write_pins(GPIO_PIN_SET, GPIO_PIN_RESET);
        break;
    case BSP_MOTOR_REVERSE:
        write_pins(GPIO_PIN_RESET, GPIO_PIN_SET);
        break;
    case BSP_MOTOR_BRAKE:
        write_pins(GPIO_PIN_SET, GPIO_PIN_SET);
        break;
    case BSP_MOTOR_COAST:
    default:
        write_pins(GPIO_PIN_RESET, GPIO_PIN_RESET);
        break;
    }
}
