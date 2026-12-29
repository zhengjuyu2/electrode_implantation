/**
 * @file    bsp_ads1220.h
 * @brief   力传感器 ADC（SPI1：PA4 = CS，PA5 = SCLK，PA6 = MISO，PA7 = MOSI，PC13 = DRDY）。
 *
 * 硬件配置与 ESP32 旧固件完全一致（见 `ads1220_init()` 写寄存器那段）：
 *   REG0 = 0x0C  MUX = AIN0/AIN1 差分，增益 64，PGA 使能
 *   REG1 = 0xA4  600 SPS，普通模式，连续转换
 *   REG2 = 0xC0  AVDD/AVSS 电源基准，IDAC 关闭
 *
 * 本模块只输出 24 位原始码值。1546.08 counts/g 换算、50 g 阈值、连续 3 次判据在
 * app/force.c（`D8`）。
 */
#ifndef BSP_ADS1220_H
#define BSP_ADS1220_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 复位器件、下发配置并回读校验。 */
int bsp_ads1220_init(void);

int bsp_ads1220_init_config(const uint8_t config[4]);
int bsp_ads1220_read_registers(uint8_t registers[4]);

/** 回读寄存器做自检；配置不符返回 BSP_ENODEV。 */
int bsp_ads1220_ping(void);

/** 启动连续转换（CMD 0x08 START/SYNC）。 */
int bsp_ads1220_start(void);

/** 进入掉电模式（CMD 0x02 POWERDOWN）。 */
int bsp_ads1220_stop(void);

/** 等待 DRDY 变低；超时返回 BSP_ETIMEOUT。 */
int bsp_ads1220_wait_drdy(uint32_t timeout_ms);

/** 读一次转换结果，raw 为符号扩展后的 24 位码值（MSB 在 rx[1]）。 */
int bsp_ads1220_read_raw(int32_t *raw, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ADS1220_H */
