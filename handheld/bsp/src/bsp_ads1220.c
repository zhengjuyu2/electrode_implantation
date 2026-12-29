/**
 * @file    bsp_ads1220.c
 * @brief   ADS1220 力传感器 ADC（SPI1，Mode 1，2.25 MHz，软件片选 PA4，数据就绪 PC13）。
 *
 * 对应 ESP32 侧 `common_components/ads1220/ads1220.c`：
 *   默认寄存器值沿用旧固件，支持独立测试配置四个寄存器；
 *   差异只有 SPI 由 ESP-IDF 换成 HAL、CS 由 GPIO 宏换成 `main.h` 的 `ADS_CS`。
 *
 * 命令字（ADS1220 与 ADS1118 不同，注意别按 ADS1118 的写）：
 *   RESET 0x06、START/SYNC 0x08、POWERDOWN 0x02、RDATA 0x10、
 *   RREG 0x2n、WREG 0x4n（n = (起始寄存器 << 2) | (个数 - 1)）
 */
#include "main.h"
#include "spi.h"
#include "bsp_err.h"
#include "bsp_port.h"
#include "bsp_ads1220.h"

#include <stdio.h>

#define ADS_CMD_RESET        0x06u
#define ADS_CMD_START_SYNC   0x08u
#define ADS_CMD_POWERDOWN    0x02u
#define ADS_CMD_RDATA        0x10u
#define ADS_CMD_RREG_ALL     0x23u
#define ADS_CMD_WREG_ALL     0x43u

#define ADS_REG0             0x0Cu   /* AIN0/AIN1、增益 64、PGA 开 */
#define ADS_REG1             0xA4u   /* 600 SPS、连续转换 */
#define ADS_REG2             0xC0u   /* AVDD/AVSS 电源基准 */

#define ADS_SPI_TIMEOUT_MS   10u
#define ADS_CS_SETTLE_NOP    24u

static uint8_t s_expected_config[4] = { ADS_REG0, ADS_REG1, ADS_REG2, 0x00u };

#define CS_LOW()  HAL_GPIO_WritePin(ADS_CS_GPIO_Port, ADS_CS_Pin, GPIO_PIN_RESET)
#define CS_HIGH() HAL_GPIO_WritePin(ADS_CS_GPIO_Port, ADS_CS_Pin, GPIO_PIN_SET)

 /* CS 拉低到第一个 SCLK 之间需要 ≥ 100 ns（tCSS） */
static void cs_settle(void)
{
    for (volatile uint32_t i = 0; i < ADS_CS_SETTLE_NOP; i++) {
        __NOP();
    }
}

static int ads_transfer(const uint8_t* tx, uint8_t* rx, uint16_t len)
{
    HAL_StatusTypeDef st;

    CS_LOW();
    cs_settle();

    if (rx != NULL) {
        st = HAL_SPI_TransmitReceive(&hspi1, (uint8_t*)tx, rx, len, ADS_SPI_TIMEOUT_MS);
    }
    else {
        st = HAL_SPI_Transmit(&hspi1, (uint8_t*)tx, len, ADS_SPI_TIMEOUT_MS);
    }

    CS_HIGH();

    return (st == HAL_OK) ? BSP_OK : BSP_EBUS;
}

static int ads_send_cmd(uint8_t cmd)
{
    uint8_t tx[1] = { cmd };

    return ads_transfer(tx, NULL, 1u);
}

int bsp_ads1220_init(void)
{
    const uint8_t config[4] = { ADS_REG0, ADS_REG1, ADS_REG2, 0x00u };

    return bsp_ads1220_init_config(config);
}

int bsp_ads1220_init_config(const uint8_t config[4])
{
    uint8_t tx[5] = { ADS_CMD_WREG_ALL, 0u, 0u, 0u, 0u };
    int rc;

    if (config == NULL) {
        return BSP_EINVAL;
    }
    for (uint32_t index = 0u; index < 4u; index++) {
        tx[index + 1u] = config[index];
    }

    CS_HIGH();

    rc = ads_send_cmd(ADS_CMD_RESET);
    if (rc != BSP_OK) {
        printf("send cmd failed!\r\n");
        return rc;
    }
    bsp_port_delay_ms(1u);

    rc = ads_transfer(tx, NULL, (uint16_t)sizeof(tx));
    if (rc != BSP_OK) {
        printf("send cfg failed!\r\n");
        return rc;
    }
    bsp_port_delay_ms(1u);

    for (uint32_t index = 0u; index < 4u; index++) {
        s_expected_config[index] = config[index];
    }
    return bsp_ads1220_ping();
}

int bsp_ads1220_read_registers(uint8_t registers[4])
{
    const uint8_t tx[5] = { ADS_CMD_RREG_ALL, 0u, 0u, 0u, 0u };
    uint8_t rx[5] = { 0 };
    int rc;

    if (registers == NULL) {
        return BSP_EINVAL;
    }
    rc = ads_transfer(tx, rx, (uint16_t)sizeof(tx));
    if (rc != BSP_OK) {
        return rc;
    }
    for (uint32_t index = 0u; index < 4u; index++) {
        registers[index] = rx[index + 1u];
    }
    return BSP_OK;
}

int bsp_ads1220_ping(void)
{
    uint8_t registers[4];
    int rc = bsp_ads1220_read_registers(registers);

    if (rc != BSP_OK) {
        printf("ads1220 ping SPI failed: rc=%d, error=0x%08lX\r\n",
               rc, (unsigned long)HAL_SPI_GetError(&hspi1));
        return rc;
    }

    for (uint32_t index = 0u; index < 4u; index++) {
        if (registers[index] != s_expected_config[index]) {
            printf("ADS1220 REG%lu=%02X expected=%02X\r\n",
                   (unsigned long)index, (unsigned int)registers[index],
                   (unsigned int)s_expected_config[index]);
            return BSP_ENODEV;
        }
    }

    return BSP_OK;
}

int bsp_ads1220_start(void)
{
    return ads_send_cmd(ADS_CMD_START_SYNC);
}

int bsp_ads1220_stop(void)
{
    return ads_send_cmd(ADS_CMD_POWERDOWN);
}

int bsp_ads1220_wait_drdy(uint32_t timeout_ms)
{
    uint32_t deadline = bsp_port_millis() + timeout_ms;

    while (bsp_port_ads_drdy_level() == 0) {
        if ((int32_t)(bsp_port_millis() - deadline) >= 0) {
            return BSP_ETIMEOUT;
        }
    }

    return BSP_OK;
}

int bsp_ads1220_read_raw(int32_t* raw, uint32_t timeout_ms)
{
    const uint8_t tx[4] = { ADS_CMD_RDATA, 0x00u, 0x00u, 0x00u };
    uint8_t rx[4] = { 0 };
    int32_t val;
    int rc;

    if (raw == NULL) {
        return BSP_EINVAL;
    }

    if (timeout_ms != 0u) {
        rc = bsp_ads1220_wait_drdy(timeout_ms);
        if (rc != BSP_OK) {
            return rc;
        }
    }

    rc = ads_transfer(tx, rx, (uint16_t)sizeof(tx));
    if (rc != BSP_OK) {
        return rc;
    }

    val = ((int32_t)rx[1] << 16) | ((int32_t)rx[2] << 8) | (int32_t)rx[3];
    if (val & 0x800000) {
        val |= (int32_t)0xFF000000;
    }

    *raw = val;
    return BSP_OK;
}
