#include <stddef.h>
#include "main.h"
#include "i2c.h"
#include "bsp_i2c.h"

static int map_status(HAL_StatusTypeDef status)
{
    switch (status) {
    case HAL_OK: return BSP_OK;
    case HAL_BUSY: return BSP_EBUSY;
    case HAL_TIMEOUT: return BSP_ETIMEOUT;
    default: return BSP_EBUS;
    }
}

int bsp_i2c_probe(uint8_t address, uint32_t timeout_ms)
{
    if (address < 0x08u || address > 0x77u || timeout_ms == 0u) {
        return BSP_EINVAL;
    }
    if (hi2c1.Instance != I2C1) {
        return BSP_ENODEV;
    }
    return map_status(HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)address << 1, 1u, timeout_ms));
}

int bsp_i2c_write(uint8_t address, const uint8_t *data, uint16_t length, uint32_t timeout_ms)
{
    if (address < 0x08u || address > 0x77u || data == NULL || length == 0u || timeout_ms == 0u) {
        return BSP_EINVAL;
    }
    if (hi2c1.Instance != I2C1) {
        return BSP_ENODEV;
    }
    return map_status(HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)address << 1,
        (uint8_t *)data, length, timeout_ms));
}

int bsp_i2c_read(uint8_t address, uint8_t *data, uint16_t length, uint32_t timeout_ms)
{
    if (address < 0x08u || address > 0x77u || data == NULL || length == 0u || timeout_ms == 0u) {
        return BSP_EINVAL;
    }
    if (hi2c1.Instance != I2C1) {
        return BSP_ENODEV;
    }
    return map_status(HAL_I2C_Master_Receive(&hi2c1, (uint16_t)address << 1,
        data, length, timeout_ms));
}
