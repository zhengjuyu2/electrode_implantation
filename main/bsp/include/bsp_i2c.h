#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

int bsp_i2c_probe(uint8_t address, uint32_t timeout_ms);
int bsp_i2c_write(uint8_t address, const uint8_t *data, uint16_t length, uint32_t timeout_ms);
int bsp_i2c_read(uint8_t address, uint8_t *data, uint16_t length, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
#endif
