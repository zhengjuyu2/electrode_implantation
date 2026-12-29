#ifndef BSP_PEDAL_H
#define BSP_PEDAL_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_PEDAL_STALE_MS  30u

typedef struct {
    uint16_t pedal1_press_adc;
    uint16_t pedal1_release_adc;
    uint16_t pedal3_press_adc;
    uint16_t pedal3_release_adc;
} bsp_pedal_config_t;

typedef struct {
    uint8_t state_valid;
    uint8_t pedal1_pressed;
    uint8_t pedal2_pressed;
    uint8_t pedal3_pressed;
    uint16_t pedal1_adc;
    uint16_t pedal3_adc;
    uint32_t sampled_ms;
} bsp_pedal_sample_t;

int bsp_pedal_init(const bsp_pedal_config_t *config);
int bsp_pedal_step(void);
int bsp_pedal_read(bsp_pedal_sample_t *sample);

#ifdef __cplusplus
}
#endif
#endif
