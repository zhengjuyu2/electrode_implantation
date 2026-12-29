#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
    uint8_t is_ext;
} bsp_can_frame_t;

int bsp_can_init(uint32_t bitrate);
int bsp_can_set_filter(uint32_t id, uint32_t mask);
int bsp_can_send(const bsp_can_frame_t *frame, uint32_t timeout_ms);
int bsp_can_recv(bsp_can_frame_t *frame, uint32_t timeout_ms);
uint32_t bsp_can_rx_dropped(void);
uint32_t bsp_can_rx_overruns(void);
int bsp_can_busoff_clear(void);

#ifdef __cplusplus
}
#endif
#endif
