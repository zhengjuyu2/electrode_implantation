/**
 * @file    bsp_can.h
 * @brief   FDCAN1（PA11 = RX，PA12 = TX）。
 *
 * 本模块只做收发与过滤，不解释报文内容；报文语义待 Q1（DBC）冻结。
 */
#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t id;
    uint8_t  dlc;      /* 0–8 */
    uint8_t  data[8];
    uint8_t  is_ext;   /* 0 标准帧，1 扩展帧 */
} bsp_can_frame_t;

/** 位速率，例如 500000。 */
int bsp_can_init(uint32_t bitrate);

/** 标准帧过滤器：mask 中为 1 的位参与比较。 */
int bsp_can_set_filter(uint32_t id, uint32_t mask);

int bsp_can_send(const bsp_can_frame_t *f, uint32_t timeout_ms);

/** 主循环从软件队列取一帧；timeout_ms=0 不等待，超时返回 BSP_ETIMEOUT。 */
int bsp_can_recv(bsp_can_frame_t *f, uint32_t timeout_ms);

uint32_t bsp_can_rx_dropped(void);
uint32_t bsp_can_rx_overruns(void);

/** 清除 Bus-Off 并重启控制器。 */
int bsp_can_busoff_clear(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_CAN_H */
