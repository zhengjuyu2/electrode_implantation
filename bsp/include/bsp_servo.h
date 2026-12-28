/**
 * @file    bsp_servo.h
 * @brief   伺服电缸（USART3，921600 8N1，PB10 = TX / PB11 = RX），设备 ID = 1。
 *
 * 读写寄存器帧格式（全部封装在实现内）：
 *   55 AA | LEN | ID | CMD | REG_L REG_H | PAYLOAD[LEN-3] | CKSUM
 *   LEN   = payload_len + 3
 *   CKSUM = (LEN + ID + CMD + REG_L + REG_H + payload 各字节之和) & 0xFF
 *
 * 命令：
 *   0x30 读状态：55 AA 01 ID 30 CKSUM，无寄存器地址；应答保留两字节后带 12 字节状态
 *   0x32 写寄存器：REG=0x0025 运动 {02 00 00 00 00 00 spd_L spd_H pos_L pos_H}
 *                  REG=0x001A 停止 {01 00}
 *
 * 位置量程 0–2000，速度量程 0–500（沿用旧固件，均为 uint16 小端）。
 */
#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_SERVO_POS_MAX        2000u
#define BSP_SERVO_SPEED_MAX      500u
#define BSP_SERVO_DEFAULT_TIMEOUT 200u
#define BSP_SERVO_DIAG_TX_MAX     20u
#define BSP_SERVO_DIAG_RX_MAX     32u

/** 电缸回传的一帧状态（对应旧固件 servo_snapshot_t）。 */
typedef struct {
    int16_t  target_pos;    /**< 目标位置 */
    int16_t  actual_pos;    /**< 实际位置 */
    uint16_t current;       /**< 电流 */
    int16_t  force;         /**< 电缸自带的力值 */
    uint16_t force_raw;     /**< 力值原始码 */
    int8_t   temp;          /**< 温度 ℃ */
    uint8_t  err;           /**< 故障码 */
    uint32_t timestamp_ms;
} bsp_servo_status_t;

typedef struct {
    uint32_t tx_started;
    uint32_t tx_completed;
    uint32_t rx_bytes;
    uint32_t valid_frames;
    uint32_t matched_frames;
    uint32_t checksum_errors;
    uint32_t parser_timeouts;
    uint32_t uart_error_flags;
    uint8_t uart_rx_active;
    uint8_t tx_len;
    uint8_t rx_len;
    uint8_t tx[BSP_SERVO_DIAG_TX_MAX];
    uint8_t rx[BSP_SERVO_DIAG_RX_MAX];
} bsp_servo_diagnostics_t;

/** 打开 USART3 的接收中断并复位解析器。 */
int bsp_servo_init(void);

int bsp_servo_extend(uint16_t speed, uint16_t pos,
                     uint32_t timeout_ms);

int bsp_servo_read_status(uint32_t timeout_ms);

int bsp_servo_stop(void);

int bsp_servo_ping(void);

void bsp_servo_step(void);
int bsp_servo_result(bsp_servo_status_t *st);
int bsp_servo_get_diagnostics(bsp_servo_diagnostics_t *diagnostic);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SERVO_H */
