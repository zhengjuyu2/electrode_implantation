/**
 * @file    bsp_servo.h
 * @brief   伺服电缸（USART3，921600 8N1，PB10 = TX / PB11 = RX），设备 ID = 1。
 *
 * 帧格式（与 ESP32 侧 `servo_frame.c` 一致，全部封装在实现内）：
 *   55 AA | LEN | ID | CMD | REG_L REG_H | PAYLOAD[LEN-3] | CKSUM
 *   LEN   = payload_len + 3
 *   CKSUM = (LEN + ID + CMD + REG_L + REG_H + payload 各字节之和) & 0xFF
 *
 * 命令：
 *   0x30 读状态（payload 0），应答 payload 12 字节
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

/** 电缸回传的一帧状态（对应旧固件 servo_snapshot_t）。 */
typedef struct {
    int16_t  target_pos;    /**< 目标位置 */
    int16_t  actual_pos;    /**< 实际位置 */
    uint16_t current;       /**< 电流 */
    int16_t  force;         /**< 电缸自带的力值 */
    uint16_t force_raw;     /**< 力值原始码 */
    int8_t   temp;          /**< 温度 ℃ */
    uint8_t  err;           /**< 故障码 */
} bsp_servo_status_t;

/** 打开 USART3 的接收中断并复位解析器。 */
int bsp_servo_init(void);

/**
 * @brief 运动到指定位置。
 * @param speed 0–BSP_SERVO_SPEED_MAX
 * @param pos   0–BSP_SERVO_POS_MAX
 * @param st    非 NULL 时回填应答里的状态
 */
int bsp_servo_extend(uint16_t speed, uint16_t pos,
                     bsp_servo_status_t *st, uint32_t timeout_ms);

/** 读一次状态（0x30）。 */
int bsp_servo_read_status(bsp_servo_status_t *st, uint32_t timeout_ms);

/** 停止（0x32 / REG 0x001A），不等待应答。 */
int bsp_servo_stop(void);

/** 供 NODE_INIT 自检：无应答返回 BSP_ENODEV。 */
int bsp_servo_ping(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SERVO_H */
