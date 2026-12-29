/**
 * @file    app_system.h
 * @brief   从控板（手持从控节点）状态机：NODE_INIT / STANDBY / ARMED / ACTIVE / FAULT。
 *
 * 设计依据 `移植需求确认.md` 附录 A 与 D3/D7/D9/D10：
 *   - 主控管工作流，从控只做安全执行；从控不产生 UI 状态。
 *   - ACTIVE 时下发运动；超过 200 ms 没有新目标回 ARMED 保持位置。
 *   - 普通故障自动刹车；超力故障先取消当前运动并将伺服退回位置 0，确认到位后等待复位。
 *   - 复位双条件：收到主控复位 + 力值已回落 + 通讯已恢复（`D10`）。
 *
 * 状态机只吃事件，不碰 CAN 协议细节；`app_can` 负责把总线报文翻译成 `app_event_t`。
 */
#ifndef APP_SYSTEM_H
#define APP_SYSTEM_H

#include <stdint.h>
#include <stdbool.h>
#include "bsp_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_NODE_INIT = 0,   /**< 上电自检 + 等力传感去皮完成 */
    APP_NODE_STANDBY,    /**< 待命：电机滑行休眠、伺服停止 */
    APP_NODE_ARMED,      /**< 已使能：伺服保持位置，等运动目标 */
    APP_NODE_ACTIVE,     /**< 执行中：接受位置/电机目标 */
    APP_NODE_FAULT       /**< 故障锁定：刹车/超力退回 + 等复位 */
} app_node_state_t;

typedef enum {
    APP_FAULT_NONE = 0,
    APP_FAULT_FORCE = 1,      /**< 超力：退回位置 0 后人工复位 */
    APP_FAULT_COMM = 2,       /**< 通讯丢失（心跳恢复后自动复位） */
    APP_FAULT_SERVO = 3,      /**< 伺服无应答 */
    APP_FAULT_SELFTEST = 4,   /**< 自检失败（ADC / 力传） */
    APP_FAULT_ESTOP = 5
} app_fault_t;

typedef enum {
    APP_EV_CMD_ARM = 1,
    APP_EV_CMD_DISARM,
    APP_EV_CMD_TARGET,
    APP_EV_CMD_MOTOR,
    APP_EV_CMD_ESTOP,
    APP_EV_CMD_STOP,
    APP_EV_HEARTBEAT,
    APP_EV_RESET,
    APP_EV_FORCE_AUTO_RESET
} app_ev_type_t;

typedef struct {
    app_ev_type_t type;
    union {
        struct {
            uint16_t speed;   /**< 0–500 */
            uint16_t pos;     /**< 0–2000 */
        } target;
        struct {
            uint8_t pressed;
        } motor;
        int32_t force;
    } data;
} app_event_t;

typedef struct {
    app_node_state_t state;
    app_fault_t fault;
    uint16_t target_speed;
    uint16_t target_pos;
    int16_t actual_pos;
    uint16_t actual_speed;
    uint8_t position_valid;
    uint8_t actual_speed_valid;
    uint8_t servo_forward;
    uint8_t motor_phase;
    int32_t force_relative;
    uint8_t force_ready;
    uint8_t force_valid;
    uint8_t forward_blocked;
    uint8_t heartbeat_ok;
    uint8_t force_reset_ready; /* Eligible for main's delayed automatic force reset. */
} app_status_t;

/** 初始化电机/伺服/力传，注册超力回调。返回 BSP 错误码（不影响状态机继续跑）。 */
int app_system_init(uint32_t now_ms);

/** 周期性推进（内部 10 ms 节拍，可每毫秒调用）。 */
void app_system_step(uint32_t now_ms);

/** 投递事件。任意上下文可调用（含 ISR），队列满返回 BSP_EBUSY。 */
int app_system_post(const app_event_t *ev);

/** 心跳（收到主控任一合法报文时由 app_can 调用）。 */
int app_system_notify_heartbeat(uint32_t now_ms);

app_node_state_t app_system_get_state(void);
app_fault_t app_system_get_fault(void);

/** 回填状态快照；now_ms 用于判断心跳是否新鲜。 */
void app_system_get_status(app_status_t *out, uint32_t now_ms);

/** 触发超力时的相对码值（CAN 故障报文 / 日志用）。 */
int32_t app_system_get_trip_force(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_SYSTEM_H */
