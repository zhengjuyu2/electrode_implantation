/**
 * @file    app_force.h
 * @brief   力判据：去皮、中值滤波、50 g 连续 3 次触发。
 *
 * 移植自 ESP32 旧固件 `main/force/force.c`，判据数值不变（`移植需求确认.md` D4）：
 *   上电丢弃 50 个样本（fillter 灌满 + 稳定）→ 采 500 个中值求均值作为零点 →
 *   进入监控：`median - offset >= 77304 counts`（= 50 g）连续 3 次即判超力。
 *
 * 与旧固件的差别只有两处，都是架构决定的：
 *   1. 旧代码在 `RUN` 状态里才监控；本版由 app_system 在 ARMED/ACTIVE 时调用
 *      `app_force_set_enabled(true)`，状态切换不再和 force 内部状态耦合。
 *   2. 旧代码自己 `servo_stop()` 再发事件；本版只上报事件，刹车由 app_system 统一做，
 *      避免"两台设备同时动手"。
 */
#ifndef APP_FORCE_H
#define APP_FORCE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    APP_FORCE_STATE_INIT = 0,   /**< 尚未完成 ADC 配置 */
    APP_FORCE_STATE_WARMUP,     /**< 丢弃前 50 个样本 */
    APP_FORCE_STATE_TARE,       /**< 采 500 个中值求零点 */
    APP_FORCE_STATE_MONITOR,    /**< 正常监控 */
    APP_FORCE_STATE_TRIPPED     /**< 已触发，等待人工复位 */
} app_force_state_t;

/** 超力回调：在监控上下文里调用，实现方必须短小（只投事件，不要做阻塞动作）。 */
typedef void (*app_force_trip_hook_t)(int32_t relative_counts);

/** 初始化 ADS1220 并启动连续转换。返回 BSP 错误码。 */
int app_force_init(void);

/** 周期性推进（内部按 APP_FORCE_PERIOD_MS 自定节拍，可以每毫秒调）。 */
void app_force_step(uint32_t now_ms);

bool app_force_is_ready(void);
app_force_state_t app_force_get_state(void);

/** 最近一次原始码值（未去零）。 */
int32_t app_force_get_raw(void);

/** 去零后的相对码值（gross - offset），供 CAN 状态帧与日志用。 */
int32_t app_force_get_relative(void);

/** 去皮得到的零点偏移。 */
int32_t app_force_get_offset(void);

/** 当前是否已回落到阈值以下（故障复位条件之一，`D10`）。 */
bool app_force_is_recovered(void);

/** 故障复位后调用：清零触发计数、离开 TRIPPED，重新进入监控。 */
void app_force_clear_trip(void);

/** 注册超力回调（app_system 在 init 里注册）。 */
void app_force_set_trip_hook(app_force_trip_hook_t hook);

/** 使能/关闭判据（关闭时仍采样，但不再触发；用于 STANDBY 不误报）。 */
void app_force_set_enabled(bool enable);

#endif /* APP_FORCE_H */
