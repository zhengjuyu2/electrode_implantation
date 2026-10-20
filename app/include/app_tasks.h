/**
 * @file    app_tasks.h
 * @brief   FreeRTOS 任务装配：把 app 各模块的 step 各自包成一个任务。
 *
 * 依据 `移植需求确认.md` D6：四个任务，`force_task` 优先级最高（安全判断不能
 * 被 ui/can 拖住），`ctrl_task` 是状态机主节拍，`can_task`/`imu_task` 本版先
 * 占位（对应模块还没移植），用弱符号留出实现位置。
 *
 * 与旧 ESP32 固件的差别：旧固件是 `main.c` 里 xTaskCreate 一把梭，本层把创建
 * 集中在 app_tasks.c，main.c 只调 app_main_init/app_main_start 两行。
 *
 * 并发约定（重要）：
 *   - `app_system_step()` 只在 ctrl_task 里跑，是状态机的唯一执行者。
 *   - `app_force_step()` 只在 force_task 里跑；它通过 trip hook 调
 *     `app_system_post()`，该队列是单生产者/单消费者（force 生产、ctrl 消费），
 *     所以不需要加锁。
 *   - `app_system_notify_heartbeat()` / `app_system_post()` 允许从 can_task
 *     调用（都是单字写入或入队，M4 上天然原子）。**不要**在多个任务里同时调
 *     `app_system_step()`。
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdint.h>
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 任务优先级（configMAX_PRIORITIES = 7，数值越大越高） */
#define APP_TASK_PRIO_FORCE   5
#define APP_TASK_PRIO_CTRL    4
#define APP_TASK_PRIO_CAN     3
#define APP_TASK_PRIO_IMU     2

/* 栈深度，单位是字（1 字 = 4 B）。G431 只有 32 KB SRAM，别随手加大。 */
#define APP_TASK_STACK_FORCE  256u   /* 1 KB */
#define APP_TASK_STACK_CTRL   384u   /* 1.5 KB */
#define APP_TASK_STACK_CAN    256u   /* 1 KB */
#define APP_TASK_STACK_IMU    256u   /* 1 KB */

/** 创建全部任务（不含调度器启动）。返回 0 成功，-1 表示创建失败（堆不够）。 */
int app_tasks_start(void);

/**
 * can_task 的周期回调，每 `APP_CTRL_PERIOD_MS` 调一次。
 * 本版由 app_tasks.c 提供空实现（弱符号），实现 app_can 后同名强定义自动覆盖。
 */
void app_can_step(uint32_t now_ms);

/**
 * imu_task 的周期回调，每 `APP_CTRL_PERIOD_MS` 调一次。
 * 同上，等 app_imu 移植后再给强定义。
 */
void app_imu_step(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* APP_TASKS_H */
