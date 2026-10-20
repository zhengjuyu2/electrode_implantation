/**
 * @file    app_main.h
 * @brief   app 层入口：`main.c` 只需在两条 USER CODE 区内各加一行调用。
 *
 * USER CODE BEGIN 2 区（所有 MX_xxx_Init 之后）：
 *   app_main_init();    // 板级 + 各模块初始化
 *
 * USER CODE BEGIN 3 区（`while (1)` 里）：
 *   app_main_loop();    // 每调用一次推进一拍，内部自己控 10 ms 节拍
 *
 * 调度模型：**裸机主循环，没有 RTOS**。四个 step 在同一拍里顺序执行，天然互斥、
 * 不需要加锁；一整拍最坏约 2 ms（主要是 100 kHz 的 I²C 读 IMU），周期 10 ms
 * 还有约 80% 余量。时延最紧的是力判据（连续 3 拍 = 30 ms），远大于单拍耗时。
 */
#ifndef APP_MAIN_H
#define APP_MAIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 板级 + 各模块初始化，一次性调用。 */
void app_main_init(void);

/**
 * 主循环体：内部按 10 ms 节拍推进力采样、状态机、CAN、IMU。
 * 放在 `main.c` 的 `while (1)` 里反复调用；内部会自己让出 1 ms，不会空转烧 CPU。
 */
void app_main_loop(void);

/**
 * @name 未实现的阶段（占位）
 * 这两个 step 由后续的 CAN 报文与 IMU 采样替换；目前是空实现，
 * 保证主循环结构已经完整。实现时删掉 `app_main.c` 末尾的空桩即可。
 * @{
 */
void app_can_step(uint32_t now_ms);
void app_imu_step(uint32_t now_ms);
/** @} */

#ifdef __cplusplus
}
#endif

#endif /* APP_MAIN_H */
