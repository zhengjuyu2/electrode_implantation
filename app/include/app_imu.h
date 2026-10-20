/**
 * @file    app_imu.h
 * @brief   IMU 阶段：给力判据提供**重力方向**（用于重力补偿），不提供姿态角。
 *
 * 设计依据（2026-10-19 确认）：IMU 在这个项目里的唯一用途是**补偿力传受到的重力投影**。
 * 力传感器测到的是沿其轴线的合力，手持端自重会随姿态改变该轴上的投影：
 *
 *     F_测量 = F_操作 + 自重沿力轴的投影
 *     offset_counts(姿态) = b + kx·gx + ky·gy + kz·gz      g = 机体系重力单位矢量
 *
 * 所以这里只输出 `g`（已用陀螺做互补滤波、归一化到 1 g），**不需要欧拉角、不需要
 * 磁力计航向、不引入 MotionFX**。完整推导、标定方法与失效策略见
 * `知识库/力传重力补偿.md`。
 *
 * 当前状态（`APP_IMU_ENABLE == 0`）：整个模块是空实现，`app_imu_gravity()` 永远返回
 * false，力判据仍按"单点去皮"工作。接口先占住，等框架搭完再启用。
 */
#ifndef APP_IMU_H
#define APP_IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 IMU 并做一次静态自检。
 * @return BSP_OK 表示六轴可用；未启用或器件缺失返回 BSP_ENOTSUP / BSP_ENODEV。
 * @note   自检除 WHO_AM_I 外还要判 |g| ≈ 1：设备明显在动时不该允许进 ARMED。
 */
int app_imu_init(uint32_t now_ms);

/** 周期调用（10 ms 一拍）：采样 → 互补滤波 → 更新重力方向快照。 */
void app_imu_step(uint32_t now_ms);

/**
 * @brief 取当前重力在**机体坐标系**下的单位矢量（单位 g，方向为重力方向）。
 * @param g_out 长度 3 的数组，顺序与 `bsp_imu_sample_t` 的 accel 一致（x/y/z）。
 * @return true 表示快照有效（IMU 已启用且滤波收敛）；false 表示不可用。
 */
bool app_imu_gravity(float g_out[3]);

/** 上一个有效样本之后经过的毫秒数；无有效样本返回 UINT32_MAX。 */
uint32_t app_imu_gravity_age_ms(uint32_t now_ms);

/** IMU 是否已启用并自检通过。 */
bool app_imu_ready(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_IMU_H */
