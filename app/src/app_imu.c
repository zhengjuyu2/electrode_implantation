/**
 * @file    app_imu.c
 * @brief   IMU 阶段 —— 当前为**空实现**（`APP_IMU_ENABLE == 0`）。
 *
 * 为什么先空着：IMU 的唯一用途是给力判据做重力补偿（见 `知识库/力传重力补偿.md`），
 * 而补偿系数要靠多姿态标定才能确定，硬件还没焊。先把接口占住、把调用点接好，
 * 等框架搭完再启用，避免现在就把 `app_force` 改成"依赖 IMU"。
 *
 * 启用步骤（届时按顺序做）：
 *   1. `app_config.h` 里 `APP_IMU_ENABLE` 改 1；
 *   2. 实现 `app_imu_step()`：`bsp_imu_read()` → 加速度低通 + 陀螺互补滤波 → 存单位矢量；
 *   3. `app_main_init()` 里 `#if APP_IMU_ENABLE` 段会调用 `app_imu_init()`；
 *   4. `app_force.c` 的零点改为 `b + kx·gx + ky·gy + kz·gz`，并在 `g` 不可用时上报
 *      `APP_FAULT_SELFTEST`（已定：拒绝使能，不降级）。
 */
#include "app_imu.h"

#include "app_config.h"
#include "bsp_err.h"

#if APP_IMU_ENABLE

/* 预留：启用时在这里实现互补滤波与快照（约 50 行）。
   状态量：float s_g[3]; uint32_t s_g_ms; bool s_ready;
   滤波：alpha ≈ 0.98 @100 Hz（时间常数约 0.5 s），用 bsp_imu_read_gyro() 积分、
   bsp_imu_read_accel() 归一化后校正，最后输出机体系重力单位矢量。 */

#else /* !APP_IMU_ENABLE —— 空实现 */

int app_imu_init(uint32_t now_ms)
{
    (void)now_ms;
    return BSP_ENOTSUP;   /* 未启用：调用方据此知道拿不到重力方向 */
}

void app_imu_step(uint32_t now_ms)
{
    (void)now_ms;
}

bool app_imu_gravity(float g_out[3])
{
    (void)g_out;
    return false;
}

uint32_t app_imu_gravity_age_ms(uint32_t now_ms)
{
    (void)now_ms;
    return UINT32_MAX;     /* 从未有过有效样本 */
}

bool app_imu_ready(void)
{
    return false;
}

#endif /* APP_IMU_ENABLE */
