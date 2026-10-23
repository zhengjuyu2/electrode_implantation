/**
 * @file    bsp_imu.h
 * @brief   板载惯性单元：LSM6DSO（六轴）+ LIS2MDL（磁），I2C1：PA15 = SCL，PB7 = SDA。
 *
 * 中断脚 IMU_INT = PB15、MAG_INT = PA8 由实现内部处理，不向上暴露回调。
 */
#ifndef BSP_IMU_H
#define BSP_IMU_H

#include <stdint.h>
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float accel_mps2[3];
    float gyro_dps[3];
    uint32_t timestamp_ms;
} bsp_imu_motion_t;

typedef struct {
    float accel_mps2[3];  /* x, y, z */
    float gyro_dps[3];    /* x, y, z */
    float mag_ut[3];      /* x, y, z */
    float temp_c;
} bsp_imu_sample_t;

/** 读 WHO_AM_I 自检，不符返回 BSP_ENODEV。 */
int bsp_imu_init(void);

int bsp_imu_data_ready(void);

int bsp_imu_read_motion(bsp_imu_motion_t *out);

/** 一次读完六轴 + 磁 + 温度。 */
int bsp_imu_read(bsp_imu_sample_t *out);

int bsp_imu_read_accel(float xyz[3]);
int bsp_imu_read_gyro(float xyz[3]);
int bsp_imu_read_mag(float xyz[3]);

#ifdef __cplusplus
}
#endif

#endif /* BSP_IMU_H */
