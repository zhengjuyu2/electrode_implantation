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
    float mag_ut[3];
    int16_t raw[3];
    uint32_t timestamp_ms;
} bsp_imu_magnetic_t;

typedef struct {
    uint8_t who_am_i;
    uint8_t cfg[3];
    uint8_t cfg_single[3];
    uint8_t status;
    int16_t offset[3];
    int16_t raw_burst[3];
    int16_t raw_single[3];
} bsp_imu_mag_diagnostics_t;

typedef struct {
    float baseline_ut[3];
    float stimulated_ut[3];
    float delta_ut[3];
    uint8_t passed;
    int restore_rc;
} bsp_imu_mag_self_test_t;

typedef struct {
    float accel_mps2[3];  /* x, y, z */
    float gyro_dps[3];    /* x, y, z */
    float mag_ut[3];      /* x, y, z */
    float temp_c;
} bsp_imu_sample_t;

/** 读 WHO_AM_I 自检，不符返回 BSP_ENODEV。 */
int bsp_imu_init(void);

/** 只初始化 LSM6DSO 六轴，不访问可选的 LIS2MDL。 */
int bsp_imu_motion_init(void);

int bsp_imu_data_ready(void);

int bsp_imu_read_motion(bsp_imu_motion_t *out);

int bsp_imu_mag_init(void);
int bsp_imu_mag_set_offset_cancellation(uint8_t enabled);
int bsp_imu_mag_data_ready(void);
int bsp_imu_read_magnetic(bsp_imu_magnetic_t *out);
int bsp_imu_mag_diagnostics(bsp_imu_mag_diagnostics_t *out);
int bsp_imu_mag_self_test(bsp_imu_mag_self_test_t *out);

/** 一次读完六轴 + 磁 + 温度。 */
int bsp_imu_read(bsp_imu_sample_t *out);

int bsp_imu_read_accel(float xyz[3]);
int bsp_imu_read_gyro(float xyz[3]);
int bsp_imu_read_mag(float xyz[3]);

#ifdef __cplusplus
}
#endif

#endif /* BSP_IMU_H */
