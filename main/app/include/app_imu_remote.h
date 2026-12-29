#ifndef APP_IMU_REMOTE_H
#define APP_IMU_REMOTE_H

#include <stdint.h>

typedef struct {
    int16_t accel_mg[3];
    int16_t gyro_cdps[3];
    uint32_t timestamp_ms;
} app_imu_remote_sample_t;

void app_imu_remote_init(void);
void app_imu_remote_update(const app_imu_remote_sample_t *sample,
                           uint32_t receive_ms);
uint8_t app_imu_remote_gravity(float gravity[3]);
uint8_t app_imu_remote_valid(uint32_t now_ms);
void app_imu_remote_quaternion(float quaternion[4]);

#endif
