#ifndef APP_IMU_H
#define APP_IMU_H

#include <stdbool.h>
#include <stdint.h>

int app_imu_init(uint32_t now_ms);
void app_imu_step(uint32_t now_ms);
bool app_imu_ready(void);
int app_imu_last_error(void);
uint32_t app_imu_motion_age_ms(uint32_t now_ms);
bool app_imu_motion(float accel_mps2[3], float gyro_dps[3],
                    uint32_t *timestamp_ms);

#endif
