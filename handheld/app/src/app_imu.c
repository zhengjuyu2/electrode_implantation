#include "app_imu.h"

#include <stddef.h>

#include "app_config.h"
#include "bsp_err.h"
#include "bsp_imu.h"

static bool s_driver_ready;
static int s_last_error;
static uint32_t s_next_retry_ms;
static bool s_motion_valid;
static bsp_imu_motion_t s_motion;

int app_imu_init(uint32_t now_ms)
{
    s_motion_valid = false;
    s_next_retry_ms = now_ms + APP_SENSOR_INIT_RETRY_MS;
#if APP_IMU_ENABLE
    s_last_error = bsp_imu_motion_init();
    s_driver_ready = s_last_error == BSP_OK;
#else
    s_driver_ready = false;
    s_last_error = BSP_ENOTSUP;
#endif
    return s_last_error;
}

void app_imu_step(uint32_t now_ms)
{
    bsp_imu_motion_t sample;
    int result;

    (void)now_ms;
    if (!s_driver_ready) {
#if APP_IMU_ENABLE
        if ((int32_t)(now_ms - s_next_retry_ms) >= 0) {
            (void)app_imu_init(now_ms);
        }
#endif
        return;
    }
    result = bsp_imu_read_motion(&sample);
    if (result != BSP_EBUSY) {
        s_last_error = result;
    }
    if (result == BSP_OK) {
        s_motion = sample;
        s_motion_valid = true;
    } else if (result != BSP_EBUSY) {
        s_motion_valid = false;
    }
}

uint32_t app_imu_motion_age_ms(uint32_t now_ms)
{
    return s_motion_valid ? (uint32_t)(now_ms - s_motion.timestamp_ms) : UINT32_MAX;
}

bool app_imu_ready(void)
{
    return s_driver_ready;
}

int app_imu_last_error(void)
{
    return s_last_error;
}

bool app_imu_motion(float accel_mps2[3], float gyro_dps[3],
                    uint32_t *timestamp_ms)
{
    if (!s_motion_valid || accel_mps2 == NULL || gyro_dps == NULL ||
        timestamp_ms == NULL) {
        return false;
    }
    for (uint8_t axis = 0u; axis < 3u; axis++) {
        accel_mps2[axis] = s_motion.accel_mps2[axis];
        gyro_dps[axis] = s_motion.gyro_dps[axis];
    }
    *timestamp_ms = s_motion.timestamp_ms;
    return true;
}
