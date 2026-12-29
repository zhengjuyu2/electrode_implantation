#include "app_imu_remote.h"

#include <math.h>
#include <stddef.h>

#include "app_config.h"

#define DEG_TO_RAD 0.01745329251994329577f

static float s_q[4];
static float s_integral[3];
static float s_gravity[3];
static float s_align_sum[3];
static uint32_t s_align_count;
static uint32_t s_last_ms;
static uint32_t s_receive_ms;
static uint8_t s_valid;

static uint8_t normalize(float value[3])
{
    float norm = sqrtf(value[0] * value[0] + value[1] * value[1] +
                        value[2] * value[2]);
    if (norm < 0.001f) {
        return 0u;
    }
    value[0] /= norm;
    value[1] /= norm;
    value[2] /= norm;
    return 1u;
}

static void update_gravity(void)
{
    float q0 = s_q[0];
    float q1 = s_q[1];
    float q2 = s_q[2];
    float q3 = s_q[3];
    s_gravity[0] = 2.0f * (q1 * q3 - q0 * q2);
    s_gravity[1] = 2.0f * (q0 * q1 + q2 * q3);
    s_gravity[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
}

static void align(const float accel[3])
{
    float roll = atan2f(accel[1], accel[2]);
    float pitch = atan2f(-accel[0],
        sqrtf(accel[1] * accel[1] + accel[2] * accel[2]));
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    s_q[0] = cr * cp;
    s_q[1] = sr * cp;
    s_q[2] = cr * sp;
    s_q[3] = -sr * sp;
    s_integral[0] = s_integral[1] = s_integral[2] = 0.0f;
    update_gravity();
    s_valid = 1u;
}

void app_imu_remote_init(void)
{
    s_q[0] = 1.0f;
    s_q[1] = s_q[2] = s_q[3] = 0.0f;
    s_integral[0] = s_integral[1] = s_integral[2] = 0.0f;
    s_gravity[0] = s_gravity[1] = 0.0f;
    s_gravity[2] = 1.0f;
    s_align_sum[0] = s_align_sum[1] = s_align_sum[2] = 0.0f;
    s_align_count = 0u;
    s_last_ms = 0u;
    s_receive_ms = 0u;
    s_valid = 0u;
}

void app_imu_remote_update(const app_imu_remote_sample_t *sample,
                           uint32_t receive_ms)
{
    float accel[3];
    float gyro[3];
    float norm;
    float dt;
    float q0;
    float q1;
    float q2;
    float q3;
    float qdot[4];

    if (sample == NULL) {
        return;
    }
    accel[0] = (float)sample->accel_mg[0] / 1000.0f;
    accel[1] = (float)sample->accel_mg[1] / 1000.0f;
    accel[2] = (float)sample->accel_mg[2] / 1000.0f;
    gyro[0] = (float)sample->gyro_cdps[0] * 0.01f * DEG_TO_RAD;
    gyro[1] = (float)sample->gyro_cdps[1] * 0.01f * DEG_TO_RAD;
    gyro[2] = (float)sample->gyro_cdps[2] * 0.01f * DEG_TO_RAD;
    if ((uint32_t)(receive_ms - s_receive_ms) > 100u) {
        app_imu_remote_init();
    }
    s_receive_ms = receive_ms;
    norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] +
                 accel[2] * accel[2]);
    if (!s_valid) {
        if (norm < 0.80f || norm > 1.20f ||
            (gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]) >
                (APP_IMU_ALIGN_GYRO_DPS * DEG_TO_RAD) *
                (APP_IMU_ALIGN_GYRO_DPS * DEG_TO_RAD) ||
            !normalize(accel)) {
            s_align_count = 0u;
            s_align_sum[0] = s_align_sum[1] = s_align_sum[2] = 0.0f;
            return;
        }
        s_align_sum[0] += accel[0];
        s_align_sum[1] += accel[1];
        s_align_sum[2] += accel[2];
        s_last_ms = receive_ms;
        if (++s_align_count < APP_IMU_ALIGN_SAMPLES) {
            return;
        }
        if (normalize(s_align_sum)) {
            align(s_align_sum);
            s_last_ms = receive_ms;
        }
        return;
    }
    dt = (float)(uint32_t)(receive_ms - s_last_ms) * 0.001f;
    if (dt < 0.002f) {
        return;
    }
    if (dt > 0.100f) {
        s_valid = 0u;
        s_align_count = 0u;
        s_align_sum[0] = s_align_sum[1] = s_align_sum[2] = 0.0f;
        return;
    }
    q0 = s_q[0]; q1 = s_q[1]; q2 = s_q[2]; q3 = s_q[3];
    if (norm >= 0.80f && norm <= 1.20f && normalize(accel)) {
        float hx = q1 * q3 - q0 * q2;
        float hy = q0 * q1 + q2 * q3;
        float hz = q0 * q0 - 0.5f + q3 * q3;
        float error[3] = {
            accel[1] * hz - accel[2] * hy,
            accel[2] * hx - accel[0] * hz,
            accel[0] * hy - accel[1] * hx
        };
        for (uint8_t axis = 0u; axis < 3u; axis++) {
            s_integral[axis] += 2.0f * APP_IMU_MAHONY_KI * error[axis] * dt;
            if (s_integral[axis] > 0.5f) s_integral[axis] = 0.5f;
            if (s_integral[axis] < -0.5f) s_integral[axis] = -0.5f;
            gyro[axis] += 2.0f * APP_IMU_MAHONY_KP * error[axis] + s_integral[axis];
        }
    }
    qdot[0] = 0.5f * (-q1 * gyro[0] - q2 * gyro[1] - q3 * gyro[2]);
    qdot[1] = 0.5f * ( q0 * gyro[0] + q2 * gyro[2] - q3 * gyro[1]);
    qdot[2] = 0.5f * ( q0 * gyro[1] - q1 * gyro[2] + q3 * gyro[0]);
    qdot[3] = 0.5f * ( q0 * gyro[2] + q1 * gyro[1] - q2 * gyro[0]);
    s_q[0] += qdot[0] * dt; s_q[1] += qdot[1] * dt;
    s_q[2] += qdot[2] * dt; s_q[3] += qdot[3] * dt;
    norm = sqrtf(s_q[0] * s_q[0] + s_q[1] * s_q[1] +
                 s_q[2] * s_q[2] + s_q[3] * s_q[3]);
    if (norm < 0.001f) {
        s_valid = 0u;
        return;
    }
    s_q[0] /= norm; s_q[1] /= norm; s_q[2] /= norm; s_q[3] /= norm;
    update_gravity();
    s_last_ms = receive_ms;
}

uint8_t app_imu_remote_gravity(float gravity[3])
{
    if (!s_valid || gravity == NULL) {
        return 0u;
    }
    gravity[0] = s_gravity[0];
    gravity[1] = s_gravity[1];
    gravity[2] = s_gravity[2];
    return 1u;
}

uint8_t app_imu_remote_valid(uint32_t now_ms)
{
    return s_valid && (uint32_t)(now_ms - s_receive_ms) <= 100u;
}

void app_imu_remote_quaternion(float quaternion[4])
{
    if (quaternion == NULL) return;
    for (uint8_t index = 0u; index < 4u; index++) {
        quaternion[index] = s_q[index];
    }
}
