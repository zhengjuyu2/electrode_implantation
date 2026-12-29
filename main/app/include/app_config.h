#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define APP_PEDAL_INPUT_CONFIGURED      1
#define APP_PEDAL1_PRESS_ADC            2100u
#define APP_PEDAL1_RELEASE_ADC          2250u
#define APP_PEDAL3_PRESS_ADC            3650u
#define APP_PEDAL3_RELEASE_ADC          3800u

#if APP_PEDAL1_PRESS_ADC >= APP_PEDAL1_RELEASE_ADC || APP_PEDAL3_PRESS_ADC >= APP_PEDAL3_RELEASE_ADC || APP_PEDAL1_RELEASE_ADC > 4095u || APP_PEDAL3_RELEASE_ADC > 4095u
#error "Pedal thresholds must satisfy press < release <= 4095"
#endif

#define APP_MODE1_BUTTON_ACTIVE_LOW    1
#define APP_MODE2_BUTTON_ACTIVE_LOW    1
#define APP_SERVO_DIRECTION_CONFIGURED 1
#define APP_SERVO_DOWN_POSITION        0u
#define APP_SERVO_UP_POSITION          2000u
#define APP_SERVO_SPEED                50u
#define APP_FORCE_AUTO_RESET_MS        5000u
#define APP_OLED_ENABLE                1
#define APP_DISPLAY_PERIOD_MS          200u
#define APP_PC_ENABLE                  1
#define APP_PC_I2C_ADDRESS             0x22u
#define APP_PC_REPORT_PERIOD_MS        100u
#define APP_PC_SESSION_TIMEOUT_MS      2000u
#define APP_FORCE_CAL_PRINT_ENABLE      1
#define APP_FORCE_MN_PER_COUNT          0.0063430f
#define APP_FORCE_WARMUP_DISCARD        50u
#define APP_FORCE_TARE_SAMPLES          500u
#define APP_FORCE_THRESHOLD_COUNTS      77304L
#define APP_FORCE_FORWARD_STOP_MN      (-3000)
#define APP_FORCE_CONSECUTIVE            3u
#define APP_FORCE_RESULT_TIMEOUT_MS    100u
#define APP_IMU_ALIGN_GYRO_DPS           5.0f
#define APP_IMU_ALIGN_SAMPLES           50u
#define APP_IMU_MAHONY_KP                2.0f
#define APP_IMU_MAHONY_KI                0.05f
/* Provisional fit of six pose means using measured gravity in g.
   Zero-load model: ADC = bias + Kx*gx + Ky*gy + Kz*gz.
   Re-taring changes the bias reference, not these sensitivities.
   See app/gravity_calibration.md for data and residuals. */
#define APP_FORCE_GRAVITY_KX_COUNTS    -335.9f
#define APP_FORCE_GRAVITY_KY_COUNTS   23083.0f
#define APP_FORCE_GRAVITY_KZ_COUNTS   -3249.1f

#if APP_SERVO_SPEED == 0 || APP_SERVO_SPEED > 500u
#error "Servo speed must be 1..500"
#endif

#endif
