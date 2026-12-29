/**
 * @file    app_config.h
 * @brief   app 层可调参数集中处。数值来源都写在注释里，改这里不改逻辑。
 *
 * 与 ESP32 旧固件的对应关系见 `README.md`；前进负力限位为本项目新增。
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ---------------- 调度 ---------------- */
#define APP_CTRL_PERIOD_MS            10u    /* 主循环一拍；旧 ESP32 是 vTaskDelay(10) 的 10 ms */
#define APP_FORCE_PERIOD_MS           10u    /* 力采样周期；旧 force_task 的 1 tick */
#define APP_FORCE_TELEMETRY_TIMEOUT_MS 300u   /* 去皮后滤波样本的显示及前进限位有效期 */

/* ---------------- 力判据（旧 force.c 原值） ---------------- */
#define APP_FORCE_WARMUP_DISCARD      50u     /* FORCE_WARMUP_DISCARD_COUNT */
#define APP_FORCE_TARE_SAMPLES        500u    /* FORCE_TARE_MEDIAN_SAMPLES */
#define APP_FORCE_COUNTS_PER_GRAM     1546.08f
#define APP_FORCE_MN_PER_COUNT        0.0063430f
#define APP_FORCE_FORWARD_STOP_MN     (-3000) /* 力值 < 此值时禁止伺服前进 */
#define APP_FORCE_THRESHOLD_G         50.0f
#define APP_FORCE_CONSECUTIVE         3u      /* FORCE_EMERGENCY_CONSECUTIVE_SAMPLES */
#define APP_FORCE_READ_TIMEOUT_MS     20u     /* 600 SPS 时一次转换 1.67 ms，20 ms 足够 */
#define APP_FORCE_MAX_READ_ERRORS     5u      /* 标定阶段连续失败达到此值时重启累计 */
#define APP_SENSOR_INIT_RETRY_MS      500u
#define APP_SENSOR_STARTUP_TIMEOUT_MS 3000u

#if APP_SENSOR_INIT_RETRY_MS == 0u || APP_SENSOR_STARTUP_TIMEOUT_MS <= APP_SENSOR_INIT_RETRY_MS
#error "Sensor startup timeout must allow initialization retries"
#endif

/* 50 g × 1546.08 counts/g = 77304 counts（编译期算好，避免运行期浮点比较） */
#define APP_FORCE_THRESHOLD_COUNTS \
    ((int32_t)(APP_FORCE_THRESHOLD_G * APP_FORCE_COUNTS_PER_GRAM + 0.5f))

#if APP_FORCE_PERIOD_MS == 0u || APP_FORCE_TARE_SAMPLES == 0u || \
    APP_FORCE_CONSECUTIVE == 0u || APP_FORCE_READ_TIMEOUT_MS == 0u || \
    APP_FORCE_TELEMETRY_TIMEOUT_MS < APP_FORCE_PERIOD_MS || \
    APP_FORCE_MAX_READ_ERRORS == 0u
#error "Force sampling and filtering parameters must be valid"
#endif

/* ---------------- 运动 ---------------- */
#define APP_SERVO_TIMEOUT_MS          200u    /* 旧 servo_extend(..., 100) 放宽到 200，921600 下足够 */
#define APP_SERVO_MAX_FAIL           3u       /* 连发 3 帧无应答判伺服故障 */
#define APP_SERVO_STARTUP_MS          1000u
#define APP_SERVO_PROBE_ATTEMPTS      5u
#define APP_SERVO_PROBE_RETRY_MS      500u
#define APP_SERVO_POLL_MS             100u
#define APP_SERVO_FEEDBACK_TIMEOUT_MS 300u
#define APP_SERVO_SPEED_WINDOW_MS     100u
#define APP_FORCE_RETRACT_SPEED       50u      /* 超力保护退回后限位的速度 */
#define APP_FORCE_RETRACT_TIMEOUT_MS  60000u
#define APP_ACTIVE_HOLD_MS           200u     /* ACTIVE 超过 200 ms 没有新目标 → 回 ARMED 保持位置 */
#define APP_MOTOR_REVERSE_MS          320u
#define APP_MOTOR_RETURN_MS           320u
#define APP_MOTOR_WAKE_MS             1u
#define APP_MOTOR_RETURN_BRAKE_MS     20u

#if APP_SERVO_PROBE_ATTEMPTS == 0 || APP_SERVO_PROBE_RETRY_MS == 0
#error "Servo startup attempts and retry interval must be nonzero"
#endif

#if APP_FORCE_RETRACT_SPEED == 0u || APP_FORCE_RETRACT_SPEED > 500u
#error "Force retract speed must be 1..500"
#endif

#if APP_FORCE_RETRACT_TIMEOUT_MS < (2000000u / APP_FORCE_RETRACT_SPEED + 1000u) || APP_FORCE_RETRACT_TIMEOUT_MS > 600000u
#error "Force retract timeout must cover full travel and remain within 600 s"
#endif

#if APP_MOTOR_REVERSE_MS == 0 || APP_MOTOR_REVERSE_MS > 60000u || APP_MOTOR_RETURN_MS == 0 || APP_MOTOR_RETURN_MS > 60000u
#error "Motor travel times must be 1..60000 ms"
#endif

#if APP_MOTOR_WAKE_MS < 1u || APP_MOTOR_WAKE_MS > 60000u || APP_MOTOR_RETURN_BRAKE_MS == 0 || APP_MOTOR_RETURN_BRAKE_MS > 60000u
#error "Motor wake and return brake times must be 1..60000 ms"
#endif

/* ---------------- 通讯 ---------------- */
#define APP_HB_TIMEOUT_MS             100u     /* 知识库 分布式控制与CAN通信.md：心跳超时 50–100 ms */
#define APP_EVT_QUEUE_LEN             16u

/* ---------------- CAN（知识库 CAN报文协议.md） ---------------- */
#define APP_CAN_NODE_ID               1u       /* 从控节点号；主控 = 0（不作从站），0x200 为广播 */
#define APP_CAN_BITRATE               500000ul
#define APP_CAN_TX_PERIOD_MS          10u      /* STATUS + HEARTBEAT = 100 Hz */
#define APP_CAN_EMCY_REPEAT_MS        100u     /* FAULT 期间重发 EMCY 的间隔 */
#define APP_CAN_RX_BURST              8u       /* 一拍最多取的帧数，避免 RX FIFO 堵住时饿死其它阶段 */
#define APP_CAN_TX_TIMEOUT_MS         2u       /* 单帧发送超时；AutoRetransmission 关，失败由下一拍重发 */
#define APP_FORCE_RESULT_TIMEOUT_MS  100u

#define APP_MOTOR_TEST_ENABLE         0
#define APP_MOTOR_TEST_RUN_MS         2000u

#define APP_SERVO_TEST_ENABLE         0
#define APP_SERVO_TEST_STARTUP_MS     1000u
#define APP_SERVO_TEST_PROBE_ATTEMPTS 3u
#define APP_SERVO_TEST_RETRY_MS       200u
#define APP_SERVO_TEST_TRAVEL_TIMEOUT_MS 30000u
#define APP_SERVO_TEST_POLL_MS        100u
#define APP_SERVO_TEST_SPEED          100u
#define APP_SERVO_TEST_FORWARD_POS    2000u
#define APP_SERVO_TEST_REVERSE_POS    0u

#if APP_SERVO_TEST_PROBE_ATTEMPTS == 0 || APP_SERVO_TEST_RETRY_MS == 0
#error "Servo test startup attempts and retry interval must be nonzero"
#endif

#if APP_SERVO_TEST_TRAVEL_TIMEOUT_MS <= APP_SERVO_TIMEOUT_MS || APP_SERVO_TEST_SPEED == 0 || APP_SERVO_TEST_SPEED > 500u
#error "Servo test travel timeout must exceed response timeout; speed must be 1..500"
#endif

#if APP_SERVO_TEST_POLL_MS == 0 || APP_SERVO_TEST_POLL_MS >= APP_SERVO_TEST_TRAVEL_TIMEOUT_MS
#error "Servo test poll period must be nonzero and shorter than the travel timeout"
#endif

#if APP_SERVO_TEST_FORWARD_POS > 2000u || APP_SERVO_TEST_REVERSE_POS >= APP_SERVO_TEST_FORWARD_POS
#error "Servo test positions must satisfy 0 <= reverse < forward <= 2000"
#endif

#define APP_ADS1220_TEST_ENABLE       0
#define APP_ADS1220_TEST_SAMPLE_MS    10u
#define APP_ADS1220_TEST_PRINT_MS     200u
#define APP_ADS1220_TEST_TIMEOUT_MS   100u
#define APP_ADS1220_TEST_WARMUP       50u
#define APP_ADS1220_TEST_TARE_SAMPLES 100u
#define APP_ADS1220_TEST_GAIN         128u
#define APP_ADS1220_TEST_VREF_UV      2048000L

#if APP_ADS1220_TEST_TARE_SAMPLES == 0 || APP_ADS1220_TEST_SAMPLE_MS == 0 || APP_ADS1220_TEST_TIMEOUT_MS == 0
#error "ADS1220 test sample count and timeouts must be nonzero"
#endif

#if APP_ADS1220_TEST_GAIN != 128u || APP_ADS1220_TEST_VREF_UV != 2048000L
#error "ADS1220 test conversion must match REG0=0x6E and REG2=0x00"
#endif

/* ---------------- IMU / 重力补偿 ---------------- */
/* 六轴 Mahony 只使用 LSM6DSO 的加速度计和陀螺仪；LIS2MDL 不参与。 */
#define APP_IMU_ENABLE                1
#define APP_IMU_PRINT_TEST_ENABLE     0
#define APP_IMU_PRINT_PERIOD_MS       200u
#define APP_MAG_PRINT_TEST_ENABLE     0
#define APP_MAG_PRINT_PERIOD_MS       200u
#define APP_MAG_SELF_TEST_ENABLE      0
#define APP_MAG_COMPARE_ENABLE        0
#define APP_MAG_COMPARE_PHASE_MS      15000u
#define APP_MAG_COMPARE_STILL_MS      5000u
#define APP_MAG_COMPARE_SETTLE_MS     500u

#if APP_MAG_COMPARE_STILL_MS >= APP_MAG_COMPARE_PHASE_MS
#error "Magnetic comparison still time must be shorter than the mode duration"
#endif

#define APP_IMU_PERIOD_MS             10u      /* 与主循环同拍；启用后先跑 100 Hz */
#define APP_IMU_MAHONY_KP             2.0f
#define APP_IMU_MAHONY_KI             0.05f
#define APP_IMU_ACCEL_MIN_G           0.80f    /* 超出 0.8..1.2 g 时暂停加速度校正 */
#define APP_IMU_ACCEL_MAX_G           1.20f
#define APP_IMU_ALIGN_SAMPLES         50u      /* 上电静止 0.5 s 后建立初始倾角 */
#define APP_IMU_ALIGN_GYRO_DPS        5.0f
#define APP_IMU_ALIGN_TIMEOUT_MS      3000u
#define APP_IMU_GRAVITY_TIMEOUT_MS    100u

#if APP_IMU_ALIGN_SAMPLES == 0 || APP_IMU_GRAVITY_TIMEOUT_MS < APP_IMU_PERIOD_MS
#error "IMU alignment samples and gravity timeout must be valid"
#endif

/* 多姿态标定系数，单位为 counts/g：
   Kx=(raw(+X)-raw(-X))/2，Ky/Kz 同理。零值可先观察未补偿基线，填入实测值后
   才会产生实际重力补偿量。补偿公式为 K·(g-g_tare)。 */
#define APP_FORCE_GRAVITY_KX_COUNTS  0.0f
#define APP_FORCE_GRAVITY_KY_COUNTS  0.0f
#define APP_FORCE_GRAVITY_KZ_COUNTS  0.0f

/* 正常应用待机或故障锁定时输出六姿态标定数据；USART1 115200。 */
#define APP_FORCE_CAL_PRINT_ENABLE    0
#define APP_FORCE_CAL_PRINT_PERIOD_MS 1000u

#if APP_FORCE_CAL_PRINT_ENABLE && !APP_IMU_ENABLE
#error "Force calibration print requires IMU"
#endif

#if APP_FORCE_CAL_PRINT_ENABLE && APP_FORCE_CAL_PRINT_PERIOD_MS < 1000u
#error "Force calibration print period must be at least 1000 ms"
#endif

#endif /* APP_CONFIG_H */
