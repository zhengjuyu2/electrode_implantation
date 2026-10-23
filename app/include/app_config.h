/**
 * @file    app_config.h
 * @brief   app 层可调参数集中处。数值来源都写在注释里，改这里不改逻辑。
 *
 * 与 ESP32 旧固件的对应关系见 `README.md`，量纲与判据一条都没改。
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ---------------- 调度 ---------------- */
#define APP_CTRL_PERIOD_MS            10u    /* 主循环一拍；旧 ESP32 是 vTaskDelay(10) 的 10 ms */
#define APP_FORCE_PERIOD_MS           10u    /* 力采样周期；旧 force_task 的 1 tick */

/* ---------------- 力判据（旧 force.c 原值） ---------------- */
#define APP_FORCE_WARMUP_DISCARD      50u     /* FORCE_WARMUP_DISCARD_COUNT */
#define APP_FORCE_TARE_SAMPLES        500u    /* FORCE_TARE_MEDIAN_SAMPLES */
#define APP_FORCE_COUNTS_PER_GRAM     1546.08f
#define APP_FORCE_THRESHOLD_G         50.0f
#define APP_FORCE_CONSECUTIVE         3u      /* FORCE_EMERGENCY_CONSECUTIVE_SAMPLES */
#define APP_FORCE_READ_TIMEOUT_MS     20u     /* 600 SPS 时一次转换 1.67 ms，20 ms 足够 */
#define APP_FORCE_MAX_READ_ERRORS     5u      /* 连续读失败次数上限，超过则上报故障 */

/* 50 g × 1546.08 counts/g = 77304 counts（编译期算好，避免运行期浮点比较） */
#define APP_FORCE_THRESHOLD_COUNTS \
    ((int32_t)(APP_FORCE_THRESHOLD_G * APP_FORCE_COUNTS_PER_GRAM + 0.5f))

/* ---------------- 运动 ---------------- */
#define APP_SERVO_TIMEOUT_MS          200u    /* 旧 servo_extend(..., 100) 放宽到 200，921600 下足够 */
#define APP_SERVO_MAX_FAIL           3u       /* 连发 3 帧无应答判伺服故障 */
#define APP_ACTIVE_HOLD_MS           200u     /* ACTIVE 超过 200 ms 没有新目标 → 回 ARMED 保持位置 */
#define APP_MOTOR_DEFAULT_HOLD_MS     2000u    /* 电机命令没带 hold_ms 时的默认量 */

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

/* 电机点动时序（原 ESP32 SYSTEM_MOTOR_ACTION_MS = 40） */
#define APP_MOTOR_JOG_HOLD_MS         40u

/* ---------------- IMU / 重力补偿（知识库 力传重力补偿.md） ---------------- */
/* 0 = 空实现（当前）：不采样、不参与力判据，力判据仍是单点去皮。
   1 = 启用：采 LSM6DSO/LIS2MDL，算重力方向，供 app_force 做重力补偿。 */
#define APP_IMU_ENABLE                0
#define APP_IMU_PRINT_TEST_ENABLE     1
#define APP_IMU_PRINT_PERIOD_MS       200u
#define APP_IMU_PERIOD_MS             10u      /* 与主循环同拍；启用后先跑 100 Hz */
#define APP_IMU_FILTER_ALPHA          0.98f    /* 互补滤波系数 @100 Hz，时间常数约 0.5 s */

#endif /* APP_CONFIG_H */
