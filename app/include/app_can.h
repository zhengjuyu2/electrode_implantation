/**
 * @file    app_can.h
 * @brief   从控节点的 CAN 协议层：把总线报文翻成 app_event_t，把状态翻成报文。
 *
 * 报文定义见 `知识库/CAN报文协议.md` 与 `知识库/can/electrode_can.dbc`。
 * 本模块不认识状态机语义，也不碰寄存器；`bsp_can` 负责收发。
 */
#ifndef APP_CAN_H
#define APP_CAN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化 FDCAN（500 kbit/s、全接收过滤器）。返回 BSP 错误码。 */
int app_can_init(uint32_t now_ms);

/** 周期调用（10 ms 一拍）：收帧 → 投事件，并发 STATUS/HEARTBEAT（100 Hz）。 */
void app_can_step(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* APP_CAN_H */
