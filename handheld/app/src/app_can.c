/**
 * @file    app_can.c
 * @brief   从控节点的 CAN 协议层。
 *
 * 报文定义见 `知识库/CAN报文协议.md` 与 `知识库/can/electrode_can.dbc`：
 *   COB-ID = 功能码 << 7 | 节点号
 *     0x080+n EMCY      从控 -> 主控，事件触发 + FAULT 期间每 100 ms 重发
 *     0x180+n STATUS    从控 -> 主控，100 Hz
 *     0x200+n COMMAND   主控 -> 从控，100 Hz（n = 0 为广播；cmd=5 为普通 STOP）
 *     0x700+n HEARTBEAT 从控 -> 主控，100 Hz
 *   全部小端；力用 mN（i16），位置/速度用伺服原始码（i16）。
 *
 * 三条实现约定：
 *   1. `motor_key` 是**电平**，从控状态机执行定时反转、刹车保持、正转回位和休眠。
 *      用事件位会在丢帧时静默失效，电平才抗丢帧。
 *   2. `seq` 相同视为重复帧直接丢弃，并回传 `last_seq` 做应用层确认。
 *   3. 判活只依赖报文到达：收到合法 COMMAND 即 `app_system_notify_heartbeat()`，
 *      不因任何业务字段异常而认为通讯中断。
 */
#include "app_can.h"

#include <string.h>

#include "app_config.h"
#include "app_force.h"
#include "app_imu.h"
#include "app_system.h"
#include "bsp_can.h"
#include "bsp_board.h"
#include "bsp_err.h"

 /* ---------------- 报文常量 ---------------- */

#define CAN_ID_EMCY(n)       (0x080u + (uint32_t)(n))
#define CAN_ID_STATUS(n)     (0x180u + (uint32_t)(n))
#define CAN_ID_COMMAND(n)    (0x200u + (uint32_t)(n))
#define CAN_ID_HEARTBEAT(n)  (0x700u + (uint32_t)(n))

#define CAN_NODE_BROADCAST   0u

/* COMMAND.cmd */
#define CAN_CMD_IDLE         0u   /* 撤防 */
#define CAN_CMD_ARM          1u
#define CAN_CMD_TARGET       2u
#define CAN_CMD_ESTOP        3u
#define CAN_CMD_RESET        4u
#define CAN_CMD_STOP         5u

/* COMMAND.flags */
#define CAN_FLAG_MOTOR_KEY   0x01u

/* STATUS.flags（bit2 == 力判据生效） */
#define CAN_STATUS_FLAG_FORCE_READY  0x01u
#define CAN_STATUS_FLAG_HB_OK        0x02u
#define CAN_STATUS_FLAG_MONITOR      0x04u
#define CAN_STATUS_FLAG_FORCE_VALID  0x10u
#define CAN_STATUS_FLAG_FORWARD_BLOCKED 0x20u
#define FORCE_RESULT_HISTORY_LEN 9u

/* ---------------- 内部状态 ---------------- */

static struct {
    uint8_t  ready;
    uint8_t  have_seq;
    uint8_t  last_seq;
    uint8_t  hb_seq;
    uint8_t  emcy_seq;
    uint16_t last_pos;       /* 最近一次下发的目标位置 */
    uint16_t last_speed;
    uint32_t tx_next;
    uint32_t emcy_next;
    app_node_state_t prev_state;
} s_can;

static struct {
    uint8_t sequence;
    uint8_t part;
    uint8_t pending;
    uint8_t flags;
    uint8_t node_state;
    uint8_t have_timestamp;
    uint8_t have_result;
    uint8_t history_next;
    uint8_t history_count;
    uint32_t result_timestamp;
    struct {
        uint32_t timestamp_ms;
        uint8_t sequence;
    } history[FORCE_RESULT_HISTORY_LEN];
    uint16_t force_sequence;
    uint32_t timestamp_ms;
    uint32_t started_ms;
    int16_t accel_mg[3];
    int16_t gyro_cdps[3];
    int32_t force_raw;
} s_raw_sensor;

/* ---------------- 小工具 ---------------- */

static void put_i16(uint8_t* p, int16_t v)
{
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u & 0xFFu);
    p[1] = (uint8_t)(u >> 8);
}

static uint16_t get_u16(const uint8_t* p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t counts_to_mn(int32_t counts)
{
    float mn = (float)counts * APP_FORCE_MN_PER_COUNT;

    if (mn > 32767.0f) {
        mn = 32767.0f;
    }
    else if (mn < -32768.0f) {
        mn = -32768.0f;
    }
    return (int16_t)mn;
}

static int32_t get_i32(const uint8_t *data)
{
    uint32_t value = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
        ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    return (int32_t)value;
}

static int send_frame(uint32_t id, const uint8_t* data, uint8_t dlc)
{
    bsp_can_frame_t f;

    memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = dlc;
    f.is_ext = 0u;
    memcpy(f.data, data, dlc);

    return bsp_can_send(&f, APP_CAN_TX_TIMEOUT_MS);
}

static void put_u32(uint8_t *data, uint32_t value)
{
    for (uint8_t index = 0u; index < 4u; index++) {
        data[index] = (uint8_t)(value >> (8u * index));
    }
}

static void put_i32(uint8_t *data, int32_t value)
{
    put_u32(data, (uint32_t)value);
}

static int16_t clamp_i16(float value)
{
    if (value > 32767.0f) {
        return 32767;
    }
    if (value < -32768.0f) {
        return -32768;
    }
    return (int16_t)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}

static void service_raw_sensor(uint32_t now_ms)
{
    float accel[3];
    float gyro[3];
    uint32_t timestamp_ms;
    uint32_t force_ms;
    uint8_t force_valid;
    bsp_can_frame_t frame;

    if (s_raw_sensor.pending &&
        (uint32_t)(now_ms - s_raw_sensor.started_ms) > 40u) {
        s_raw_sensor.pending = 0u;
    }
    if (!s_raw_sensor.pending) {
        if (!app_imu_motion(accel, gyro, &timestamp_ms) ||
            app_imu_motion_age_ms(now_ms) > 30u ||
            (s_raw_sensor.have_timestamp &&
             timestamp_ms == s_raw_sensor.timestamp_ms)) {
            return;
        }
        for (uint8_t axis = 0u; axis < 3u; axis++) {
            s_raw_sensor.accel_mg[axis] = clamp_i16(accel[axis] * 101.971621f);
            s_raw_sensor.gyro_cdps[axis] = clamp_i16(gyro[axis] * 100.0f);
        }
        force_valid = app_force_raw(&s_raw_sensor.force_raw,
            &s_raw_sensor.force_sequence, &force_ms);
        if (!force_valid || (uint32_t)(now_ms - force_ms) > 30u) {
            force_valid = 0u;
        }
        s_raw_sensor.flags = (uint8_t)(0xA0u | force_valid);
        s_raw_sensor.node_state = (uint8_t)app_system_get_state();
        s_raw_sensor.timestamp_ms = timestamp_ms;
        s_raw_sensor.have_timestamp = 1u;
        s_raw_sensor.started_ms = now_ms;
        s_raw_sensor.sequence++;
        s_raw_sensor.part = 0u;
        s_raw_sensor.pending = 1u;
    }

    memset(&frame, 0, sizeof(frame));
    frame.id = APP_CAN_RAW_SENSOR_ID;
    frame.dlc = 8u;
    frame.data[0] = s_raw_sensor.sequence;
    frame.data[1] = s_raw_sensor.part;
    if (s_raw_sensor.part == 0u) {
        for (uint8_t axis = 0u; axis < 3u; axis++) {
            put_i16(&frame.data[2u + axis * 2u], s_raw_sensor.accel_mg[axis]);
        }
    } else if (s_raw_sensor.part == 1u) {
        for (uint8_t axis = 0u; axis < 3u; axis++) {
            put_i16(&frame.data[2u + axis * 2u], s_raw_sensor.gyro_cdps[axis]);
        }
    } else if (s_raw_sensor.part == 2u) {
        put_i32(&frame.data[2], s_raw_sensor.force_raw);
        put_i16(&frame.data[6], (int16_t)s_raw_sensor.force_sequence);
    } else {
        put_u32(&frame.data[2], s_raw_sensor.timestamp_ms);
        frame.data[6] = s_raw_sensor.flags;
        frame.data[7] = s_raw_sensor.node_state;
    }
    if (bsp_can_send(&frame, 0u) == BSP_OK) {
        s_raw_sensor.part++;
        if (s_raw_sensor.part == 4u) {
            s_raw_sensor.history[s_raw_sensor.history_next].timestamp_ms =
                s_raw_sensor.timestamp_ms;
            s_raw_sensor.history[s_raw_sensor.history_next].sequence =
                s_raw_sensor.sequence;
            s_raw_sensor.history_next = (uint8_t)((s_raw_sensor.history_next + 1u) %
                FORCE_RESULT_HISTORY_LEN);
            if (s_raw_sensor.history_count < FORCE_RESULT_HISTORY_LEN) {
                s_raw_sensor.history_count++;
            }
            s_raw_sensor.pending = 0u;
        }
    }
}

static void handle_force_result(const bsp_can_frame_t *frame, uint32_t now_ms)
{
    if (frame->dlc != 8u || (frame->data[1] & 0xE0u) != 0u) {
        return;
    }
    for (uint8_t index = 0u; index < s_raw_sensor.history_count; index++) {
        uint32_t timestamp = s_raw_sensor.history[index].timestamp_ms;
        if (s_raw_sensor.history[index].sequence != frame->data[0] ||
            (uint16_t)timestamp != get_u16(&frame->data[6])) {
            continue;
        }
        if ((uint32_t)(now_ms - timestamp) > APP_FORCE_RESULT_TIMEOUT_MS ||
            (s_raw_sensor.have_result &&
             (int32_t)(timestamp - s_raw_sensor.result_timestamp) <= 0)) {
            return;
        }
        s_raw_sensor.have_result = 1u;
        s_raw_sensor.result_timestamp = timestamp;
        app_force_set_remote(get_i32(&frame->data[2]), frame->data[1], timestamp);
        return;
    }
}

/* ---------------- 收：COMMAND → 事件 ---------------- */

static int post_event(const app_event_t* ev)
{
    return app_system_post(ev);
}

static int handle_motor_key(uint8_t key)
{
    app_event_t ev;

    memset(&ev, 0, sizeof(ev));
    ev.type = APP_EV_CMD_MOTOR;
    ev.data.motor.pressed = (key != 0u);
    return post_event(&ev);
}

static void handle_command(const bsp_can_frame_t* f, uint32_t now_ms)
{
    uint8_t  cmd;
    uint8_t  flags;
    uint8_t  seq;
    uint16_t pos;
    uint16_t speed;
    app_event_t ev;

    if (f->dlc < 7u) {
        return;
    }

    /* 报文能到就说明链路活着；判活不看内容是否合法 */
    (void)app_system_notify_heartbeat(now_ms);

    cmd = f->data[0];
    flags = f->data[1];
    pos = get_u16(&f->data[2]);
    speed = get_u16(&f->data[4]);
    seq = f->data[6];

    if ((s_can.have_seq != 0u) && (seq == s_can.last_seq)) {
        return;   /* 重复帧：seq 未变 */
    }
    memset(&ev, 0, sizeof(ev));

    switch (cmd) {
    case CAN_CMD_ARM:
        ev.type = APP_EV_CMD_ARM;
        break;

    case CAN_CMD_TARGET:
        if (pos > 2000u) {
            pos = 2000u;
        }
        if (speed > 500u) {
            speed = 500u;
        }
        s_can.last_pos = pos;
        s_can.last_speed = speed;
        ev.type = APP_EV_CMD_TARGET;
        ev.data.target.pos = pos;
        ev.data.target.speed = speed;
        break;

    case CAN_CMD_ESTOP:
        ev.type = APP_EV_CMD_ESTOP;
        break;

    case CAN_CMD_STOP:
        ev.type = APP_EV_CMD_STOP;
        break;

    case CAN_CMD_RESET:
        ev.type = (flags & 0x02u) != 0u ? APP_EV_FORCE_AUTO_RESET : APP_EV_RESET;
        break;

    case CAN_CMD_IDLE:
    default:
        ev.type = APP_EV_CMD_DISARM;
        if (cmd == CAN_CMD_IDLE) {
            ev.data.target.speed = speed;
        }
        break;
    }

    if (post_event(&ev) != BSP_OK) {
        return;
    }
    if (cmd == CAN_CMD_ARM || cmd == CAN_CMD_TARGET || cmd == CAN_CMD_STOP) {
        if (handle_motor_key((uint8_t)(flags & CAN_FLAG_MOTOR_KEY)) != BSP_OK) {
            return;
        }
    }
    s_can.have_seq = 1u;
    s_can.last_seq = seq;
}

/* ---------------- 发：STATUS / HEARTBEAT / EMCY ---------------- */

static void send_status(uint32_t now_ms)
{
    app_status_t st;
    uint8_t d[8];
    uint8_t flags = 0u;

    app_system_get_status(&st, now_ms);

    if (st.force_ready != 0u) {
        flags |= CAN_STATUS_FLAG_FORCE_READY;
    }
    if (st.force_valid != 0u) {
        flags |= CAN_STATUS_FLAG_FORCE_VALID;
    }
    if (st.forward_blocked != 0u) {
        flags |= CAN_STATUS_FLAG_FORWARD_BLOCKED;
    }
    if (st.heartbeat_ok != 0u) {
        flags |= CAN_STATUS_FLAG_HB_OK;
    }
    if (st.force_reset_ready != 0u) {
        flags |= 0x40u;
    }
    if ((st.state == APP_NODE_ARMED) || (st.state == APP_NODE_ACTIVE)) {
        flags |= CAN_STATUS_FLAG_MONITOR;
    }

    d[0] = (uint8_t)st.state;
    d[1] = (uint8_t)st.fault;
    put_i16(&d[2], counts_to_mn(st.force_relative));
    put_i16(&d[4], st.actual_pos);
    d[6] = s_can.last_seq;
    d[7] = flags | (st.position_valid ? 0x08u : 0u);

    (void)send_frame(CAN_ID_STATUS(APP_CAN_NODE_ID), d, 8u);
}

static void send_heartbeat(uint32_t now_ms)
{
    app_status_t status;
    uint8_t d[8];

    app_system_get_status(&status, now_ms);
    d[0] = (uint8_t)status.state;
    d[1] = (uint8_t)status.fault;
    d[2] = s_can.hb_seq;
    d[3] = (uint8_t)status.target_speed;
    d[4] = (uint8_t)(status.target_speed >> 8);
    d[5] = (uint8_t)status.actual_speed;
    d[6] = (uint8_t)(status.actual_speed >> 8);
    d[7] = (uint8_t)(0x80u | (status.motor_phase << 2) |
        (status.servo_forward ? 0x02u : 0u) |
        (status.actual_speed_valid ? 0x01u : 0u));
    s_can.hb_seq++;

    (void)send_frame(CAN_ID_HEARTBEAT(APP_CAN_NODE_ID), d, 8u);
}

static void send_emcy(uint32_t now_ms)
{
    app_status_t st;
    uint8_t d[8];

    app_system_get_status(&st, now_ms);

    d[0] = (uint8_t)st.fault;
    d[1] = (uint8_t)st.state;
    put_i16(&d[2], counts_to_mn(app_system_get_trip_force()));
    put_i16(&d[4], (int16_t)s_can.last_pos);
    d[6] = s_can.emcy_seq;
    d[7] = 0u;

    (void)send_frame(CAN_ID_EMCY(APP_CAN_NODE_ID), d, 8u);
}

/* ---------------- 对外接口 ---------------- */

int app_can_init(uint32_t now_ms)
{
    int rc;

    rc = bsp_can_init(APP_CAN_BITRATE);
    if (rc != BSP_OK) {
        return rc;
    }

    /* 先用全接收过滤器，报文的取舍在 app 层做；将来要多节点再收窄 mask */
    rc = bsp_can_set_filter(0u, 0u);
    if (rc != BSP_OK) {
        return rc;
    }

    memset(&s_can, 0, sizeof(s_can));
    memset(&s_raw_sensor, 0, sizeof(s_raw_sensor));
    s_can.ready = 1u;
    s_can.tx_next = now_ms;
    s_can.emcy_next = now_ms;
    s_can.prev_state = app_system_get_state();

    return BSP_OK;
}

void app_can_step(uint32_t now_ms)
{
    bsp_can_frame_t f;
    uint8_t i;
    app_node_state_t state;

    if (s_can.ready == 0u) {
        if (app_can_init(now_ms) != BSP_OK) {
            return;   /* 收发器/控制器还没就绪，下一拍再试 */
        }
    }

    /* ---- 收：只认发给本节点或广播的 COMMAND ---- */
    for (i = 0u; i < APP_CAN_RX_BURST; i++) {
        if (bsp_can_recv(&f, 0u) != BSP_OK) {
            break;
        }
        if (f.is_ext != 0u) {
            continue;
        }
        if (f.id == APP_CAN_FORCE_RESULT_ID) {
            handle_force_result(&f, now_ms);
            continue;
        }
        if ((f.id == CAN_ID_COMMAND(APP_CAN_NODE_ID)) ||
            (f.id == CAN_ID_COMMAND(CAN_NODE_BROADCAST))) {
            handle_command(&f, now_ms);
        }
    }

    /* ---- EMCY：进入 FAULT 立刻发，之后每 100 ms 重发 ---- */
    state = app_system_get_state();
    if (state == APP_NODE_FAULT) {
        if ((s_can.prev_state != APP_NODE_FAULT) ||
            ((int32_t)(now_ms - s_can.emcy_next) >= 0)) {
            send_emcy(now_ms);
            s_can.emcy_next = now_ms + APP_CAN_EMCY_REPEAT_MS;
            if (s_can.prev_state != APP_NODE_FAULT) {
                s_can.emcy_seq++;
            }
        }
    }
    s_can.prev_state = state;

    /* ---- 发：100 Hz 上报 ---- */
    if ((int32_t)(now_ms - s_can.tx_next) >= 0) {
        s_can.tx_next += APP_CAN_TX_PERIOD_MS;
        if ((int32_t)(now_ms - s_can.tx_next) >= (int32_t)APP_CAN_TX_PERIOD_MS) {
            s_can.tx_next = now_ms + APP_CAN_TX_PERIOD_MS;   /* 落后太多就重新对齐 */
        }
        send_status(now_ms);
        send_heartbeat(now_ms);
    }
    service_raw_sensor(now_ms);
}
