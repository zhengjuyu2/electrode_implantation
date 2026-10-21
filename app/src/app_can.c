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
 *   1. `motor_key` 是**电平**，从控做边沿检测（上升沿正转 40 ms、下降沿反转 40 ms）。
 *      用事件位会在丢帧时静默失效，电平才抗丢帧。
 *   2. `seq` 相同视为重复帧直接丢弃，并回传 `last_seq` 做应用层确认。
 *   3. 判活只依赖报文到达：收到合法 COMMAND 即 `app_system_notify_heartbeat()`，
 *      不因任何业务字段异常而认为通讯中断。
 */
#include "app_can.h"

#include <string.h>

#include "app_config.h"
#include "app_system.h"
#include "bsp_can.h"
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

/* 力：mN = counts × 0.0063430（= 9806.65 / 1546.08 / 1000） */
#define CAN_COUNTS_TO_MN    0.0063430f

/* ---------------- 内部状态 ---------------- */

static struct {
    uint8_t  ready;
    uint8_t  have_seq;
    uint8_t  last_seq;
    uint8_t  motor_key;      /* 上一帧的 motor_key 电平，用于边沿检测 */
    uint8_t  hb_seq;
    uint8_t  emcy_seq;
    uint16_t last_pos;       /* 最近一次下发的目标位置 */
    uint16_t last_speed;
    uint32_t tx_next;
    uint32_t emcy_next;
    app_node_state_t prev_state;
} s_can;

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
    float mn = (float)counts * CAN_COUNTS_TO_MN;

    if (mn > 32767.0f) {
        mn = 32767.0f;
    }
    else if (mn < -32768.0f) {
        mn = -32768.0f;
    }
    return (int16_t)mn;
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

/* ---------------- 收：COMMAND → 事件 ---------------- */

static void post_event(const app_event_t* ev)
{
    /* 队列满说明这一拍的事件比状态机能吃的还多，丢掉即可：
       100 Hz 重发下一条命令会带回同样的语义（motor_key 是电平）。 */
    (void)app_system_post(ev);
}

static void handle_motor_key(uint8_t key)
{
    app_event_t ev;

    if (key == s_can.motor_key) {
        return;
    }
    s_can.motor_key = key;

    memset(&ev, 0, sizeof(ev));
    ev.type = APP_EV_CMD_MOTOR;
    ev.data.motor.out = (key != 0u) ? BSP_MOTOR_FORWARD : BSP_MOTOR_REVERSE;
    ev.data.motor.hold_ms = APP_MOTOR_JOG_HOLD_MS;
    post_event(&ev);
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
    s_can.have_seq = 1u;
    s_can.last_seq = seq;

    memset(&ev, 0, sizeof(ev));

    switch (cmd) {
    case CAN_CMD_ARM:
        ev.type = APP_EV_CMD_ARM;
        post_event(&ev);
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
        post_event(&ev);
        break;

    case CAN_CMD_ESTOP:
        ev.type = APP_EV_CMD_ESTOP;
        post_event(&ev);
        break;

    case CAN_CMD_STOP:
        ev.type = APP_EV_CMD_STOP;
        post_event(&ev);
        break;

    case CAN_CMD_RESET:
        ev.type = APP_EV_RESET;
        post_event(&ev);
        break;

    case CAN_CMD_IDLE:
    default:
        ev.type = APP_EV_CMD_DISARM;
        post_event(&ev);
        break;
    }

    handle_motor_key((uint8_t)(flags & CAN_FLAG_MOTOR_KEY));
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
    if (st.heartbeat_ok != 0u) {
        flags |= CAN_STATUS_FLAG_HB_OK;
    }
    if ((st.state == APP_NODE_ARMED) || (st.state == APP_NODE_ACTIVE)) {
        flags |= CAN_STATUS_FLAG_MONITOR;
    }

    d[0] = (uint8_t)st.state;
    d[1] = (uint8_t)st.fault;
    put_i16(&d[2], counts_to_mn(st.force_relative));
    put_i16(&d[4], (int16_t)s_can.last_pos);
    d[6] = s_can.last_seq;
    d[7] = flags;

    (void)send_frame(CAN_ID_STATUS(APP_CAN_NODE_ID), d, 8u);
}

static void send_heartbeat(void)
{
    uint8_t d[4];

    d[0] = (uint8_t)app_system_get_state();
    d[1] = (uint8_t)app_system_get_fault();
    d[2] = s_can.hb_seq;
    d[3] = 0u;
    s_can.hb_seq++;

    (void)send_frame(CAN_ID_HEARTBEAT(APP_CAN_NODE_ID), d, 4u);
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
        send_heartbeat();
    }
}
