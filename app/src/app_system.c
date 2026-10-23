/**
 * @file    app_system.c
 * @brief   从控状态机实现（移植自 ESP32 `main/system/system.c`，按双板架构重切）。
 *
 * 旧代码把"按钮 → 状态 → 电机/伺服"写成一个 354 行的大状态机；本版拆成：
 *   状态机（本文件，只认事件） + 力判据（app_force） + 报文翻译（app_can，后续）。
 */
#include <stddef.h>
#include "app_config.h"
#include "app_system.h"
#include "app_force.h"
#include "bsp_err.h"
#include "bsp_motor.h"
#include "bsp_servo.h"

typedef struct {
    volatile uint16_t head;
    volatile uint16_t tail;
    app_event_t item[APP_EVT_QUEUE_LEN];
} ev_ring_t;

static ev_ring_t s_ring;

static app_node_state_t s_state;
static app_fault_t s_fault;

static uint32_t s_next_ctrl_ms;
static uint32_t s_t_last_hb;
static uint32_t s_t_last_target;

static bool s_hb_seen;
static bool s_selftest_done;
static bool s_force_init_ok;
static bool s_reset_requested;
static bool s_estop_latched;
static bool s_pending_force_fault;
static int32_t s_force_at_trip;

static bool s_target_dirty;
static uint16_t s_speed;
static uint16_t s_pos;
static uint32_t s_servo_fail;
static bool s_servo_pending;

static bool s_motor_active;
static uint32_t s_motor_deadline;

static uint16_t clamp_u16(uint16_t v, uint16_t lo, uint16_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static bool hb_fresh(uint32_t now_ms)
{
    return s_hb_seen && ((uint32_t)(now_ms - s_t_last_hb) <= APP_HB_TIMEOUT_MS);
}

/* 未接 CAN 时心跳从未出现：视为"不因通讯判故障"，避免台架裸跑就进 FAULT */
static bool hb_acceptable(uint32_t now_ms)
{
    return !s_hb_seen || hb_fresh(now_ms);
}

static void set_state(app_node_state_t next, uint32_t now_ms)
{
    if (s_state == next) {
        return;
    }

    app_node_state_t last = s_state;
    s_servo_pending = false;

    if (last == APP_NODE_ACTIVE) {
        if (next != APP_NODE_FAULT) {
            bsp_motor_set_output(BSP_MOTOR_COAST);
            bsp_motor_sleep(0);
        }
        s_motor_active = false;
        bsp_servo_stop();
    } else if (last == APP_NODE_ARMED) {
        bsp_servo_stop();
    } else {
        /* INIT / STANDBY / FAULT：无额外退出动作 */
    }

    s_state = next;
    if (last == APP_NODE_FAULT) {
        s_reset_requested = false;
        s_estop_latched = false;
    }

    switch (next) {
    case APP_NODE_STANDBY:
        bsp_motor_sleep(0);
        bsp_motor_set_output(BSP_MOTOR_COAST);
        bsp_servo_stop();
        app_force_set_enabled(false);
        s_target_dirty = false;
        s_servo_fail = 0;
        break;

    case APP_NODE_ARMED:
        bsp_motor_sleep(0);
        bsp_motor_set_output(BSP_MOTOR_COAST);
        app_force_set_enabled(true);
        s_target_dirty = false;
        s_servo_fail = 0;
        break;

    case APP_NODE_ACTIVE:
        app_force_set_enabled(true);
        s_t_last_target = now_ms;
        break;

    case APP_NODE_FAULT:
        /* D7：故障自动刹车，nSLEEP 保持唤醒让慢衰减制动生效 */
        bsp_motor_set_output(BSP_MOTOR_BRAKE);
        bsp_motor_sleep(1);
        bsp_servo_stop();
        app_force_set_enabled(false);
        s_motor_active = false;
        s_target_dirty = false;
        break;

    case APP_NODE_INIT:
    default:
        break;
    }
}

static void enter_fault(app_fault_t fault, uint32_t now_ms)
{
    s_reset_requested = false;
    s_fault = fault;
    set_state(APP_NODE_FAULT, now_ms);
}

static void on_force_trip(int32_t relative_counts)
{
    s_force_at_trip = relative_counts;
    s_pending_force_fault = true;
}

int app_system_init(uint32_t now_ms)
{
    (void)now_ms;

    s_ring.head = 0u;
    s_ring.tail = 0u;

    s_state = APP_NODE_INIT;
    s_fault = APP_FAULT_NONE;
    s_next_ctrl_ms = 0u;
    s_t_last_hb = 0u;
    s_t_last_target = 0u;
    s_hb_seen = false;
    s_selftest_done = false;
    s_reset_requested = false;
    s_estop_latched = false;
    s_pending_force_fault = false;
    s_force_at_trip = 0;
    s_target_dirty = false;
    s_speed = 0u;
    s_pos = 0u;
    s_servo_fail = 0u;
    s_servo_pending = false;
    s_motor_active = false;
    s_motor_deadline = 0u;

    (void)bsp_motor_init();
    (void)bsp_servo_init();

    s_force_init_ok = (app_force_init() == BSP_OK);
    app_force_set_trip_hook(on_force_trip);

    return s_force_init_ok ? BSP_OK : BSP_ENODEV;
}

int app_system_post(const app_event_t *ev)
{
    if (ev == NULL) {
        return BSP_EINVAL;
    }

    uint16_t head = s_ring.head;
    uint16_t tail = s_ring.tail;

    if ((uint16_t)(head - tail) >= (uint16_t)APP_EVT_QUEUE_LEN) {
        return BSP_EBUSY;
    }

    s_ring.item[head % APP_EVT_QUEUE_LEN] = *ev;
    s_ring.head = (uint16_t)(head + 1u);
    return BSP_OK;
}

int app_system_notify_heartbeat(uint32_t now_ms)
{
    s_t_last_hb = now_ms;
    s_hb_seen = true;
    return BSP_OK;
}

static bool pop_event(app_event_t *out)
{
    uint16_t tail = s_ring.tail;

    if (tail == s_ring.head) {
        return false;
    }

    *out = s_ring.item[tail % APP_EVT_QUEUE_LEN];
    s_ring.tail = (uint16_t)(tail + 1u);
    return true;
}

static void handle_event(const app_event_t *ev, uint32_t now_ms)
{
    switch (ev->type) {
    case APP_EV_CMD_ARM:
        if (s_state == APP_NODE_STANDBY) {
            set_state(APP_NODE_ARMED, now_ms);
        }
        break;

    case APP_EV_CMD_DISARM:
        if (s_state == APP_NODE_ARMED || s_state == APP_NODE_ACTIVE) {
            s_fault = APP_FAULT_NONE;
            set_state(APP_NODE_STANDBY, now_ms);
        }
        break;

    case APP_EV_CMD_TARGET:
        if (s_state == APP_NODE_ARMED || s_state == APP_NODE_ACTIVE) {
            s_speed = clamp_u16(ev->data.target.speed, 0u, BSP_SERVO_SPEED_MAX);
            s_pos = clamp_u16(ev->data.target.pos, 0u, BSP_SERVO_POS_MAX);
            s_target_dirty = true;
            s_t_last_target = now_ms;
            if (s_state == APP_NODE_ARMED) {
                set_state(APP_NODE_ACTIVE, now_ms);
            }
        }
        break;

    case APP_EV_CMD_MOTOR:
        if (s_state == APP_NODE_ACTIVE) {
            uint32_t hold = (ev->data.motor.hold_ms != 0u) ? ev->data.motor.hold_ms
                                                           : APP_MOTOR_DEFAULT_HOLD_MS;
            bsp_motor_sleep(1);
            bsp_motor_set_output(ev->data.motor.out);
            s_motor_active = (ev->data.motor.out != BSP_MOTOR_COAST);
            s_motor_deadline = now_ms + hold;
        }
        break;

    case APP_EV_CMD_ESTOP:
        s_estop_latched = true;
        s_reset_requested = false;
        if (s_state != APP_NODE_FAULT || s_fault == APP_FAULT_COMM) {
            enter_fault(APP_FAULT_ESTOP, now_ms);
        }
        break;

    case APP_EV_CMD_STOP:
        if (s_state == APP_NODE_ACTIVE) {
            s_target_dirty = false;
            s_servo_pending = false;
            set_state(APP_NODE_ARMED, now_ms);
        } else if (s_state == APP_NODE_ARMED) {
            s_target_dirty = false;
            s_servo_pending = false;
            (void)bsp_servo_stop();
        }
        break;

    case APP_EV_HEARTBEAT:
        (void)app_system_notify_heartbeat(now_ms);
        break;

    case APP_EV_RESET:
        if (s_state == APP_NODE_FAULT) {
            s_reset_requested = true;
        }
        break;

    default:
        break;
    }
}

static void do_selftest(uint32_t now_ms)
{
    if (!s_selftest_done) {
        int rc;

        if (!s_servo_pending) {
            rc = bsp_servo_ping();
            if (rc == BSP_EBUSY) {
                return;
            }
            if (rc != BSP_OK) {
                enter_fault(APP_FAULT_SERVO, now_ms);
                return;
            }
            s_servo_pending = true;
            return;
        }

        rc = bsp_servo_result(NULL);
        if (rc == BSP_EBUSY) {
            return;
        }
        s_servo_pending = false;
        s_selftest_done = true;
        if (rc != BSP_OK) {
            enter_fault(APP_FAULT_SERVO, now_ms);
            return;
        }
        if (!s_force_init_ok) {
            enter_fault(APP_FAULT_SELFTEST, now_ms);
            return;
        }
    }

    if (s_state == APP_NODE_INIT && app_force_is_ready()) {
        set_state(APP_NODE_STANDBY, now_ms);
    }
}

static void service_active(uint32_t now_ms)
{
    if (s_servo_pending) {
        int rc = bsp_servo_result(NULL);

        if (rc == BSP_OK) {
            s_servo_pending = false;
            s_servo_fail = 0u;
            s_t_last_target = now_ms;
        } else if (rc != BSP_EBUSY) {
            s_servo_pending = false;
            s_target_dirty = true;
            if (++s_servo_fail >= APP_SERVO_MAX_FAIL) {
                enter_fault(APP_FAULT_SERVO, now_ms);
                return;
            }
        }
    }

    if (s_target_dirty && !s_servo_pending) {
        int rc = bsp_servo_extend(s_speed, s_pos, APP_SERVO_TIMEOUT_MS);

        if (rc == BSP_OK) {
            s_target_dirty = false;
            s_servo_pending = true;
        } else if (rc != BSP_EBUSY && ++s_servo_fail >= APP_SERVO_MAX_FAIL) {
            enter_fault(APP_FAULT_SERVO, now_ms);
            return;
        }
    }

    if (s_motor_active && ((int32_t)(now_ms - s_motor_deadline) >= 0)) {
        bsp_motor_set_output(BSP_MOTOR_COAST);
        s_motor_active = false;
    }

    if (!hb_acceptable(now_ms)) {
        enter_fault(APP_FAULT_COMM, now_ms);
        return;
    }

    /* D9：200 ms 没有新目标 → 回 ARMED 保持位置，不丢使能 */
    if ((int32_t)(now_ms - s_t_last_target) > (int32_t)APP_ACTIVE_HOLD_MS) {
        set_state(APP_NODE_ARMED, now_ms);
    }
}

static void service_fault(uint32_t now_ms)
{
    if (s_estop_latched &&
        (!s_reset_requested || !app_force_is_ready() ||
         !app_force_is_recovered() || !hb_fresh(now_ms))) {
        return;
    }

    switch (s_fault) {
    case APP_FAULT_ESTOP:
        app_force_clear_trip();
        s_fault = APP_FAULT_NONE;
        set_state(s_selftest_done ? APP_NODE_STANDBY : APP_NODE_INIT, now_ms);
        break;

    case APP_FAULT_COMM:
        if (hb_fresh(now_ms)) {
            s_fault = APP_FAULT_NONE;
            set_state(APP_NODE_STANDBY, now_ms);
        }
        break;

    case APP_FAULT_FORCE:
        /* D10：主控确认 + 力值回落 + 通讯可接受，三个条件都满足才复位 */
        if (s_reset_requested && app_force_is_recovered() && hb_acceptable(now_ms)) {
            s_reset_requested = false;
            app_force_clear_trip();
            s_fault = APP_FAULT_NONE;
            set_state(APP_NODE_STANDBY, now_ms);
        }
        break;

    case APP_FAULT_SERVO:
    case APP_FAULT_SELFTEST:
        if (s_reset_requested) {
            s_reset_requested = false;
            s_fault = APP_FAULT_NONE;
            set_state(APP_NODE_STANDBY, now_ms);
        }
        break;

    default:
        break;
    }
}

void app_system_step(uint32_t now_ms)
{
    if ((int32_t)(now_ms - s_next_ctrl_ms) < 0) {
        return;
    }
    s_next_ctrl_ms += APP_CTRL_PERIOD_MS;
    bsp_servo_step();

    app_event_t ev;
    while (pop_event(&ev)) {
        handle_event(&ev, now_ms);
    }

    if (s_pending_force_fault) {
        s_pending_force_fault = false;
        if (s_state != APP_NODE_FAULT) {
            enter_fault(APP_FAULT_FORCE, now_ms);
        }
    }

    switch (s_state) {
    case APP_NODE_INIT:
        do_selftest(now_ms);
        break;

    case APP_NODE_STANDBY:
        break;

    case APP_NODE_ARMED:
        if (!hb_acceptable(now_ms)) {
            set_state(APP_NODE_STANDBY, now_ms);
        }
        break;

    case APP_NODE_ACTIVE:
        service_active(now_ms);
        break;

    case APP_NODE_FAULT:
        service_fault(now_ms);
        break;

    default:
        break;
    }
}

app_node_state_t app_system_get_state(void)
{
    return s_state;
}

app_fault_t app_system_get_fault(void)
{
    return s_fault;
}

void app_system_get_status(app_status_t *out, uint32_t now_ms)
{
    if (out == NULL) {
        return;
    }
    out->state = s_state;
    out->fault = s_fault;
    out->target_speed = s_speed;
    out->target_pos = s_pos;
    out->force_relative = app_force_get_relative();
    out->force_ready = app_force_is_ready() ? 1u : 0u;
    out->heartbeat_ok = hb_acceptable(now_ms) ? 1u : 0u;
}

int32_t app_system_get_trip_force(void)
{
    return s_force_at_trip;
}
