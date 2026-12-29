/**
 * @file    app_system.c
 * @brief   从控状态机实现（移植自 ESP32 `main/system/system.c`，按双板架构重切）。
 *
 * 旧代码把"按钮 → 状态 → 电机/伺服"写成一个 354 行的大状态机；本版拆成：
 *   状态机（本文件，只认事件） + 力判据（app_force） + 报文翻译（app_can，后续）。
 */
#include <stddef.h>
#include <stdio.h>
#include "app_config.h"
#include "app_system.h"
#include "app_force.h"
#include "app_imu.h"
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
static uint32_t s_init_ms;
static uint32_t s_next_servo_probe_ms;
static uint32_t s_servo_probe_fail;
static uint32_t s_t_last_hb;
static uint32_t s_t_last_target;

static bool s_hb_seen;
static bool s_selftest_done;
static bool s_reset_requested;
static bool s_estop_latched;
static bool s_pending_force_fault;
static int32_t s_force_at_trip;
typedef enum {
    FORCE_RETRACT_IDLE = 0,
    FORCE_RETRACT_SEND,
    FORCE_RETRACT_WAIT_MOVE,
    FORCE_RETRACT_POLL,
    FORCE_RETRACT_WAIT_POLL,
    FORCE_RETRACT_DONE,
    FORCE_RETRACT_CANCELLED
} force_retract_phase_t;

static force_retract_phase_t s_force_retract_phase;
static uint32_t s_force_retract_started_ms;
static uint32_t s_force_retract_next_poll_ms;

static bool s_target_dirty;
static uint16_t s_speed;
static uint16_t s_pos;
static uint32_t s_servo_fail;
static bool s_servo_pending;
static bool s_servo_forward;
static bool s_poll_pending;
static uint32_t s_next_poll_ms;
static bool s_feedback_seen;
static int16_t s_actual_pos;
static uint32_t s_feedback_ms;
static int16_t s_speed_reference_pos;
static uint32_t s_speed_reference_ms;
static uint16_t s_actual_speed;
static bool s_actual_speed_valid;
static bool s_actual_forward;
static uint32_t s_actual_speed_ms;

typedef enum {
    MOTOR_SLEEP = 0,
    MOTOR_WAKING,
    MOTOR_REVERSE,
    MOTOR_HOLD,
    MOTOR_RETURN,
    MOTOR_RETURN_BRAKE
} motor_phase_t;

static motor_phase_t s_motor_phase;
static bool s_motor_key;
static uint32_t s_motor_started;
static uint32_t s_motor_deadline;
static uint32_t s_motor_return_ms;

static void motor_enter_sleep(void)
{
    bsp_motor_sleep(0);
    bsp_motor_set_output(BSP_MOTOR_COAST);
    s_motor_phase = MOTOR_SLEEP;
}

static void service_motor(uint32_t now_ms)
{
    if (s_state != APP_NODE_ARMED && s_state != APP_NODE_ACTIVE) {
        return;
    }

    switch (s_motor_phase) {
    case MOTOR_SLEEP:
        if (s_motor_key) {
            bsp_motor_set_output(BSP_MOTOR_COAST);
            bsp_motor_sleep(1);
            s_motor_deadline = now_ms + APP_MOTOR_WAKE_MS;
            s_motor_phase = MOTOR_WAKING;
        }
        break;

    case MOTOR_WAKING:
        if (!s_motor_key) {
            motor_enter_sleep();
        } else if ((int32_t)(now_ms - s_motor_deadline) >= 0) {
            bsp_motor_set_output(BSP_MOTOR_REVERSE);
            s_motor_started = now_ms;
            s_motor_deadline = now_ms + APP_MOTOR_REVERSE_MS;
            s_motor_phase = MOTOR_REVERSE;
        }
        break;

    case MOTOR_REVERSE:
        if (!s_motor_key || (int32_t)(now_ms - s_motor_deadline) >= 0) {
            uint32_t elapsed = (uint32_t)(now_ms - s_motor_started);
            if (elapsed > APP_MOTOR_REVERSE_MS) {
                elapsed = APP_MOTOR_REVERSE_MS;
            }
            s_motor_return_ms = (elapsed * APP_MOTOR_RETURN_MS +
                APP_MOTOR_REVERSE_MS - 1u) / APP_MOTOR_REVERSE_MS;
            bsp_motor_set_output(BSP_MOTOR_BRAKE);
            s_motor_phase = MOTOR_HOLD;
        }
        break;

    case MOTOR_HOLD:
        if (!s_motor_key) {
            if (s_motor_return_ms == 0u) {
                motor_enter_sleep();
            } else {
                bsp_motor_set_output(BSP_MOTOR_FORWARD);
                s_motor_deadline = now_ms + s_motor_return_ms;
                s_motor_phase = MOTOR_RETURN;
            }
        }
        break;

    case MOTOR_RETURN:
        if ((int32_t)(now_ms - s_motor_deadline) >= 0) {
            bsp_motor_set_output(BSP_MOTOR_BRAKE);
            s_motor_deadline = now_ms + APP_MOTOR_RETURN_BRAKE_MS;
            s_motor_phase = MOTOR_RETURN_BRAKE;
        }
        break;

    case MOTOR_RETURN_BRAKE:
        if ((int32_t)(now_ms - s_motor_deadline) >= 0) {
            motor_enter_sleep();
        }
        break;

    default:
        break;
    }
}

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

static bool forward_blocked(uint32_t now_ms)
{
    return app_force_forward_blocked(now_ms);
}

static bool sensors_valid(uint32_t now_ms)
{
    bool valid = app_force_is_valid(now_ms);
#if APP_IMU_ENABLE
    valid = valid && app_imu_ready() &&
        app_imu_motion_age_ms(now_ms) <= APP_IMU_GRAVITY_TIMEOUT_MS;
#endif
    return valid;
}

static bool force_auto_reset_ready(uint32_t now_ms)
{
    return s_state == APP_NODE_FAULT && s_fault == APP_FAULT_FORCE &&
        s_force_retract_phase == FORCE_RETRACT_DONE && !s_estop_latched &&
        sensors_valid(now_ms) && app_force_is_recovered() && !forward_blocked(now_ms) &&
        hb_fresh(now_ms) && s_feedback_seen &&
        (uint32_t)(now_ms - s_feedback_ms) <= APP_SERVO_FEEDBACK_TIMEOUT_MS && s_actual_pos <= 0;
}

static bool target_is_forward(uint32_t now_ms)
{
    /* Position increases when advancing. Without fresh feedback, only the
       lower endpoint is known not to advance. */
    if (!s_feedback_seen ||
        (uint32_t)(now_ms - s_feedback_ms) > APP_SERVO_FEEDBACK_TIMEOUT_MS) {
        return s_pos != 0u;
    }
    return (int32_t)s_pos > (int32_t)s_actual_pos;
}

static void set_state(app_node_state_t next, uint32_t now_ms)
{
    if (s_state == next) {
        return;
    }

    app_node_state_t last = s_state;
    if (s_poll_pending) {
        s_poll_pending = false;
        (void)bsp_servo_stop();
    }
    s_servo_pending = false;
    s_servo_forward = false;

    if (last == APP_NODE_ACTIVE) {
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
        motor_enter_sleep();
        s_motor_key = false;
        bsp_servo_stop();
        app_force_set_enabled(false);
        s_target_dirty = false;
        s_servo_fail = 0;
        break;

    case APP_NODE_ARMED:
        if (last != APP_NODE_ACTIVE) {
            motor_enter_sleep();
            s_motor_key = false;
        }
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
        s_motor_phase = MOTOR_SLEEP;
        s_motor_key = false;
        s_target_dirty = false;
        break;

    case APP_NODE_INIT:
        s_init_ms = now_ms;
        s_next_servo_probe_ms = now_ms + APP_SERVO_STARTUP_MS;
        s_servo_probe_fail = 0u;
        break;

    default:
        break;
    }
}

static void enter_fault(app_fault_t fault, uint32_t now_ms)
{
    s_reset_requested = false;
    s_fault = fault;
    if (fault == APP_FAULT_FORCE) {
        s_force_retract_phase = FORCE_RETRACT_SEND;
        s_force_retract_started_ms = now_ms;
        s_force_retract_next_poll_ms = now_ms;
    }
    set_state(APP_NODE_FAULT, now_ms);
    if (fault == APP_FAULT_SELFTEST) {
        printf("SELFTEST4 adc=%u rc=%d imu=%u rc=%d age=%lu force=%u\r\n",
            (unsigned int)app_force_adc_ready(), app_force_last_error(),
            (unsigned int)app_imu_ready(), app_imu_last_error(),
            (unsigned long)app_imu_motion_age_ms(now_ms),
            (unsigned int)app_force_is_valid(now_ms));
    }
}

static void on_force_trip(int32_t relative_counts)
{
    s_force_at_trip = relative_counts;
    s_pending_force_fault = true;
}

int app_system_init(uint32_t now_ms)
{
    s_ring.head = 0u;
    s_ring.tail = 0u;

    s_state = APP_NODE_INIT;
    s_fault = APP_FAULT_NONE;
    s_next_ctrl_ms = now_ms;
    s_init_ms = now_ms;
    s_next_servo_probe_ms = now_ms + APP_SERVO_STARTUP_MS;
    s_servo_probe_fail = 0u;
    s_t_last_hb = 0u;
    s_t_last_target = 0u;
    s_hb_seen = false;
    s_selftest_done = false;
    s_reset_requested = false;
    s_estop_latched = false;
    s_pending_force_fault = false;
    s_force_at_trip = 0;
    s_force_retract_phase = FORCE_RETRACT_IDLE;
    s_force_retract_started_ms = now_ms;
    s_force_retract_next_poll_ms = now_ms;
    s_target_dirty = false;
    s_speed = 0u;
    s_pos = 0u;
    s_servo_fail = 0u;
    s_servo_pending = false;
    s_servo_forward = false;
    s_poll_pending = false;
    s_next_poll_ms = now_ms;
    s_feedback_seen = false;
    s_actual_pos = 0;
    s_feedback_ms = 0u;
    s_speed_reference_pos = 0;
    s_speed_reference_ms = 0u;
    s_actual_speed = 0u;
    s_actual_speed_valid = false;
    s_actual_forward = false;
    s_actual_speed_ms = 0u;
    s_motor_phase = MOTOR_SLEEP;
    s_motor_key = false;
    s_motor_started = 0u;
    s_motor_return_ms = 0u;
    s_motor_deadline = 0u;

    (void)bsp_motor_init();
    (void)bsp_servo_init();

    int force_result = app_force_init();
    app_force_set_trip_hook(on_force_trip);

    return force_result;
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
        if (s_state != APP_NODE_FAULT && ev->data.target.speed > 0u &&
            ev->data.target.speed <= BSP_SERVO_SPEED_MAX) {
            s_speed = ev->data.target.speed;
        }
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
        if (s_state == APP_NODE_ARMED || s_state == APP_NODE_ACTIVE) {
            s_motor_key = ev->data.motor.pressed != 0u;
        }
        break;

    case APP_EV_CMD_ESTOP:
        s_estop_latched = true;
        s_reset_requested = false;
        (void)bsp_servo_stop();
        if (s_state == APP_NODE_FAULT && s_fault == APP_FAULT_FORCE) {
            s_force_retract_phase = FORCE_RETRACT_CANCELLED;
        }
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
            s_servo_forward = false;
            s_poll_pending = false;
            (void)bsp_servo_stop();
        }
        break;

    case APP_EV_HEARTBEAT:
        (void)app_system_notify_heartbeat(now_ms);
        break;

    case APP_EV_FORCE_AUTO_RESET:
        /* Automatic requests are consumed now or discarded, never latched. */
        if (force_auto_reset_ready(now_ms)) {
            app_force_clear_trip();
            s_fault = APP_FAULT_NONE;
            set_state(APP_NODE_STANDBY, now_ms);
        }
        break;

    case APP_EV_RESET:
        if (s_state == APP_NODE_FAULT &&
            (s_fault != APP_FAULT_FORCE ||
             s_force_retract_phase == FORCE_RETRACT_DONE ||
             s_force_retract_phase == FORCE_RETRACT_CANCELLED)) {
            s_reset_requested = true;
        }
        break;

    default:
        break;
    }
}

static void update_servo_feedback(const bsp_servo_status_t *status)
{
    uint32_t elapsed = (uint32_t)(status->timestamp_ms - s_speed_reference_ms);

    if (!s_feedback_seen ||
        (uint32_t)(status->timestamp_ms - s_feedback_ms) > APP_SERVO_FEEDBACK_TIMEOUT_MS ||
        elapsed > APP_SERVO_FEEDBACK_TIMEOUT_MS) {
        s_speed_reference_pos = status->actual_pos;
        s_speed_reference_ms = status->timestamp_ms;
        s_actual_speed_valid = false;
    } else if (elapsed >= APP_SERVO_SPEED_WINDOW_MS) {
        int32_t delta = (int32_t)status->actual_pos - s_speed_reference_pos;
        uint32_t speed;
        s_actual_forward = delta > 0;
        if (delta < 0) {
            delta = -delta;
        }
        speed = ((uint32_t)delta * 1000u + elapsed / 2u) / elapsed;
        s_actual_speed = speed > 65535u ? 65535u : (uint16_t)speed;
        s_actual_speed_valid = true;
        s_actual_speed_ms = status->timestamp_ms;
        s_speed_reference_pos = status->actual_pos;
        s_speed_reference_ms = status->timestamp_ms;
    }
    s_actual_pos = status->actual_pos;
    s_feedback_ms = status->timestamp_ms;
    s_feedback_seen = true;
}

static void service_servo_poll(uint32_t now_ms)
{
    bsp_servo_status_t status;
    int rc;

    if (s_poll_pending) {
        rc = bsp_servo_result(&status);
        if (rc == BSP_EBUSY) {
            return;
        }
        s_poll_pending = false;
        if (rc == BSP_OK) {
            update_servo_feedback(&status);
        }
    }
    if ((int32_t)(now_ms - s_next_poll_ms) >= 0) {
        rc = bsp_servo_read_status(APP_SERVO_POLL_MS);
        if (rc != BSP_EBUSY) {
            s_next_poll_ms = now_ms + APP_SERVO_POLL_MS;
        }
        s_poll_pending = rc == BSP_OK;
    }
}

static void retry_servo_probe(uint32_t now_ms)
{
    s_servo_probe_fail++;
    if (s_servo_probe_fail >= APP_SERVO_PROBE_ATTEMPTS) {
        enter_fault(APP_FAULT_SERVO, now_ms);
    } else {
        s_next_servo_probe_ms = now_ms + APP_SERVO_PROBE_RETRY_MS;
    }
}

static void do_selftest(uint32_t now_ms)
{
    bool local_sensors_ready = app_force_adc_ready();
#if APP_IMU_ENABLE
    local_sensors_ready = local_sensors_ready && app_imu_ready() &&
        app_imu_motion_age_ms(now_ms) <= APP_IMU_GRAVITY_TIMEOUT_MS;
#endif
    if (!local_sensors_ready) {
        if ((uint32_t)(now_ms - s_init_ms) > APP_SENSOR_STARTUP_TIMEOUT_MS) {
            enter_fault(APP_FAULT_SELFTEST, now_ms);
        }
        return;
    }
    if (!s_selftest_done) {
        int rc;

        if (!s_servo_pending) {
            if ((int32_t)(now_ms - s_next_servo_probe_ms) < 0) {
                return;
            }
            rc = bsp_servo_read_status(APP_SERVO_TIMEOUT_MS);
            if (rc == BSP_EBUSY) {
                return;
            }
            if (rc != BSP_OK) {
                retry_servo_probe(now_ms);
                return;
            }
            s_servo_pending = true;
            return;
        }

        bsp_servo_status_t status;
        rc = bsp_servo_result(&status);
        if (rc == BSP_EBUSY) {
            return;
        }
        s_servo_pending = false;
        if (rc != BSP_OK) {
            retry_servo_probe(now_ms);
            return;
        }
        update_servo_feedback(&status);
        s_selftest_done = true;
    }

    if (s_state == APP_NODE_INIT && sensors_valid(now_ms)) {
        set_state(APP_NODE_STANDBY, now_ms);
    }
}

static void service_active(uint32_t now_ms)
{
    bool blocked = forward_blocked(now_ms);

    if (!hb_acceptable(now_ms)) {
        enter_fault(APP_FAULT_COMM, now_ms);
        return;
    }
    if ((uint32_t)(now_ms - s_t_last_target) > APP_ACTIVE_HOLD_MS) {
        set_state(APP_NODE_ARMED, now_ms);
        return;
    }

    /* A received reverse target must not hide an older in-flight advance. */
    if (blocked && s_servo_forward) {
        (void)bsp_servo_stop();
        s_servo_pending = false;
        s_servo_forward = false;
    }

    if (s_servo_pending) {
        bsp_servo_status_t status;
        int rc = bsp_servo_result(&status);

        if (rc == BSP_OK) {
            update_servo_feedback(&status);
            s_servo_pending = false;
            s_servo_fail = 0u;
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
        bool forward = target_is_forward(now_ms);
        int rc;

        if (blocked && forward) {
            /* Consume this target, keeping ACTIVE for COMMAND confirmation.
               A later fresh TARGET is required before motion can resume. */
            s_target_dirty = false;
        } else {
            rc = bsp_servo_extend(s_speed, s_pos, APP_SERVO_TIMEOUT_MS);

            if (rc == BSP_OK) {
                s_target_dirty = false;
                s_servo_pending = true;
                s_servo_forward = forward;
            } else if (rc != BSP_EBUSY && ++s_servo_fail >= APP_SERVO_MAX_FAIL) {
                enter_fault(APP_FAULT_SERVO, now_ms);
                return;
            }
        }
    }
}

static void service_force_retract(uint32_t now_ms)
{
    bsp_servo_status_t status;
    int rc;

    if ((uint32_t)(now_ms - s_force_retract_started_ms) >=
        APP_FORCE_RETRACT_TIMEOUT_MS) {
        (void)bsp_servo_stop();
        s_force_retract_phase = FORCE_RETRACT_IDLE;
        enter_fault(APP_FAULT_SERVO, now_ms);
        return;
    }

    if (s_force_retract_phase == FORCE_RETRACT_WAIT_MOVE ||
        s_force_retract_phase == FORCE_RETRACT_WAIT_POLL) {
        rc = bsp_servo_result(&status);
        if (rc == BSP_EBUSY) {
            return;
        }
        if (rc == BSP_OK) {
            update_servo_feedback(&status);
            if (status.actual_pos <= 0) {
                s_force_retract_phase = FORCE_RETRACT_DONE;
                return;
            }
            s_force_retract_phase = FORCE_RETRACT_POLL;
        } else {
            s_force_retract_phase = FORCE_RETRACT_SEND;
        }
        s_force_retract_next_poll_ms = now_ms + APP_SERVO_POLL_MS;
    }

    if ((int32_t)(now_ms - s_force_retract_next_poll_ms) < 0) {
        return;
    }
    if (s_force_retract_phase == FORCE_RETRACT_SEND) {
        rc = bsp_servo_extend(APP_FORCE_RETRACT_SPEED, 0u, APP_SERVO_TIMEOUT_MS);
        if (rc == BSP_OK) {
            s_force_retract_phase = FORCE_RETRACT_WAIT_MOVE;
        }
    } else {
        rc = bsp_servo_read_status(APP_SERVO_POLL_MS);
        if (rc == BSP_OK) {
            s_force_retract_phase = FORCE_RETRACT_WAIT_POLL;
        }
    }
    if (rc != BSP_OK && rc != BSP_EBUSY) {
        s_force_retract_next_poll_ms = now_ms + APP_SERVO_POLL_MS;
    }
}

static void service_fault(uint32_t now_ms)
{
    if (s_estop_latched &&
        (!s_reset_requested || !sensors_valid(now_ms) ||
         !app_force_is_recovered() || !hb_fresh(now_ms))) {
        return;
    }

    if (s_fault == APP_FAULT_FORCE &&
        s_force_retract_phase != FORCE_RETRACT_DONE &&
        s_force_retract_phase != FORCE_RETRACT_CANCELLED) {
        service_force_retract(now_ms);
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
        if (!s_estop_latched && s_force_retract_phase == FORCE_RETRACT_DONE) {
            service_servo_poll(now_ms);
        }
        /* D10：主控确认 + 力值回落 + 通讯可接受，三个条件都满足才复位 */
        if (s_reset_requested && sensors_valid(now_ms) &&
            app_force_is_recovered() && hb_acceptable(now_ms)) {
            s_reset_requested = false;
            app_force_clear_trip();
            s_fault = APP_FAULT_NONE;
            set_state(APP_NODE_STANDBY, now_ms);
        }
        break;

    case APP_FAULT_SERVO:
    case APP_FAULT_SELFTEST:
        if (s_reset_requested && sensors_valid(now_ms)) {
            s_reset_requested = false;
            app_force_clear_trip();
            s_fault = APP_FAULT_NONE;
            set_state(s_selftest_done ? APP_NODE_STANDBY : APP_NODE_INIT, now_ms);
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
    if ((int32_t)(now_ms - s_next_ctrl_ms) >= (int32_t)APP_CTRL_PERIOD_MS) {
        s_next_ctrl_ms = now_ms + APP_CTRL_PERIOD_MS;
    }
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

#if APP_IMU_ENABLE
    if ((s_state == APP_NODE_ARMED || s_state == APP_NODE_ACTIVE) &&
        (!app_imu_ready() ||
         app_imu_motion_age_ms(now_ms) > APP_IMU_GRAVITY_TIMEOUT_MS ||
         !app_force_is_valid(now_ms))) {
        enter_fault(APP_FAULT_SELFTEST, now_ms);
    }
#endif

    switch (s_state) {
    case APP_NODE_INIT:
        do_selftest(now_ms);
        break;

    case APP_NODE_STANDBY:
        service_servo_poll(now_ms);
        break;

    case APP_NODE_ARMED:
        if (!hb_acceptable(now_ms)) {
            if (s_motor_phase != MOTOR_SLEEP) {
                enter_fault(APP_FAULT_COMM, now_ms);
            } else {
                set_state(APP_NODE_STANDBY, now_ms);
            }
            break;
        }
        service_servo_poll(now_ms);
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
    service_motor(now_ms);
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
    out->actual_pos = s_actual_pos;
    out->actual_speed = s_actual_speed;
    out->position_valid = s_feedback_seen &&
        (uint32_t)(now_ms - s_feedback_ms) <= APP_SERVO_FEEDBACK_TIMEOUT_MS;
    out->actual_speed_valid = out->position_valid && s_actual_speed_valid &&
        (uint32_t)(now_ms - s_actual_speed_ms) <= APP_SERVO_FEEDBACK_TIMEOUT_MS;
    out->servo_forward = out->actual_speed_valid && s_actual_forward;
    out->motor_phase = s_state == APP_NODE_FAULT ? 6u : (uint8_t)s_motor_phase;
    out->force_relative = app_force_get_relative();
    out->force_ready = app_force_is_ready() ? 1u : 0u;
    out->force_valid = app_force_is_valid(now_ms) ? 1u : 0u;
    out->forward_blocked = forward_blocked(now_ms) ? 1u : 0u;
    out->heartbeat_ok = hb_acceptable(now_ms) ? 1u : 0u;
    out->force_reset_ready = force_auto_reset_ready(now_ms);
}

int32_t app_system_get_trip_force(void)
{
    return s_force_at_trip;
}
