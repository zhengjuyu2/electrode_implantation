#include <stddef.h>
#include <string.h>

#include "app_system.h"
#include "app_config.h"
#include "bsp_oled.h"
#include "bsp_settings.h"

#define APP_CONTROL_PERIOD_MS 10u
#define APP_CAN_TX_TIMEOUT_MS  2u
#define APP_COUNT_INCREMENT_READY 0x01u
#define APP_COUNT_DECREMENT_READY 0x02u

#define REMOTE_STATE_INIT     0u
#define REMOTE_STATE_STANDBY  1u
#define REMOTE_STATE_ARMED    2u
#define REMOTE_STATE_ACTIVE   3u
#define REMOTE_STATE_FAULT    4u
#define REMOTE_FAULT_COMM     2u
#define REMOTE_FAULT_FORCE    1u

typedef struct {
    uint8_t valid;
    uint8_t sent;
    uint8_t confirmed;
    app_can_command_t command;
    uint8_t motor_key;
    uint16_t position;
    uint16_t speed;
    uint8_t sequence;
    uint32_t started_ms;
    uint32_t status_generation;
    uint32_t speed_generation;
} command_request_t;

static app_ui_state_t s_state;
static app_can_snapshot_t s_remote;
static app_control_config_t s_config;
static uint8_t s_configured;
static uint8_t s_mode;
static uint8_t s_count_ready;
static uint8_t s_motion_ready;
static bsp_pedal_sample_t s_pedals;
static uint8_t s_pedals_valid;
static uint8_t s_reset_requested;
static command_request_t s_request;
static int s_command_error;
static uint8_t s_next_sequence;
static uint32_t s_next_step_ms;
static uint32_t s_next_display_ms;
static uint8_t s_restore_speed_pending;
static int s_speed_save_error;
static uint8_t s_force_recovery_timing;
static uint8_t s_force_auto_reset_requested;
static uint32_t s_force_recovery_since_ms;

static uint8_t remote_online(uint32_t now_ms)
{
    return s_remote.heartbeat_valid != 0u &&
        (uint32_t)(now_ms - s_remote.heartbeat_ms) <= APP_CAN_HEARTBEAT_TIMEOUT_MS;
}

static uint8_t remote_status_fresh(uint32_t now_ms)
{
    return s_remote.status_valid != 0u &&
        (uint32_t)(now_ms - s_remote.status_ms) <= APP_CAN_STATUS_TIMEOUT_MS;
}

static void set_state(app_ui_state_t state)
{
    if (s_state == state) {
        return;
    }
    s_state = state;
    s_reset_requested = 0u;
    s_force_recovery_timing = 0u;
    s_force_auto_reset_requested = 0u;
    s_request.valid = 0u;
    if (state == APP_UI_FAULT || state == APP_UI_DISCONNECTED) {
        if (state == APP_UI_FAULT) {
            s_mode = APP_MODE_IDLE;
        }
        s_motion_ready = 0u;
        s_count_ready = 0u;
    }
}

static int command_failed(int result)
{
    s_command_error = result;
    s_request.valid = 0u;
    return result;
}

static uint8_t command_state_matches(void)
{
    if (s_request.command == APP_CAN_CMD_STOP &&
        s_remote.status_state == REMOTE_STATE_FAULT) {
        return 1u;
    }
    if (s_remote.status_fault != 0u || s_remote.fault != 0u ||
        s_remote.state != s_remote.status_state) {
        return 0u;
    }
    switch (s_request.command) {
    case APP_CAN_CMD_DISARM:
        return s_remote.status_state == REMOTE_STATE_STANDBY &&
            (s_request.speed == 0u || (s_remote.speed_valid &&
             s_remote.speed == s_request.speed &&
             s_remote.speed_generation != s_request.speed_generation));
    case APP_CAN_CMD_RESET:
    case APP_CAN_CMD_FORCE_AUTO_RESET:
        return s_remote.status_state == REMOTE_STATE_STANDBY;
    case APP_CAN_CMD_ARM:
    case APP_CAN_CMD_STOP:
        return s_remote.status_state == REMOTE_STATE_ARMED;
    case APP_CAN_CMD_TARGET:
        return s_remote.status_state == REMOTE_STATE_ACTIVE;
    default:
        return 0u;
    }
}

static int send_command(app_can_command_t command, uint8_t motor_key,
                        uint16_t position, uint16_t speed,
                        uint32_t timeout_ms, uint32_t now_ms)
{
    int result;
    uint8_t same_command = s_request.valid && command == s_request.command &&
        motor_key == s_request.motor_key && position == s_request.position &&
        speed == s_request.speed;

    if (same_command && s_request.sent && remote_online(now_ms) &&
        remote_status_fresh(now_ms) &&
        s_remote.status_generation != s_request.status_generation &&
        s_remote.last_command_sequence == s_request.sequence &&
        command_state_matches()) {
        s_request.confirmed = 1u;
    }
    if (!same_command ||
        (s_request.confirmed && (command == APP_CAN_CMD_TARGET ||
                                !command_state_matches()))) {
        s_next_sequence++;
        if (s_remote.status_valid &&
            s_next_sequence == s_remote.last_command_sequence) {
            s_next_sequence++;
        }
        s_request.command = command;
        s_request.motor_key = motor_key;
        s_request.position = position;
        s_request.speed = speed;
        s_request.sequence = s_next_sequence;
        s_request.started_ms = now_ms;
        s_request.sent = 0u;
        s_request.confirmed = 0u;
        s_request.valid = 1u;
    }
    if (!s_request.confirmed &&
        (uint32_t)(now_ms - s_request.started_ms) >= timeout_ms) {
        return command_failed(BSP_ETIMEOUT);
    }
    result = app_can_send_command(s_request.command, s_request.motor_key,
        s_request.position, s_request.speed, s_request.sequence,
        APP_CAN_TX_TIMEOUT_MS);
    if (result == BSP_OK && !s_request.sent) {
        s_request.sent = 1u;
        s_request.status_generation = s_remote.status_generation;
        s_request.speed_generation = s_remote.speed_generation;
    } else if (result != BSP_OK && result != BSP_EBUSY &&
               result != BSP_ETIMEOUT) {
        return command_failed(result);
    }
    return s_request.confirmed ? BSP_OK : BSP_EBUSY;
}

static void process_button_event(int id, bsp_btn_event_t event)
{
    uint8_t mode;
    if (event == BSP_BTN_PRESS &&
        (id == BSP_BUTTON_MODE1 || id == BSP_BUTTON_MODE2) &&
        s_state != APP_UI_FAULT) {
        if (id == BSP_BUTTON_MODE1) {
            mode = s_mode == APP_MODE_RUN ? APP_MODE_IDLE : s_mode + 1u;
        } else {
            mode = s_mode == APP_MODE_IDLE ? APP_MODE_RUN : s_mode - 1u;
        }
        s_mode = mode;
        s_count_ready = 0u;
        s_motion_ready = 0u;
        s_request.valid = 0u;
        s_command_error = BSP_OK;
        s_next_display_ms = s_next_step_ms - APP_CONTROL_PERIOD_MS;
        if (s_state == APP_UI_IDLE || s_state == APP_UI_MODE1 ||
            s_state == APP_UI_ARMING || s_state == APP_UI_RUN) {
            set_state(s_mode == APP_MODE_RUN ? APP_UI_ARMING :
                (s_mode == APP_MODE_SPEED ? APP_UI_MODE1 : APP_UI_IDLE));
        }
    } else if (id == BSP_BUTTON_MODE2 && event == BSP_BTN_LONG &&
               s_state == APP_UI_FAULT) {
        if (!s_reset_requested) {
            s_reset_requested = 1u;
            s_request.valid = 0u;
            s_command_error = BSP_OK;
        }
    }
}

static void process_buttons(void)
{
    int id;
    bsp_btn_event_t event;
    for (id = 0; id < BSP_BUTTON_COUNT; id++) {
        while (bsp_button_poll(id, &event) == BSP_OK) {
            process_button_event(id, event);
        }
    }
}

static void handle_remote(uint32_t now_ms)
{
    uint8_t online = remote_online(now_ms);
    uint8_t fresh = remote_status_fresh(now_ms);
    uint8_t emcy_fresh = s_remote.emcy_valid &&
        (uint32_t)(now_ms - s_remote.emcy_ms) <= APP_CAN_STATUS_TIMEOUT_MS;

    if ((online || fresh || emcy_fresh) && s_remote.fault != 0u &&
        s_remote.fault != REMOTE_FAULT_COMM) {
        set_state(APP_UI_FAULT);
    }
    if (s_state == APP_UI_FAULT) {
        if (online && fresh && s_remote.fault == 0u &&
            s_remote.status_fault == 0u &&
            s_remote.state == REMOTE_STATE_INIT &&
            s_remote.status_state == REMOTE_STATE_INIT) {
            s_mode = APP_MODE_IDLE;
            set_state(APP_UI_INIT);
            s_command_error = BSP_OK;
        }
        if (s_reset_requested && (!online || !fresh)) {
            (void)command_failed(BSP_ETIMEOUT);
            s_reset_requested = 0u;
        }
        return;
    }
    if (!online || !fresh || s_remote.fault == REMOTE_FAULT_COMM ||
        s_remote.state == REMOTE_STATE_INIT ||
        s_remote.status_state == REMOTE_STATE_INIT ||
        s_remote.status_state >= REMOTE_STATE_FAULT) {
        if (s_state != APP_UI_INIT) {
            set_state(APP_UI_DISCONNECTED);
        }
    }
}

static void service_connection(uint32_t now_ms)
{
    if (send_command(APP_CAN_CMD_DISARM, 0u, 0u, s_config.speed,
            APP_CONNECT_RETRY_MS, now_ms) == BSP_OK) {
        set_state(s_mode == APP_MODE_SPEED ? APP_UI_MODE1 : APP_UI_IDLE);
        s_command_error = BSP_OK;
    }
}

static void service_idle(uint32_t now_ms)
{
    int result = send_command(APP_CAN_CMD_DISARM, 0u, 0u, s_config.speed,
        APP_COMMAND_CONFIRM_TIMEOUT_MS, now_ms);
    if (result != BSP_OK && result != BSP_EBUSY) {
        set_state(APP_UI_DISCONNECTED);
    }
}

static void service_arming(uint32_t now_ms)
{
    int result;
    result = send_command(APP_CAN_CMD_ARM, 0u, 0u, 0u,
        APP_COMMAND_CONFIRM_TIMEOUT_MS, now_ms);
    if (result == BSP_OK) {
        set_state(APP_UI_RUN);
    } else if (result != BSP_EBUSY) {
        set_state(APP_UI_DISCONNECTED);
    }
}

static void service_run(uint32_t now_ms)
{
    int result;
    uint16_t position;
    uint8_t moving;
    uint8_t motor_key;
    if (s_remote.status_state == REMOTE_STATE_STANDBY) {
        set_state(APP_UI_DISCONNECTED);
        return;
    }
    if (!s_pedals_valid) {
        s_motion_ready = 0u;
    } else if (!s_pedals.pedal1_pressed && !s_pedals.pedal2_pressed &&
               !s_pedals.pedal3_pressed) {
        s_motion_ready = 1u;
    }
    moving = s_pedals_valid && s_motion_ready && s_configured &&
        (s_pedals.pedal1_pressed != s_pedals.pedal3_pressed);
    if (s_pedals.pedal1_pressed && s_remote.forward_blocked) {
        moving = 0u;
    }
    motor_key = s_pedals_valid && s_motion_ready && s_pedals.pedal2_pressed;
    if (!moving) {
        result = send_command(APP_CAN_CMD_STOP, motor_key, 0u, 0u,
            APP_COMMAND_CONFIRM_TIMEOUT_MS, now_ms);
    } else {
        position = s_pedals.pedal1_pressed ? s_config.up_position : s_config.down_position;
        result = send_command(APP_CAN_CMD_TARGET, motor_key, position, s_config.speed,
            APP_COMMAND_CONFIRM_TIMEOUT_MS, now_ms);
    }
    if (result != BSP_OK && result != BSP_EBUSY) {
        set_state(APP_UI_DISCONNECTED);
    }
}

static void service_fault(uint32_t now_ms)
{
    int result;
    uint8_t force_recovery_ready = s_mode == APP_MODE_IDLE &&
        remote_online(now_ms) && remote_status_fresh(now_ms) &&
        s_remote.state == REMOTE_STATE_FAULT && s_remote.status_state == REMOTE_STATE_FAULT &&
        s_remote.fault == REMOTE_FAULT_FORCE && s_remote.status_fault == REMOTE_FAULT_FORCE &&
        (s_remote.flags & 0x40u) != 0u && s_remote.force_valid &&
        s_remote.position_valid && s_remote.actual_position <= 0 && !s_remote.forward_blocked &&
        s_pedals_valid && !s_pedals.pedal1_pressed && !s_pedals.pedal2_pressed && !s_pedals.pedal3_pressed;
    uint8_t reset_acknowledged = s_request.valid && s_request.sent &&
        (s_request.command == APP_CAN_CMD_RESET || s_request.command == APP_CAN_CMD_FORCE_AUTO_RESET) &&
        remote_online(now_ms) && remote_status_fresh(now_ms) &&
        s_remote.status_generation != s_request.status_generation &&
        s_remote.last_command_sequence == s_request.sequence &&
        s_remote.state == REMOTE_STATE_STANDBY && s_remote.status_state == REMOTE_STATE_STANDBY &&
        s_remote.fault == 0u && s_remote.status_fault == 0u;
    if (force_recovery_ready) {
        if (!s_force_recovery_timing) {
            s_force_recovery_timing = 1u;
            s_force_recovery_since_ms = now_ms;
        }
        if (!s_reset_requested &&
            (uint32_t)(now_ms - s_force_recovery_since_ms) >= APP_FORCE_AUTO_RESET_MS) {
            s_reset_requested = 1u;
            s_force_auto_reset_requested = 1u;
            s_request.valid = 0u;
        }
    } else {
        s_force_recovery_timing = 0u;
        if (s_force_auto_reset_requested && !reset_acknowledged) {
            s_reset_requested = 0u;
            s_force_auto_reset_requested = 0u;
            s_request.valid = 0u;
        }
    }
    if (!s_reset_requested) {
        (void)send_command(APP_CAN_CMD_STOP, 0u, 0u, 0u,
            APP_COMMAND_CONFIRM_TIMEOUT_MS, now_ms);
        return;
    }
    result = send_command(s_force_auto_reset_requested ? APP_CAN_CMD_FORCE_AUTO_RESET : APP_CAN_CMD_RESET,
        0u, 0u, 0u,
        APP_RESET_CONFIRM_TIMEOUT_MS, now_ms);
    if (result == BSP_OK) {
        s_mode = APP_MODE_IDLE;
        set_state(APP_UI_IDLE);
    } else if (result != BSP_EBUSY) {
        s_reset_requested = 0u;
        s_force_auto_reset_requested = 0u;
        s_force_recovery_timing = 0u;
    }
}

int app_system_init(uint32_t now_ms)
{
    s_state = APP_UI_INIT;
    s_force_recovery_timing = 0u;
    s_force_auto_reset_requested = 0u;
    s_mode = APP_MODE_IDLE;
    s_count_ready = 0u;
    s_motion_ready = 0u;
    s_pedals_valid = 0u;
    s_reset_requested = 0u;
    memset(&s_remote, 0, sizeof(s_remote));
    memset(&s_config, 0, sizeof(s_config));
    s_config.speed = APP_SERVO_SPEED;
    s_restore_speed_pending = bsp_settings_load_speed(&s_config.speed) == BSP_OK;
    s_speed_save_error = BSP_OK;
    memset(&s_request, 0, sizeof(s_request));
    memset(&s_pedals, 0, sizeof(s_pedals));
    s_command_error = BSP_OK;
    s_next_sequence = 0u;
    s_next_step_ms = now_ms;
    s_next_display_ms = now_ms;
    s_configured = 0u;
    return BSP_OK;
}

int app_system_configure(const app_control_config_t *config)
{
    if (config == NULL || config->down_position > 2000u ||
        config->up_position > 2000u || config->speed == 0u || config->speed > 500u ||
        config->down_position == config->up_position || s_state == APP_UI_RUN ||
        s_state == APP_UI_ARMING) {
        return BSP_EINVAL;
    }
    {
        uint16_t restored_speed = s_config.speed;
        s_config = *config;
        if (s_restore_speed_pending) {
            s_config.speed = restored_speed;
        }
        s_restore_speed_pending = 0u;
    }
    s_configured = 1u;
    return BSP_OK;
}

static void service_count(void)
{
    uint8_t increment_pressed;
    uint8_t decrement_pressed;
    uint16_t speed = s_config.speed;
    s_pedals_valid = bsp_pedal_read(&s_pedals) == BSP_OK && s_pedals.state_valid;
    if (s_mode != APP_MODE_SPEED || !s_pedals_valid) {
        s_count_ready = 0u;
        return;
    }
    increment_pressed = s_pedals.pedal1_pressed &&
        (s_count_ready & APP_COUNT_INCREMENT_READY);
    decrement_pressed = s_pedals.pedal3_pressed &&
        (s_count_ready & APP_COUNT_DECREMENT_READY);
    s_count_ready = (s_pedals.pedal1_pressed ? 0u : APP_COUNT_INCREMENT_READY) |
        (s_pedals.pedal3_pressed ? 0u : APP_COUNT_DECREMENT_READY);
    if (increment_pressed && !decrement_pressed) {
        if (speed < 500u) {
            speed++;
        }
    } else if (decrement_pressed && !increment_pressed && speed > 1u) {
        speed--;
    }
    if (speed != s_config.speed) {
        s_speed_save_error = bsp_settings_save_speed(speed);
        if (s_speed_save_error == BSP_OK) {
            s_config.speed = speed;
        }
    }
}

#if APP_OLED_ENABLE
static void draw_mode(void)
{
    static const uint16_t glyphs[4][16] = {
        {
            0x0100u, 0x0080u, 0x3FFFu, 0x2001u,
            0x4412u, 0x0808u, 0x1004u, 0x0000u,
            0x0FF8u, 0x0080u, 0x0080u, 0x0080u,
            0x0080u, 0x0080u, 0x3FFEu, 0x0000u
        },
        {
            0x1000u, 0x0BFEu, 0x0002u, 0x2082u,
            0x2082u, 0x2082u, 0x2FFAu, 0x2082u,
            0x21C2u, 0x22A2u, 0x2492u, 0x288Au,
            0x2082u, 0x2082u, 0x200Au, 0x2004u
        },
        {
            0x0888u, 0x0888u, 0x0BFEu, 0x0888u,
            0x7E00u, 0x09FCu, 0x1904u, 0x1DFCu,
            0x2B04u, 0x29FCu, 0x4820u, 0x0BFEu,
            0x0850u, 0x0888u, 0x0904u, 0x0A03u
        },
        {
            0x0024u, 0x0022u, 0x0022u, 0x0020u,
            0x7FFFu, 0x0020u, 0x0020u, 0x1F20u,
            0x0420u, 0x0420u, 0x0410u, 0x0411u,
            0x0789u, 0x3C05u, 0x1003u, 0x0001u
        }
    };
    unsigned int character_index;
    unsigned int row;
    unsigned int column;
    if (s_mode == APP_MODE_SPEED) {
        (void)bsp_oled_text(0, 0, "Speed");
        return;
    }
    if (s_mode == APP_MODE_RUN) {
        (void)bsp_oled_text(0, 0, "run");
        return;
    }
    for (character_index = 0u; character_index < 4u; character_index++) {
        for (row = 0u; row < 16u; row++) {
            for (column = 0u; column < 16u; column++) {
                (void)bsp_oled_pixel((int)(character_index * 16u + column),
                    (int)row, glyphs[character_index][row] & (0x8000u >> column));
            }
        }
    }
}
#endif

static void service_display(uint32_t now_ms)
{
#if APP_OLED_ENABLE
    if ((int32_t)(now_ms - s_next_display_ms) < 0 || bsp_oled_is_busy()) {
        return;
    }
    s_next_display_ms = now_ms + APP_DISPLAY_PERIOD_MS;
    if (bsp_oled_clear() != BSP_OK) {
        return;
    }
    draw_mode();
    if (s_mode == APP_MODE_RUN) {
        uint8_t online = remote_online(now_ms) && remote_status_fresh(now_ms);
        if (online && s_remote.actual_speed_valid) {
            (void)bsp_oled_printf(0, 12, "SPD~:%u step/s",
                (unsigned int)s_remote.actual_speed);
        } else {
            (void)bsp_oled_text(0, 12, "SPD~:-- step/s");
        }
        if (online && s_remote.position_valid) {
            (void)bsp_oled_printf(0, 24, "POS:%d steps",
                (int)s_remote.actual_position);
        } else {
            (void)bsp_oled_text(0, 24, "POS:-- steps");
        }
        if (online && s_remote.force_valid) {
            (void)bsp_oled_printf(0, 36, "FORCE:%d mN", (int)s_remote.force_mn);
        } else {
            (void)bsp_oled_text(0, 36, "FORCE:-- mN");
        }
        (void)bsp_oled_printf(0, 48, "CAN:%s F:%u IN:%s", online ? "OK" : "OFF",
            (unsigned int)s_remote.fault, s_pedals_valid ? "OK" : "--");
        (void)bsp_oled_flush();
        return;
    }
    (void)bsp_oled_printf(0, 16, "SPEED:%u %s", (unsigned int)s_config.speed,
        s_speed_save_error != BSP_OK ? "SAVE!" :
        s_state == APP_UI_FAULT ? "FAULT" :
        (remote_online(now_ms) && s_remote.speed_valid &&
        s_remote.speed == s_config.speed ? "SYNC" : "WAIT"));
    if (s_mode == APP_MODE_SPEED) {
        (void)bsp_oled_printf(0, 32, "P1:%u P3:%u",
            (unsigned int)s_pedals.pedal1_adc, (unsigned int)s_pedals.pedal3_adc);
        (void)bsp_oled_printf(0, 48, "INPUT:%s P:%u%u%u",
            s_pedals_valid ? "OK" : "--",
            (unsigned int)s_pedals.pedal1_pressed,
            (unsigned int)s_pedals.pedal2_pressed,
            (unsigned int)s_pedals.pedal3_pressed);
    } else {
        (void)bsp_oled_printf(0, 32, "CAN: %s F:%u", remote_online(now_ms) &&
            remote_status_fresh(now_ms) ? "OK" : "OFF", (unsigned int)s_remote.fault);
        (void)bsp_oled_printf(0, 48, "INPUT:%s SERVO:%s", s_pedals_valid ? "OK" : "--",
            remote_online(now_ms) && remote_status_fresh(now_ms) &&
            s_remote.position_valid && s_remote.fault == 0u &&
            s_remote.status_fault == 0u &&
            s_remote.status_state >= REMOTE_STATE_STANDBY &&
            s_remote.status_state < REMOTE_STATE_FAULT ? "OK" : "--");
    }
    (void)bsp_oled_flush();
#else
    (void)now_ms;
#endif
}

void app_system_step(uint32_t now_ms)
{
    if ((int32_t)(now_ms - s_next_step_ms) < 0) {
        return;
    }
    s_next_step_ms += APP_CONTROL_PERIOD_MS;
    if ((int32_t)(now_ms - s_next_step_ms) >= (int32_t)APP_CONTROL_PERIOD_MS) {
        s_next_step_ms = now_ms + APP_CONTROL_PERIOD_MS;
    }
    process_buttons();
    service_count();
    if (app_can_get_snapshot(&s_remote) != BSP_OK) {
        service_display(now_ms);
        return;
    }
    handle_remote(now_ms);
    switch (s_state) {
    case APP_UI_INIT:
    case APP_UI_DISCONNECTED:
        service_connection(now_ms);
        break;
    case APP_UI_IDLE:
    case APP_UI_MODE1:
        service_idle(now_ms);
        break;
    case APP_UI_ARMING:
        service_arming(now_ms);
        break;
    case APP_UI_RUN:
        service_run(now_ms);
        break;
    case APP_UI_FAULT:
        service_fault(now_ms);
        break;
    default:
        break;
    }
    service_display(now_ms);
}

app_ui_state_t app_system_get_state(void)
{
    return s_state;
}

uint8_t app_system_get_mode(void)
{
    return s_mode;
}

uint32_t app_system_get_count(void)
{
    return s_config.speed;
}

void app_system_get_status(app_system_status_t *status)
{
    if (status == NULL) {
        return;
    }
    status->state = s_state;
    status->remote = s_remote;
    status->mode = s_mode;
    status->count = s_config.speed;
    status->pedal_valid = s_pedals_valid;
    status->pedal2_pressed = s_pedals.pedal2_pressed;
    status->down_position = s_config.down_position;
    status->up_position = s_config.up_position;
    status->command_pending = s_request.valid && !s_request.confirmed;
    status->command = s_request.command;
    status->command_sequence = s_request.sequence;
    status->command_error = s_command_error;
}
