#ifndef APP_SYSTEM_H
#define APP_SYSTEM_H

#include <stdint.h>

#include "app_can.h"
#include "bsp_button.h"
#include "bsp_pedal.h"
#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_CONNECT_RETRY_MS           200u
#define APP_COMMAND_CONFIRM_TIMEOUT_MS 300u
#define APP_RESET_CONFIRM_TIMEOUT_MS   3000u

typedef enum {
    APP_MODE_IDLE = 0,
    APP_MODE_SPEED,
    APP_MODE_RUN
} app_mode_t;

typedef enum {
    APP_UI_INIT = 0,
    APP_UI_IDLE,
    APP_UI_MODE1,
    APP_UI_ARMING,
    APP_UI_RUN,
    APP_UI_FAULT,
    APP_UI_DISCONNECTED
} app_ui_state_t;

typedef struct {
    uint16_t down_position;
    uint16_t up_position;
    uint16_t speed;
} app_control_config_t;

typedef struct {
    app_ui_state_t state;
    app_can_snapshot_t remote;
    uint8_t mode;
    uint32_t count;
    uint8_t pedal_valid;
    uint8_t pedal2_pressed;
    uint16_t down_position;
    uint16_t up_position;
    uint8_t command_pending;
    app_can_command_t command;
    uint8_t command_sequence;
    int command_error;
} app_system_status_t;

int app_system_init(uint32_t now_ms);
int app_system_configure(const app_control_config_t *config);
void app_system_step(uint32_t now_ms);
app_ui_state_t app_system_get_state(void);
uint8_t app_system_get_mode(void);
uint32_t app_system_get_count(void);
void app_system_get_status(app_system_status_t *status);

#ifdef __cplusplus
}
#endif
#endif
