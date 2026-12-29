#ifndef APP_CAN_H
#define APP_CAN_H

#include <stdint.h>

#include "bsp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_CAN_NODE_ID       1u
#define APP_CAN_COMMAND_ID    (0x200u + APP_CAN_NODE_ID)
#define APP_CAN_STATUS_ID     (0x180u + APP_CAN_NODE_ID)
#define APP_CAN_EMCY_ID       (0x080u + APP_CAN_NODE_ID)
#define APP_CAN_HEARTBEAT_ID  (0x700u + APP_CAN_NODE_ID)
#define APP_CAN_CALIBRATION_ID (0x380u + APP_CAN_NODE_ID)
#define APP_CAN_RAW_SENSOR_ID  (0x390u + APP_CAN_NODE_ID)
#define APP_CAN_FORCE_RESULT_ID (0x390u + 2u)
#define APP_CAN_HEARTBEAT_TIMEOUT_MS 100u
#define APP_CAN_STATUS_TIMEOUT_MS    300u
#define APP_CAN_RX_BURST             8u

typedef enum {
    APP_CAN_CMD_DISARM = 0u,
    APP_CAN_CMD_ARM = 1u,
    APP_CAN_CMD_TARGET = 2u,
    APP_CAN_CMD_ESTOP = 3u,
    APP_CAN_CMD_RESET = 4u,
    APP_CAN_CMD_STOP = 5u,
    APP_CAN_CMD_FORCE_AUTO_RESET = 6u /* Encoded as RESET with flags.bit1. */
} app_can_command_t;

typedef struct {
    uint8_t status_valid;
    uint8_t heartbeat_valid;
    uint8_t emcy_valid;
    uint8_t state;
    uint8_t fault;
    int16_t force_mn;       /* STATUS: filtered, tared force in mN */
    uint8_t force_valid;    /* STATUS flags; also check local reception age */
    uint8_t forward_blocked;
    int16_t emcy_force_mn;  /* Force captured when the fault occurred */
    int16_t position;
    int16_t actual_position;
    uint8_t position_valid;
    uint16_t actual_speed;
    uint8_t actual_speed_valid;
    uint8_t execution_valid;
    uint8_t servo_forward;
    uint8_t motor_phase;
    uint8_t last_command_sequence;
    uint8_t flags;
    uint8_t heartbeat_sequence;
    uint8_t speed_valid;
    uint16_t speed;
    uint32_t speed_generation;
    uint8_t event_sequence;
    uint8_t status_state;
    uint8_t status_fault;
    uint32_t status_generation;
    uint32_t status_ms;
    uint32_t heartbeat_ms;
    uint32_t emcy_ms;
} app_can_snapshot_t;

int app_can_send_command(app_can_command_t command, uint8_t motor_key,
                         uint16_t position, uint16_t speed, uint8_t sequence,
                         uint32_t timeout_ms);
int app_can_send_stop(uint8_t motor_key, uint8_t sequence, uint32_t timeout_ms);
int app_can_init(uint32_t now_ms);
void app_can_step(uint32_t now_ms);
int app_can_get_snapshot(app_can_snapshot_t *snapshot);

#ifdef __cplusplus
}
#endif
#endif
