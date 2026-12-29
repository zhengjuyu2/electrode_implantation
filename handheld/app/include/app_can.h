#ifndef APP_CAN_H
#define APP_CAN_H

#include <stdint.h>

#define APP_CAN_RAW_SENSOR_ID (0x390u + 1u)
#define APP_CAN_FORCE_RESULT_ID (0x390u + 2u)

int app_can_init(uint32_t now_ms);
void app_can_step(uint32_t now_ms);

#endif
