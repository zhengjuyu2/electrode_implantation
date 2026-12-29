#ifndef APP_FORCE_H
#define APP_FORCE_H

#include <stdint.h>
#include <stdbool.h>

typedef void (*app_force_trip_hook_t)(int32_t relative_counts);

int app_force_init(void);
bool app_force_adc_ready(void);
int app_force_last_error(void);
void app_force_step(uint32_t now_ms);
bool app_force_raw(int32_t *raw, uint16_t *sequence, uint32_t *timestamp_ms);
void app_force_set_remote(int32_t relative_counts, uint8_t flags, uint32_t now_ms);
bool app_force_is_ready(void);
bool app_force_is_valid(uint32_t now_ms);
int32_t app_force_get_raw(void);
bool app_force_forward_blocked(uint32_t now_ms);
int32_t app_force_get_relative(void);
bool app_force_is_recovered(void);
void app_force_clear_trip(void);
void app_force_set_trip_hook(app_force_trip_hook_t hook);
void app_force_set_enabled(bool enable);

#endif
