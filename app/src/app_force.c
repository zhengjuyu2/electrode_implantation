#include "app_force.h"

#include <stddef.h>

#include "app_config.h"
#include "bsp_ads1220.h"
#include "bsp_board.h"
#include "bsp_err.h"

static bool s_driver_ready;
static int s_last_error;
static bool s_raw_valid;
static bool s_enabled;
static bool s_tripped;
static uint8_t s_remote_flags;
static int32_t s_raw;
static int32_t s_relative;
static uint16_t s_raw_sequence;
static uint32_t s_raw_ms;
static uint32_t s_remote_ms;
static uint32_t s_next_sample_ms;
static uint32_t s_next_retry_ms;
static app_force_trip_hook_t s_hook;

static int start_adc(void)
{
    int result = bsp_ads1220_init();
    if (result == BSP_OK) {
        result = bsp_ads1220_start();
    }
    s_driver_ready = result == BSP_OK;
    s_last_error = result;
    return result;
}

int app_force_init(void)
{
    s_raw_valid = false;
    s_enabled = false;
    s_tripped = false;
    s_remote_flags = 0u;
    s_raw = 0;
    s_relative = 0;
    s_raw_sequence = 0u;
    s_raw_ms = 0u;
    s_remote_ms = 0u;
    s_next_sample_ms = 0u;
    s_next_retry_ms = 0u;
    return start_adc();
}

bool app_force_adc_ready(void)
{
    return s_driver_ready;
}

int app_force_last_error(void)
{
    return s_last_error;
}

void app_force_step(uint32_t now_ms)
{
    int32_t raw;
    int result;

    if (!s_driver_ready) {
        if ((int32_t)(now_ms - s_next_retry_ms) >= 0) {
            (void)start_adc();
            s_next_retry_ms = now_ms + APP_SENSOR_INIT_RETRY_MS;
        }
        return;
    }
    if ((int32_t)(now_ms - s_next_sample_ms) < 0) {
        return;
    }
    s_next_sample_ms = now_ms + APP_FORCE_PERIOD_MS;
    result = bsp_ads1220_read_raw(&raw, APP_FORCE_READ_TIMEOUT_MS);
    s_last_error = result;
    if (result != BSP_OK) {
        s_raw_valid = false;
        return;
    }
    s_raw = raw;
    s_raw_ms = bsp_millis();
    s_raw_sequence++;
    s_raw_valid = true;
}

bool app_force_raw(int32_t *raw, uint16_t *sequence, uint32_t *timestamp_ms)
{
    if (!s_raw_valid || raw == NULL || sequence == NULL || timestamp_ms == NULL) {
        return false;
    }
    *raw = s_raw;
    *sequence = s_raw_sequence;
    *timestamp_ms = s_raw_ms;
    return true;
}

void app_force_set_remote(int32_t relative_counts, uint8_t flags, uint32_t now_ms)
{
    s_relative = relative_counts;
    s_remote_flags = flags;
    s_remote_ms = now_ms;
    if (s_enabled && !s_tripped && (flags & 0x0Bu) == 0x0Bu) {
        s_tripped = true;
        if (s_hook != NULL) {
            s_hook(relative_counts);
        }
    }
}

bool app_force_is_ready(void)
{
    return (s_remote_flags & 0x01u) != 0u;
}

int32_t app_force_get_raw(void)
{
    return s_raw;
}

bool app_force_is_valid(uint32_t now_ms)
{
    return (s_remote_flags & 0x03u) == 0x03u &&
        (uint32_t)(now_ms - s_remote_ms) <= APP_FORCE_RESULT_TIMEOUT_MS;
}

bool app_force_forward_blocked(uint32_t now_ms)
{
    return !app_force_is_valid(now_ms) || (s_remote_flags & 0x10u) != 0u;
}

int32_t app_force_get_relative(void)
{
    return s_relative;
}

bool app_force_is_recovered(void)
{
    return (s_remote_flags & 0x04u) != 0u;
}

void app_force_clear_trip(void)
{
    s_tripped = false;
}

void app_force_set_trip_hook(app_force_trip_hook_t hook)
{
    s_hook = hook;
}

void app_force_set_enabled(bool enable)
{
    s_enabled = enable;
}
