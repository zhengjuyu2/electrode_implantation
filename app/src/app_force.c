/**
 * @file    app_force.c
 * @brief   力判据实现（移植自 ESP32 `main/force/force.c`）。
 */
#include <stddef.h>
#include "app_config.h"
#include "app_force.h"
#include "app_median3.h"
#include "bsp_ads1220.h"
#include "bsp_err.h"

static app_force_state_t s_state;
static app_force_trip_hook_t s_hook;

static app_median3_t s_median;
static int32_t s_offset;
static int64_t s_tare_sum;
static uint32_t s_tare_count;
static uint32_t s_warmup_left;
static int32_t s_over_count;
static uint32_t s_read_errors;

static int32_t s_raw;
static int32_t s_relative;
static bool s_recovered;
static bool s_enabled;

static uint32_t s_next_sample_ms;
static uint32_t s_next_retry_ms;

static void restart_pipeline(uint32_t now_ms)
{
    app_median3_reset(&s_median);
    s_tare_sum = 0;
    s_tare_count = 0u;
    s_warmup_left = APP_FORCE_WARMUP_DISCARD;
    s_over_count = 0;
    s_read_errors = 0u;
    s_relative = 0;
    s_recovered = true;
    s_next_sample_ms = now_ms + APP_FORCE_PERIOD_MS;
    s_state = APP_FORCE_STATE_WARMUP;
}

int app_force_init(void)
{
    int rc = bsp_ads1220_init();

    if (rc == BSP_OK) {
        rc = bsp_ads1220_start();
    }

    s_state = (rc == BSP_OK) ? APP_FORCE_STATE_WARMUP : APP_FORCE_STATE_INIT;
    s_offset = 0;
    s_raw = 0;
    s_relative = 0;
    s_recovered = true;
    s_enabled = false;
    s_hook = NULL;
    s_warmup_left = APP_FORCE_WARMUP_DISCARD;
    s_tare_sum = 0;
    s_tare_count = 0u;
    s_over_count = 0;
    s_read_errors = 0u;
    app_median3_reset(&s_median);
    s_next_sample_ms = 0u;
    s_next_retry_ms = 0u;
    return rc;
}

void app_force_set_trip_hook(app_force_trip_hook_t hook)
{
    s_hook = hook;
}

void app_force_set_enabled(bool enable)
{
    s_enabled = enable;
    if (!enable) {
        s_over_count = 0;
    }
}

bool app_force_is_ready(void)
{
    return (s_state == APP_FORCE_STATE_MONITOR) || (s_state == APP_FORCE_STATE_TRIPPED);
}

app_force_state_t app_force_get_state(void)
{
    return s_state;
}

int32_t app_force_get_raw(void)
{
    return s_raw;
}

int32_t app_force_get_relative(void)
{
    return s_relative;
}

int32_t app_force_get_offset(void)
{
    return s_offset;
}

bool app_force_is_recovered(void)
{
    return s_recovered;
}

void app_force_clear_trip(void)
{
    s_over_count = 0;
    s_state = APP_FORCE_STATE_MONITOR;
    app_median3_reset(&s_median);
    s_next_sample_ms += APP_FORCE_PERIOD_MS;
}

static void handle_sample(int32_t now_ms)
{
    int32_t raw;
    int rc = bsp_ads1220_read_raw(&raw, APP_FORCE_READ_TIMEOUT_MS);

    if (rc != BSP_OK) {
        s_read_errors++;
        if (s_read_errors >= APP_FORCE_MAX_READ_ERRORS) {
            /* 连续读不到就重置滤波器，避免把坏样本带进中值 */
            app_median3_reset(&s_median);
            s_read_errors = 0u;
        }
        return;
    }
    s_read_errors = 0u;
    s_raw = raw;

    switch (s_state) {
    case APP_FORCE_STATE_WARMUP:
        if (s_warmup_left > 0u) {
            s_warmup_left--;
            if (s_warmup_left == 0u) {
                app_median3_reset(&s_median);
                s_tare_sum = 0;
                s_tare_count = 0u;
                s_state = APP_FORCE_STATE_TARE;
            }
        }
        break;

    case APP_FORCE_STATE_TARE: {
        int32_t median;
        if (app_median3_push(&s_median, raw, &median)) {
            s_tare_sum += median;
            s_tare_count++;
            s_relative = median;
            if (s_tare_count >= APP_FORCE_TARE_SAMPLES) {
                s_offset = (int32_t)(s_tare_sum / (int64_t)APP_FORCE_TARE_SAMPLES);
                s_raw = 0;
                s_relative = 0;
                s_recovered = true;
                app_median3_reset(&s_median);
                s_state = APP_FORCE_STATE_MONITOR;
            }
        }
        break;
    }

    case APP_FORCE_STATE_MONITOR:
    case APP_FORCE_STATE_TRIPPED: {
        int32_t median;
        if (!app_median3_push(&s_median, raw, &median)) {
            break;
        }
        s_relative = median - s_offset;
        s_recovered = (s_relative < APP_FORCE_THRESHOLD_COUNTS);

        if (s_relative >= APP_FORCE_THRESHOLD_COUNTS) {
            if (s_over_count < (int32_t)APP_FORCE_CONSECUTIVE) {
                s_over_count++;
            }
        } else {
            s_over_count = 0;
        }

        if (s_enabled && s_state == APP_FORCE_STATE_MONITOR &&
            s_over_count >= (int32_t)APP_FORCE_CONSECUTIVE) {
            s_state = APP_FORCE_STATE_TRIPPED;
            if (s_hook != NULL) {
                s_hook(s_relative);
            }
        }
        break;
    }

    case APP_FORCE_STATE_INIT:
    default:
        break;
    }

    (void)now_ms;
}

void app_force_step(uint32_t now_ms)
{
    if (s_state == APP_FORCE_STATE_INIT) {
        if ((int32_t)(now_ms - s_next_retry_ms) < 0) {
            return;
        }
        if (app_force_init() == BSP_OK) {
            restart_pipeline(now_ms);
        } else {
            s_next_retry_ms = now_ms + 500u;
        }
        return;
    }

    if ((int32_t)(now_ms - s_next_sample_ms) < 0) {
        return;
    }
    s_next_sample_ms += APP_FORCE_PERIOD_MS;
    handle_sample(now_ms);
}
