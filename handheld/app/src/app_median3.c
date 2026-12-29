/**
 * @file    app_median3.c
 * @brief   三点中值滤波（旧固件 median3.c 的等价实现）。
 */
#include "app_median3.h"

void app_median3_reset(app_median3_t *filter)
{
    filter->count = 0;
    filter->next_index = 0;
    filter->samples[0] = 0;
    filter->samples[1] = 0;
    filter->samples[2] = 0;
}

bool app_median3_push(app_median3_t *filter, int32_t raw, int32_t *median)
{
    filter->samples[filter->next_index] = raw;
    filter->next_index = (uint8_t)((filter->next_index + 1u) % 3u);

    if (filter->count < 3u) {
        filter->count++;
    }

    if (filter->count < 3u) {
        return false;
    }

    int32_t a = filter->samples[0];
    int32_t b = filter->samples[1];
    int32_t c = filter->samples[2];
    int32_t temp;

    if (a > b) { temp = a; a = b; b = temp; }
    if (b > c) { temp = b; b = c; c = temp; }
    if (a > b) { temp = a; a = b; b = temp; }

    *median = b;
    return true;
}
