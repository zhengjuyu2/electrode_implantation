/**
 * @file    app_median3.h
 * @brief   三点中值滤波，与旧固件 `main/force/median3.c` 行为一致（逐行搬运）。
 */
#ifndef APP_MEDIAN3_H
#define APP_MEDIAN3_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int32_t samples[3];
    uint8_t count;
    uint8_t next_index;
} app_median3_t;

void app_median3_reset(app_median3_t *filter);

/** 推入一个样本；累计满 3 个后返回 true 并回填中值。 */
bool app_median3_push(app_median3_t *filter, int32_t raw, int32_t *median);

#endif /* APP_MEDIAN3_H */
