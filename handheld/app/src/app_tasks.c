/**
 * @file    app_tasks.c
 * @brief   FreeRTOS 任务装配 —— 四个任务各包一个 app 模块的 step。
 *
 * 节拍策略：全部用 `vTaskDelayUntil()` 做绝对节拍，不用 `vTaskDelay()`，
 * 这样即便某次 step 超时也不会累积漂移（旧 ESP32 固件的 force_task 已是这个写法）。
 *
 * 关于 HAL_Delay：BSP 内部的阻塞式 HAL 调用（伺服串口帧、ADS1220 SPI 读）
 * 现在的实现里还有 `HAL_Delay()`，跑在任务里会空转 CPU。等硬件到位、外设中断
 * 打开后再换成 DMA/中断 + 信号量；这一版先保证移植结构正确。
 */
#include "app_tasks.h"

#include "FreeRTOS.h"
#include "task.h"

#include "app_force.h"
#include "app_system.h"
#include "bsp_board.h"

/* AC5 / GCC / IAR 的弱符号写法不同，统一一下 */
#if defined(__CC_ARM)
  #define APP_WEAK __weak
#elif defined(__GNUC__)
  #define APP_WEAK __attribute__((weak))
#else
  #define APP_WEAK
#endif

/*------------------------------- 弱实现占位 --------------------------------*/

APP_WEAK void app_can_step(uint32_t now_ms)
{
    (void)now_ms;   /* app_can 还没移植：CAN 报文骨架在 FR 清单里，属于下一步 */
}

APP_WEAK void app_imu_step(uint32_t now_ms)
{
    (void)now_ms;   /* app_imu 还没移植：bsp_imu 已可用，采样放到后面接 */
}

/*------------------------------- 各任务体 ---------------------------------*/

static void force_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;

    for (;;)
    {
        app_force_step(bsp_millis());
        vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_FORCE_PERIOD_MS));
    }
}

static void ctrl_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;

    for (;;)
    {
        app_system_step(bsp_millis());
        vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_CTRL_PERIOD_MS));
    }
}

static void can_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;

    for (;;)
    {
        app_can_step(bsp_millis());
        vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_CTRL_PERIOD_MS));
    }
}

static void imu_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;

    for (;;)
    {
        app_imu_step(bsp_millis());
        vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_CTRL_PERIOD_MS));
    }
}

/*------------------------------- 创建入口 ---------------------------------*/

int app_tasks_start(void)
{
    BaseType_t ok = pdPASS;

    ok &= xTaskCreate(force_task, "force", APP_TASK_STACK_FORCE, NULL,
                      APP_TASK_PRIO_FORCE, NULL);
    ok &= xTaskCreate(ctrl_task,  "ctrl",  APP_TASK_STACK_CTRL,  NULL,
                      APP_TASK_PRIO_CTRL,  NULL);
    ok &= xTaskCreate(can_task,   "can",   APP_TASK_STACK_CAN,   NULL,
                      APP_TASK_PRIO_CAN,   NULL);
    ok &= xTaskCreate(imu_task,   "imu",   APP_TASK_STACK_IMU,   NULL,
                      APP_TASK_PRIO_IMU,   NULL);

    return (ok == pdPASS) ? 0 : -1;
}

/*------------------------------- 内核钩子 ---------------------------------*/

/**
 * @brief  栈溢出钩子（configCHECK_FOR_STACK_OVERFLOW = 2）。
 * @note   调试时在这里下断点；`taskGET_CURRENT_TASK_NAME` 请用调试器看
 *         pxCurrentTCB->pcTaskName。生产上直接刹车，避免带着坏栈继续跑。
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;

    /* 安全兜底：电机刹车（IN1=IN2=1、nSLEEP 保持 1），伺服停止。 */
    (void)bsp_motor_set_output(BSP_MOTOR_BRAKE);

    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/**
 * @brief  堆申请失败钩子（configUSE_MALLOC_FAILED_HOOK = 1）。
 * @note   典型原因：configTOTAL_HEAP_SIZE 太小或任务栈开太大。
 */
void vApplicationMallocFailedHook(void)
{
    (void)bsp_motor_set_output(BSP_MOTOR_BRAKE);

    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}
