/*
 * FreeRTOS V202212.01 内核配置 —— STM32G431CBT6 / Cortex-M4F / 144 MHz / Keil AC5
 *
 * 时基说明（重要）：
 *   HAL 的 1 ms 时基改用 TIM6（见 Core/Src/stm32g4xx_hal_timebase_tim.c），
 *   SysTick 完全让给 FreeRTOS。因此 stm32g4xx_it.c 里必须**删掉**生成器给的
 *   SVC_Handler / PendSV_Handler / SysTick_Handler 三个空壳，否则与 port.c
 *   里的同名强符号冲突（本文件末尾把三个名字映射到 port.c 的实现）。
 *
 * 中断优先级约束：
 *   configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5 —— 优先级数值 < 5 的 ISR
 *   禁止调用任何 FreeRTOS API（xxxFromISR 也不行）。当前工程的外设中断
 *   （USART3 / FDCAN1 / EXTI）都没开，将来开的时候优先级请给 5 及以下数值。
 *
 * CubeMX 重新生成后需要人工恢复的项：
 *   1. stm32g4xx_it.c：三个空壳 handler 删掉、TIM6_DAC_IRQHandler 补回来。
 *   2. System Clock Configuration 页把 Timebase Source 选成 TIM6（这样生成器
 *      本来就不会再给 SysTick_Handler，且会自己生成时基文件）。
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
    #include <stdint.h>
    extern uint32_t SystemCoreClock;
#endif

#define configUSE_PREEMPTION                        1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION     1
#define configUSE_TICKLESS_IDLE                     0
#define configUSE_IDLE_HOOK                         0
#define configUSE_TICK_HOOK                         0

/* 144 MHz SYSCLK，1 ms 节拍 */
#define configCPU_CLOCK_HZ                          (SystemCoreClock)
#define configTICK_RATE_HZ                          ((TickType_t)1000)

#define configMAX_PRIORITIES                        7
#define configMINIMAL_STACK_SIZE                    ((uint16_t)128)

/* G431CB 只有 32 KB SRAM：堆给 10 KB，剩下的留给 HAL 句柄/缓冲/主栈。 */
#define configTOTAL_HEAP_SIZE                       ((size_t)(10 * 1024))
#define configMAX_TASK_NAME_LEN                     12
#define configUSE_16_BIT_TICKS                      0
#define configIDLE_SHOULD_YIELD                     1
#define configUSE_TASK_NOTIFICATIONS                1
#define configUSE_MUTEXES                           1
#define configUSE_RECURSIVE_MUTEXES                 1
#define configUSE_COUNTING_SEMAPHORES               1
#define configQUEUE_REGISTRY_SIZE                   0
#define configUSE_QUEUE_SETS                        0
#define configUSE_TIME_SLICING                      1
#define configUSE_NEWLIB_REENTRANT                  0
#define configENABLE_BACKWARD_COMPATIBILITY         0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS     0
#define configUSE_APPLICATION_TASK_TAG              0

/* 调试辅助：栈溢出检查打开（2 = 填 0xA5 模式检查），malloc 失败钩子打开。 */
#define configCHECK_FOR_STACK_OVERFLOW              2
#define configUSE_MALLOC_FAILED_HOOK                1
#define configUSE_TRACE_FACILITY                    0
#define configGENERATE_RUN_TIME_STATS               0
#define configUSE_STATS_FORMATTING_FUNCTIONS        0

/* 软件定时器：本版没用到，但保留以便将来做超时兜底（占用约 1 KB 堆）。 */
#define configUSE_TIMERS                            1
#define configTIMER_TASK_PRIORITY                   (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH                    5
#define configTIMER_TASK_STACK_DEPTH                ((uint16_t)128)

#define configSUPPORT_STATIC_ALLOCATION             0
#define configSUPPORT_DYNAMIC_ALLOCATION            1

/* API 裁剪：只保留 app 层用得到的。 */
#define INCLUDE_vTaskPrioritySet                    1
#define INCLUDE_uxTaskPriorityGet                   1
#define INCLUDE_vTaskDelete                         1
#define INCLUDE_vTaskSuspend                        1
#define INCLUDE_vTaskDelayUntil                     1
#define INCLUDE_vTaskDelay                          1
#define INCLUDE_eTaskGetState                       1
#define INCLUDE_xTaskGetCurrentTaskHandle           1
#define INCLUDE_uxTaskGetStackHighWaterMark         1
#define INCLUDE_xTimerPendFunctionCall              0

/* Cortex-M4 优先级位宽与内核中断优先级。 */
#ifdef __NVIC_PRIO_BITS
    #define configPRIO_BITS                         __NVIC_PRIO_BITS
#else
    #define configPRIO_BITS                         4
#endif

#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5

#define configKERNEL_INTERRUPT_PRIORITY \
    (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* 三个异常向量交给 port.c（stm32g4xx_it.c 里对应的空壳必须删掉）。 */
#define xPortPendSVHandler                          PendSV_Handler
#define vPortSVCHandler                             SVC_Handler
#define xPortSysTickHandler                         SysTick_Handler

#ifndef __IAR_SYSTEMS_ASM__
    #define configASSERT(x) \
        if ((x) == 0) { taskDISABLE_INTERRUPTS(); for (;;) { } }
#endif

#endif /* FREERTOS_CONFIG_H */
