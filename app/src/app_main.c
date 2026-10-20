/**
 * @file    app_main.c
 * @brief   app 层入口：初始化 + 裸机 10 ms 主循环。
 *
 * 调度模型：**单个 `while (1)` 主循环，没有 RTOS**。
 *
 *   每一拍（10 ms）顺序执行：
 *     app_force_step()   ── 力采样 → 中值 → 去皮/阈值 → 投事件
 *     app_system_step()  ── 从控状态机（唯一执行者）
 *     app_can_step()     ── CAN 收发（协议层，100 Hz 上报 STATUS/HEARTBEAT）
 *     app_imu_step()     ── IMU 采样（空实现；重力补偿待启用）
 *
 * 为什么不用 RTOS：四个阶段周期相同、全都非阻塞，一拍最坏约 2 ms，而时延最紧的
 * 力判据窗口是 30 ms（连续 3 拍）。抢占调度在这里没有收益，反而把"栈/优先级/
 * 临界区"这些静默故障面引入给接手的人。
 *
 * 并发约定（裸机单线程，全部天然成立，写在这里是给以后想加中断的人看）：
 *   - `app_system_step()` 只在主循环里调用，其他地方禁止调用；
 *   - `app_force_step()` 里投事件用 `app_system_post()`，在中断里也可以投
 *     （单生产者单消费者环，写入是单字操作）。
 */
#include "app_main.h"

#include "app_config.h"
#include "app_force.h"
#include "app_imu.h"
#include "app_system.h"
#include "bsp_board.h"

 
/** 上一次执行四个 step 的时刻（ms）。 */
static uint32_t s_last_ms;

void app_main_init(void)
{
    (void)bsp_board_init();

    uint32_t now = bsp_millis();
    (void)app_system_init(now);

    s_last_ms = now;
    /* 重力补偿是力判据的一部分，但当前 APP_IMU_ENABLE == 0：空实现返回 BSP_ENOTSUP，
       不改变任何行为。启用后这里会做自检，失败则 app_force 上报 SELFTEST 故障。 */
#if APP_IMU_ENABLE
    (void)app_imu_init(now);
#endif
}

void app_main_loop(void)
{
    uint32_t now = bsp_millis();

    if ((uint32_t)(now - s_last_ms) < APP_CTRL_PERIOD_MS) {
        /* 还没到下一拍。让出 1 ms 再回来问，避免 while (1) 空转烧 CPU；
           代价是节拍抖动最多 1 ms，对 10 ms 周期和 30 ms 判据都无关紧要。 */
        bsp_delay_ms(1u);
        return;
    }

    /* 按绝对时刻累加，而不是 s_last = now：否则每拍里四个 step 的执行时间会被
       算进周期，实际周期就从 10 ms 漂到 10~12 ms。落后两拍以上（某一拍被长时间
       阻塞）时直接重新对齐，不补跑。 */
    s_last_ms += APP_CTRL_PERIOD_MS;
    if ((uint32_t)(now - s_last_ms) >= APP_CTRL_PERIOD_MS) {
        s_last_ms = now;
    }

    app_force_step(now);
    app_system_step(now);
    app_can_step(now);
    app_imu_step(now);
}

