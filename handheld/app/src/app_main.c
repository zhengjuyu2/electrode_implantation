#include "app_main.h"

#include "app_config.h"
#include "app_can.h"
#include "app_force.h"
#include "app_imu.h"
#include "app_system.h"
#include "bsp_board.h"

static uint32_t s_last_ms;

void app_main_init(void)
{
    uint32_t now;

    (void)bsp_board_init();
    now = bsp_millis();
    (void)app_imu_init(now);
    (void)app_system_init(now);
    s_last_ms = now;
}

void app_main_loop(void)
{
    uint32_t now = bsp_millis();

    if ((uint32_t)(now - s_last_ms) < APP_CTRL_PERIOD_MS) {
        app_can_step(now);
        bsp_delay_ms(1u);
        return;
    }
    s_last_ms += APP_CTRL_PERIOD_MS;
    if ((uint32_t)(now - s_last_ms) >= APP_CTRL_PERIOD_MS) {
        s_last_ms = now;
    }

    app_imu_step(now);
    app_force_step(bsp_millis());
    now = bsp_millis();
    app_can_step(now);
    app_system_step(now);
}
