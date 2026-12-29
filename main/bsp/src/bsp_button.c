#include <stddef.h>
#include <string.h>
#include "main.h"
#include "bsp_button.h"
#include "bsp_port.h"

#define BUTTON_DEBOUNCE_MS 20u
#define BUTTON_LONG_MS     800u
#define BUTTON_QUEUE_SIZE  4u

typedef struct {
    uint8_t initialized;
    uint8_t active_low;
    uint8_t candidate;
    uint8_t stable;
    uint8_t armed;
    uint8_t long_sent;
    uint8_t head;
    uint8_t tail;
    uint32_t changed_ms;
    uint32_t pressed_ms;
    uint32_t dropped;
    bsp_btn_event_t events[BUTTON_QUEUE_SIZE];
} button_t;

static button_t s_buttons[BSP_BUTTON_COUNT];

static uint8_t read_pin(int id, uint8_t active_low)
{
    GPIO_PinState level;
    if (id == BSP_BUTTON_MODE1) {
        level = HAL_GPIO_ReadPin(MODE_BTN1_GPIO_Port, MODE_BTN1_Pin);
    } else if (id == BSP_BUTTON_MODE2) {
        level = HAL_GPIO_ReadPin(MODE_BTN2_GPIO_Port, MODE_BTN2_Pin);
    } else {
        level = HAL_GPIO_ReadPin(BUTTON_PANEL_GPIO_Port, BUTTON_PANEL_Pin);
    }
    return active_low ? level == GPIO_PIN_RESET : level == GPIO_PIN_SET;
}

static void post_event(button_t *button, bsp_btn_event_t event)
{
    if ((uint8_t)(button->head - button->tail) >= BUTTON_QUEUE_SIZE) {
        button->dropped++;
        return;
    }
    button->events[button->head % BUTTON_QUEUE_SIZE] = event;
    button->head++;
}

int bsp_button_init(int id, int active_low)
{
    button_t *button;
    GPIO_InitTypeDef gpio = {0};
    GPIO_TypeDef *port;
    if (id < 0 || id >= BSP_BUTTON_COUNT || (active_low != 0 && active_low != 1)) {
        return BSP_EINVAL;
    }
    button = &s_buttons[id];
    port = id == BSP_BUTTON_MODE1 ? MODE_BTN1_GPIO_Port :
        (id == BSP_BUTTON_MODE2 ? MODE_BTN2_GPIO_Port : BUTTON_PANEL_GPIO_Port);
    gpio.Pin = id == BSP_BUTTON_MODE1 ? MODE_BTN1_Pin :
        (id == BSP_BUTTON_MODE2 ? MODE_BTN2_Pin : BUTTON_PANEL_Pin);
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = active_low ? GPIO_PULLUP : GPIO_PULLDOWN;
    HAL_GPIO_Init(port, &gpio);
    memset(button, 0, sizeof(*button));
    button->active_low = (uint8_t)active_low;
    button->candidate = read_pin(id, button->active_low);
    button->stable = button->candidate;
    button->armed = !button->stable;
    button->changed_ms = bsp_port_millis();
    button->initialized = 1u;
    return BSP_OK;
}

void bsp_button_step(void)
{
    int id;
    uint32_t now_ms = bsp_port_millis();
    uint8_t raw;
    button_t *button;
    for (id = 0; id < BSP_BUTTON_COUNT; id++) {
        button = &s_buttons[id];
        if (!button->initialized) {
            continue;
        }
        raw = read_pin(id, button->active_low);
        if (raw != button->candidate) {
            button->candidate = raw;
            button->changed_ms = now_ms;
        }
        if (button->candidate != button->stable &&
            (uint32_t)(now_ms - button->changed_ms) >= BUTTON_DEBOUNCE_MS) {
            button->stable = button->candidate;
            if (button->stable) {
                button->pressed_ms = now_ms;
                button->long_sent = 0u;
                if (button->armed) {
                    post_event(button, BSP_BTN_PRESS);
                }
            } else {
                if (button->armed && !button->long_sent) {
                    post_event(button, (uint32_t)(now_ms - button->pressed_ms) >= BUTTON_LONG_MS
                        ? BSP_BTN_LONG : BSP_BTN_SHORT);
                }
                button->armed = 1u;
            }
        }
        if (button->stable && button->candidate && button->armed && !button->long_sent &&
            (uint32_t)(now_ms - button->pressed_ms) >= BUTTON_LONG_MS) {
            post_event(button, BSP_BTN_LONG);
            button->long_sent = 1u;
        }
    }
}

int bsp_button_poll(int id, bsp_btn_event_t *event)
{
    button_t *button;
    if (id < 0 || id >= BSP_BUTTON_COUNT || event == NULL) {
        return BSP_EINVAL;
    }
    button = &s_buttons[id];
    if (!button->initialized) {
        return BSP_ENODEV;
    }
    if (button->head == button->tail) {
        return BSP_ETIMEOUT;
    }
    *event = button->events[button->tail % BUTTON_QUEUE_SIZE];
    button->tail++;
    return BSP_OK;
}

int bsp_button_is_pressed(int id)
{
    if (id < 0 || id >= BSP_BUTTON_COUNT) {
        return BSP_EINVAL;
    }
    return s_buttons[id].initialized ? s_buttons[id].stable : BSP_ENODEV;
}

uint32_t bsp_button_dropped(int id)
{
    return id >= 0 && id < BSP_BUTTON_COUNT ? s_buttons[id].dropped : 0u;
}
