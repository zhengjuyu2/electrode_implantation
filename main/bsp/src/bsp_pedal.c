#include <stddef.h>
#include <string.h>
#include "adc.h"
#include "bsp_pedal.h"
#include "bsp_port.h"

#define PEDAL_SAMPLE_PERIOD_MS 5u
#define PEDAL_DEBOUNCE_MS      20u
#define PEDAL_ADC_TIMEOUT_MS   10u

typedef struct {
    uint8_t candidate;
    uint8_t stable;
    uint8_t released;
    uint32_t changed_ms;
} pedal_input_t;

static uint8_t s_initialized;
static uint8_t s_sampled;
static bsp_pedal_sample_t s_sample;
static bsp_pedal_config_t s_config;
static pedal_input_t s_inputs[3];
static uint32_t s_adc_pair;
static volatile uint8_t s_adc_ready;
static volatile uint8_t s_adc_error;
static volatile uint32_t s_adc_completed_ms;
static uint8_t s_adc_pending;
static uint32_t s_adc_started_ms;
static uint32_t s_next_sample_ms;

static void invalidate(void)
{
    unsigned int index;
    memset(&s_sample, 0, sizeof(s_sample));
    memset(s_inputs, 0, sizeof(s_inputs));
    for (index = 0u; index < 3u; index++) {
        s_inputs[index].candidate = 1u;
        s_inputs[index].stable = 1u;
    }
    s_sampled = 0u;
}

int bsp_pedal_init(const bsp_pedal_config_t *config)
{
    GPIO_InitTypeDef gpio = {0};
    if (config == NULL || s_initialized ||
        config->pedal1_press_adc >= config->pedal1_release_adc ||
        config->pedal3_press_adc >= config->pedal3_release_adc ||
        config->pedal1_release_adc > 4095u || config->pedal3_release_adc > 4095u) {
        return BSP_EINVAL;
    }
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {
        return BSP_EBUS;
    }
    s_config = *config;
    invalidate();
    s_adc_ready = 0u;
    s_adc_error = 0u;
    s_adc_pending = 0u;
    s_next_sample_ms = bsp_port_millis();
    s_initialized = 1u;
    return BSP_OK;
}

static uint8_t analog_pressed(uint16_t value, uint16_t press,
                              uint16_t release, uint8_t previous)
{
    if (value <= press) {
        return 1u;
    }
    if (value >= release) {
        return 0u;
    }
    return previous;
}

static void update_input(pedal_input_t *input, uint8_t pressed, uint32_t now_ms)
{
    if (pressed != input->candidate) {
        input->candidate = pressed;
        input->changed_ms = now_ms;
    }
    if ((uint32_t)(now_ms - input->changed_ms) >= PEDAL_DEBOUNCE_MS) {
        input->stable = input->candidate;
        if (!input->stable) {
            input->released = 1u;
        }
    }
}

static void update_sample(uint32_t now_ms)
{
    uint16_t pedal1_adc = (uint16_t)s_adc_pair;
    uint16_t pedal3_adc = (uint16_t)(s_adc_pair >> 16);
    uint8_t pedal1 = analog_pressed(pedal1_adc, s_config.pedal1_press_adc,
        s_config.pedal1_release_adc, s_inputs[0].candidate);
    uint8_t pedal2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET;
    uint8_t pedal3 = analog_pressed(pedal3_adc, s_config.pedal3_press_adc,
        s_config.pedal3_release_adc, s_inputs[2].candidate);
    update_input(&s_inputs[0], pedal1, now_ms);
    update_input(&s_inputs[1], pedal2, now_ms);
    update_input(&s_inputs[2], pedal3, now_ms);
    s_sample.pedal1_pressed = s_inputs[0].stable;
    s_sample.pedal2_pressed = s_inputs[1].stable;
    s_sample.pedal3_pressed = s_inputs[2].stable;
    s_sample.pedal1_adc = pedal1_adc;
    s_sample.pedal3_adc = pedal3_adc;
    s_sample.state_valid = s_inputs[0].released && s_inputs[1].released &&
        s_inputs[2].released;
    s_sample.sampled_ms = s_adc_completed_ms;
    s_sampled = 1u;
}

int bsp_pedal_step(void)
{
    uint32_t now_ms = bsp_port_millis();
    if (!s_initialized) {
        return BSP_ENODEV;
    }
    if (s_sampled && (uint32_t)(now_ms - s_sample.sampled_ms) >= BSP_PEDAL_STALE_MS) {
        invalidate();
    }
    if (s_adc_pending) {
        if (s_adc_error || (!s_adc_ready &&
            (uint32_t)(now_ms - s_adc_started_ms) >= PEDAL_ADC_TIMEOUT_MS)) {
            (void)HAL_ADC_Stop_DMA(&hadc1);
            s_adc_pending = 0u;
            s_adc_ready = 0u;
            s_adc_error = 0u;
            invalidate();
            s_next_sample_ms = now_ms + PEDAL_SAMPLE_PERIOD_MS;
            return BSP_EBUS;
        }
        if (!s_adc_ready) {
            return BSP_EBUSY;
        }
        s_adc_pending = 0u;
        s_adc_ready = 0u;
        if (HAL_ADC_Stop_DMA(&hadc1) != HAL_OK) {
            invalidate();
            s_next_sample_ms = now_ms + PEDAL_SAMPLE_PERIOD_MS;
            return BSP_EBUS;
        }
        if ((uint32_t)(now_ms - s_adc_completed_ms) >= BSP_PEDAL_STALE_MS) {
            invalidate();
        } else {
            update_sample(now_ms);
        }
    }
    if ((int32_t)(now_ms - s_next_sample_ms) < 0) {
        return BSP_OK;
    }
    s_next_sample_ms = now_ms + PEDAL_SAMPLE_PERIOD_MS;
    s_adc_started_ms = now_ms;
    s_adc_error = 0u;
    s_adc_ready = 0u;
    if (HAL_ADC_Start_DMA(&hadc1, &s_adc_pair, 2u) != HAL_OK) {
        (void)HAL_ADC_Stop_DMA(&hadc1);
        invalidate();
        return BSP_EBUS;
    }
    s_adc_pending = 1u;
    return BSP_OK;
}

int bsp_pedal_read(bsp_pedal_sample_t *sample)
{
    if (sample == NULL) {
        return BSP_EINVAL;
    }
    if (s_sampled && (uint32_t)(bsp_port_millis() - s_sample.sampled_ms)
        >= BSP_PEDAL_STALE_MS) {
        invalidate();
    }
    *sample = s_sample;
    return s_initialized && s_sampled ? BSP_OK : BSP_ENODEV;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *adc)
{
    if (adc == &hadc1) {
        s_adc_completed_ms = bsp_port_millis();
        s_adc_ready = 1u;
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *adc)
{
    if (adc == &hadc1) {
        s_adc_error = 1u;
    }
}
