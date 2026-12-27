//
//

#include "LED.h"

#include "main.h"

enum {
    LED_MAX_BRIGHTNESS = 100,
    LED_BREATH_HALF_PERIOD_MS = 1000
};

static uint8_t last_light_level = LED_MAX_BRIGHTNESS;

static void set_brightness(uint8_t light_level)
{
    const uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(&htim17) + 1U;
    const uint32_t on_counts = period_counts * light_level / LED_MAX_BRIGHTNESS;
    __HAL_TIM_SET_COMPARE(&htim17, TIM_CHANNEL_1, on_counts);
}

/* TIM17 and PD1 are configured by MX_TIM17_Init() before calling LED_Init(). */
void LED_Init(void)
{
    LED_Off();
    if (HAL_TIM_PWM_Start(&htim17, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }
}

void LED_On(uint8_t light_level)
{
    const uint8_t brightness = light_level > LED_MAX_BRIGHTNESS
                                ? LED_MAX_BRIGHTNESS : light_level;
    if (brightness != 0U)
    {
        last_light_level = brightness;
    }
    set_brightness(brightness);
}

void LED_Off(void)
{
    set_brightness(0U);
}

void LED_Toggle(void)
{
    if (__HAL_TIM_GET_COMPARE(&htim17, TIM_CHANNEL_1) == 0U)
    {
        set_brightness(last_light_level);
    }
    else
    {
        LED_Off();
    }
}

void LED_breath(void)
{
    const uint32_t cycle_ms = 2U * LED_BREATH_HALF_PERIOD_MS;
    const uint32_t phase_ms = HAL_GetTick() % cycle_ms;
    const uint32_t ramp_ms = phase_ms <= LED_BREATH_HALF_PERIOD_MS
                             ? phase_ms : cycle_ms - phase_ms;
    set_brightness((uint8_t)(ramp_ms * LED_MAX_BRIGHTNESS / LED_BREATH_HALF_PERIOD_MS));
}
