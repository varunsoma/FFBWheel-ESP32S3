#include "inputs.h"
#include "ffb_wheel.h"
#include "driver/gpio.h"

/* Button n (0..7) on these GPIOs; bit n of Inputs_ReadButtons() = button n+1 */
static const int s_btn_pins[8] = { 12, 13, 14, 15, 16, 17, 18, 21 };

void Inputs_Init(void)
{
    uint64_t mask = (1ULL << PIN_REVERSE);
    for (int i = 0; i < 8; i++) mask |= (1ULL << s_btn_pins[i]);

    gpio_config_t in = {0};
    in.pin_bit_mask = mask;
    in.mode         = GPIO_MODE_INPUT;
    in.pull_up_en   = GPIO_PULLUP_ENABLE;
    in.pull_down_en = GPIO_PULLDOWN_DISABLE;
    in.intr_type    = GPIO_INTR_DISABLE;
    gpio_config(&in);

    gpio_config_t led = {0};
    led.pin_bit_mask = (1ULL << PIN_LED);
    led.mode         = GPIO_MODE_OUTPUT;
    led.pull_up_en   = GPIO_PULLUP_DISABLE;
    led.pull_down_en = GPIO_PULLDOWN_DISABLE;
    led.intr_type    = GPIO_INTR_DISABLE;
    gpio_config(&led);
    gpio_set_level(PIN_LED, 0);
}

uint8_t Inputs_ReadButtons(void)
{
    uint8_t mask = 0;
    for (int b = 0; b < 8; b++) {
        if (gpio_get_level(s_btn_pins[b]) == 0) mask |= (uint8_t)(1U << b);
    }
    return mask;
}

uint8_t Inputs_ReverseSwitchPressed(void)
{
    return (gpio_get_level(PIN_REVERSE) == 0) ? 1 : 0;
}

void Inputs_ToggleLED(void)
{
    static int s_level = 0;
    s_level = !s_level;
    gpio_set_level(PIN_LED, s_level);
}
