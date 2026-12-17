#include "motor.h"
#include "ffb_wheel.h"
#include "driver/ledc.h"

/* BTS7960 H-bridge: RPWM (GPIO10, LEDC ch0), LPWM (GPIO11, LEDC ch1).
   10-bit LEDC at 20 kHz; duty values 0..PWM_MAX (999) fit in 0..1023.      */

#define MOTOR_MODE  LEDC_LOW_SPEED_MODE
#define MOTOR_CH_R  LEDC_CHANNEL_0
#define MOTOR_CH_L  LEDC_CHANNEL_1

static void set_duty(ledc_channel_t ch, uint32_t duty)
{
    ledc_set_duty(MOTOR_MODE, ch, duty);
    ledc_update_duty(MOTOR_MODE, ch);
}

void Motor_Init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode      = MOTOR_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer);

    ledc_channel_config_t ch = {0};
    ch.speed_mode = MOTOR_MODE;
    ch.timer_sel  = LEDC_TIMER_0;
    ch.intr_type  = LEDC_INTR_DISABLE;
    ch.duty       = 0;
    ch.hpoint     = 0;

    ch.channel  = MOTOR_CH_R;
    ch.gpio_num = PIN_MOTOR_RPWM;
    ledc_channel_config(&ch);

    ch.channel  = MOTOR_CH_L;
    ch.gpio_num = PIN_MOTOR_LPWM;
    ledc_channel_config(&ch);

    Motor_Stop();
}

void Motor_Set(int32_t value, uint8_t max_pct)
{
    if (max_pct > 100) max_pct = 100;

    int32_t ceiling = (PWM_MAX * max_pct) / 100;
    if (value >  ceiling) value =  ceiling;
    if (value < -ceiling) value = -ceiling;

    if (value > 0) {
        set_duty(MOTOR_CH_R, (uint32_t)value);
        set_duty(MOTOR_CH_L, 0);
    } else if (value < 0) {
        set_duty(MOTOR_CH_R, 0);
        set_duty(MOTOR_CH_L, (uint32_t)(-value));
    } else {
        Motor_Stop();
    }
}

void Motor_Stop(void)
{
    set_duty(MOTOR_CH_R, 0);
    set_duty(MOTOR_CH_L, 0);
}
