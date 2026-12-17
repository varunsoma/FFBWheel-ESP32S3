#include "adc_input.h"
#include "config.h"
#include "inputs.h"
#include "esp_adc/adc_oneshot.h"

/* ADC DMA result buffer */
volatile uint16_t g_adc[ADC_CHANNELS];

/* ADC1 channels for GPIO4..GPIO9 (ADC1_CH3..CH8) */
static adc_oneshot_unit_handle_t s_adc1;
static const adc_channel_t s_adc_chan[ADC_CHANNELS] = {
    ADC_CHANNEL_3, ADC_CHANNEL_4, ADC_CHANNEL_5,
    ADC_CHANNEL_6, ADC_CHANNEL_7, ADC_CHANNEL_8,
};

/* Sample every pot into g_adc[] (replaces the STM32 DMA scan)           */
static void adc_sample_all(void)
{
    for (uint8_t i = 0; i < ADC_CHANNELS; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc1, s_adc_chan[i], &raw) == ESP_OK) {
            g_adc[i] = (uint16_t)raw;
        }
    }
}

/* ── Two-stage filter ────────────────────────────────────────────────────── */
/* Stage 1: EMA with configurable shift (alpha = 1/2^shift)
   Stage 2: Hysteresis — output only updates when change > threshold        */
#define ADC_HYSTERESIS  3

static uint32_t s_filtered[ADC_CHANNELS];
static uint16_t s_output[ADC_CHANNELS];
static uint8_t  s_filter_init = 0;

/* Map filter_strength (0-3) to EMA shift (0=no filter, 3=heavy)           */
static uint8_t get_ema_shift(void)
{
    switch (g_cfg.filter_strength) {
        case 0:  return 0;   /* off — pass through raw                      */
        case 1:  return 3;   /* light  — alpha = 1/8,  ~8ms lag             */
        case 3:  return 6;   /* heavy  — alpha = 1/64, ~64ms lag            */
        default: return 5;   /* medium — alpha = 1/32, ~32ms lag (default)  */
    }
}

void ADC_Filter_Update(void)
{
    adc_sample_all();
    uint8_t shift = get_ema_shift();

    if (!s_filter_init) {
        for (uint8_t i = 0; i < ADC_CHANNELS; i++) {
            s_filtered[i] = (uint32_t)g_adc[i] << (shift ? shift : 1);
            s_output[i]   = g_adc[i];
        }
        s_filter_init = 1;
        return;
    }

    for (uint8_t i = 0; i < ADC_CHANNELS; i++) {
        uint32_t raw = (uint32_t)g_adc[i];

        if (shift == 0) {
            /* Filter off — use raw directly, still apply hysteresis       */
            s_filtered[i] = raw << 1;
        } else {
            s_filtered[i] = s_filtered[i]
                            - (s_filtered[i] >> shift)
                            + raw;
        }

        uint16_t ema_val = (uint16_t)(s_filtered[i] >> (shift ? shift : 1));
        int32_t  delta   = (int32_t)ema_val - (int32_t)s_output[i];
        if (delta < 0) delta = -delta;
        if (delta > ADC_HYSTERESIS || shift == 0)
            s_output[i] = ema_val;
    }
}

static inline uint16_t adc_filtered(uint8_t ch)
{
    return s_output[ch];
}

uint16_t ADC_GetRawFiltered(uint8_t ch)
{
    return (ch < ADC_CHANNELS) ? adc_filtered(ch) : 0;
}

/* ── Init ────────────────────────────────────────────────────────────────── */
void ADC_Input_Init(void)
{
    adc_oneshot_unit_init_cfg_t unit = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    adc_oneshot_new_unit(&unit, &s_adc1);

    /* 12 dB attenuation covers the 0..3.1 V range of a pot fed from 3.3 V */
    adc_oneshot_chan_cfg_t chan = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    for (uint8_t i = 0; i < ADC_CHANNELS; i++) {
        adc_oneshot_config_channel(s_adc1, s_adc_chan[i], &chan);
    }
}

uint16_t ADC_GetRaw(uint8_t ch)
{
    return (ch < ADC_CHANNELS) ? g_adc[ch] : 0;
}

/* ── 5-point custom curve interpolation ─────────────────────────────────── */
/* pts[5]: output% at input 0,25,50,75,100%.
   Linearly interpolates between the 5 control points.                      */
static float apply_custom_curve(float norm, const uint8_t *pts)
{
    /* norm is 0.0-1.0, map to segment index 0-3                           */
    float scaled = norm * 4.0f;   /* 4 segments between 5 points           */
    int   seg    = (int)scaled;
    if (seg >= 4) return (float)pts[4] / 100.0f;
    if (seg <  0) return (float)pts[0] / 100.0f;

    float t  = scaled - (float)seg;
    float y0 = (float)pts[seg]     / 100.0f;
    float y1 = (float)pts[seg + 1] / 100.0f;
    return y0 + (y1 - y0) * t;
}

/* ── Pedal axis processing ───────────────────────────────────────────────── */
static int16_t apply_pedal_curve(uint16_t raw, uint16_t cal_min,
                                  uint16_t cal_max, const uint8_t *pts,
                                  uint8_t curve_mode)
{
    if (cal_max <= cal_min) return 0;

    if (raw < cal_min) raw = cal_min;
    if (raw > cal_max) raw = cal_max;

    float norm = (float)(raw - cal_min) / (float)(cal_max - cal_min);

    switch (curve_mode) {
        case 0: norm = apply_custom_curve(norm, pts); break; /* custom pts  */
        case 2: norm = norm * norm;                   break; /* square      */
        case 3: norm = norm * norm * norm;            break; /* cubic       */
        default: break;                                       /* linear      */
    }

    return (int16_t)(norm * 32767.0f);
}

int16_t ADC_GetAxis(uint8_t axis)
{
    uint16_t raw = adc_filtered(axis);
    switch (axis) {
        case ADC_IDX_STEER:  return 0;
        case ADC_IDX_THR:
            return apply_pedal_curve(raw, g_cfg.thr_min, g_cfg.thr_max,
                                     g_cfg.thr_pts, g_cfg.thr_curve);
        case ADC_IDX_BRAKE:
            return apply_pedal_curve(raw, g_cfg.brake_min, g_cfg.brake_max,
                                     g_cfg.brake_pts, g_cfg.brake_curve);
        case ADC_IDX_CLUTCH:
            return apply_pedal_curve(raw, g_cfg.clutch_min, g_cfg.clutch_max,
                                     g_cfg.clutch_pts, g_cfg.clutch_curve);
        default: return 0;
    }
}

/* ── Steering angle (degrees) ────────────────────────────────────────────── */
float ADC_GetWheelAngle(void)
{
    uint16_t raw = adc_filtered(ADC_IDX_STEER);

    uint16_t mn = g_cfg.steer_min;
    uint16_t mx = g_cfg.steer_max;
    uint16_t ct = g_cfg.steer_center;

    if (raw < mn) raw = mn;
    if (raw > mx) raw = mx;

    uint16_t range_right = (mx > ct) ? (mx - ct) : 1;
    uint16_t range_left  = (ct > mn) ? (ct - mn) : 1;

    float pot_angle;
    if (raw >= ct) {
        pot_angle = (float)(raw - ct) / (float)range_right
                    * (g_cfg.pot_degrees / 2.0f);
    } else {
        pot_angle = -((float)(ct - raw) / (float)range_left)
                    * (g_cfg.pot_degrees / 2.0f);
    }

    float wheel_angle = pot_angle * g_cfg.pulley_ratio;

    if (g_cfg.steer_invert) wheel_angle = -wheel_angle;

    float dz = (float)g_cfg.center_deadzone;
    if (wheel_angle > -dz && wheel_angle < dz) wheel_angle = 0.0f;

    return wheel_angle;
}

/* ── Gear detection ──────────────────────────────────────────────────────── */
Gear_t ADC_GetGear(void)
{
    uint16_t x = adc_filtered(ADC_IDX_SHFT_X);
    uint16_t y = adc_filtered(ADC_IDX_SHFT_Y);

    uint8_t left   = (x < g_cfg.shft_x_left);
    uint8_t right  = (x > g_cfg.shft_x_right);
    uint8_t center = (!left && !right);
    uint8_t fwd    = (y > g_cfg.shft_y_fwd);
    uint8_t rev    = (y < g_cfg.shft_y_rev);
    uint8_t rev_sw = Inputs_ReverseSwitchPressed();

    if (center && !fwd && !rev) return GEAR_N;
    if (fwd && left)   return rev_sw ? GEAR_R : GEAR_1;
    if (rev  && left)   return GEAR_2;
    if (fwd  && center) return GEAR_3;
    if (rev  && center) return GEAR_4;
    if (fwd  && right)  return GEAR_5;
    if (rev  && right)  return GEAR_6;
    return GEAR_N;
}
