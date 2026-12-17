#include "encoder.h"
#include "encoder_hw.h"
#include "config.h"
#include "ffb_wheel.h"

static int64_t s_center        = 0;   /* hardware count at wheel center       */
static float   s_deg_per_count = 0.0f;

/* ── Init quadrature decoder on GPIO39 (A) / GPIO40 (B) ─────────────────── */
void Encoder_Init(uint16_t ppr)
{
    /* full rotation = 360 deg, encoder gives ppr*4 counts (4x quadrature)  */
    if (ppr == 0) ppr = 600;
    s_deg_per_count = 360.0f / (float)((uint32_t)ppr * 4U);

    EncoderHW_Begin(PIN_ENC_A, PIN_ENC_B);
    s_center = 0;
}

/* ── Set current position as center ─────────────────────────────────────── */
void Encoder_SetCenter(void)
{
    s_center = EncoderHW_GetCount();
}

/* ── Signed count relative to center ────────────────────────────────────── */
int32_t Encoder_GetCount(void)
{
    return (int32_t)(EncoderHW_GetCount() - s_center);
}

/* ── Wheel angle in degrees ─────────────────────────────────────────────── */
float Encoder_GetAngle(void)
{
    float angle = (float)Encoder_GetCount() * s_deg_per_count;

    if (g_cfg.steer_invert) angle = -angle;

    float dz = (float)g_cfg.center_deadzone;
    if (angle > -dz && angle < dz) angle = 0.0f;

    float limit = (float)g_cfg.wheel_range / 2.0f;
    if (angle >  limit) angle =  limit;
    if (angle < -limit) angle = -limit;

    return angle;
}
