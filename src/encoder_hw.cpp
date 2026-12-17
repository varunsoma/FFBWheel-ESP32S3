#include "encoder_hw.h"
#include <ESP32Encoder.h>   /* madhephaestus/ESP32Encoder: PCNT, 64-bit count */

static ESP32Encoder s_enc;

extern "C" void EncoderHW_Begin(int pin_a, int pin_b)
{
    ESP32Encoder::useInternalWeakPullResistors = puType::up;
    s_enc.attachFullQuad(pin_a, pin_b);   /* full quadrature = 4 counts per PPR */
    s_enc.clearCount();
}

extern "C" int64_t EncoderHW_GetCount(void)
{
    return (int64_t)s_enc.getCount();
}
