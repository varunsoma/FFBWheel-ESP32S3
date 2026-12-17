#ifndef ENCODER_HW_H
#define ENCODER_HW_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Quadrature decoder backed by the ESP32 PCNT peripheral (4x counting). */
void    EncoderHW_Begin(int pin_a, int pin_b);
int64_t EncoderHW_GetCount(void);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_HW_H */
