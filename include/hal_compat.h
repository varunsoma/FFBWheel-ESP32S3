#ifndef HAL_COMPAT_H
#define HAL_COMPAT_H

/* Drop-in replacement for the STM32 HAL tick used by the portable app code
 * (ffb_engine.c, serial_cmd.c, failsafe.c). Returns milliseconds since boot. */

#include <stdint.h>
#include "esp_timer.h"

static inline uint32_t HAL_GetTick(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

#endif /* HAL_COMPAT_H */
