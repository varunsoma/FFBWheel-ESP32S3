#ifndef ADC_INPUT_H
#define ADC_INPUT_H

#include "ffb_wheel.h"

/* Configure ADC1 channels for the six pots (GPIO4..GPIO9)                  */
void ADC_Input_Init(void);

/* Sample all channels, then update the EMA filter.
   Call every 5ms from the main loop (HID tick)                            */
void ADC_Filter_Update(void);

/* Pedal axis: calibrated + curve applied, returns 0 to +32767              */
int16_t ADC_GetAxis(uint8_t axis);

/* Steering angle in degrees (pot mode only)                                */
float ADC_GetWheelAngle(void);

/* Gear from H-pattern shifter pots                                         */
Gear_t ADC_GetGear(void);

/* Raw unfiltered ADC value 0-4095 (diagnostics only)                       */
uint16_t ADC_GetRaw(uint8_t ch);

/* Filtered ADC value 0-4095                                                */
uint16_t ADC_GetRawFiltered(uint8_t ch);

#endif /* ADC_INPUT_H */
