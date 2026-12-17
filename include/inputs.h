#ifndef INPUTS_H
#define INPUTS_H

#include <stdint.h>

/* Buttons (8, active LOW, pull-ups), reverse-gear switch, status LED. */
void    Inputs_Init(void);
/* Bit n set = button n+1 pressed */
uint8_t Inputs_ReadButtons(void);
/* 1 when the reverse pushdown switch is pressed */
uint8_t Inputs_ReverseSwitchPressed(void);
void    Inputs_ToggleLED(void);

#endif /* INPUTS_H */
