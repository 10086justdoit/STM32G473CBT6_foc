#ifndef _DELAY_H
#define _DELAY_H
#include "stm32G4xx_hal.h"

#define Systick_HZ 170e6

void Delay_us(uint16_t us);
uint16_t now_us(void);

#endif
