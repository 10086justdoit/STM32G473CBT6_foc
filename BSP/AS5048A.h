#ifndef __AS5048A_H
#define __AS5048A_H

#include "main.h"
#include "spi.h"
#include "Delay.h"  

extern float Angle_el_lala;

void AS5048A_Init(void);
uint16_t AS5048A_SwapData(void); 
float Get_Angle(uint8_t mode);

void Cal_Cycles_Init(void);
float Get_Velocity(void);
uint32_t Get_cycle(void);
float Get_Velocity2(float angle_rad);

#endif
