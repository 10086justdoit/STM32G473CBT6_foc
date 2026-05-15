#ifndef __INA240_H
#define __INA240_H

#include "main.h"
#include "adc.h"
#include "stm32g4xx_hal.h"    

extern uint16_t AD_Data[2];
extern uint16_t AD_JCon_Data[2];

extern float Gain_A,Gain_B,Gain_C;
extern float offset_ia,offset_ib;
extern float current_a,current_b,current_c;

void INA240_Init(void);
float Get_ADC_Volt(uint8_t CHx);
void ADC_Zero_Drift(void);
void Get_Current(void);
float Read_ADC_Channel(uint32_t channel);


#endif

