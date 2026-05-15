#ifndef __VOFA_H
#define __VOFA_H

#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

void Vofa_FireWater(const char *format, ...);
void Vofa_FireWater2(const char *format, ...);
void Vofa_JustFloat(float *_data, uint8_t _num);

/* 新增：DMA 非阻塞发送 */
uint8_t Vofa_FireWater_DMA(const char *format, ...);
uint8_t Vofa_JustFloat_DMA(float *_data, uint8_t _num);

uint8_t Vofa_IsBusy(void);
void Vofa_TxCpltCallback(UART_HandleTypeDef *huart);


#endif
