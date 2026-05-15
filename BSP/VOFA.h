#ifndef __VOFA_H
#define __VOFA_H

#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

void Vofa_FireWater(const char *format, ...);
void Vofa_FireWater2(const char *format, ...);
void Vofa_JustFloat(float *_data, uint8_t _num);

	
#endif
