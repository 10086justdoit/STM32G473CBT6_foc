#ifndef __LOWPASSFILTER_H
#define __LOWPASSFILTER_H

#include "main.h"

float LPF_Current_a(float x);
float LPF_Current_b(float x);
float LPF_Current_c(float x);
float LPF_Current_alpha(float x);
float LPF_Current_beta(float x);
float LPF_Current_d(float x);
float LPF_Current_q(float x);

float LPF_Vel(float x);
	
#endif
