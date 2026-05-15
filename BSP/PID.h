#ifndef __PID_H
#define __PID_H

#include "main.h"
#include "FOC.h"
#include "INA240.h"

extern float Id_output,Iq_output;

void Set_PID_Id(float set_P,float set_I,float set_D,float limit);
void Set_PID_Iq(float set_P,float set_I,float set_D,float limit);
float PID_Control_Id(float error);
float PID_Control_Iq(float error);

void Set_PID_vel(float set_P,float set_I,float set_D,float limit);
float PID_Control_vel(float error);

void Set_PID_angle(float set_P,float set_I,float set_D,float limit);
float PID_Control_angle(float error);

#endif


