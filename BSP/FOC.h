#ifndef __FOC_H
#define __FOC_H

#include "main.h"
#include "tim.h"
#include "AS5048A.h"
#include "arm_math.h"
#include "arm_const_structs.h"
#include <math.h>   // fabs

// sign function
#define _sign(a) (((a) < 0) ? -1 : ((a) > 0))   // 返回符号：负数 -1，正数 1，零 0
#define _round(x) ((x) >= 0 ? (long)((x) + 0.5) : (long)((x) - 0.5))  // 四舍五入，返回 long 型整数
#define _constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt))) // 限幅处理，限定在 low 到 high 之间
#define _sqrt(a) (_sqrtApprox(a))    // 近似平方根函数（需要实现 _sqrtApprox）
#define _isset(a) ((a) != (NOT_SET))    // 判断变量是否已设置（不等于 NOT_SET）


// utility defines
#define _2_SQRT3 1.15470053838f
#define _SQRT3 1.73205080757f
#define _1_SQRT3 0.57735026919f
#define _SQRT3_2 0.86602540378f
#define _SQRT2 1.41421356237f
#define _120_D2R 2.09439510239f
#define _PI 3.14159265359f
#define _PI_2 1.57079632679f
#define _PI_3 1.0471975512f
#define _2PI 6.28318530718f
#define _3PI_2 4.71238898038f
#define _PI_6 0.52359877559f

#define PWM_Period 4250
#define voltage_sensor_align 1.5 //零点对齐时所用电压
#define BLDC_Pole 11

extern float i_alpha,i_beta;
extern float i_q,i_d;
extern float theta;

extern float zero_electric_angle;
extern int dir;
extern float Ta,Tb,Tc;
extern uint8_t sector;

void BLDC_Init(void);
void SetSVPWM(float Uq,float Ud,float angle_el);
uint8_t alignSensor(void);
float _normalizeAngle(float angle_el);

float fast_sqrt(float x);


#endif















