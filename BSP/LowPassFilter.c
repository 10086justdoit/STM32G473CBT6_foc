#include "LowPassFilter.h"

float y_ia_prev,y_ib_prev,y_ic_prev,y_ialpha_prev,y_ibeta_prev,y_id_prev,y_iq_prev;
float y_vel_prev;

/************************ 电流环滤波 ***************************/
float LPF_Current_a(float x)
{
    float y = 0.95f * y_ia_prev + 0.05f * x;
    y_ia_prev = y;
    return y;
}

float LPF_Current_b(float x)
{
    float y = 0.95f * y_ib_prev + 0.05f * x;
    y_ib_prev = y;
    return y;
}

float LPF_Current_c(float x)
{
    float y = 0.95f * y_ic_prev + 0.05f * x;
    y_ic_prev = y;
    return y;
}

float LPF_Current_alpha(float x)
{
    float y = 0.95f * y_ialpha_prev + 0.05f * x;
    y_ialpha_prev = y;
    return y;
}

float LPF_Current_beta(float x)
{
    float y = 0.95f * y_ibeta_prev + 0.05f * x;
    y_ibeta_prev = y;
    return y;
}

float LPF_Current_d(float x)
{
    float y = 0.95f * y_id_prev + 0.05f * x;
    y_id_prev = y;
    return y;
}

float LPF_Current_q(float x)
{
    float y = 0.95f * y_iq_prev + 0.05f * x;
    y_iq_prev = y;
    return y;
}

/************************ 转速环滤波 ***************************/
float LPF_Vel(float x)
{
    float y = 0.70f * y_vel_prev + 0.30f * x;
    y_vel_prev = y;
    return y;
}














///************************ 电流环滤波 ***************************/
//float LPF_Current_a(float x)
//{
//	float y = 0.90f * y_ia_prev + 0.10f * x;
//	
//	y_ia_prev = y;
//	
//	return y;
//}

//float LPF_Current_b(float x)
//{
//	float y = 0.90f * y_ib_prev + 0.10f * x;
//	
//	y_ib_prev=y;
//	
//	return y;
//}

//float LPF_Current_c(float x)
//{
//	float y = 0.90f * y_ic_prev + 0.10f * x;
//	
//	y_ic_prev=y;
//	
//	return y;
//}

//float LPF_Current_alpha(float x)
//{
//	float y = 0.90f * y_ialpha_prev + 0.10f * x;
//	
//	y_ialpha_prev = y;
//	
//	return y;
//}

//float LPF_Current_beta(float x)
//{
//	float y = 0.90f * y_ibeta_prev + 0.10f * x;
//	
//	y_ibeta_prev=y;
//	
//	return y;
//}

//float LPF_Current_d(float x)
//{
//	float y = 0.90f * y_id_prev + 0.10f * x;
//	
//	y_id_prev = y;
//	
//	return y;
//}

//float LPF_Current_q(float x)
//{
//	float y = 0.90f * y_iq_prev + 0.10f * x;
//	
//	y_iq_prev=y;
//	
//	return y;
//}

///************************ 转速环滤波 ***************************/

//float LPF_Vel(float x)
//{
//	float y = 0.90f * y_vel_prev + 0.10f * x;
//	
//	y_vel_prev = y;
//	
//	return y;
//}



