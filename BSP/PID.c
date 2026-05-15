#include "PID.h"

float Ts  = 0.002f;    // = 2毫秒 (2ms)
float Ts1 = 0.00005f;  // = 50微秒 (50μs)  
float Ts2 = 0.0005f;   // = 500微秒 (500μs)

//电流环 Id Iq
float PID_P_Id,PID_I_Id,PID_D_Id;
float PID_I_Id_prev,Id_output_prev,Id_error_prev;
float Id_output,Vd_output_limit;

float PID_P_Iq,PID_I_Iq,PID_D_Iq;
float PID_I_Iq_prev,Iq_output_prev,Iq_error_prev;
float Iq_output,Vq_output_limit;
//转速环
float PID_P_vel,PID_I_vel,PID_D_vel;
float PID_I_vel_prev,vel_output_prev,vel_error_prev;
float vel_output,I_output_limit;
//位置环
float PID_P_angle,PID_I_angle,PID_D_angle;
float PID_I_angle_prev,angle_output_prev,angle_error_prev;
float angle_output,Speed_output_limit;

/************************ 电流环PID ***************************/
void Set_PID_Id(float set_P,float set_I,float set_D,float limit)
{
	//设置PID值
	PID_P_Id = set_P;
	PID_I_Id = set_I;
	PID_D_Id = set_D;
	
	//限幅
	Vd_output_limit = limit;
	
	//初始化初值
	PID_I_Id_prev = 0.0f;
	Id_output_prev = 0.0f;
	Id_error_prev = 0.0f;
}

//设置电流环PID
void Set_PID_Iq(float set_P,float set_I,float set_D,float limit)
{
	//设置PID值
	PID_P_Iq = set_P;
	PID_I_Iq = set_I;
	PID_D_Iq = set_D;
	
	//限幅
	Vq_output_limit = limit;
	
	//初始化初值
	PID_I_Iq_prev = 0.0f;
	Iq_output_prev = 0.0f;
	Iq_error_prev = 0.0f;
}

// PID 控制器函数
float PID_Control_Id(float error)
{
	float P,I,D,output;
	
	//P环
	P = PID_P_Id * error;
	//I环
	I = PID_I_Id_prev + PID_I_Id * Ts1 * 0.5f * (error + Id_error_prev);
	// D环
  D = PID_D_Id * (error - Id_error_prev) / Ts1;
	
	I = _constrain(I, -5, 5);  // 限制积分项幅度
	
	// 将P,I,D三环的计算值加起来
  output = P + I + D;
  output = _constrain(output, -Vd_output_limit, Vd_output_limit);
		
	// 保存值（为了下一次循环）
	PID_I_Id_prev = I;
	Id_output_prev = output;
	Id_error_prev = error;
	
	Id_output = output; // 方便监测
	
	return output;	
}

float PID_Control_Iq(float error)
{
	float P,I,D,output;
	
	//P环
	P = PID_P_Iq * error;
	//I环      
	I = PID_I_Iq_prev + PID_I_Iq * Ts1 * 0.5f * (error + Iq_error_prev);
	//D环     
  D = PID_D_Iq * (error - Iq_error_prev) / Ts1;
	
	I = _constrain(I, -5, 5);  // 限制积分项幅度
	
	// 将P,I,D三环的计算值加起来
  output = P + I + D;
  output = _constrain(output, -Vq_output_limit, Vq_output_limit);
		
	// 保存值（为了下一次循环）
	PID_I_Iq_prev = I;
	Iq_output_prev = output;
	Iq_error_prev = error;
	
	Iq_output = output;	// 方便监测
	
	return output;	
}

/************************ 速度环PID ***************************/

void Set_PID_vel(float set_P,float set_I,float set_D,float limit)
{
	//设置PID值
	PID_P_vel = set_P;
	PID_I_vel = set_I;
	PID_D_vel = set_D;
	
	//限幅
	I_output_limit = limit;
	
	//初始化初值
	PID_I_vel_prev = 0.0f;
	vel_output_prev = 0.0f;
	vel_error_prev = 0.0f;
}

float PID_Control_vel(float error)
{
	float P,I,D,output;
	
	//P环
	P = PID_P_vel * error;
	//I环     
	I = PID_I_vel_prev + PID_I_vel * Ts2 * 0.5f * (error + vel_error_prev);
	//D环    
  D = PID_D_vel * (error - vel_error_prev) / Ts2;
	
	I = _constrain(I, -0.45f, 0.45f);  // 限制积分项幅度
	
	// 将P,I,D三环的计算值加起来
  output = P + I + D;
  output = _constrain(output, -I_output_limit, I_output_limit);
		
	// 保存值（为了下一次循环）
	PID_I_vel_prev = I;
	vel_output_prev = output;
	vel_error_prev = error;
	
	vel_output = output;	// 方便监测
	
	return output;	
}

/************************ 位置环PID ***************************/

void Set_PID_angle(float set_P,float set_I,float set_D,float limit)
{
	//设置PID值
	PID_P_angle = set_P;
	PID_I_angle = set_I;
	PID_D_angle = set_D;
	
	//限幅
	Speed_output_limit = limit;
	
	//初始化初值
	PID_I_angle_prev = 0.0f;
	angle_output_prev = 0.0f;
	angle_error_prev = 0.0f;
}

float PID_Control_angle(float error)
{
	float P,I,D,output;
	
	//P环
	P = PID_P_angle * error;
	//I环  
	I = PID_I_angle_prev + PID_I_angle * Ts * 0.5f * (error + angle_error_prev);
	//D环  
  D = PID_D_angle * (error - angle_error_prev) / Ts;
	
	// 将P,I,D三环的计算值加起来
  output = P + I + D;
  output = _constrain(output, -Speed_output_limit, Speed_output_limit);
	
//	I = _constrain(I,-2.5f,2.5f);  // 限制积分项幅度
		
	// 保存值（为了下一次循环）
	PID_I_angle_prev = I;
	angle_output_prev = output;
	angle_error_prev = error;
	
	angle_output = output;	// 方便监测
	
	return output;	
}









