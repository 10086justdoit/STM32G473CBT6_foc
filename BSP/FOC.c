#include "FOC.h"

float i_a,i_b,i_c;
float i_alpha,i_beta;
float i_q,i_d;
float u_d,u_q;
float u_alpha,u_beta;
float u_a,u_b,u_c;
uint8_t sector;
float T0,T1,T2;
float Ta,Tb,Tc;
float theta = 0;
float Uref;

float voltage_power_supply = 12;   // 输入电压24V
float sensor_offset = 0;
float zero_electric_angle = 0;
int dir = 1;
float Angle_mid, Angle_end;  // 存储旋转过程中的中间角度和结束角度

/************************ 电机初始化 ***************************/
void BLDC_Init(void)
{
	//EN_ON
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
	
	// 开启
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_3);
}

/************************ 输出SVPWM ***************************/
void SetSVPWM(float Uq,float Ud,float angle_el)
{
	Uq = _constrain(Uq,-0.577f * voltage_power_supply,0.577f * voltage_power_supply);
	
	if(fabs(Ud) > 0) // Ud and Uq
	{
		Uref = sqrt(Ud * Ud + Uq * Uq) / voltage_power_supply; // sqrt 5us --- fast_sart 490ns
		angle_el = _normalizeAngle(dir * angle_el + atan2f(Uq, Ud)); // atan2 30us ---  atan2f 5us
	}
	else
	{
		if(Uq > 0)
		{
			angle_el = _normalizeAngle(dir * angle_el + _PI_2); // 若Uq为正，电角度加90°（变换旋转坐标系）
			Uref = Uq / voltage_power_supply;
		}
		else
		{
			angle_el = _normalizeAngle(dir * angle_el - _PI_2); // 若Uq为负，电角度减90°
			Uq = fabs(Uq);  // 将Uq变为正值
			Uref = Uq / voltage_power_supply;
		}	
	}
	
	sector = (angle_el / _PI_3) + 1;  // 计算当前角度位于哪一个扇区

	T1 = _SQRT3 * arm_sin_f32(sector * _PI_3 - angle_el) * Uref;  // 计算SVPWM T1时间（矢量作用时间1）
	T2 = _SQRT3 * arm_sin_f32(angle_el - (sector - 1.0f) * _PI_3) * Uref; // 计算SVPWM T2时间
	T0 = 1 - T1 - T2;   // T0为零矢量作用时间（总时间归一化为1）	

	switch(sector) 
	{
		case 1:
			Ta = T1 + T2 + T0/2;
			Tb = T2 + T0/2;
			Tc = T0/2;
			break;
		case 2:
			Ta = T1 +  T0/2;
			Tb = T1 + T2 + T0/2;
			Tc = T0/2;
			break;
		case 3:
			Ta = T0/2;
			Tb = T1 + T2 + T0/2;
			Tc = T2 + T0/2;
			break;
		case 4:
			Ta = T0/2;
			Tb = T1+ T0/2;
			Tc = T1 + T2 + T0/2;
			break;
		case 5:
			Ta = T2 + T0/2;
			Tb = T0/2;
			Tc = T1 + T2 + T0/2;
			break;
		case 6:
			Ta = T1 + T2 + T0/2;
			Tb = T0/2;
			Tc = T1 + T0/2;
			break;
		default:  
			Ta = 0;
			Tb = 0;
			Tc = 0;
	}
	
	// 输出PWM
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,Ta * PWM_Period);    
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,Tb * PWM_Period);
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,Tc * PWM_Period);
}


/************************ 零位对齐 ***************************/

uint8_t alignSensor(void)  // 确定初始电角度，进行传感器对齐
{
    uint16_t i;  

    /* 第1步：正向旋转一整圈电角度，观察机械角度的变化情况 */
    for(i = 0; i < 500; i++)  // 共 500 步，模拟旋转一整圈,电角度从 270 度开始，逐步增加至 630 度
    {
        float angle1 = _3PI_2 + _2PI * i / 500.0f;  // 计算当前电角度，步进旋转
        SetSVPWM(voltage_sensor_align, 0, angle1);  // 施加电压，逐步旋转转子
        HAL_Delay(2);  // 每步延时 2 毫秒，确保电机有足够时间响应
    }

    /* 第2步：记录顺时针旋转后的机械角度 */
    Angle_mid = Get_Angle(2);  

    /* 第3步：反向旋转回起始位置 */ 
    for(i = 500; i > 0; i--)  // 从 500 步反向回到 0 ,电角度逐步从 630 度回到 270 度
    {
        float angle1 = _3PI_2 + _2PI * i / 500.0f;  // 计算反向电角度
        SetSVPWM(voltage_sensor_align, 0, angle1);  // 施加反向电压
        HAL_Delay(2);  // 每步延时 2 毫秒
    }

    /* 第4步：记录反向旋转回起始位置后的机械角度 */ 
    Angle_end = Get_Angle(2);  

    /* 第5步：停止电机输出 */ 
    SetSVPWM(0, 0, 0);  
    HAL_Delay(200);  // 稳定等待 200 毫秒，确保系统稳定

    /* 第6步：计算前后角度差，判断机械角度是否变化 */ 
    float move = fabs(Angle_mid - Angle_end);  

    if(move < _2PI / 101.0f)  // 如果机械角度几乎没有变化，说明转子未动，对齐失败
    {        
        SetSVPWM(0, 0, 0);  // 停止电机输出
        return 0;  // 返回 0，表示对齐失败
    }

    /* 第7步：判断转动方向 */ 
    if(Angle_mid < Angle_end)  // 若前进角度小于返回角度，说明转子顺时针转动
    {
        dir = -1;  // 设置转动方向为顺时针
    }
    else  // 否则为逆时针转动
    {
        dir = 1;  // 设置转动方向为逆时针
    }

    /* 第8步：将转子固定在一个已知电角度位置上，确保测量零偏 */ 
    SetSVPWM(voltage_sensor_align, 0, _3PI_2);  // 施加 270 度电压，确保转子稳定在该位置
    HAL_Delay(400);  // 稳定保持一段时间

    /* 第9步：读取当前机械角度，乘以极对数得到电角度零点 */ 
    zero_electric_angle = Get_Angle(2) * BLDC_Pole;  

    /* 第10步：停止电机，完成对齐过程 */ 
    SetSVPWM(0, 0, 0);  // 停止电机输出
    HAL_Delay(200);  // 稳定等待 200 毫秒

    return 1;  // 对齐成功，返回 1
}

/************************ 标准化角度 ***************************/

float _normalizeAngle(float angle_el)
{
  float a = fmod(angle_el, _2PI);   //fmod():对浮点数取余
  return a >= 0 ? a : (a + _2PI);
}




// 快速平方根函数（Fast Square Root）
// 功能：近似计算 sqrt(x)
// 速度比 sqrtf() 快约 8~10 倍，误差小于 0.5%
float fast_sqrt(float x)
{
    if (x <= 0.0f)
        return 0.0f;

    union { float f; uint32_t i; } conv = { x };
    conv.i = 0x1fbd1df5 + (conv.i >> 1);  // 魔数（经验值）
    float y = conv.f;

    // 一次牛顿迭代，提高精度
    y = y * (1.5f - 0.5f * x * y * y);

    // 返回 sqrt(x) = x * (1/sqrt(x))
    return x * y;
}




