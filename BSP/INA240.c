#include "INA240.h"

uint16_t AD_Data[2]={0,0};//两个通道采集数据存在这个数组里面

const float Res = 0.010; //采样电阻10mΩ
const uint8_t amp_gain = 50; //放大倍数
const int16_t zero_num = 1000;
float K_volt_to_amps; //采样电压转电流

float Gain_A,Gain_B,Gain_C;
float offset_ia,offset_ib;
float current_a,current_b,current_c;

extern uint16_t Value[2];

/******************** 开启和初始化电流检测 *************************/

//开启电流检测
void INA240_Init(void)
{
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET); // 关闭PWM的EN使能
	
	K_volt_to_amps = 1.0f / (Res * amp_gain); //计算比例 

	Gain_A = K_volt_to_amps;
	Gain_B = K_volt_to_amps;
	Gain_C = K_volt_to_amps;
	
	ADC_Zero_Drift();
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET); // 开启PWM的EN使能
}


void ADC_Zero_Drift(void)
{
    offset_ia = 0;
    offset_ib = 0;

    for (int i = 0; i < zero_num; i++)
    {
        offset_ia +=  AD_JCon_Data[0];
        offset_ib +=  AD_JCon_Data[1];

        __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);

        HAL_Delay(2); // 确保采样稳定
    }

    offset_ia = (offset_ia / zero_num) * 3.3f / 4096.0f;
    offset_ib = (offset_ib / zero_num) * 3.3f / 4096.0f;
}





////检测ADC零漂
//void ADC_Zero_Drift(void)
//{
//	//检查0电流时的电压
//	offset_ia = 0;
//	offset_ib = 0;
//	
//	//读取1000次取平均数
//	for(int i = 0; i < zero_num; i++)
//	{
//			offset_ia += Read_ADC_Channel(ADC_CHANNEL_1);
//			offset_ib += Read_ADC_Channel(ADC_CHANNEL_2);
//			HAL_Delay(1); // 延迟确保采样稳定
//	}

//	offset_ia /= zero_num;
//	offset_ib /= zero_num;
//}

///*********************** 获取电压  ****************************/

////获取A、B、C相电压
//float Get_ADC_Volt(uint8_t CHx)  
//{  
//   float Volt;  

//   if(CHx == 1)  
//   {  
//     Volt = (float)AD_Data[0] * 3.3f / 4096.0f ; // 对应 ADC_CHANNEL_1 
//   }  
//   else if(CHx == 2)  
//   {  
//      Volt = (float)AD_Data[1] * 3.3f / 4096.0f ; // 对应 ADC_CHANNEL_2
//   }   
//   
//	 return Volt; // 返回计算的电压  
//}  

///*********************** 计算三相电流 ****************************/

////计算三相电流
//void Get_Current(void) // 1us
//{
//	current_a = ((float)AD_Data[0] * 3.3f / 4096.0f - offset_ia ) * Gain_A;
//	current_b = ((float)AD_Data[1] * 3.3f / 4096.0f - offset_ib ) * Gain_B;
//	current_c = -(current_a + current_b);
//}




