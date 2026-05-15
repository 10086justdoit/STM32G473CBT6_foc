#include "AS5048A.h"

#define SPI_CS_LOW 	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,GPIO_PIN_RESET)
#define SPI_CS_HIGH  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,GPIO_PIN_SET)

#define _2PI 6.28318530718f
#define abs(x) ((x) >= 0 ? (x) : -(x))

uint16_t Read_Clear_ErrorFlag = 0x4001;     // 清除错误标志命令
uint16_t Read_NOP = 0xc000;                 // 读取角度命令，0x3FFF 是最大值，14位分辨率         
uint16_t Read_Angle = 0xffff;               // 读取角度命令，0x3FFF 是最大值，14位分辨率 

uint16_t SPI_Rx_Data1[4] = {0,0,0,0};       // SPI 接收数据缓存
float Angle_el_lala = 0;                    // 全局变量，存储连续角度值，供其他模块使用

float angle_old, angle_new, angle_d;        // 角度差分计算相关变量
float cycle,last_cycle;                     
float vel_angle_old, vel_angle_new, vel_angle_d;
//float angle_Ts = 0.002f;  // 2ms
float angle_Ts = 0.0005f;   // 500us, 2kHz   // 注意：采样周期越短，速度计算越准确，但也更占用 CPU 资源


void AS5048A_Init(void)
{
	// 初始化
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,GPIO_PIN_SET); //拉高SPI中CS端	
}

uint16_t AS5048A_SwapData(void)
{
//	SPI_CS_LOW;
//	HAL_SPI_TransmitReceive(&hspi1,(uint8_t*)&Read_Clear_ErrorFlag,(uint8_t*)&SPI_Rx_Data1[0],1,0xffffff);
//	SPI_CS_HIGH;
//	Delay_us(1);  

//	SPI_CS_LOW;
//	HAL_SPI_TransmitReceive(&hspi1,(uint8_t*)&Read_NOP,(uint8_t*)&SPI_Rx_Data1[1],1,0xffffff);
//	SPI_CS_HIGH;
//	Delay_us(1);

	SPI_CS_LOW;
	HAL_SPI_TransmitReceive(&hspi1,(uint8_t*)&Read_Angle,(uint8_t*)&SPI_Rx_Data1[2],1,0xffffff);
	SPI_CS_HIGH;
	Delay_us(1);
	
	SPI_CS_LOW;
	HAL_SPI_TransmitReceive(&hspi1,(uint8_t*)&Read_NOP,(uint8_t*)&SPI_Rx_Data1[3],1,0xffffff);
	SPI_CS_HIGH;
	Delay_us(1);

	return (SPI_Rx_Data1[3]  &  0x3FFF);	//屏蔽高两位;
}	



float Get_Angle(uint8_t mode)
{
    if(mode == 1)   //模式1：返回角度
    {
        float Angle1 = AS5048A_SwapData();
        float Angle = ((float)(Angle1)/0x3FFF * 360.0f);
        return Angle;
    }
    else if(mode == 2)   //模式2：返回弧度（连续角度）
    {
        static float full_rotation_offset = 0.0f;
        static float Angle1_prev = 0.0f;

        float raw_data = AS5048A_SwapData();    
        float Angle1 = ((float)(raw_data)/0x3FFF * _2PI);
        
        float d_angle = Angle1 - Angle1_prev;

        if(abs(d_angle) > (0.8f * _2PI))
        {
            full_rotation_offset += (d_angle > 0 ? -_2PI : _2PI);
        }        

        Angle1_prev = Angle1;
				
				Angle_el_lala = full_rotation_offset + Angle1;
				
        return (full_rotation_offset + Angle1);
    }
    else 
    {
        return 0;
    }
}

//初始化角度和相关变量
void Cal_Cycles_Init(void)
{
	angle_d = 0;
	angle_old = 0;
	last_cycle = 0;
	vel_angle_old = 0;
	vel_angle_d = 0;
}

// 获取圈数 计算速度
float Get_Velocity(void)
{
	angle_new = Get_Angle(1);
	angle_d = angle_new - angle_old; //记录采样角度差
	
	if(abs(angle_d) > 200) cycle += (angle_d > 0) ? -1 : 1;	//圈数检测 -> 角度突然跳变一定角度 检测为转一圈
	
  float vel = ((cycle - last_cycle) * 360.0f + (angle_new - angle_old)) / angle_Ts; //计算速度

	angle_old = angle_new;
	last_cycle = cycle;
	
	float rps = vel / 360.0f;
	float rpm = rps * 60.0f;
	
	return rps;
}

///* 外部每采一次样，把当前弧度传进来，返回 rad/s */
//float Get_Velocity2(float angle_rad)
//{
//    float angle_d = angle_rad - angle_old;          // 弧度差

//    /* 越过 2π 边界检测 */
//    if (angle_d > 3.5f)          cycle--;
//    else if (angle_d < -3.5f)    cycle++;

//    float vel = ((float)(cycle - last_cycle) * 2.0f * 3.1415926535f + angle_d) / angle_Ts;

//		angle_old = angle_new;
//		last_cycle = cycle;
//		
//		float rps = vel / (2.0f * 3.1415926535f);

//    return rps;   // rad/s
//}

float Get_Velocity2(float angle_rad)
{
    float angle_d = angle_rad - angle_old;          // 弧度差

    /* 越过 2π 边界检测 - 使用 π 作为阈值更合适 */
    if (angle_d > 3.1415926535f)        cycle--;
    else if (angle_d < -3.1415926535f)  cycle++;

    // 计算角速度 (rad/s)
    float vel_rad_per_sec = ((float)(cycle - last_cycle) * 2.0f * 3.1415926535f + angle_d) / angle_Ts;

    // 更新状态变量
    angle_old = angle_rad;    // 修正：更新为当前弧度值
    last_cycle = cycle;
    
    // 如果需要转成 RPS
    float rps = vel_rad_per_sec / (2.0f * 3.1415926535f);
    // float rpm = rps * 60.0f;

    return rps;   // 直接返回 rad/s，或者返回 rps 根据需求
}



// 累计圈数（测试rpm准确度）
uint32_t Get_cycle(void)
{
	float acc_cycle = (cycle * 360 + angle_old) / 360;
	
	return acc_cycle;
}
