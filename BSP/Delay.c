#include "Delay.h"  

extern TIM_HandleTypeDef htim7; // 定义外部 TIM_HandleTypeDef，已在其他地方定义  

// 1 微秒延时函数  
void Delay_us(uint16_t us) 
{  
//    // 计算需要的计数值  
//    uint32_t target_count = us; // 由于时钟频率是170MHz，所以 1 us = 1 count  

    HAL_TIM_Base_Start(&htim7);  // 启动定时器  
   

    // 等待定时器计数等于目标计数  
    while(__HAL_TIM_GetCounter(&htim7) < us) 
		{  
        // Do nothing, just wait  
    }  

    HAL_TIM_Base_Stop(&htim7);  // 停止定时器  
		
		__HAL_TIM_SetCounter(&htim7, 0);  // 将定时器计数器重置为 0 
}  

// 获取当前系统时间的函数  
uint16_t now_us(void) 
{  
	return (SysTick->LOAD - SysTick->VAL) / (SystemCoreClock / 1000000); // 计算过去的微秒数  
}


