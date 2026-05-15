#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"

#include "INA240.h"
#include "VOFA.h"

/* ========================= TIM6 裸机调度变量 ========================= */

volatile uint8_t g_foc_flag = 0;
volatile uint32_t g_foc_lost_count = 0;

/*
 * AD_JCon_Data 已经在 foc_baremetal.c 里定义过。
 * 这里不能再写：
 *
 * uint16_t AD_JCon_Data[2] = {0, 0};
 */
extern uint16_t AD_JCon_Data[2];

/* ========================= TIM6 中断回调 ========================= */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        if (g_foc_flag)
        {
            g_foc_lost_count++;
        }

        g_foc_flag = 1;
    }
}

/* ========================= ADC 注入组完成回调 ========================= */

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        AD_JCon_Data[0] = (uint16_t)hadc->Instance->JDR1;
        AD_JCon_Data[1] = (uint16_t)hadc->Instance->JDR2;
    }
}

/* ========================= UART DMA 发送完成回调 ========================= */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    Vofa_TxCpltCallback(huart);
}
