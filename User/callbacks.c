#include "main.h"
#include "adc.h"
#include "INA240.h"

/*
 * AD_JCon_Data 是 ADC 注入采样结果。
 *
 * INA240.h 里面是 extern 声明：
 *   extern uint16_t AD_JCon_Data[2];
 *
 * 所以这里必须真正定义一次。
 */
uint16_t AD_JCon_Data[2] = {0, 0};

/*
 * ADC 注入组转换完成回调。
 *
 * ADC1_IN1 -> JDR1 -> AD_JCon_Data[0] -> A 相电流
 * ADC1_IN2 -> JDR2 -> AD_JCon_Data[1] -> B 相电流
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        AD_JCon_Data[0] = (uint16_t)hadc->Instance->JDR1;
        AD_JCon_Data[1] = (uint16_t)hadc->Instance->JDR2;
    }
}
