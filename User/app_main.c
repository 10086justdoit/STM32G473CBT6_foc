#include "app_main.h"

#include "main.h"
#include "gpio.h"
#include "adc.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

#include "AS5048A.h"
#include "Delay.h"
#include "VOFA.h"
#include "FOC.h"
#include "INA240.h"

/* ========================= 测试参数 ========================= */

#define APP_ADC_REF_VOLTAGE      3.3f
#define APP_ADC_MAX_VALUE        4096.0f
#define APP_VOFA_PERIOD_MS       20U

/* ========================= 测试变量 ========================= */

static float adc_va = 0.0f;
static float adc_vb = 0.0f;

static uint32_t last_vofa_time = 0;

/* ========================= 内部函数声明 ========================= */

static void App_ADC_Start(void);
static void App_Current_Update(void);

/* ========================= App_Init ========================= */

void App_Init(void)
{
    /*
     * 当前阶段只测试：
     *   1. TIM1_CH4 触发 ADC 注入采样
     *   2. ADC1 采集 INA240 A/B 两相输出
     *   3. INA240_Init() 做零漂校准
     *   4. VOFA 显示 ADC、电压、offset、电流
     *
     * 不启动：
     *   TIM6
     *   电流环
     *   速度环
     *   位置环
     */

#ifdef DRV_EN_GPIO_Port
    /*
     * 先关闭驱动，保证零漂校准安全。
     * 如果你的 PB15 是高电平使能，这里就是关闭。
     */
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif

    AS5048A_Init();
    Cal_Cycles_Init();// 初始化角度计算相关变量

    /*
     * 必须先启动 ADC 注入采样。
     * 因为 INA240_Init() 里面的 ADC_Zero_Drift()
     * 要读取 AD_JCon_Data[0] 和 AD_JCon_Data[1]。
     */
    App_ADC_Start();

    /*
     * 等待 ADC 回调更新几次 AD_JCon_Data[]。
     */
    HAL_Delay(100);

    /*
     * 使用你上传的 INA240_Init()。
     *
     * 它内部会：
     *   1. PB15 拉低，关闭驱动
     *   2. 计算 Gain_A / Gain_B / Gain_C
     *   3. ADC_Zero_Drift() 做零漂
     *   4. PB15 拉高，打开驱动
     */
    INA240_Init();

#ifdef DRV_EN_GPIO_Port
    /*
     * 当前只是采样测试，不需要真的驱动电机。
     * 因为 INA240_Init() 结尾会打开 PB15，
     * 所以这里再关一次，保证安全。
     */
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif

    Vofa_FireWater("%.3f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
                   0.0f,
                   0.0f,
                   0.0f,
                   0.0f,
                   offset_ia,
                   offset_ib,
                   0.0f,
                   0.0f);
}

/* ========================= App_Start ========================= */

void App_Start(void)
{
    /*
     * 当前阶段不启动 TIM6。
     * ADC 由 TIM1_CH4 自动触发。
     */
}

/* ========================= App_Loop ========================= */

void App_Loop(void)
{
    if (HAL_GetTick() - last_vofa_time >= APP_VOFA_PERIOD_MS)
    {
        last_vofa_time = HAL_GetTick();

        App_Current_Update();

        /*
         * VOFA 8 通道：
         *
         * CH1: AD_JCon_Data[0]  A 相 ADC 原始值
         * CH2: AD_JCon_Data[1]  B 相 ADC 原始值
         * CH3: adc_va          A 相 INA240 输出电压
         * CH4: adc_vb          B 相 INA240 输出电压
         * CH5: offset_ia       A 相零漂电压
         * CH6: offset_ib       B 相零漂电压
         * CH7: current_a       A 相电流
         * CH8: current_b       B 相电流
         */
        Vofa_FireWater("%.3f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
                       (float)AD_JCon_Data[0],
                       (float)AD_JCon_Data[1],
                       adc_va,
                       adc_vb,
                       offset_ia,
                       offset_ib,
                       current_a,
                       current_b);
    }
}

/* ========================= 启动 TIM1_CH4 + ADC 注入采样 ========================= */

static void App_ADC_Start(void)
{
    /*
     * TIM1_CH4 是 ADC 注入组触发点。
     * CH4 不需要接到外部引脚。
     *
     * 如果 TIM1 ARR = 4249，
     * 那么 2125 大约是 PWM 中点。
     */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 2125);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    /*
     * ADC 自校准。
     * 校准应该在 ADC 正式启动前执行。
     */
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_Delay(10);

    /*
     * 启动 ADC 注入组中断模式。
     * 之后 TIM1_CH4 触发一次，ADC 就转换一次注入组。
     */
    HAL_ADCEx_InjectedStart_IT(&hadc1);
}

/* ========================= 根据你的 INA240 源文件计算电流 ========================= */

static void App_Current_Update(void)
{
    /*
     * ADC 原始值转电压。
     */
    adc_va = ((float)AD_JCon_Data[0]) * APP_ADC_REF_VOLTAGE / APP_ADC_MAX_VALUE;
    adc_vb = ((float)AD_JCon_Data[1]) * APP_ADC_REF_VOLTAGE / APP_ADC_MAX_VALUE;

    /*
     * 电流计算公式：
     *
     * current = (ADC电压 - 零漂电压) * Gain
     *
     * Gain_A / Gain_B 在 INA240_Init() 里已经计算好。
     */
    current_a = (adc_va - offset_ia) * Gain_A;
    current_b = (adc_vb - offset_ib) * Gain_B;
    current_c = -(current_a + current_b);
}
