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

/* ========================= 外部调度变量 ========================= */

extern volatile uint8_t g_foc_flag;
extern volatile uint32_t g_foc_lost_count;

/* ========================= 测试参数 ========================= */

#define APP_ADC_REF_VOLTAGE      3.3f
#define APP_ADC_MAX_VALUE        4096.0f

/*
 * VOFA 输出周期。
 *
 * 当前使用 DMA 非阻塞发送，但也不要太频繁。
 * 1000ms 输出一次，方便观察 lost_delta。
 */
#define APP_VOFA_PERIOD_MS       1000U

/* ========================= 测试变量 ========================= */

static float adc_va = 0.0f;
static float adc_vb = 0.0f;

static uint32_t foc_run_count = 0;
static uint32_t last_foc_run_count = 0;
static uint32_t foc_run_freq = 0;

static uint32_t last_lost_count = 0;
static uint32_t lost_delta = 0;

static uint32_t last_freq_tick = 0;
static uint32_t last_vofa_tick = 0;

/* ========================= 内部函数声明 ========================= */

static void App_ADC_Start(void);
static void App_Tim6_Test_RunOneCycle(void);
static void App_Current_Update(void);

/* ========================= App_Init ========================= */

void App_Init(void)
{
    /*
     * 当前阶段测试：
     *   1. TIM6 20kHz 裸机调度
     *   2. g_foc_flag 标志位机制
     *   3. g_foc_lost_count 丢周期检测
     *   4. ADC + INA240 采样
     *   5. VOFA DMA 非阻塞输出
     *
     * 当前不做：
     *   电流环
     *   速度环
     *   位置环
     *   alignSensor()
     */

#ifdef DRV_EN_GPIO_Port
    /*
     * 调度测试阶段先关闭驱动，保证安全。
     */
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif

    AS5048A_Init();
    Cal_Cycles_Init();

    /*
     * 启动 TIM1_CH4 + ADC 注入组。
     */
    App_ADC_Start();

    HAL_Delay(100);

    /*
     * INA240 零漂校准。
     *
     * 注意：
     * INA240_Init() 内部会读取 AD_JCon_Data[0/1]，
     * 所以前面必须先启动 ADC 注入采样。
     */
    INA240_Init();

#ifdef DRV_EN_GPIO_Port
    /*
     * 你的 INA240_Init() 结尾会打开驱动。
     * 当前只是采样和调度测试，所以这里再次关闭驱动。
     */
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif

    g_foc_flag = 0;
    g_foc_lost_count = 0;

    foc_run_count = 0;
    last_foc_run_count = 0;
    foc_run_freq = 0;

    last_lost_count = 0;
    lost_delta = 0;

    last_freq_tick = HAL_GetTick();
    last_vofa_tick = HAL_GetTick();

    /*
     * 启动时先发一帧 0，确认 VOFA DMA 输出正常。
    //  */
    // Vofa_FireWater_DMA("%.3f,%.3f,%.6f,%.6f",
    //                    0.0f,
    //                    0.0f,
    //                    current_a,
    //                    current_b);
}

/* ========================= App_Start ========================= */

void App_Start(void)
{
    /*
     * 从这里开始，TIM6 每 50us 进一次中断。
     */
    g_foc_flag = 0;
    g_foc_lost_count = 0;

    HAL_TIM_Base_Start_IT(&htim6);
}

/* ========================= App_Loop ========================= */

void App_Loop(void)
{
    uint8_t run_task = 0;

    /*
     * 只用极短临界区读写 g_foc_flag。
     *
     * 注意：
     * 不要在 __disable_irq() 和 __enable_irq() 中间做耗时操作。
     */
    __disable_irq();

    if (g_foc_flag)
    {
        g_foc_flag = 0;
        run_task = 1;
    }

    __enable_irq();

    /*
     * 主循环优先执行 20kHz 任务。
     */
    if (run_task)
    {
        App_Tim6_Test_RunOneCycle();
    }

    /*
     * 每 1 秒统计一次实际执行频率。
     * 理论上应该接近 20000。
     */
    if (HAL_GetTick() - last_freq_tick >= 1000U)
    {
        last_freq_tick += 1000U;

        foc_run_freq = foc_run_count - last_foc_run_count;
        last_foc_run_count = foc_run_count;
    }

    /*
     * 低频 VOFA 输出。
     *
     * 输出通道：
     * CH1: foc_run_freq，实际调度频率
     * CH2: lost_delta，每个输出周期新增丢周期数
     * CH3: current_a，A 相电流
     * CH4: current_b，B 相电流
     */
    if (HAL_GetTick() - last_vofa_tick >= APP_VOFA_PERIOD_MS)
    {
        last_vofa_tick = HAL_GetTick();

        lost_delta = g_foc_lost_count - last_lost_count;
        last_lost_count = g_foc_lost_count;

        Vofa_FireWater_DMA("%.3f,%.3f,%.6f,%.6f",
                           (float)foc_run_freq,
                           (float)lost_delta,
                           current_a,
                           current_b);
    }
}

/* ========================= 启动 TIM1_CH4 + ADC 注入组 ========================= */

static void App_ADC_Start(void)
{
    /*
     * TIM1_CH4 作为 ADC 注入组触发点。
     * CH4 不需要外部引脚输出。
     *
     * 如果 TIM1 ARR = 4249，
     * 2125 大约在 PWM 周期中点。
     */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 2125);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    /*
     * ADC 自校准。
     */
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_Delay(10);

    /*
     * 启动 ADC 注入组中断模式。
     * TIM1_CH4 触发后，ADC 转换完成进入回调。
     */
    HAL_ADCEx_InjectedStart_IT(&hadc1);
}

/* ========================= 20kHz 测试任务 ========================= */

static void App_Tim6_Test_RunOneCycle(void)
{
    /*
     * 这个函数模拟以后 FOC_Run_one_cycle() 的调度位置。
     *
     * 这里不要：
     *   1. 发串口
     *   2. HAL_Delay()
     *   3. printf()
     *   4. 大量 SPI 读写
     */

    foc_run_count++;

    /*
     * 当前先只做电流换算。
     * 计算量小，适合验证 20kHz 调度。
     */
    App_Current_Update();

    /*
     * 如果你不用示波器看 10kHz 方波，不建议打开 LED 翻转。
     * 20kHz 下频繁操作 GPIO 会增加开销。
     */
    /*
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    */
}

/* ========================= 电流换算 ========================= */

static void App_Current_Update(void)
{
    adc_va = ((float)AD_JCon_Data[0]) * APP_ADC_REF_VOLTAGE / APP_ADC_MAX_VALUE;
    adc_vb = ((float)AD_JCon_Data[1]) * APP_ADC_REF_VOLTAGE / APP_ADC_MAX_VALUE;

    current_a = (adc_va - offset_ia) * Gain_A;
    current_b = (adc_vb - offset_ib) * Gain_B;
    current_c = -(current_a + current_b);
}

