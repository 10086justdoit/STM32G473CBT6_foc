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
#include "LowPassFilter.h"
#include "PID.h"

#include <stdio.h>
#include <string.h>

/* ========================= 外部调度变量 ========================= */

extern volatile uint8_t g_foc_flag;
extern volatile uint32_t g_foc_lost_count;

/* ========================= 基础参数 ========================= */

#define APP_ADC_REF_VOLTAGE 3.3f
#define APP_ADC_MAX_VALUE 4096.0f

/*
 * VOFA 输出周期。
 * 电流环 20kHz 运行，VOFA 只低频输出。
 */
#define APP_VOFA_PERIOD_MS 50U

/*
 * 自动给 Iq 阶跃。
 *
 * 0：关闭自动阶跃，推荐用于 Debug 手动调参
 * 1：启动后延时 APP_IQ_STEP_DELAY_MS 自动给 Iq
 */
#define APP_AUTO_IQ_STEP_ENABLE 0U

#define APP_IQ_STEP_DELAY_MS 3000U
#define APP_IQ_STEP_VALUE 0.05f

/* ========================= Debug 可修改变量 ========================= */

/*
 * Debug 里直接改这两个变量。
 *
 * g_id_ref_cmd：
 *   d 轴电流目标，一般保持 0。
 *
 * g_iq_ref_cmd：
 *   q 轴电流目标，用来测试电流环。
 *
 * 第一次建议：
 *   g_iq_ref_cmd = 0.02f ~ 0.05f
 */
volatile float g_id_ref_cmd = 0.0f;
volatile float g_iq_ref_cmd = 0.0f;

/*
 * Debug 里修改 PID 参数。
 *
 * 修改完参数后，把：
 *   g_pid_apply_cmd = 1
 *
 * 程序会重新调用 Set_PID_Id() / Set_PID_Iq()，
 * 然后自动把 g_pid_apply_cmd 清 0。
 */
volatile float g_id_kp = 1.0f;
volatile float g_id_ki = 300.0f;
volatile float g_id_kd = 0.0f;
volatile float g_id_limit = 2.0f;

volatile float g_iq_kp = 4.1f;
volatile float g_iq_ki = 2300.0f;
volatile float g_iq_kd = 0.0f;
volatile float g_iq_limit = 6.7f;

volatile uint8_t g_pid_apply_cmd = 0;

/*
 * 电流环使能。
 *
 * alignSensor() 成功后会自动置 1。
 * 如果你想临时关闭输出，可以在 Debug 里改成 0。
 */
volatile uint8_t g_current_loop_enable = 0;

/*
 * PWM 输出使能。
 *
 * 1：允许 SetSVPWM(app_vq, app_vd, app_angle_el)
 * 0：强制 SetSVPWM(0, 0, 0)
 *
 * 调参时如果电机异常，Debug 里立刻改成 0。
 */
volatile uint8_t g_pwm_output_enable = 1;

/* ========================= 电流环观测变量 ========================= */

static float app_adc_va = 0.0f;
static float app_adc_vb = 0.0f;

static float app_angle_mech = 0.0f;
static float app_angle_el = 0.0f;

static float app_cos_theta = 0.0f;
static float app_sin_theta = 0.0f;

static float app_id_ref = 0.0f;
static float app_iq_ref = 0.0f;

static float app_id_error = 0.0f;
static float app_iq_error = 0.0f;

static float app_vd = 0.0f;
static float app_vq = 0.0f;

static uint32_t last_vofa_tick = 0;
static uint32_t app_start_tick = 0;

/* ========================= 内部函数声明 ========================= */

static void App_ADC_Start(void);
static void App_CurrentLoop_RunOneCycle(void);
static void App_Current_Update(void);
static void App_Clarke_Park_Update(void);
static void App_Current_PID_Update(void);
static void App_Stop_Output(void);
static void App_Apply_PID_From_Debug(void);
static void App_PrintText(const char *text);

/* ========================= App_Init ========================= */

void App_Init(void)
{
    /*
     * 当前阶段：
     *   完整 FOC 电流环调试。
     *
     * 启动流程：
     *   1. 关闭驱动
     *   2. 初始化 AS5048A
     *   3. 启动 TIM1_CH4 + ADC 注入组
     *   4. INA240 零漂校准
     *   5. 设置 Id/Iq PID
     *   6. 启动三相 PWM
     *   7. alignSensor() 零位对齐
     *   8. 对齐成功后允许进入电流环
     */

#ifdef DRV_EN_GPIO_Port
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif

    g_current_loop_enable = 0;
    g_pwm_output_enable = 1;

    g_id_ref_cmd = 0.0f;
    g_iq_ref_cmd = 0.0f;

    App_PrintText("\r\n========================================\r\n");
    App_PrintText("[APP] FOC current loop test start\r\n");
    App_PrintText("[APP] Init AS5048A...\r\n");

    AS5048A_Init();
    Cal_Cycles_Init();

    App_PrintText("[APP] Start ADC injected conversion...\r\n");

    App_ADC_Start();

    HAL_Delay(100);

    App_PrintText("[APP] INA240 zero drift calibration...\r\n");

    /*
     * INA240_Init() 会读取 AD_JCon_Data[] 做零漂校准。
     * 所以前面必须先启动 ADC 注入采样。
     */
    INA240_Init();

#ifdef DRV_EN_GPIO_Port
    /*
     * 你的 INA240_Init() 结尾会打开驱动。
     * 当前还没准备好输出，所以这里先再次关闭。
     */
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif

    App_PrintText("[APP] Set current-loop PID...\r\n");

    Set_PID_Id(g_id_kp, g_id_ki, g_id_kd, g_id_limit);
    Set_PID_Iq(g_iq_kp, g_iq_ki, g_iq_kd, g_iq_limit);

    App_PrintText("[APP] Start TIM1 PWM and driver...\r\n");

    /*
     * BLDC_Init() 内部会：
     *   1. PB15 拉高，使能驱动
     *   2. 启动 TIM1 CH1/CH2/CH3 PWM
     */
    BLDC_Init();

    SetSVPWM(0.0f, 0.0f, 0.0f);
    HAL_Delay(300);

    App_PrintText("[APP] Start alignSensor...\r\n");

    /*
     * 零位对齐。
     * 这一步电机会轻微转动。
     * 必须架空电机，并且电源限流。
     */
    if (alignSensor())
    {
        g_current_loop_enable = 1;

        App_PrintText("[OK] alignSensor success\r\n");
        App_PrintText("[OK] zero_electric_angle valid\r\n");
        App_PrintText("[OK] Ready to enter current loop\r\n");
    }
    else
    {
        g_current_loop_enable = 0;
        App_Stop_Output();

        App_PrintText("[ERROR] alignSensor failed\r\n");
        App_PrintText("[ERROR] Current loop disabled\r\n");
    }

    app_id_ref = 0.0f;
    app_iq_ref = 0.0f;

    app_vd = 0.0f;
    app_vq = 0.0f;

    g_foc_flag = 0;
    g_foc_lost_count = 0;

    last_vofa_tick = HAL_GetTick();
    app_start_tick = HAL_GetTick();

    App_PrintText("========================================\r\n");
}

/* ========================= App_Start ========================= */

void App_Start(void)
{
    /*
     * alignSensor() 成功后，才启动 TIM6 电流环调度。
     */
    if (g_current_loop_enable)
    {
        g_foc_flag = 0;
        g_foc_lost_count = 0;

        app_start_tick = HAL_GetTick();

        HAL_TIM_Base_Start_IT(&htim6);

        App_PrintText("[OK] Current loop entered\r\n");
        App_PrintText("[OK] TIM6 20kHz current-loop scheduler started\r\n");
        App_PrintText("[DEBUG] Modify g_iq_ref_cmd to test current response\r\n");
        App_PrintText("[DEBUG] Modify g_id_kp/g_id_ki/g_iq_kp/g_iq_ki, then set g_pid_apply_cmd=1\r\n");
    }
    else
    {
        App_PrintText("[ERROR] Current loop not started because alignSensor failed\r\n");
    }
}

/* ========================= App_Loop ========================= */

void App_Loop(void)
{
    uint8_t run_task = 0;

#if APP_AUTO_IQ_STEP_ENABLE
    if (g_current_loop_enable)
    {
        if ((HAL_GetTick() - app_start_tick) >= APP_IQ_STEP_DELAY_MS)
        {
            g_iq_ref_cmd = APP_IQ_STEP_VALUE;
        }
        else
        {
            g_iq_ref_cmd = 0.0f;
        }
    }
#endif

    /*
     * Debug 修改 PID 后，把 g_pid_apply_cmd 置 1。
     * 这里低频检查并应用。
     */
    if (g_pid_apply_cmd)
    {
        g_pid_apply_cmd = 0;
        App_Apply_PID_From_Debug();
    }

    /*
     * 读取 TIM6 标志位。
     * 临界区必须极短。
     */
    __disable_irq();

    if (g_foc_flag)
    {
        g_foc_flag = 0;
        run_task = 1;
    }

    __enable_irq();

    /*
     * 20kHz 电流环任务。
     */
    if (run_task && g_current_loop_enable)
    {
        App_CurrentLoop_RunOneCycle();
    }

    //    /*
    //     * VOFA 低频输出。
    //     *
    //     * 输出 6 通道：
    //     *   CH1: id_ref
    //     *   CH2: i_d
    //     *   CH3: iq_ref
    //     *   CH4: i_q
    //     *   CH5: vd
    //     *   CH6: vq
    //     */
    //    if (HAL_GetTick() - last_vofa_tick >= APP_VOFA_PERIOD_MS)
    //    {
    //        last_vofa_tick = HAL_GetTick();

    //        Vofa_FireWater_DMA("%.6f,%.6f,%.6f",
    //
    //                           app_iq_ref,
    //                           i_q,
    //                           app_vd
    //                           );

    float vofa_data[3];

    vofa_data[0] = app_iq_ref;
    vofa_data[1] = i_q;
    vofa_data[2] = app_vd;


    Vofa_JustFloat_DMA(vofa_data, 3);

}

/* ========================= 启动 TIM1_CH4 + ADC 注入组 ========================= */

static void App_ADC_Start(void)
{
    /*
     * TIM1_CH4 作为 ADC 注入组触发点。
     * CH4 不需要外部引脚输出。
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
     */
    HAL_ADCEx_InjectedStart_IT(&hadc1);
}

/* ========================= 20kHz FOC 电流环 ========================= */

static void App_CurrentLoop_RunOneCycle(void)
{
    /*
     * Step 1：读取机械角度。
     * Get_Angle(2) 返回连续机械角度，单位 rad。
     */
    app_angle_mech = Get_Angle(2);

    /*
     * Step 2：机械角度转电角度。
     *
     * app_angle_el：
     *   未乘 dir 的电角度，用于 SetSVPWM()
     *
     * theta：
     *   乘了 dir 的电角度，用于 Park 变换
     */
    app_angle_el = _normalizeAngle(app_angle_mech * BLDC_Pole - zero_electric_angle);
    theta = _normalizeAngle((float)dir * app_angle_el);

    /*
     * Step 3：ADC 原始值转相电流。
     */
    App_Current_Update();

    /*
     * Step 4：Clarke / Park。
     */
    App_Clarke_Park_Update();

    /*
     * Step 5：Id/Iq 电流环 PID。
     */
    App_Current_PID_Update();

    /*
     * Step 6：SVPWM 输出。
     */
    if (g_pwm_output_enable)
    {
        /*
         * SetSVPWM() 参数顺序：
         *   SetSVPWM(Uq, Ud, angle_el)
         *
         * 注意：
         *   这里传 app_angle_el，不传 theta。
         *   因为 SetSVPWM() 内部还会再乘 dir。
         */
        SetSVPWM(app_vq, app_vd, app_angle_el);
    }
    else
    {
        SetSVPWM(0.0f, 0.0f, 0.0f);
    }
}

/* ========================= ADC 原始值转相电流 ========================= */

static void App_Current_Update(void)
{
    app_adc_va = ((float)AD_JCon_Data[0]) * APP_ADC_REF_VOLTAGE / APP_ADC_MAX_VALUE;
    app_adc_vb = ((float)AD_JCon_Data[1]) * APP_ADC_REF_VOLTAGE / APP_ADC_MAX_VALUE;

    current_a = (app_adc_va - offset_ia) * Gain_A;
    current_b = (app_adc_vb - offset_ib) * Gain_B;
    current_c = -(current_a + current_b);

    /*
     * 电流低通滤波。
     */
    current_a = LPF_Current_a(current_a);
    current_b = LPF_Current_b(current_b);
}

/* ========================= Clarke / Park 变换 ========================= */

static void App_Clarke_Park_Update(void)
{
    /*
     * Clarke：
     * 两相采样时，使用 A/B 两相推算 alpha/beta。
     */
    i_alpha = current_a;
    i_beta = (current_a + 2.0f * current_b) * _1_SQRT3;

    app_cos_theta = arm_cos_f32(theta);
    app_sin_theta = arm_sin_f32(theta);

    /*
     * Park：
     * alpha/beta -> d/q
     */
    i_d = i_alpha * app_cos_theta + i_beta * app_sin_theta;
    i_q = -i_alpha * app_sin_theta + i_beta * app_cos_theta;

    /*
     * d/q 电流滤波。
     */
    i_d = LPF_Current_d(i_d);
    i_q = LPF_Current_q(i_q);
}

/* ========================= Id/Iq 电流环 PID ========================= */

static void App_Current_PID_Update(void)
{
    app_id_ref = g_id_ref_cmd;
    app_iq_ref = g_iq_ref_cmd;

    app_id_error = app_id_ref - i_d;
    app_iq_error = app_iq_ref - i_q;

    app_vd = PID_Control_Id(app_id_error);
    app_vq = PID_Control_Iq(app_iq_error);
}

/* ========================= Debug 应用 PID 参数 ========================= */

static void App_Apply_PID_From_Debug(void)
{
    /*
     * 防止 Debug 误填负限幅。
     */
    if (g_id_limit < 0.1f)
    {
        g_id_limit = 0.1f;
    }

    if (g_iq_limit < 0.1f)
    {
        g_iq_limit = 0.1f;
    }

    Set_PID_Id(g_id_kp, g_id_ki, g_id_kd, g_id_limit);
    Set_PID_Iq(g_iq_kp, g_iq_ki, g_iq_kd, g_iq_limit);

    App_PrintText("[DEBUG] Current-loop PID updated\r\n");
}

/* ========================= 停止输出 ========================= */

static void App_Stop_Output(void)
{
    SetSVPWM(0.0f, 0.0f, 0.0f);

#ifdef DRV_EN_GPIO_Port
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif
}

/* ========================= 串口文本提示 ========================= */

static void App_PrintText(const char *text)
{
    /*
     * 只在初始化和调参提示时使用阻塞发送。
     * 不要在 20kHz 电流环任务里调用这个函数。
     */
    HAL_UART_Transmit(&huart1,
                      (uint8_t *)text,
                      (uint16_t)strlen(text),
                      100);
}
