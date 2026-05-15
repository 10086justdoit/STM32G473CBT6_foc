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

#define APP_ADC_REF_VOLTAGE          3.3f
#define APP_ADC_MAX_VALUE            4096.0f

/*
 * 电流环 20kHz。
 * 速度环 2kHz。
 *
 * 20kHz / 10 = 2kHz
 */
#define APP_SPEED_LOOP_DIV           10U

/*
 * VOFA 输出周期。
 *
 * 用 JustFloat DMA，可以 5ms 或 10ms。
 * 如果波形太快看不清，改成 10U 或 20U。
 */
#define APP_VOFA_PERIOD_MS           5U

/*
 * 自动速度阶跃。
 *
 * 0：关闭，推荐 Debug 手动改 g_vel_ref_cmd
 * 1：自动做速度阶跃
 */
#define APP_AUTO_SPEED_STEP_ENABLE   0U

#define APP_SPEED_STEP_HOLD_MS       3000U
#define APP_SPEED_STEP_VALUE         0.05f

/* ========================= Debug 可修改变量 ========================= */

/*
 * 速度目标。
 *
 * 当前 Get_Velocity2() 按你的原代码习惯，返回接近 rps。
 *
 * g_vel_ref_cmd = 0.05  大约 3 rpm
 * g_vel_ref_cmd = 0.10  大约 6 rpm
 */
volatile float g_vel_ref_cmd = 0.0f;

/*
 * 手动电流目标。
 *
 * 当 g_speed_loop_enable = 0 时：
 *   app_iq_ref = g_iq_ref_cmd
 *
 * 当 g_speed_loop_enable = 1 时：
 *   app_iq_ref = 速度环输出
 */
volatile float g_id_ref_cmd = 0.0f;
volatile float g_iq_ref_cmd = 0.0f;

/*
 * 速度环使能。
 *
 * 1：速度环控制 iq_ref
 * 0：关闭速度环，回到手动电流环模式
 */
volatile uint8_t g_speed_loop_enable = 1;

/*
 * 电流环使能。
 * alignSensor() 成功后自动置 1。
 */
volatile uint8_t g_current_loop_enable = 0;

/*
 * PWM 输出使能。
 *
 * 异常时 Debug 里立刻改成 0，可以强制停止 SVPWM 输出。
 */
volatile uint8_t g_pwm_output_enable = 1;

/* ========================= Debug 可修改 PID 参数 ========================= */

/*
 * 电流环 PI。
 * 你现在已经验证 1.0 / 300 可以稳定跟随 0.05A。
 */
volatile float g_id_kp = 4.1f;
volatile float g_id_ki = 2300.0f;
volatile float g_id_kd = 0.0f;
volatile float g_id_limit = 6.0f;

volatile float g_iq_kp = 4.1f;
volatile float g_iq_ki = 2300.0f;
volatile float g_iq_kd = 0.0f;
volatile float g_iq_limit = 6.0f;

/*
 * 速度环 PI。
 *
 * g_speed_limit 是速度环输出限幅，也就是最大 iq_ref。
 * 第一次速度环测试建议 0.10A，不要直接上 0.6A。
 */
volatile float g_speed_kp = 0.25f;
volatile float g_speed_ki = 15.0f;
volatile float g_speed_kd = 0.0f;
volatile float g_speed_limit = 0.60f;  

/*
 * 修改 PID 后，把 g_pid_apply_cmd 改成 1。
 * 程序会重新调用 Set_PID_xxx()，然后自动清 0。
 */
volatile uint8_t g_pid_apply_cmd = 1;

/* ========================= 观测变量 ========================= */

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

static float app_vel_ref = 0.0f;
static float app_vel_meas = 0.0f;
static float app_vel_error = 0.0f;

static uint16_t app_speed_loop_cnt = 0;

static uint32_t last_vofa_tick = 0;

/* ========================= 内部函数声明 ========================= */

static void App_ADC_Start(void);
static void App_Control_RunOneCycle(void);
static void App_Current_Update(void);
static void App_Clarke_Park_Update(void);
static void App_SpeedLoop_Update(void);
static void App_Current_PID_Update(void);
static void App_Apply_PID_From_Debug(void);
static void App_Stop_Output(void);
static void App_PrintText(const char *text);

#if APP_AUTO_SPEED_STEP_ENABLE
static void App_SpeedStep_Test(void);
#endif

/* ========================= App_Init ========================= */

void App_Init(void)
{
#ifdef DRV_EN_GPIO_Port
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif

    g_current_loop_enable = 0;
    g_pwm_output_enable = 1;
    g_speed_loop_enable = 1;

    g_id_ref_cmd = 0.0f;
    g_iq_ref_cmd = 0.0f;
    g_vel_ref_cmd = 0.0f;

    App_PrintText("\r\n========================================\r\n");
    App_PrintText("[APP] FOC speed-loop test start\r\n");
    App_PrintText("[APP] Init AS5048A...\r\n");

    AS5048A_Init();
    Cal_Cycles_Init();

    App_PrintText("[APP] Start ADC injected conversion...\r\n");

    App_ADC_Start();

    HAL_Delay(100);

    App_PrintText("[APP] INA240 zero drift calibration...\r\n");

    INA240_Init();

#ifdef DRV_EN_GPIO_Port
    /*
     * INA240_Init() 结尾会打开驱动。
     * 当前还没准备好输出，所以这里先关掉。
     */
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
#endif

    App_PrintText("[APP] Set current-loop and speed-loop PID...\r\n");

    Set_PID_Id(g_id_kp, g_id_ki, g_id_kd, g_id_limit);
    Set_PID_Iq(g_iq_kp, g_iq_ki, g_iq_kd, g_iq_limit);
    Set_PID_vel(g_speed_kp, g_speed_ki, g_speed_kd, g_speed_limit);

    App_PrintText("[APP] Start TIM1 PWM and driver...\r\n");

    BLDC_Init();

    SetSVPWM(0.0f, 0.0f, 0.0f);
    HAL_Delay(300);

    App_PrintText("[APP] Start alignSensor...\r\n");

    if (alignSensor())
    {
        g_current_loop_enable = 1;

        App_PrintText("[OK] alignSensor success\r\n");
        App_PrintText("[OK] Ready to enter current loop + speed loop\r\n");
    }
    else
    {
        g_current_loop_enable = 0;
        App_Stop_Output();

        App_PrintText("[ERROR] alignSensor failed\r\n");
        App_PrintText("[ERROR] Control loop disabled\r\n");
    }

    app_id_ref = 0.0f;
    app_iq_ref = 0.0f;
    app_vel_ref = 0.0f;
    app_vel_meas = 0.0f;

    app_vd = 0.0f;
    app_vq = 0.0f;

    app_speed_loop_cnt = 0;

    g_foc_flag = 0;
    g_foc_lost_count = 0;

    last_vofa_tick = HAL_GetTick();

    App_PrintText("========================================\r\n");
}

/* ========================= App_Start ========================= */

void App_Start(void)
{
    if (g_current_loop_enable)
    {
        g_foc_flag = 0;
        g_foc_lost_count = 0;

        HAL_TIM_Base_Start_IT(&htim6);

        App_PrintText("[OK] TIM6 20kHz scheduler started\r\n");
        App_PrintText("[OK] Speed loop enabled\r\n");
        App_PrintText("[DEBUG] Modify g_vel_ref_cmd to test speed loop\r\n");
        App_PrintText("[DEBUG] First try: g_vel_ref_cmd = 0.02 or 0.05\r\n");
        App_PrintText("[DEBUG] Emergency stop: g_pwm_output_enable = 0\r\n");
    }
    else
    {
        App_PrintText("[ERROR] Speed loop not started because alignSensor failed\r\n");
    }
}

/* ========================= App_Loop ========================= */

void App_Loop(void)
{
    uint8_t run_task = 0;

#if APP_AUTO_SPEED_STEP_ENABLE
    App_SpeedStep_Test();
#endif

    if (g_pid_apply_cmd)
    {
        g_pid_apply_cmd = 0;
        App_Apply_PID_From_Debug();
    }

    __disable_irq();

    if (g_foc_flag)
    {
        g_foc_flag = 0;
        run_task = 1;
    }

    __enable_irq();

    if (run_task && g_current_loop_enable)
    {
        App_Control_RunOneCycle();
    }

    /*
     * VOFA 输出 6 通道，JustFloat：
     *
     * CH1: vel_ref
     * CH2: vel_meas
     * CH3: iq_ref
     * CH4: i_q
     * CH5: vd
     * CH6: vq
     */
    if (HAL_GetTick() - last_vofa_tick >= APP_VOFA_PERIOD_MS)
    {
        float vofa_data[6];

        last_vofa_tick = HAL_GetTick();

        vofa_data[0] = app_vel_ref;
        vofa_data[1] = app_vel_meas;
        vofa_data[2] = app_iq_ref;
        vofa_data[3] = i_q;
        vofa_data[4] = app_vd;
        vofa_data[5] = app_vq;

        Vofa_JustFloat_DMA(vofa_data, 6);
    }
}

/* ========================= 启动 TIM1_CH4 + ADC 注入组 ========================= */

static void App_ADC_Start(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 2125);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_Delay(10);

    HAL_ADCEx_InjectedStart_IT(&hadc1);
}

/* ========================= 20kHz 控制主流程 ========================= */

static void App_Control_RunOneCycle(void)
{
    /*
     * Step 1：读取机械角度
     */
    app_angle_mech = Get_Angle(2);

    /*
     * Step 2：机械角度转电角度
     */
    app_angle_el = _normalizeAngle(app_angle_mech * BLDC_Pole - zero_electric_angle);
    theta = _normalizeAngle((float)dir * app_angle_el);

    /*
     * Step 3：电流采样
     */
    App_Current_Update();

    /*
     * Step 4：Clarke / Park
     */
    App_Clarke_Park_Update();

    /*
     * Step 5：速度环，2kHz
     */
    app_speed_loop_cnt++;

    if (app_speed_loop_cnt >= APP_SPEED_LOOP_DIV)
    {
        app_speed_loop_cnt = 0;
        App_SpeedLoop_Update();
    }

    /*
     * Step 6：电流环，20kHz
     */
    App_Current_PID_Update();

    /*
     * Step 7：SVPWM
     */
    if (g_pwm_output_enable)
    {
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

    current_a = LPF_Current_a(current_a);
    current_b = LPF_Current_b(current_b);
}

/* ========================= Clarke / Park ========================= */

static void App_Clarke_Park_Update(void)
{
    i_alpha = current_a;
    i_beta = (current_a + 2.0f * current_b) * _1_SQRT3;

    app_cos_theta = arm_cos_f32(theta);
    app_sin_theta = arm_sin_f32(theta);

    i_d =  i_alpha * app_cos_theta + i_beta * app_sin_theta;
    i_q = -i_alpha * app_sin_theta + i_beta * app_cos_theta;

    i_d = LPF_Current_d(i_d);
    i_q = LPF_Current_q(i_q);
}

/* ========================= 速度环：2kHz ========================= */

static void App_SpeedLoop_Update(void)
{
    /*
     * g_speed_loop_enable = 1：
     *   速度环输出 iq_ref。
     *
     * g_speed_loop_enable = 0：
     *   手动电流环，iq_ref = g_iq_ref_cmd。
     */
    if (g_speed_loop_enable)
    {
        app_vel_ref = g_vel_ref_cmd;

        /*
         * Get_Velocity2() 当前按你的工程习惯返回 rps。
         */
        app_vel_meas = Get_Velocity2(_normalizeAngle(app_angle_mech));
        app_vel_meas = LPF_Vel(app_vel_meas);

        app_vel_error = app_vel_ref - app_vel_meas;

        /*
         * 速度环输出就是 q 轴电流目标。
         */
        app_iq_ref = PID_Control_vel(app_vel_error);
    }
    else
    {
        app_vel_ref = 0.0f;
        app_vel_meas = 0.0f;
        app_vel_error = 0.0f;

        app_iq_ref = g_iq_ref_cmd;
    }
}

/* ========================= 电流环：20kHz ========================= */

static void App_Current_PID_Update(void)
{
    app_id_ref = g_id_ref_cmd;

    app_id_error = app_id_ref - i_d;
    app_iq_error = app_iq_ref - i_q;

    app_vd = PID_Control_Id(app_id_error);
    app_vq = PID_Control_Iq(app_iq_error);
}

/* ========================= Debug 应用 PID 参数 ========================= */

static void App_Apply_PID_From_Debug(void)
{
    if (g_id_limit < 0.1f)
    {
        g_id_limit = 0.1f;
    }

    if (g_iq_limit < 0.1f)
    {
        g_iq_limit = 0.1f;
    }

    if (g_speed_limit < 0.01f)
    {
        g_speed_limit = 0.01f;
    }

    Set_PID_Id(g_id_kp, g_id_ki, g_id_kd, g_id_limit);
    Set_PID_Iq(g_iq_kp, g_iq_ki, g_iq_kd, g_iq_limit);
    Set_PID_vel(g_speed_kp, g_speed_ki, g_speed_kd, g_speed_limit);

    App_PrintText("[DEBUG] Current-loop and speed-loop PID updated\r\n");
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
    HAL_UART_Transmit(&huart1,
                      (uint8_t *)text,
                      (uint16_t)strlen(text),
                      100);
}

#if APP_AUTO_SPEED_STEP_ENABLE
static void App_SpeedStep_Test(void)
{
    uint32_t t;
    uint32_t phase;

    if (g_current_loop_enable == 0)
    {
        g_vel_ref_cmd = 0.0f;
        return;
    }

    t = HAL_GetTick() % (APP_SPEED_STEP_HOLD_MS * 4U);
    phase = t / APP_SPEED_STEP_HOLD_MS;

    switch (phase)
    {
        case 0:
            g_vel_ref_cmd = 0.0f;
            break;

        case 1:
            g_vel_ref_cmd = APP_SPEED_STEP_VALUE;
            break;

        case 2:
            g_vel_ref_cmd = 0.0f;
            break;

        case 3:
            g_vel_ref_cmd = -APP_SPEED_STEP_VALUE;
            break;

        default:
            g_vel_ref_cmd = 0.0f;
            break;
    }
}
#endif
