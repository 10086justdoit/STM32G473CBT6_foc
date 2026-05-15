#include "app_main.h"

#include "main.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

#include "AS5048A.h"
#include "Delay.h"
#include "VOFA.h"
#include "FOC.h"

/* ========================= PWM 开环测试参数 ========================= */

/*
 * 测试电压。
 *
 * 第一次建议用 0.5f ~ 0.8f。
 * 如果电机完全没反应，再慢慢加到 1.0f。
 * 不要一开始给太大。
 */
#define APP_TEST_UQ             0.8f

/*
 * 电角度每次增加量。
 *
 * App_Loop 里每 1ms 执行一次：
 *   0.003 rad/ms = 3 rad/s 电角速度
 *
 * 机械速度约为：
 *   3 / 11 / 2π * 60 ≈ 2.6 rpm
 *
 * 所以这是一个很慢的开环旋转测试。
 */
#define APP_TEST_ANGLE_STEP     0.003f

/*
 * VOFA 输出周期。
 */
#define APP_VOFA_PERIOD_MS      20U

/* ========================= 测试变量 ========================= */

static float test_angle_el = 0.0f;

static float encoder_angle = 0.0f;

static uint32_t last_pwm_time = 0;
static uint32_t last_vofa_time = 0;

/* ========================= App_Init ========================= */

void App_Init(void)
{
    /*
     * 当前阶段测试：
     *   1. TIM1 三相 PWM
     *   2. FOC/BLDC_Init()
     *   3. SetSVPWM()
     *
     * 暂时不启动：
     *   ADC
     *   TIM6
     *   电流环
     *   速度环
     *   位置环
     */

    AS5048A_Init();

    Cal_Cycles_Init();

    HAL_Delay(100);

    /*
     * 启动三相 PWM。
     *
     * 你的 BLDC_Init() 内部会：
     *   1. PB15 置 1，使能驱动
     *   2. 启动 TIM1 CH1/CH2/CH3 PWM
     */
    BLDC_Init();

    /*
     * 先输出 0，确保启动瞬间不乱给电压。
     */
    SetSVPWM(0.0f, 0.0f, 0.0f);

    HAL_Delay(500);

    Vofa_FireWater("%.3f,%.3f,%.3f,%.3f,%.3f,%.3f",
                   0.0f,
                   0.0f,
                   0.0f,
                   0.0f,
                   0.0f,
                   0.0f);
}

/* ========================= App_Start ========================= */

void App_Start(void)
{
    /*
     * 当前阶段不用启动 TIM6 中断。
     * PWM 是由 TIM1 硬件自己输出的。
     */
}

/* ========================= App_Loop ========================= */

void App_Loop(void)
{
    /*
     * 每 1ms 更新一次开环电角度。
     */
    if (HAL_GetTick() - last_pwm_time >= 1U)
    {
        last_pwm_time = HAL_GetTick();

        test_angle_el += APP_TEST_ANGLE_STEP;

        if (test_angle_el >= _2PI)
        {
            test_angle_el -= _2PI;
        }

        /*
         * 开环 SVPWM 输出。
         *
         * Uq = APP_TEST_UQ
         * Ud = 0
         * angle_el = test_angle_el
         */
        SetSVPWM(APP_TEST_UQ, 0.0f, test_angle_el);
    }

    /*
     * 每 20ms 输出一次 VOFA。
     */
    if (HAL_GetTick() - last_vofa_time >= APP_VOFA_PERIOD_MS)
    {
        last_vofa_time = HAL_GetTick();

        /*
         * 读取编码器连续机械角度。
         * 当前只是辅助观察，不参与控制。
         */
        encoder_angle = Get_Angle(2);

        /*
         * 输出 6 个通道：
         *
         * CH1: test_angle_el    当前开环电角度
         * CH2: encoder_angle    编码器机械角度
         * CH3: Ta               A 相占空比比例
         * CH4: Tb               B 相占空比比例
         * CH5: Tc               C 相占空比比例
         * CH6: sector           SVPWM 扇区
         */
        Vofa_FireWater("%.6f,%.6f,%.6f,%.6f,%.6f,%.3f",
                       test_angle_el,
                       encoder_angle,
                       Ta,
                       Tb,
                       Tc,
                       (float)sector);
    }
}
