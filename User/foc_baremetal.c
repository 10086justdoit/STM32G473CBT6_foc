#include "foc_baremetal.h"
#include "motor_config.h"

#include "FOC.h"
#include "PID.h"
#include "AS5048A.h"
#include "INA240.h"
#include "LowPassFilter.h"

#include "arm_math.h"

/*
 * ADC 注入组采样结果
 * 在 HAL_ADCEx_InjectedConvCpltCallback() 中更新。
 */
//uint16_t AD_JCon_Data[2] = {0, 0};

/*
 * 控制目标与误差
 */
float angle_target = MOTOR_DEFAULT_ANGLE_REF;
float angle_error  = 0.0f;

float vel_target = 0.0f;
float vel_error  = 0.0f;
float vel_now    = 0.0f;

float Id_target = 0.0f;
float Id_error  = 0.0f;
float Iq_target = 0.0f;
float Iq_error  = 0.0f;

/*
 * 电流变量
 */
/* current_a/current_b live in INA240.c; i_alpha/i_beta/i_d/i_q live in FOC.c. */

/*
 * 电压输出
 */
float vd = 0.0f;
float vq = 0.0f;

/*
 * 角度变量
 */
/* theta lives in FOC.c; Angle_el_lala lives in AS5048A.c. */
float Real_angle_el = 0.0f;

/*
 * 你的原工程里应该已有这些变量。
 * 如果编译提示重复定义，说明头文件里已经声明了，
 * 这里保留 extern 不会重复占内存。
 */
extern float zero_electric_angle;
extern int dir;

/*
 * INA240.c 里应该有这些零漂和增益变量。
 * 如果你的变量名不同，需要按你的 INA240.c 里实际名字修改。
 */
extern float offset_ia;
extern float offset_ib;
extern float Gain_A;
extern float Gain_B;

static uint16_t s_speed_loop_cnt = 0;
static uint16_t s_pos_loop_cnt   = 0;


/**
 * @brief FOC 裸机变量初始化
 */
void FOC_BareMetal_Init(void)
{
    AD_JCon_Data[0] = 0;
    AD_JCon_Data[1] = 0;

    angle_target = MOTOR_DEFAULT_ANGLE_REF;
    angle_error  = 0.0f;

    vel_target = 0.0f;
    vel_error  = 0.0f;
    vel_now    = 0.0f;

    Id_target = 0.0f;
    Id_error  = 0.0f;
    Iq_target = 0.0f;
    Iq_error  = 0.0f;

    current_a = 0.0f;
    current_b = 0.0f;

    i_alpha = 0.0f;
    i_beta  = 0.0f;
    i_d     = 0.0f;
    i_q     = 0.0f;

    vd = 0.0f;
    vq = 0.0f;

    theta         = 0.0f;
    Real_angle_el = 0.0f;
    Angle_el_lala = 0.0f;

    s_speed_loop_cnt = 0;
    s_pos_loop_cnt   = 0;
}


/**
 * @brief 执行一次 FOC 控制
 * @note  这个函数由 main while(1) 调用，调用频率由 TIM6 控制，目标 20kHz。
 */
void FOC_Run_one_cycle(void)
{
    float get_angle;
    float cos_theta;
    float sin_theta;

    /*
     * 1. 读取编码器角度
     * get_angle：机械角度，单位 rad。
     */
    get_angle = Get_Angle(2);

    /*
     * 这个变量用于 VOFA 观察。
     */
    Angle_el_lala = get_angle;

    /*
     * 2. 机械角度转换为电角度
     */
    Real_angle_el = _normalizeAngle(get_angle * MOTOR_POLE_PAIRS - zero_electric_angle);
    theta         = _normalizeAngle((float)dir * Real_angle_el);

    /*
     * 3. ADC 原始值转换为相电流
     * PA0 -> A 相
     * PA1 -> B 相
     */
    current_a = ((float)AD_JCon_Data[0] * 3.3f / 4096.0f - offset_ia) * Gain_A;
    current_b = ((float)AD_JCon_Data[1] * 3.3f / 4096.0f - offset_ib) * Gain_B;

    /*
     * 4. 相电流低通滤波
     */
    current_a = LPF_Current_a(current_a);
    current_b = LPF_Current_b(current_b);

    /*
     * 5. Clarke 变换
     */
    i_alpha = current_a;
    i_beta  = (current_a + 2.0f * current_b) * 0.57735026919f;

    /*
     * 6. Park 变换
     */
    cos_theta = arm_cos_f32(theta);
    sin_theta = arm_sin_f32(theta);

    i_d =  i_alpha * cos_theta + i_beta * sin_theta;
    i_q = -i_alpha * sin_theta + i_beta * cos_theta;

    i_d = LPF_Current_d(i_d);
    i_q = LPF_Current_q(i_q);

    /*
     * 7. 位置环：500Hz
     */
    s_pos_loop_cnt++;

    if (s_pos_loop_cnt >= POSITION_LOOP_DIV)
    {
        s_pos_loop_cnt = 0;

        angle_error = angle_target - get_angle;
        vel_target  = PID_Control_angle(angle_error);
    }

    /*
     * 8. 速度环：2kHz
     */
    s_speed_loop_cnt++;

    if (s_speed_loop_cnt >= SPEED_LOOP_DIV)
    {
        s_speed_loop_cnt = 0;

        vel_now   = Get_Velocity2(_normalizeAngle(get_angle));
        vel_now   = LPF_Vel(vel_now);
        vel_error = vel_target - vel_now;
        Iq_target = PID_Control_vel(vel_error);
    }

    /*
     * 9. 电流环：20kHz
     */
    Id_target = 0.0f;

    Id_error = Id_target - i_d;
    Iq_error = Iq_target - i_q;

    vd = PID_Control_Id(Id_error);
    vq = PID_Control_Iq(Iq_error);

    /*
     * 10. SVPWM 更新三相 PWM
     * 注意：你原来的 SetSVPWM 参数顺序是 SetSVPWM(Uq, Ud, angle_el)
     */
    SetSVPWM(vq, vd, Real_angle_el);
}
