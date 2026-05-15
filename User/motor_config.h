#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 电机参数配置
 * 根据你的原工程，6010 电机这里先按 11 对极处理。
 */
#define MOTOR_POLE_PAIRS          (11.0f)

/*
 * 控制周期
 */
#define FOC_CONTROL_FREQ_HZ       (20000.0f)
#define FOC_CONTROL_TS            (1.0f / FOC_CONTROL_FREQ_HZ)

/*
 * 控制环分频
 * 电流环：20 kHz，每次执行
 * 速度环：2 kHz，每 10 次执行
 * 位置环：500 Hz，每 40 次执行
 */
#define SPEED_LOOP_DIV            (10U)
#define POSITION_LOOP_DIV         (40U)

/*
 * 默认目标
 */
#define MOTOR_DEFAULT_ANGLE_REF   (3.5f)

/*
 * PID 参数
 */
#define PID_ID_KP                 (4.1f)
#define PID_ID_KI                 (2300.0f)
#define PID_ID_KD                 (0.0f)
#define PID_ID_LIMIT              (6.7f)

#define PID_IQ_KP                 (4.1f)
#define PID_IQ_KI                 (2300.0f)
#define PID_IQ_KD                 (0.0f)
#define PID_IQ_LIMIT              (6.7f)

#define PID_SPEED_KP              (0.25f)
#define PID_SPEED_KI              (15.0f)
#define PID_SPEED_KD              (0.0f)
#define PID_SPEED_LIMIT           (0.6f)

#define PID_ANGLE_KP              (1.0f)
#define PID_ANGLE_KI              (0.0f)
#define PID_ANGLE_KD              (0.0f)
#define PID_ANGLE_LIMIT           (5.0f)

#ifdef __cplusplus
}
#endif

#endif
