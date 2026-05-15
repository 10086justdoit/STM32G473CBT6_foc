#ifndef FOC_BAREMETAL_H
#define FOC_BAREMETAL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern uint16_t AD_JCon_Data[2];

extern float angle_target;
extern float angle_error;

extern float vel_target;
extern float vel_error;
extern float vel_now;

extern float Id_target;
extern float Id_error;
extern float Iq_target;
extern float Iq_error;

extern float current_a;
extern float current_b;

extern float i_alpha;
extern float i_beta;
extern float i_d;
extern float i_q;

extern float vd;
extern float vq;

extern float theta;
extern float Real_angle_el;
extern float Angle_el_lala;

void FOC_BareMetal_Init(void);
void FOC_Run_one_cycle(void);

#ifdef __cplusplus
}
#endif

#endif
