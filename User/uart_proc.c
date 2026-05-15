#include "uart_proc.h"

#include "main.h"
#include "usart.h"

#include "VOFA.h"
#include "foc_baremetal.h"

/**
 * @brief VOFA 串口输出任务
 * @note  裸机里面不能每次 while 都发，否则会严重影响 FOC。
 *        这里限制为大约 1ms 发送一次。
 */
void UART_Proc(void)
{
    static uint32_t s_last_tick = 0;

    float vofa_buf[6];

    /*
     * 1ms 发送一次。
     */
    if ((HAL_GetTick() - s_last_tick) < 1U)
    {
        return;
    }

    s_last_tick = HAL_GetTick();

    /*
     * 建议先只看这 6 个核心变量。
     */
    vofa_buf[0] = Id_target;
    vofa_buf[1] = i_d;
    vofa_buf[2] = Iq_target;
    vofa_buf[3] = i_q;
    vofa_buf[4] = vd;
    vofa_buf[5] = vq;

    Vofa_FireWater("%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
                   vofa_buf[0], vofa_buf[1], vofa_buf[2],
                   vofa_buf[3], vofa_buf[4], vofa_buf[5]);
}
