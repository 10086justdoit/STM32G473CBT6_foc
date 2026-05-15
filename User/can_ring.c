#include "can_ring.h"
#include "foc_baremetal.h"

#define CAN_RING_SIZE    80U

static CAN_Rx_Msg s_can_ring[CAN_RING_SIZE];

static volatile uint8_t s_can_wr = 0;
static volatile uint8_t s_can_rd = 0;


/**
 * @brief 初始化 CAN 环形缓冲区
 */
void CAN_Ring_Init(void)
{
    s_can_wr = 0;
    s_can_rd = 0;
}


/**
 * @brief 在 FDCAN 接收中断中写入 Ring Buffer
 */
void CAN_Ring_Push_FromISR(const CAN_Rx_Msg *msg)
{
    uint8_t next;

    if (msg == 0)
    {
        return;
    }

    next = (uint8_t)((s_can_wr + 1U) % CAN_RING_SIZE);

    /*
     * 缓冲区满了就丢弃新数据。
     */
    if (next == s_can_rd)
    {
        return;
    }

    s_can_ring[s_can_wr] = *msg;
    s_can_wr = next;
}


/**
 * @brief 在主循环中处理 CAN 数据
 */
void CAN_Rx_Process_from_Ring(void)
{
    CAN_Rx_Msg rx_msg;

    /*
     * 为了避免一次处理太多 CAN 帧影响 FOC，
     * 每次 App_Loop 最多处理 2 帧。
     */
    uint8_t process_count = 0;

    while ((s_can_rd != s_can_wr) && (process_count < 2U))
    {
        rx_msg = s_can_ring[s_can_rd];
        s_can_rd = (uint8_t)((s_can_rd + 1U) % CAN_RING_SIZE);

        process_count++;

        /*
         * 按你原来的协议解析。
         * 如果协议格式不同，这里按你的 MyCAN 协议修改。
         */
        if (rx_msg.Length >= 16U &&
            rx_msg.Data[0] == 0xFF &&
            rx_msg.Data[13] == 0xFF)
        {
            int16_t joint_value;
            float last_joint_rad;

            joint_value = (int16_t)((rx_msg.Data[9] << 8) | rx_msg.Data[10]);
            last_joint_rad = (float)joint_value / 10000.0f;

            /*
             * 更新位置目标。
             */
            angle_target = last_joint_rad * 21.0f + 3.5f;
        }
    }
}
