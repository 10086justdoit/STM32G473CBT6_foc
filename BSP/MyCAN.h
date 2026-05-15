#ifndef __MYCAN_H
#define __MYCAN_H

#include "main.h"
#include "fdcan.h"
#include "stm32g4xx_hal_fdcan.h"

// 发送数据结构体
typedef struct {
    uint32_t ID;         // 报文ID
    uint32_t IdType;     // ID类型（FDCAN_STANDARD_ID 或 FDCAN_EXTENDED_ID）
    uint32_t FrameType;  // 帧类型（FDCAN_DATA_FRAME 或 FDCAN_REMOTE_FRAME）
    uint8_t Length;      // 数据长度（0~8）
    uint8_t Data[8];       // 数据指针
} CAN_Tx_Msg;

// 接收数据结构体
typedef struct {
    uint32_t ID;         // 报文ID
    uint8_t Length;      // 数据长度（字节数）
    uint8_t Data[64];    // 数据缓冲（64字节，满足FD CAN最大数据）
    uint8_t IsExtended;  // 是否扩展帧
    uint8_t IsRemote;    // 是否遥控帧
} CAN_Rx_Msg;


HAL_StatusTypeDef Init_Filter(void);
HAL_StatusTypeDef MyCAN_Transmit(CAN_Tx_Msg *msg);

uint8_t MyCAN_ReceiveFlag(void); 
HAL_StatusTypeDef MyCAN_Receive(CAN_Rx_Msg *msg);
uint8_t FDCAN_DLC_To_Bytes(uint32_t dlc);

#endif










