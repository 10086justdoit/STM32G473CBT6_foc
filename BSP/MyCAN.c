#include "MyCAN.h"

/**
 * @brief  初始化FDCAN过滤器，配置为双ID列表模式
 * 
 * @details
 * 1. 使用过滤器0，设置为双ID列表模式（FDCAN_FILTER_DUAL）
 * 2. 仅接收标准ID为0x111和0x222的CAN帧
 * 3. 通过全局过滤器拒绝所有不符合条件的帧（包括不匹配的帧和远程帧）
 * 4. 匹配的帧将被存入RX FIFO0
 * 
 * @note 
 * - 标准ID范围：0x000-0x7FF（11位）
 * - 必须在CAN控制器启动前调用此函数（HAL_FDCAN_Start()之前）
 * 
 * @retval HAL_OK   过滤器配置成功
 * @retval HAL_ERROR配置失败，检查hfdcan3初始化状态
 */
 HAL_StatusTypeDef Init_Filter(void) 
{
    // --- 配置全局过滤器：拒绝所有非匹配帧 ---
    HAL_StatusTypeDef status = HAL_FDCAN_ConfigGlobalFilter(
        &hfdcan3, 
        FDCAN_REJECT,          // 拒绝不匹配的标准帧
        FDCAN_REJECT,          // 拒绝不匹配的扩展帧
        FDCAN_REJECT_REMOTE,   // 拒绝标准远程帧
        FDCAN_REJECT_REMOTE    // 拒绝扩展远程帧
    );
    if (status != HAL_OK) {
        return status;
    }

    // --- 单个过滤器配置：接收0x777 ---
    FDCAN_FilterTypeDef filter = {
        .IdType       = FDCAN_STANDARD_ID,     // 标准ID模式（11位）
        .FilterIndex  = 0,                     // 使用过滤器0
        .FilterType   = FDCAN_FILTER_DUAL,     // 双ID列表模式
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, // 存入FIFO0
        .FilterID1    = 0x088,                 // 第一个目标ID
        .FilterID2    = 0x123                  // 第二个目标ID
    };
    return HAL_FDCAN_ConfigFilter(&hfdcan3, &filter);
}


/**
 * @brief 发送 CAN 报文
 * @param msg 发送数据结构体指针
 * @retval HAL 状态
 */
HAL_StatusTypeDef MyCAN_Transmit(CAN_Tx_Msg *msg) 
{
    FDCAN_TxHeaderTypeDef TxHeader;

    // 基础参数
    TxHeader.Identifier = msg->ID;
    TxHeader.IdType = msg->IdType;
    TxHeader.TxFrameType = msg->FrameType;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;  // 错误状态指示
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS; // 不启用事件 FIFO
    TxHeader.MessageMarker = 0;                      // 消息标记（可选）

    // 关键修改：启用 CAN FD 和比特率切换
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;

    // 数据长度转换（支持 0~64 字节）
    if (msg->Length <= 8) 
		{
			// 经典 CAN 或短帧（0~8字节）
			switch (msg->Length) 
			{
				case 0:  TxHeader.DataLength = FDCAN_DLC_BYTES_0; break;
				case 1:  TxHeader.DataLength = FDCAN_DLC_BYTES_1; break;
				case 2:  TxHeader.DataLength = FDCAN_DLC_BYTES_2; break;
				case 3:  TxHeader.DataLength = FDCAN_DLC_BYTES_3; break;
				case 4:  TxHeader.DataLength = FDCAN_DLC_BYTES_4; break;
				case 5:  TxHeader.DataLength = FDCAN_DLC_BYTES_5; break;
				case 6:  TxHeader.DataLength = FDCAN_DLC_BYTES_6; break;
				case 7:  TxHeader.DataLength = FDCAN_DLC_BYTES_7; break;
				case 8:  TxHeader.DataLength = FDCAN_DLC_BYTES_8; break;
				default: return HAL_ERROR; // 不支持的长度
			}
    } 
		else 
		{
			// CAN FD 长帧（9~64字节）
			switch (msg->Length) 
			{
				case 12: TxHeader.DataLength = FDCAN_DLC_BYTES_12; break;
				case 16: TxHeader.DataLength = FDCAN_DLC_BYTES_16; break;
				case 20: TxHeader.DataLength = FDCAN_DLC_BYTES_20; break;
				case 24: TxHeader.DataLength = FDCAN_DLC_BYTES_24; break;
				case 32: TxHeader.DataLength = FDCAN_DLC_BYTES_32; break;
				case 48: TxHeader.DataLength = FDCAN_DLC_BYTES_48; break;
				case 64: TxHeader.DataLength = FDCAN_DLC_BYTES_64; break;
				default: return HAL_ERROR; // 不支持的 DLC
			}
    }

    // 调用 HAL 库发送
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &TxHeader, msg->Data);
}

/**
 * @brief 判断 RX FIFO0 是否有接收到的数据
 * @retval 1: 有数据；0: 无数据
 */
uint8_t MyCAN_ReceiveFlag(void) 
{
    return HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) > 0;
}

/**
 * @brief 接收 CAN 报文
 * @param msg 接收数据结构体指针，函数内部填充数据
 * @retval HAL 状态
 */
HAL_StatusTypeDef MyCAN_Receive(CAN_Rx_Msg *msg)
{
    FDCAN_RxHeaderTypeDef RxHeader;

    // 判断是否有数据
    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) == 0)
        return HAL_ERROR; // 无数据返回错误

    // 读取一帧数据
    if (HAL_FDCAN_GetRxMessage(&hfdcan3, FDCAN_RX_FIFO0, &RxHeader, msg->Data) != HAL_OK)
        return HAL_ERROR;

    msg->ID = RxHeader.Identifier;
    msg->Length = FDCAN_DLC_To_Bytes(RxHeader.DataLength);
    msg->IsExtended = (RxHeader.IdType == FDCAN_EXTENDED_ID) ? 1 : 0;
    msg->IsRemote = (RxHeader.RxFrameType == FDCAN_REMOTE_FRAME) ? 1 : 0;

    return HAL_OK;
}

/**
 * @brief DLC 转换为实际字节数
 */
uint8_t FDCAN_DLC_To_Bytes(uint32_t dlc)
{
    switch (dlc)
    {
			case FDCAN_DLC_BYTES_0:  return 0;
			case FDCAN_DLC_BYTES_1:  return 1;
			case FDCAN_DLC_BYTES_2:  return 2;
			case FDCAN_DLC_BYTES_3:  return 3;
			case FDCAN_DLC_BYTES_4:  return 4;
			case FDCAN_DLC_BYTES_5:  return 5;
			case FDCAN_DLC_BYTES_6:  return 6;
			case FDCAN_DLC_BYTES_7:  return 7;
			case FDCAN_DLC_BYTES_8:  return 8;
			case FDCAN_DLC_BYTES_12: return 12;
			case FDCAN_DLC_BYTES_16: return 16;
			case FDCAN_DLC_BYTES_20: return 20;
			case FDCAN_DLC_BYTES_24: return 24;
			case FDCAN_DLC_BYTES_32: return 32;
			case FDCAN_DLC_BYTES_48: return 48;
			case FDCAN_DLC_BYTES_64: return 64;
			default: return 0;
    }
}











