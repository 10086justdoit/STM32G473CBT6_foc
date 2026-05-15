#include "VOFA.h"

/***************************  发送字符串 ******************************/

void Vofa_FireWater(const char *format, ...)
{
    uint8_t txBuffer[100];
    uint32_t n;
    va_list args;

    va_start(args, format);
    n = vsnprintf((char *)txBuffer, sizeof(txBuffer) - 2, format, args); // 预留2个字节用于\r\n

    // 在结尾添加\r\n
    if (n > 0 && n < sizeof(txBuffer) - 2) {
        txBuffer[n++] = '\r';
        txBuffer[n++] = '\n';
    }

    // 串口发送函数
    HAL_UART_Transmit(&huart1, txBuffer, n, 1000);

    va_end(args);
}

void Vofa_FireWater2(const char *format, ...)
{
    uint8_t txBuffer[100];
    uint32_t n;
    va_list args;

    va_start(args, format);
    n = vsnprintf((char *)txBuffer, sizeof(txBuffer) - 1, format, args); // 预留2个字节用于\r\n

    // 在结尾添加\r\n
    if (n > 0 && n < sizeof(txBuffer) - 1) 
		{
        txBuffer[n++] = '\n';
    }

    // 串口发送函数
    HAL_UART_Transmit(&huart1, txBuffer, n, 1000);

    va_end(args);
}

// 输入个数和数组地址
void Vofa_JustFloat(float *_data, uint8_t _num)
{    
	  uint8_t tempData[100];
    uint8_t temp_end[4] = {0, 0, 0x80, 0x7F};
    float temp_copy[_num];

    memcpy(&temp_copy, _data, sizeof(float) * _num);
    
    memcpy(tempData, (uint8_t *)&temp_copy, sizeof(temp_copy));
    memcpy(&tempData[_num * 4], &temp_end[0], 4);


		HAL_UART_Transmit(&huart1, tempData, (_num + 1) * 4, 1000);
			
//	  uint8_t tempData[100];  // 用于存储要发送的数据
//    uint8_t temp_end[4] = {0, 0, 0x80, 0x7F};  // 帧尾

//    // 复制浮点数据到临时数组
//    memcpy(tempData, _data, sizeof(float) * _num);

//    // 添加帧尾
//    memcpy(&tempData[_num * sizeof(float)], temp_end, sizeof(temp_end));

//    // 通过 UART 发送数据
//    HAL_UART_Transmit(&huart1, tempData, (_num * sizeof(float)) + sizeof(temp_end), 1000);  // 发送数据+帧尾	

}



/* ========================= VOFA DMA 非阻塞发送 ========================= */

/*
 * 注意：
 * DMA 发送不能使用局部数组。
 *
 * 错误写法：
 *   uint8_t txBuffer[100];
 *   HAL_UART_Transmit_DMA(&huart1, txBuffer, n);
 *
 * 因为 DMA 还没发完，函数已经返回，局部数组可能失效。
 *
 * 所以这里必须使用 static 全局缓冲区。
 */

static uint8_t vofa_dma_tx_buffer[128];
static volatile uint8_t vofa_dma_busy = 0;

/*
 * 查询 VOFA DMA 是否正在发送。
 */
uint8_t Vofa_IsBusy(void)
{
    return vofa_dma_busy;
}

/*
 * FireWater DMA 非阻塞发送。
 *
 * 返回值：
 *   1：本帧已经启动 DMA 发送
 *   0：上一帧还没发完，本帧丢弃
 */
uint8_t Vofa_FireWater_DMA(const char *format, ...)
{
    uint32_t n;
    va_list args;

    /*
     * 如果上一帧还没有发完，直接丢弃当前帧。
     * 这样不会阻塞 FOC 主循环。
     */
    if (vofa_dma_busy)
    {
        return 0;
    }

    va_start(args, format);
    n = vsnprintf((char *)vofa_dma_tx_buffer,
                  sizeof(vofa_dma_tx_buffer) - 2,
                  format,
                  args);
    va_end(args);

    if (n <= 0)
    {
        return 0;
    }

    if (n >= sizeof(vofa_dma_tx_buffer) - 2)
    {
        n = sizeof(vofa_dma_tx_buffer) - 2;
    }

    vofa_dma_tx_buffer[n++] = '\r';
    vofa_dma_tx_buffer[n++] = '\n';

    vofa_dma_busy = 1;

    if (HAL_UART_Transmit_DMA(&huart1, vofa_dma_tx_buffer, n) != HAL_OK)
    {
        vofa_dma_busy = 0;
        return 0;
    }

    return 1;
}

/*
 * JustFloat DMA 非阻塞发送
 *
 * VOFA 设置：
 *   数据引擎选择 JustFloat
 *
 * 数据格式：
 *   float1 float2 float3 ... + 帧尾 00 00 80 7F
 *
 * 返回值：
 *   1：成功启动 DMA 发送
 *   0：当前 DMA 忙，或者参数错误，本帧丢弃
 */
uint8_t Vofa_JustFloat_DMA(float *_data, uint8_t _num)
{
    uint32_t data_len;
    uint8_t temp_end[4] = {0, 0, 0x80, 0x7F};

    /*
     * 参数保护
     */
    if (_data == NULL)
    {
        return 0;
    }

    if (_num == 0)
    {
        return 0;
    }

    /*
     * vofa_dma_tx_buffer 是 128 字节。
     *
     * 每个 float 4 字节，最后还要加 4 字节帧尾。
     * 所以最大 float 数量：
     *   (128 - 4) / 4 = 31
     */
    if (_num > 31)
    {
        _num = 31;
    }

    /*
     * 如果上一帧还没有发完，直接丢弃当前帧。
     * 调试数据允许丢帧，不能阻塞 FOC。
     */
    if (vofa_dma_busy)
    {
        return 0;
    }

    data_len = (uint32_t)_num * sizeof(float);

    /*
     * 拷贝 float 数据。
     */
    memcpy(vofa_dma_tx_buffer,
           (uint8_t *)_data,
           data_len);

    /*
     * 添加 JustFloat 帧尾。
     */
    memcpy(&vofa_dma_tx_buffer[data_len],
           temp_end,
           4);

    vofa_dma_busy = 1;

    if (HAL_UART_Transmit_DMA(&huart1,
                              vofa_dma_tx_buffer,
                              data_len + 4) != HAL_OK)
    {
        vofa_dma_busy = 0;
        return 0;
    }

    return 1;
}

/*
 * UART DMA 发送完成回调入口。
 *
 * 这个函数不要直接被 HAL 调用。
 * HAL 调用的是 HAL_UART_TxCpltCallback()。
 * 你在 callbacks.c 里调用这个函数即可。
 */
void Vofa_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        vofa_dma_busy = 0;
    }
}


