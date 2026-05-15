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

