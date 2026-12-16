#ifndef BSP_USART_H
#define BSP_USART_H

#include "stm32f4xx_hal.h"

/**
 *@brief 启动UART循环DMA接收
 */
HAL_StatusTypeDef bsp_usart_start(UART_HandleTypeDef *huart);

/**
 *@brief 读取已经接收到的数据
 *@param destination 数据存放的地址
 *@param  capacity 目标缓冲区的容量
 *@return 实际读取的字节数
 */
uint16_t bsp_usart_read(uint8_t *destination, uint16_t capacity);

/**
 *@brief 异步发送串口数据
 */
HAL_StatusTypeDef bsp_usart_send(const uint8_t *data, uint16_t length);

#endif
