//第一版就是usart6+dma循环接收+中断发送

#include "bsp_usart.h"
#include <string.h>

#define RX_SIZE 256U

//DMA接收缓冲区，会在CPU之外修改数组的内容
static volatile uint8_t rx[RX_SIZE];

//异步发送缓冲区
static uint8_t tx[128];

//当前读取位置
static uint16_t read;

static UART_HandleTypeDef *usart_handle;

/**
 *@brief 启动串口DMA配置
 */
HAL_StatusTypeDef bsp_usart_start(UART_HandleTypeDef *huart)
{
    if (usart_handle != NULL ||
        huart == NULL ||
        huart->Instance != USART6) {
        return HAL_ERROR;
    }

    read = 0;

    HAL_StatusTypeDef status;

    status = HAL_UART_Receive_DMA(huart, (uint8_t *)&rx, RX_SIZE);

    if (status == HAL_OK) {
        usart_handle = huart;
    }

    return status;
}

/**
 *@brief 从DMA循环缓冲区读取数据
 */
uint16_t bsp_usart_read(uint8_t *destination, uint16_t capacity)
{
    if (usart_handle == NULL ||
        destination == NULL ||
        capacity == 0) {
        return 0;
    };

    //DMA的NDTR寄存器表示当前还需要搬来多少数据，用总长度减去剩余长度，就可以知道当前DMA写入的位置
    uint16_t write = (RX_SIZE - __HAL_DMA_GET_COUNTER(usart_handle->hdmarx))%RX_SIZE;

    uint16_t n = 0;

    while (read != write && n < capacity) {
        destination[n++] = rx[read];

        read = (read + 1) % RX_SIZE;
    }

    return n;
}

/**
 *@brief 使用中断方式发送串口数据
 */
HAL_StatusTypeDef bsp_usart_send(const uint8_t *data, uint16_t length)
{
    if (usart_handle == NULL ||
        data == NULL ||
        length == 0 ||
        length > sizeof(tx)) {
        return HAL_ERROR;
    }

    //需要对上次发送是否已经完成进行判断，以防止正在发送的数据被覆盖
    if (usart_handle->gState != HAL_UART_STATE_READY) {
        return HAL_BUSY;
    }

    memcpy(tx, data, length);

    return HAL_UART_Transmit_IT(usart_handle, tx, length);
}