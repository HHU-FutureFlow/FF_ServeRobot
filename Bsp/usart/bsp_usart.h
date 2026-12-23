#ifndef BSP_USART_H
#define BSP_USART_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

//最大支持注册的串口设备数量（当前覆盖usart6、usart3、uart7并且预留一路）
#define BSP_USART_NUM    4U

//单次串口单次dma发送缓冲区大小
#define BSP_USART_TX_SIZE    128U

//单路串口单帧dma接收缓冲区大小
#define BSP_USART_RX_SIZE    128U

#endif