#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>

#include "stm32f4xx_hal_can.h"
#include "stm32f4xx_hal.h"

/**
 *@brief CAN接收回调函数类型
 *id 接收到的标准帧id
 *data 接收到的数据
 *length 接收到数据的长度
 */

typedef void(*BSP_CAN_RX)
(
    uint16_t id,
    const uint8_t *data,
    uint8_t length
);

/**
 *@brief 注册CAN设备
 */
bool bsp_can_register(uint8_t id, BSP_CAN_RX rx);

/**
 *@brief 配置过滤器并且启动CAN通信
 */
HAL_StatusTypeDef bsp_can_start(CAN_HandleTypeDef *hcan);

/**
 *@brief 发送CAN标准数据帧
 */
HAL_StatusTypeDef bsp_can_send(uint16_t id, const uint8_t *data, uint8_t length);

#endif