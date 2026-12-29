#ifndef INPUT_H
#define INPUT_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

/**
 *@brief 遥控器解析后的数据结构体
 */
typedef struct {
    bool online;    //当前是否在线
    float lx;       //左摇杆X归一化值[-1.0,1.0]，向右为正
    float ly;       //左摇杆Y归一化值[-1.0,1.0]，向上为正
    float rx;       //右摇杆X归一化值[-1.0,1.0]，向右为正
    float ry;       //左摇杆Y归一化值[-1.0,1.0]，向上为正
    float lt;       //左扳机归一化值[0.0,1.0]
    float rt;       //右扳机归一化值[0.0,1.0]
    uint16_t buttons;
}rc_input_t;

/**
 *@brief 初始化并注册遥控串口接收通道
 *@details 内部调用bsp_usart_register注册串口，必须在bsp_start()之前调用
 *@param huart 遥控接收串口句柄（当前对应&huart7）
 *@param overtime 遥控断连超时时间，单位ms（暂设为200ms）
 *@return true 注册成功
 *        false 参数非法、看门狗初始化失败或串口注册失败
 */
bool input_init(UART_HandleTypeDef *huart, uint32_t overtime);

/**
 *@brief 获取最新的遥控器状态与归一化数值
 *@param out 保存遥控数据的输出结构体指针
 *@return true 遥控器当前在线且数据有效
 *        false 参数非法、未初始化或遥控器已离线
 */
bool input_get(rc_input_t *out);

#endif
