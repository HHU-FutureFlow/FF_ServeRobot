//基于vofa+justfloat协议的波形输出模块

#ifndef BSP_LOG_H
#define BSP_LOG_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

//单帧最多支持的float波形通道数
#define BSP_LOG_CH    16U

/**
 *@brief 初始化vofa+波形输出通道
 *@details
 *内部调用bsp_usart_register注册串口实例，必须在bsp_start()启动外设前调用；
 *注册前需确保对应串口已经开启tx dma。
 *@param huart 用于连接vofa+的串口句柄指针（当前对应&huart3）
 *@return true 初始化成功
 *        false 重复初始化、参数非法、未开启tx dma或串口注册失败等
 */
bool bsp_log_init(UART_HandleTypeDef * huart);

/**
 *@brief 发送一帧vofa+justfloat浮点波形数据
 *@details
 *协议格式为：N个小端float原始字节+固定4字节帧尾{0x00，0x00，0x80，0x7F}
 *内部通过dma异步提交发送，不阻塞控制循环；如果发送前检查到NaN/Inf会直接拦截丢弃
 *@param ch float数据首地址，依次对应vofa+中的各个波形通道
 *@param cnt 本帧要发送的通道数量，范围：1~BSP_LOG_CH。
 *@return true 成功提交dma发送
 *        false 未初始化，参数非法存在NaN/Inf等
 */
bool bsp_log_vofa(const float *ch, uint8_t cnt);

#endif

