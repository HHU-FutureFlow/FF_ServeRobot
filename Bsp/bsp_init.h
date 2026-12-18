#ifndef BSP_INIT_H
#define BSP_INIT_H

#include <stdbool.h>

/**
 *@brief 初始化bsp驱动
 *@details
 *在cubemx生成的初始化函数执行完成后调用
 *当前进行以下操作：
 *1.初始化dwt计时器
 *2.检查usart6接收dma
 *3.启动usart6的dma接收
 *@return true 初始化成功
 *        false 初始化失败
 */
bool bsp_init(void);

/**
 *@brief 在电机注册完成后启动的bsp
 *@details
 *在所有电机完成注册后调用
 *当前进行以下操作：
 *1.配置can过滤器
 *2.启动can1
 *3.开启can接收中断通知
 *@return true 启动成功
 *        false 启动失败
 */
bool bsp_start(void);

#endif
