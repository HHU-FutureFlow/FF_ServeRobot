#ifndef BSP_INIT_H
#define BSP_INIT_H

#include <stdbool.h>

/**
 *@brief 初始化bsp驱动
 *@details
 *在cubemx生成的初始化函数执行完成后调用
 *当前进行以下操作：
 *1.初始化dwt计时器
 *@return true 初始化成功
 *        false 初始化失败
 */
bool bsp_init(void);

/**
 *@brief 在设备注册完成后启动的bsp
 *@details
 *在所有can与串口设备完成注册后调用
 *当前进行以下操作：
 *1.启动所有已注册串口的dma空闲接收
 *2.配置can过滤器并启动can1接收中断通知
 *@return true 启动成功
 *        false 启动失败
 */
bool bsp_start(void);

#endif
