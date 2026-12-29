/*当前配置主频为168MHz，1s经过168000000个CPU周期*/

#ifndef BSP_DWT_H
#define BSP_DWT_H

#include <stdint.h>
#include <stdbool.h>

/**
 *@brief 初始化DWT
 *@return true 成功
 *        false 失败
 */
bool bsp_dwt_init(void);

/**
 *@brief 获取当前CPU周期计数值
 *@return 当前周期计数值
 */
 uint32_t bsp_dwt_now(void);

/**
 *@brief 计算两次计数之间的时间差
 *@param start 起始计数
 *@param end   结束计数
 *@return 时间差，单位us
 */
 uint32_t bsp_dwt_deltaT1(uint32_t start, uint32_t end);

/**
 *@brief 获取距离上一次调用所经过的时间
 *@param last 上一次的周期计数的地址
 *@return 时间差，单位为s
 */
float bsp_dwt_deltaT2(uint32_t *last);

/**
 *@brief 获取DWT累计时间，168MHz时的回绕大概是25.57s，一个回绕周期必须调用一次
 */
uint64_t bsp_dwt_get_us(void);

/**
 *@brief 微秒级阻塞延时
 *@param us 延时时间，单位us
 */
void bsp_dwt_delay_us(uint32_t us);

#endif