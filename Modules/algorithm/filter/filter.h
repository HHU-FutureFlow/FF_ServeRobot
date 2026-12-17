#ifndef FILTER_H
#define FILTER_H

#include <stdbool.h>

/**
 *@brief 一阶低通滤波器结构体
 */
//y(k)=αx(k)+(1-α)y(k-1);α=Δt/(τ+Δt)
typedef struct {
    float tau;    //滤波时间常数τ：越大滤波效果越强，响应越慢
    float output;    //y(k-1)
    bool ready;    //初始化标志
    bool first_sample;    //首次采样的标志
}filter_lpf1;

/**
 *@brief 初始化一阶低通滤波器
 *@param f 滤波器结构体地址
 *@param tau 滤波时间常数τ
 *@return true 初始化成功
 *        false 初始化失败
 */
bool filter_lpf1_init(filter_lpf1 *f, float tau);

/**
 *@brief 复位一阶低通滤波器
 *当电机重新使能，电机长时间离线后恢复等情况下清除历史滤波的数据，滤波参数保留
 *@param f 滤波器结构体指针
 */
void filter_lpf1_reset(filter_lpf1 *f);

/**
 *@brief 执行一次一阶低通滤波器
 *@param f 滤波器结构体地址
 *@param input 当前输入数据
 *@param dt 实际的采样周期
 *@param out 滤波结果存放地址
 *@return true 计算成功
 *        false 计算失败
 */
bool filter_lpf1_cal(filter_lpf1 *f, float input, float dt, float *out);

#endif

