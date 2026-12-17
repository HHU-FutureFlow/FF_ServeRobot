#ifndef PID_H
#define PID_H

#include <stdbool.h>

/**
 *@brief PID参数结构体
 */
typedef struct {
    float kp;
    float ki;
    float kd;
    float i_limit;
    float out_limit;    //总输出限幅
    float d_tau;    //微分低通滤波常数
    float max_dt;    //最大允许控制周期
}pid_config;

/**
 *@brief PID控制器实例结构体
 */
typedef struct {
    pid_config config;
    float p;
    float i;
    float d;
    float out;
    float last_error;    //上一次误差，用来梯形积分计算
    float last_measure;    //上一次测量值，用于测量值微分计算
    bool has_history;    //判断是否存在历史数据，防止第一次运行产生错误的积分与微分结果
    bool ready;    //初始化完成标志
}pid_controller;

/**
 *@brief 初始化PID控制器
 *@param pid PID控制器实例地址
 *@param config PID配置参数地址
 *@return true 初始化成功
 *        false 初始化失败
 */
bool pid_init(pid_controller *pid, const pid_config *config);

/**
 *@brief 复位PID控制器
 *@param pid PID控制器实例地址
 */
void pid_reset(pid_controller *pid);

/**
 *@brief 执行一次PID计算
 *@param pid PID控制器实例地址
 *@param target 目标值
 *@param measure 实际测量值
 *@param dt 实际控制周期
 *@param out 最终输出值存放地址
 *@return true 计算成功
 *        false 计算失败
 */
bool pid_cal(pid_controller *pid, float target, float measure, float dt, float *out);

#endif

