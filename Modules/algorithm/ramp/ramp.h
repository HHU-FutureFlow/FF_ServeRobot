//参考Sguan电机库边写的斜坡规划器

#ifndef RAMP_H
#define RAMP_H

#include <stdbool.h>

/**
 *@brief 一阶速度斜坡规划器结构体
 */
typedef struct {
    float max_rate;    //允许的最大变化率
    float max_dt;      //允许的最大调用间隔
    float out;         //当前规划输出值
    bool ready;        //初始化完成标志
}ramp_vel_t;

/**
 *@brief 二阶梯形位置-速度轨迹规划器配置结构体
 */
typedef struct {
    float max_vel;       //允许的最大运动速度
    float max_acc;       //允许的最大加/减速度
    float arrive_tol;    //到位判断位置容差
    float max_dt;        //允许的最大步长dt
}ramp_pos_config;

/**
 *@brief 二阶梯形位置-速度轨迹规划器运行实例
 */
typedef struct {
    ramp_pos_config config;
    float pos;       //当前规划出的参考位置
    float vel;       //当前规划出的参考速度
    float target;    //当前要达到的目标
    bool arrived;    //是否已经平稳到达目标并停稳
    bool ready;      //初始化完成标志
}ramp_pos_t;

/**
 *@brief 初始化一阶速度斜坡器
 *@param r 斜坡器实例指针
 *@param max_rate 最大变化率
 *@param max_dt 最大允许步长
 *@return true 初始化成功
 *        false 初始化失败，参数非法
 */
bool ramp_vel_init(ramp_vel_t *r, float max_rate, float max_dt);

/**
 *@brief 复位一阶速度斜坡器输出
 *@param r 斜坡器实例指针
 *@param  init_value 复位后的起始输出值
 */
void ramp_vel_reset(ramp_vel_t *r, float init_value);

/**
 *@brief 执行一次一阶速度斜坡计算
 *@param r 斜坡器实例指针
 *@param target 目标值
 *@param dt 这个周期实际的时间步长
 *@param out 输出平滑后的参考值地址
 *@return true 计算成功
 *        false 计算失败，参数非法或者根本没有初始化
 */
bool ramp_vel_cal(ramp_vel_t *r, float target, float dt, float *out);

/**
 *@brief 初始化二阶梯形位置-速度规划器
 *@param r 规划器实例指针
 *@param config 配置结构体指针
 *@return true 初始化成功
 *        false 初始化失败
 */
bool ramp_pos_init(ramp_pos_t *r, const ramp_pos_config *config);

/**
 *@brief 将位置规划器同步对齐到指定初始位置与速度
 *@details
 *必须在电机刚上电、从LOCK切入FOC、或重设零点前调用一次
 *@param r 规划器实例指针
 *@param init_pos 初始位置（传当前实际反馈 pos）
 *@param init_vel 初始速度（静止起步传 0.0f）
 */
void ramp_pos_reset(ramp_pos_t *r, float init_pos, float init_vel);

/**
 *@brief 执行一次二阶梯形轨迹递推
 *@param r 规划器实例指针
 *@param target 最终目标位置（支持运行途中动态改目标甚至中途反向）
 *@param dt 本周期真实时间步长（s，须在 (0, max_dt] 内）
 *@param out_pos 当前时刻平滑参考位置（不可为NULL）
 *@param out_vel 当前时刻前馈参考速度（不需要时可传NULL）
 *@return true 计算成功
 *        false 计算失败，参数非法、未初始化或dt超限
 */
bool ramp_pos_cal(ramp_pos_t *r, float target, float dt, float *out_pos, float *out_vel);

/**
 *@brief 查询位置规划是否已到达目标且速度归零
 */
bool ramp_pos_arrived(const ramp_pos_t *r);

#endif
