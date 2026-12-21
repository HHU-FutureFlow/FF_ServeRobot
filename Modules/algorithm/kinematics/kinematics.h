#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdbool.h>

/**
 *@brief 车轮物理位置的枚举
 */
typedef enum {
    WHEEL_LF,    //左前轮
    WHEEL_RF,    //右前轮
    WHEEL_LB,    //左后轮
    WHEEL_RB,    //右后轮
    WHEEL_NUM    //默认为4
}wheel_index;

/**
 *@brief 底盘中心速度
 *x正方向为车头前方
 *y正方向为左侧
 *wz正方向为逆时针旋转
 */
typedef struct {
    float vx;
    float vy;
    float wz;
}body_speed;

/**
 *@brief 四全向轮运动学配置
 *当前的算法适用于四个主动滚动方向与车体纵轴成45°的全向轮底盘
 */
typedef struct {
    float radius;    //车轮半径
    float half_length;    //前后轮心距的一半
    float half_width;    //左右轮心距的一半
    float rpm_limit;    //车轮允许最大转速
}kinematics_config;

/**@brief 四全向轮逆运动学解算
 *@param c 底盘运动学配置结构体地址
 *@param speed 底盘目标速度结构体地址
 *@param rpm 四个车轮的目标转速存放地址
 *@return 解算成功返回true
 *@note 对应数组下标为左前、右前、左后、右后
 */
bool kinematics_inverse(const kinematics_config *c, const body_speed *speed, float rpm[WHEEL_NUM]);

/**
 *@brief 四全向轮正运动学解算
 *@param c 底盘运动学配置结构体地址
 *@param rpm 四个车轮实际转速
 *@param speed 底盘实际速度存放地址
 *@return 解算成功返回true
 */
bool kinematics_forward(const kinematics_config *c, const float rpm[WHEEL_NUM], body_speed *speed);

#endif
