/*整车参数管理*/

#ifndef PARAMETER_H
#define PARAMETER_H

/*==========电机硬件配置==========*/

/*
 *数组顺序统一为：
 *左前、右前、左后、右后
 *数组中的数组表示电调编号
 */
#define DJI_3508_ID    {1,2,3,4}

/*===========底盘机械参数==========*/

//车轮半径，单位m（未定）
#define WHEEL_RADIUS    0.0f

//前后轮心距的一半，单位m（未定）
#define CHASSIS_HALF_LENGTH    0.0f

//左右轮心距的一半，单位m（未定）
#define CHASSIS_HALF_WIDTH    0.0f

/*===========底盘控制参数==========*/

//车轮允许的最大转速
#define CHASSIS_RPM_LIMIT    0.0f

//速度环比例系数
#define CHASSIS_SPEED_KP    0.0f
//速度环积分系数
#define CHASSIS_SPEED_KI    0.0f

/*==========系统周期配置==========*/

/*
 *整车反馈轮询的最小时间间隔，单位us
 *理想的话目前对应1000Hz的轮询频率，实际还有主循环在跑的时间之类的影响
 */
#define ROBOT_POLL    1000U

/*==========设备监测配置==========*/

/*
 *3508电机反馈超时时间。单位ms
 *距离最后一次有效反馈到达该时间daemon监测模块就判断电机离线
 *当前20ms为初版的调试值
 */
#define DJI_3508_OVERTIME    20U

#endif
