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

/*
 *底盘1CAN发送组号:0对应电调ID1~4(0x200);1对应电调ID5~8(0x1FF)
 */
#define CHASSIS_MOTOR_GROUP    0U

/*
 *四轮安装方向符号：
 *kinematics.c约定“从轮外侧看顺时针旋转（即整车逆时针自转切线方向）”为正轮速；
 *实际电机正转方向与该约定一致填1.0f，反向装填-1.0f
 */
#define CHASSIS_WHEEL_DIR    {1.0f, 1.0f, 1.0f, 1.0f}

/*
 *底盘3508定制行星减速箱减速比（15.8:1）
 */
#define M3508_GEAR_RATIO    15.8f

/*===========底盘机械参数==========*/

//车轮半径，单位m（未定）
#define WHEEL_RADIUS    0.0f

//前后轮心距的一半，单位m（未定）
#define CHASSIS_HALF_LENGTH    0.0f

//左右轮心距的一半，单位m（未定）
#define CHASSIS_HALF_WIDTH    0.0f

/*===========底盘控制参数==========*/

//车轮允许的最大转速，15.8:1减速箱空载极限约570rpm
#define CHASSIS_RPM_LIMIT    0.0f

//3508 C620 电调电流指令绝对值上限（满量程 16384U 对应 ±20A）
#define CHASSIS_CURRENT_LIMIT    16384U

//平动速度斜坡最大加速度与自转角速度斜坡最大角加速度，防全向轮起步打滑
#define CHASSIS_ACC_XY            4.0f
#define CHASSIS_ACC_WZ            8.0f

//轮速环PID参数（以轮子输出轴RPM 闭环单位）
#define CHASSIS_SPEED_KP         0.0f
#define CHASSIS_SPEED_KI         0.0f
#define CHASSIS_SPEED_KD         0.0f
#define CHASSIS_SPEED_I_LIMIT    6000.0f    //积分抗饱和限幅（电调原始电流单位）
#define CHASSIS_SPEED_D_TAU      0.01f      //D项一阶低通滤波时间常数(s)
#define CHASSIS_SPEED_MAX_DT     0.05f      //PID与斜坡最大允许步长(s)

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

/*
 *底盘控制指令超时保护时间，单位ms
 *超过该时间未收到新的cmd更新则强制切零电流停车
 */
#define CHASSIS_CMD_OVERTIME        100U

/*==========遥控器与指令映射配置==========*/

//遥控器掉线超时时间（ms）（通过是否收到有效crc帧进行判断）
#define RC_OVERTIME    200U

//手柄摇杆满偏对应的底盘期望速度上限（暂设为0）
#define CHASSIS_MAX_VX    0.0f    //前进/后退最大速度（m/s）
#define CHASSIS_MAX_VY    0.0f    //左移/右移最大速度（m/s）
#define CHASSIS_MAX_WZ    0.0f    //原地自转最大角速度（rad/s）

//遥控接收归一化后的死区阈值
#define RC_STICK_DEADZONE    0.05f
#define RC_TRIG_DEADZONE     0.05f

#endif
