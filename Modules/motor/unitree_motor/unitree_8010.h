#ifndef UNITREE_8010_H
#define UNITREE_8010_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

//单条485总线最多允许注册的8010（官方id范围为0~14，当前暂定需要机械臂三个，击球一个，俯仰一个共五个）
#define UNITREE_8010_MAX_NUM    8U
#define UNITREE_8010_MAX_ID     14U

//8010行星减速箱减速比
#define UNITREE_8010_GEAR_RATIO    6.33f

//官方协议允许的kp/kd最大增益范围
#define UNITREE_8010_KP_MAX    25.599f
#define UNITREE_8010_KD_MAX    25.599f

//单个电机等待回包的微妙超时时间（4Mbps下正常收发约为150us，超时300us自动就跳过防止总线堵死）
#define UNITREE_8010_OVERTIME    300U

//整个总线一轮轮询的最小启动间隔，单位us，对应的是1000Hz
#define UNITREE_8010_POLL    1000U

/**
 *@brief 8010工作模式枚举
 */
typedef enum {
    UNITREE_MODE_LOCK = 0,    //锁定模式，没有力矩输出
    UNITREE_MODE_FOC = 1,     //FOC力位混合闭环模式
    UNITREE_MODE_CALI = 2,    //编码器零点校准模式
}unitree_8010_mode_t;

/**
 *@brief 8010电机控制指令结构体
 */
typedef struct {
    unitree_8010_mode_t mode;    //工作模式
    float pos;                   //输出轴期望角度（rad）
    float vel;                   //输出轴期望角速度（rad/s）
    float torque;                //输出轴前馈力矩（N*m）
    float kp;                    //转子端位置刚度系数（0~25.599）
    float kd;                    //转子端速度阻尼系数（0~25.599）
}unitree_8010_cmd;

/**
 *@brief 8010电机反馈结构体
 */
typedef struct {
    uint8_t mode;             //电机当前回报的工作状态
    uint8_t error;            //电机错误码（0正常，1过热，2过流，3过压，4编码器故障）
    int8_t temp;              //电机温度（℃）
    uint16_t foot_force;      //足端力原始采样值（目前好像没啥用）
    float pos;                //输出轴实际角度（rad）
    float vel;                //输出轴实际角速度（rad/s）
    float torque;             //输出轴实际输出力矩（N*m）
    uint32_t rx_time;         //最近一次有效反馈时间（ms）
    uint32_t cnt;             //累计收到有效反馈帧的次数
    uint32_t overtime_cnt;    //回包超时次数
}unitree_8010_feedback;

/**
 *@brief 初始化宇树8010通信总线（绑定串口转485所用的uart）
 *@details
 *必须在bsp_start()启动所有串口dma之前调用，内部通过bsp_usart_register注册接收回调
 *@param huart 连接串口转485模块的uart句柄（当前用&huart6）
 *@return true 总线注册成功
 *        false 注册失败
 */
bool unitree_8010_bus_init(UART_HandleTypeDef *huart);

/**
 *@brief 注册一个8010
 *@param id 电机id
 *@param overtime 反馈超时判定时间（ms）
 *@return true 注册成功
 *        false 注册失败
 */
bool unitree_8010_init(uint8_t id, uint32_t overtime);

/**
 *@brief  更新指定8010的目标控制指令
 *@param id 电机id（0~14）
 *@param cmd 控制指令结构体指针
 *@return true 设置成功
 *        false 设置失败
 */
bool unitree_8010_set(uint8_t id, const unitree_8010_cmd *cmd);

/**
 *@brief 读取指定8010的最新反馈并判断在线状态
 *@param id 电机id
 *@param out 输出反馈结构体指针（这里设置为：如果电机已经注册，即使判断为离线也会copy最近一次的结构体来查error/overtime cnt
 *@return true 电机在线
 *        false 未注册或者已经离线
 */
bool unitree_8010_get(uint8_t id, unitree_8010_feedback *out);

/**
 *@brief 8010总线非阻塞轮询状态机（建议在1kHz的主循环中周期性调用）
 *@details
 *一轮轮询会采用：发一个->收回调里触发下一个
 *1.总线空闲且距离上一轮轮询超过UNITREE_8010_POLL时，从第0个已注册电机发起本轮通信
 *2.正常情况下收到回包会在dma空闲回调中立即接力发送下一个电机
 *3.若某个电机超过UNITREE_8010_OVERTIME仍然没有回包，本函数累计overtime_cnt并跳过，启动下一个电机
 */
void unitree_8010_poll(void);

#endif
