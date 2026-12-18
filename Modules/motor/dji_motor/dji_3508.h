#ifndef DJI_3508_H
#define DJI_3508_H

#include <stdint.h>
#include <stdbool.h>

/**
 *@brief 3508电机反馈数据结构体
 */
typedef struct {
    uint16_t angle;    //转子单圈机械角度原始值，范围：0~8191
    int16_t rpm;    //转子实际转速
    int16_t current_raw;    //电调反馈的实际转矩电流原始值
    uint8_t temp;    //电机温度
    uint32_t rx_time;    //最近一次有效反馈时间
    uint32_t cnt;    //累计接收到的有效反馈帧数，用以调试通信状态
}dji_3508_feedback;

/**
 *@brief CAN控制报文发送结果
 */
typedef enum {
    DJI_TX_ERROR,
    DJI_TX_BUSY,
    DJI_TX_ZERO,
    DJI_TX_CMD
}dji_tx_t;

/**
 *@brief 初始化并注册3508电机
 *@param id 电调编号（1~8）
 *@param overtime 电机反馈超时时间
 *@return true 注册成功
 *        false 注册失败
 */
bool dji_3508_init(uint8_t id, uint32_t overtime);

/**
 *@brief 获取指定电机的实时反馈
 *@param id 电调编号
 *@param out 保存反馈数据的地址
 *@return true 电机在线，数据有效
 *        false 电机离线或者参数异常
 */
bool dji_3508_get(uint8_t id, dji_3508_feedback *out);

/**
 *@brief 发送一组电机控制指令
 *@param group 电机组编号（0：电机1~4；1：电机5~8
 *@param cmd 四个电机的电流指令数组
 *@param limit 允许的最大指令
 *@param enable 电机输出使能
 *@return 当前控制报文提交结果
 */
dji_tx_t dji_3508_send(uint8_t group, const int16_t cmd[4], uint16_t limit, bool enable);

#endif
