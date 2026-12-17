#ifndef DAEMON_H
#define DAEMON_H

#include <stdbool.h>
#include <stdint.h>

/**
 *@brief 设备离线检测结构体
 */
typedef struct {
    uint32_t overtime;    //设备允许的最大反馈间隔,单位ms
    uint32_t last_time;
    bool is_get;    //是否已经收到过有效数据
}daemon_t;

/**
 *@brief 初始化设备离线检测
 *@param dst 离线检测实例地址
 *@param overtime 设备超时时间
 *@return true 初始化成功
 *        false 初始化失败
 */
bool daemon_init(daemon_t *dst, uint32_t overtime);

/**
 *@brief 更新设备的最后一次通信时间（在成功接收到有效反馈数据后调用）
 *@param dst 离线检测实例地址
 *@param now_time 当前时间，单位ms
 */
void daemon_feed(daemon_t *dst, uint32_t now_time);

/**
 *@brief 检查设备是否在线
 *@param dst 离线检测实例地址
 *@param now_time 当前时间，单位ms
 *@return true 设备在线
 *        false 设备离线
 */
bool daemon_online(daemon_t *dst, uint32_t now_time);

#endif
