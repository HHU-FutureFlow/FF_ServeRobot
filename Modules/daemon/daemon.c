#include "daemon.h"

#include <stddef.h>

/**
 *@brief 初始化设备离线检测
 */
bool daemon_init(daemon_t *dst, uint32_t overtime)
{
    if (dst == NULL ||
        overtime == 0U) {
        return false;
    }

    *dst = (daemon_t){0};

    dst->overtime = overtime;

    return true;
}

/**
 *@brief 更新设备的最后一次的通信时间
 */
//不直接HAL_GetTick是为了不依赖HAL库，以提高此模块复用性
void daemon_feed(daemon_t *dst, uint32_t now_time)
{
    if (dst == NULL) {
        return;
    }

    dst->last_time = now_time;

    dst->is_get = true;
}

/**
 *@brief 检查设备是否在线
 */
bool daemon_online(daemon_t *dst, uint32_t now_time)
{
    if (dst == NULL ||
        !dst->is_get) {
        return false;
    }

    //当前时间与上次反馈时间之差
    uint32_t deltaT = now_time - dst->last_time;

    if (deltaT >= dst->overtime) {
        dst->is_get = false;

        return false;
    }

    return true;
}