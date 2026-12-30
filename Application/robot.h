#ifndef ROBOT_H
#define ROBOT_H

#include <stdbool.h>

/**
 *@brief 整车应用层在这里统一初始化
 *@details
 *依次初始化msg_center、cmd、chassis
 *必须在bsp_start()之前调用，确保串口和can设备在总启动前完成注册
 *@return true 整车应用层全部初始化成功
 *        false 存在模块初始化失败
 */
bool robot_init(void);

/**
 *@brief 整车应用层主调度任务
 */
void robot_task(void);

#endif
