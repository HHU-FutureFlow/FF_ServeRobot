#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>

/**
 *@brief 初始化底盘控制模块
 *@details
 *1.向msg_center注册MSG_CHASSIS_CMD与MSG_CHASSIS_FDB话题
 *2.向dji_3508注册四个3508，这个步骤要再bsp_start()启动can之前调用
 *@return true 底盘已经全部准备就绪并且可以投入使用了
 *        false 有模块注册失败
 */
bool chassis_init(void);

/**
 *@brief 底盘控制周期任务
 */
void chassis_poll(void);

#endif
