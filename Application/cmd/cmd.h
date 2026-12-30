#ifndef CMD_H
#define CMD_H

#include <stdbool.h>

/**
 *@brief  初始化整车指令的仲裁模块
 *@details
 *1.向msg_center注册MSG_CHASSIS_CMD话题
 *2.调用input_init初始化uart7遥控接收，这里必须要在bsp_start()之前调用
 *@return true 初始化成功
 *        false 初始化失败
 */
bool cmd_init(void);

/**
 *@brief 整车指令仲裁周期任务
 *@details
 *读取遥控输入，上电锁死/start解锁/back急停等
 */
void cmd_poll(void);

#endif
