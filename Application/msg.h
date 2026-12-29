#ifndef MSG_H
#define MSG_H

#include "kinematics.h"
#include "msg_center.h"

#include <stdbool.h>
#include <stdint.h>

/**
 *@brief 全车消息话题id枚举（目前只接入了与底盘相关的话题）
 */
typedef enum {
    MSG_CHASSIS_CMD = 0,    //底盘目标速度控制指令
    MSG_CHASSIS_FDB,        //底盘在线状态和实际速度反馈
    MSG_TOPIC_NUM
}robot_msg_id_t;

_Static_assert(MSG_TOPIC_NUM <= MSG_CENTER_MAX_TOPICS, "MSG_TOPIC_NUM exceeds MSG_CENTER_MAX_TOPICS");

/**
 *@brief 底盘控制指令消息
 */
typedef struct {
    bool enable;          //使能标志（false时四轮速度切零，pid清零，斜坡指令清零
    body_speed speed;     //目标车体中心速度
    uint32_t stamp_ms;    //发布时间戳，用于超时保护
}chassis_cmd_t;

/**
 *@brief 底盘运行状态反馈消息
 */
typedef struct {
    bool all_online;              //4个3508是否全部在线
    uint8_t online_mask;          //bit0~bit3分别对应：LF，RF，LB，RB
    body_speed robot_actual_speed;      //由轮速正解得到的实际车体中心速度
    float wheel_target_rpm[4];    //各轮目标输出轴转速
    float wheel_actual_rpm[4];    //各轮实测输出轴转速
}chassis_fdb_t;

_Static_assert(sizeof(chassis_cmd_t) <= MSG_CENTER_MAX_BYTES, "chassis_cmd_t too large");
_Static_assert(sizeof(chassis_fdb_t) <= MSG_CENTER_MAX_BYTES, "chassis_fdb_t too large");

#endif
