#include "cmd.h"

#include "input.h"
#include "msg.h"
#include "msg_center.h"
#include "parameter.h"
#include "usart.h"

#include <string.h>

static bool cmd_ready = false;
static bool robot_enable = false;    //整车的使能标志，目前默认上电锁死，安下手柄start解锁
static uint16_t last_button = 0U;    //上一个周期的按键位图，用于检测按键上升沿

/**
 *@brief 初始化整车指令仲裁模块
 */
bool cmd_init(void)
{
    if (cmd_ready) {
        return false;
    }

    robot_enable = false;
    last_button = 0U;

    //注册底盘指令发布话题
    if (!msg_center_register(MSG_CHASSIS_CMD, sizeof(chassis_cmd_t))) {
        return false;
    }

    //初始化uart7遥控接收与200ms看门狗
    if (!input_init(&huart7, RC_OVERTIME)) {
        return false;
    }

    cmd_ready = true;
    return true;
}

/**
 *@brief 整车指令仲裁周期任务（当前仅输出底盘控制指令）
 */
void cmd_poll(void)
{
    if (!cmd_ready) {
        return;
    }

    rc_input_t  rc;
    bool rc_online = input_get(&rc);
    chassis_cmd_t chassis_cmd;

    memset(&chassis_cmd, 0, sizeof(chassis_cmd));

    chassis_cmd.stamp_ms = HAL_GetTick();

    //如果遥控离线，强制锁死，enable=false，重新连接后必须再解锁
    if (!rc_online) {
        robot_enable = false;
        last_button = 0U;
        chassis_cmd.enable = false;
        (void)msg_center_pub(MSG_CHASSIS_CMD, &chassis_cmd, sizeof(chassis_cmd));
        return;
    }

    //计算按键上升沿，本周期按下且上一个周期未按下，防止长按重复触发
    uint16_t rising_edge = (uint16_t)(rc.buttons & (uint16_t)(~last_button));
    last_button = rc.buttons;

    //back的急停操作优先级高于start解锁
    //back不用计算上升沿，按下就直接急停
    if ((rc.buttons & RC_BTN_BACK) != 0U) {
        robot_enable = false;
    }
    else if ((rising_edge & RC_BTN_START) != 0U) {
        robot_enable = true;
    }

    chassis_cmd.enable = robot_enable;


    //kinematics:vx向前为正，vy向左为正，wz逆时针为正
    //手柄：ly向上为正，lx/rx向右为正，所以vy和wz需要取负号
    if (robot_enable) {
        chassis_cmd.speed.vx = rc.ly * CHASSIS_MAX_VX;
        chassis_cmd.speed.vy = -rc.lx * CHASSIS_MAX_VY;
        chassis_cmd.speed.wz = -rc.rx * CHASSIS_MAX_WZ;
    }

    (void)msg_center_pub(MSG_CHASSIS_CMD, &chassis_cmd, sizeof(chassis_cmd));
}
