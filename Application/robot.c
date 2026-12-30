#include "robot.h"

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "chassis.h"
#include "cmd.h"
#include "input.h"
#include "msg.h"
#include "msg_center.h"
#include "parameter.h"

//vofa+输出周期：20ms=20000us
#define ROBOT_VOFA_US    20000ULL

static bool robot_ready = false;
static uint64_t last_poll_us = 0ULL;
static uint64_t last_log_us = 0ULL;

/**
 *@brief 向vofa+发送遥控状态、使能锁、底盘四轮转速波形
 */
static void robot_log_vofa(void)
{
    rc_input_t rc = {0};
    bool rc_ok = input_get(&rc);

    chassis_cmd_t cmd = {0};
    chassis_fdb_t fdb = {0};
    uint32_t seq = 0U;

    (void)msg_center_snap(MSG_CHASSIS_CMD, &cmd, sizeof(cmd), &seq);
    (void)msg_center_snap(MSG_CHASSIS_FDB, &fdb, sizeof(fdb), &seq);

    float ch[14] = {
        rc_ok ? 1.0f : 0.0f,             //CH0:遥控在线状态
        rc.lx,                           //CH1:左摇杆X（平移左右）
        rc.ly,                           //CH2:左摇杆Y（前后）
        rc.rx,                           //CH3:右摇杆X（原地自转）
        cmd.enable ? 1.0f : 0.0f,        //CH4:start解锁/back急停使能状态
        fdb.all_online ? 1.0f : 0.0f,    //CH5:4个3508全在线状态
        fdb.wheel_target_rpm[0],         //CH6:LF目标轮速(rpm)
        fdb.wheel_target_rpm[1],         //CH7:RF目标轮速(rpm)
        fdb.wheel_target_rpm[2],         //CH8:LB目标轮速(rpm)
        fdb.wheel_target_rpm[3],         //CH9:RB目标轮速(rpm)
        fdb.wheel_actual_rpm[0],         //CH10:LF实测轮速(rpm)
        fdb.wheel_actual_rpm[1],         //CH11:RF实测轮速(rpm)
        fdb.wheel_actual_rpm[2],         //CH12:LB实测轮速(rpm)
        fdb.wheel_actual_rpm[3]          //CH13:RB实测轮速(rpm)
    };

    (void)bsp_log_vofa(ch, 14U);
}

/**
 *@brief 整车应用层统一初始化
 */
bool robot_init(void)
{
    if (robot_ready) {
        return false;
    }

    msg_center_init();

    if (!cmd_init()) {
        return false;
    }

    if (!chassis_init()) {
        return false;
    }

    uint64_t now_us = bsp_dwt_get_us();
    last_poll_us = now_us;
    last_log_us = now_us;
    robot_ready = true;
    return true;
}

/**
 *@brief 整车应用层主调度任务
 */
void robot_task(void)
{
    if (!robot_ready) {
        return;
    }

    uint64_t now_us = bsp_dwt_get_us();

    if ((now_us - last_poll_us) > ROBOT_POLL) {
        last_poll_us = now_us;

        cmd_poll();
        chassis_poll();
    }

    if ((now_us - last_log_us) > ROBOT_VOFA_US) {
        last_log_us = now_us;
        robot_log_vofa();
    }
}