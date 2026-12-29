#include "chassis.h"

#include "bsp_dwt.h"
#include "dji_3508.h"
#include "kinematics.h"
#include "msg.h"
#include "msg_center.h"
#include "parameter.h"
#include "pid.h"
#include "ramp.h"

#include <math.h>
#include <string.h>

#include "stm32f4xx_hal.h"

//按照LF，RF，LB，RB顺序映射can id和方向符号
static const uint8_t chassis_id[WHEEL_NUM] = DJI_3508_ID;
static const float wheel_dir[WHEEL_NUM] = CHASSIS_WHEEL_DIR;

static kinematics_config kin_config;
static pid_controller speed_pid[WHEEL_NUM];
static ramp_vel_t ramp_vx;
static ramp_vel_t ramp_vy;
static ramp_vel_t ramp_wz;

static chassis_cmd_t last_cmd;
static uint32_t last_cmd_seq;
static uint32_t last_dwt_tick;
static bool chassis_ready = false;

/**
 *@brief 将浮点数类型的电流计算结果四舍五入然后限幅为int类型的电调指令
 */
static int16_t clamp_current(float value, uint16_t limit)
{
    if (!isfinite(value)) {
        return 0;
    }

    float lim = (float)limit;

    if (value > lim) {
        return (int16_t)limit;
    }
    if (value < -lim) {
        return (int16_t)(-(int32_t)limit);
    }

    return (int16_t)lroundf(value);
}

/**
 *@brief 复位底盘pid和三轴速度斜坡器，并且强制让电流为0
 */
static void chassis_reset(void)
{
    int16_t zero_current[WHEEL_NUM] = {0, 0, 0, 0};

    for (uint8_t i = 0U; i < WHEEL_NUM; i++) {
        pid_reset(&speed_pid[i]);
    }

    ramp_vel_reset(&ramp_vx, 0.0f);
    ramp_vel_reset(&ramp_vy, 0.0f);
    ramp_vel_reset(&ramp_wz, 0.0f);

    (void)dji_3508_send(CHASSIS_MOTOR_GROUP, zero_current, CHASSIS_CURRENT_LIMIT, false);
}
/**
 *@brief 初始化底盘模块
 */
bool chassis_init(void)
{
    chassis_ready = false;
    memset(&last_cmd, 0, sizeof(last_cmd));
    last_cmd_seq = 0U;

    //注册底盘订阅与发布的话题
    if (!msg_center_register(MSG_CHASSIS_CMD, sizeof(chassis_cmd_t))) {
        return false;
    }
    if (!msg_center_register(MSG_CHASSIS_FDB, sizeof(chassis_fdb_t))) {
        return false;
    }

    //注册四个3508
    for (uint8_t i = 0U; i < WHEEL_NUM; i++) {
        if (!dji_3508_init(chassis_id[i], DJI_3508_OVERTIME)) {
            return false;
        }
    }

    //检验物理实际尺寸，减速比与电流上限参数
    kin_config.radius = WHEEL_RADIUS;
    kin_config.half_length = CHASSIS_HALF_LENGTH;
    kin_config.half_width = CHASSIS_HALF_WIDTH;
    kin_config.rpm_limit = CHASSIS_RPM_LIMIT;

    if (kin_config.radius <= 0.0f ||
        kin_config.half_length <= 0.0f ||
        kin_config.half_width <= 0.0f||
        kin_config.rpm_limit <= 0.0f ||
        M3508_GEAR_RATIO <= 0.0f ||
        CHASSIS_CURRENT_LIMIT == 0U ||
        CHASSIS_CURRENT_LIMIT > 16384U) {
        return false;
    }

    //初始化四轮轮速pid（输出轴rpm）
    const pid_config pid_cfg = {
        .kp = CHASSIS_SPEED_KP,
        .ki = CHASSIS_SPEED_KI,
        .kd = CHASSIS_SPEED_KD,
        .i_limit = CHASSIS_SPEED_I_LIMIT,
        .out_limit = (float)CHASSIS_CURRENT_LIMIT,
        .d_tau = CHASSIS_SPEED_D_TAU,
        .max_dt = CHASSIS_SPEED_MAX_DT
    };

    for (uint8_t i = 0U; i < WHEEL_NUM; i++) {
        if (!pid_init(&speed_pid[i], &pid_cfg)) {
            return false;
        }
    }

    //初始化三轴速度斜坡器
    if (!ramp_vel_init(&ramp_vx, CHASSIS_ACC_XY,CHASSIS_SPEED_MAX_DT) ||
        !ramp_vel_init(&ramp_vy, CHASSIS_ACC_XY,CHASSIS_SPEED_MAX_DT) ||
        !ramp_vel_init(&ramp_wz, CHASSIS_ACC_WZ,CHASSIS_SPEED_MAX_DT)) {
        return false;
    }

    last_dwt_tick = bsp_dwt_now();
    chassis_ready = true;
    return true;
}

/**
 *@brief 底盘控制周期任务
 */
void chassis_poll(void)
{
    uint32_t now = HAL_GetTick();
    float dt = bsp_dwt_deltaT2(&last_dwt_tick);

    //读取并检查最新的底盘控制指令
    chassis_cmd_t rx_cmd;

    if (msg_center_sub(MSG_CHASSIS_CMD, &rx_cmd, sizeof(rx_cmd), &last_cmd_seq)) {
        last_cmd = rx_cmd;
    }

    bool cmd_legal = last_cmd.enable && ((now - last_cmd.stamp_ms) <= CHASSIS_CMD_OVERTIME);

    //读取四个3508反馈，转子转速/15.8，再乘方向符号
    dji_3508_feedback motor_feedback[WHEEL_NUM];
    float measure_wheel_rpm[WHEEL_NUM] = {0.0f};
    uint8_t online_mask = 0U;
    bool all_online = true;

    for (uint8_t i = 0U; i < WHEEL_NUM; i++) {
        if (dji_3508_get(chassis_id[i], &motor_feedback[i])) {
            online_mask |= (uint8_t)(1U << i);
            measure_wheel_rpm[i] = ((float)motor_feedback[i].rpm / M3508_GEAR_RATIO * wheel_dir[i]);
        }
        else {
            all_online = false;
        }
    }

    //读取反馈消息并通过正运动学解算出当前实际车速
    chassis_fdb_t feedback_msg;
    memset(&feedback_msg, 0, sizeof(feedback_msg));
    feedback_msg.all_online = all_online;
    feedback_msg.online_mask = online_mask;
    memcpy(feedback_msg.wheel_actual_rpm, measure_wheel_rpm, sizeof(measure_wheel_rpm));

    if (chassis_ready && all_online) {
        (void)kinematics_forward(&kin_config, measure_wheel_rpm, &feedback_msg.robot_actual_speed);
    }

    //安全设置:未就绪/任意一个车轮掉线/指令超时就复位并给零电流
    if (!chassis_ready ||
        !all_online ||
        !cmd_legal) {
        chassis_reset();
        (void)msg_center_pub(MSG_CHASSIS_FDB, &feedback_msg, sizeof(feedback_msg));
        return;
    }

    //对目标车速做三轴一阶斜坡规划
    body_speed slope_speed = {0.0f};

    if (!ramp_vel_cal(&ramp_vx, last_cmd.speed.vx, dt, &slope_speed.vx) ||
        !ramp_vel_cal(&ramp_vy, last_cmd.speed.vy, dt, &slope_speed.vy) ||
        !ramp_vel_cal(&ramp_wz, last_cmd.speed.wz, dt, &slope_speed.wz)) {
        chassis_reset();
        (void)msg_center_pub(MSG_CHASSIS_FDB, &feedback_msg, sizeof(feedback_msg));
        return;
    }

    //逆运动学解算出目标轮速
    float target_wheel_rpm[WHEEL_NUM] = {0.0f};

    if (!kinematics_inverse(&kin_config, &slope_speed, target_wheel_rpm)) {
        chassis_reset();
        (void)msg_center_pub(MSG_CHASSIS_FDB, &feedback_msg, sizeof(feedback_msg));
        return;
    }

    memcpy(feedback_msg.wheel_target_rpm, target_wheel_rpm, sizeof(target_wheel_rpm));

    int16_t motor_cmd[WHEEL_NUM] = {0, 0, 0, 0};

    for (uint8_t i = 0U; i < WHEEL_NUM; i++) {
        float pid_out = 0.0f;

        if (!pid_cal(&speed_pid[i], target_wheel_rpm[i], measure_wheel_rpm[i], dt, &pid_out)) {
            chassis_reset();
            (void)msg_center_pub(MSG_CHASSIS_FDB, &feedback_msg, sizeof(feedback_msg));
            return;
        }

        motor_cmd[i] = clamp_current(pid_out * wheel_dir[i], CHASSIS_CURRENT_LIMIT);
    }

    //下发can控制帧，并发布底盘状态反馈
    (void)dji_3508_send(CHASSIS_MOTOR_GROUP, motor_cmd, CHASSIS_CURRENT_LIMIT, true);
    (void)msg_center_pub(MSG_CHASSIS_FDB, &feedback_msg, sizeof(feedback_msg));
}
