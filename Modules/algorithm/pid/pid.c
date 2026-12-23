#include "pid.h"

#include <math.h>
#include <stddef.h>

/**
 *@brief 对称限幅函数
 *@param value 需要进行限幅的数值
 *@param limit 允许的最大绝对值
 *@return 限幅后的数值
 */
static float sym_limit(float value, float limit)
{
    if (!isfinite(value) ||
        !isfinite(limit) ||
        limit <= 0.0f) {
        return 0.0f;
    }

    if (value > limit) {
        return limit;
    }

    if (value < -limit) {
        return -limit;
    }

    return value;
}

/**
 *@brief 初始化PID控制器
 */
bool pid_init(pid_controller *pid, const pid_config *config)
{
    if (pid == NULL) {
        return false;
    }

    //对于配置的参数临时保存：如果config为空，则全0；复制过来可以避免初始化原有参数都清零
    const pid_config c = config ? *config : (pid_config){0};

    *pid = (pid_controller){0};

    if (config == NULL ||
        !isfinite(c.kp) ||
        !isfinite(c.ki) ||
        !isfinite(c.kd) ||
        !isfinite(c.i_limit) ||
        c.i_limit < 0.0f ||
        !isfinite(c.d_tau) ||
        c.d_tau < 0.0f ||
        !isfinite(c.max_dt) ||
        c.max_dt <= 0.0f ||
        !isfinite(c.out_limit) ||
        c.out_limit <= 0.0f) {
        return false;
    }

    pid->config = c;
    pid->ready = true;

    return true;
}

/**
 *@brief 复位PID控制器
 */
void pid_reset(pid_controller *pid)
{
    if (pid == NULL) {
        return;
    }

    //保存当前的PID配置参数
    const pid_config config = pid->config;

    const bool ready = pid->ready;

    *pid = (pid_controller){.config = config, .ready = ready};
}

/**
 *@brief 执行一次位置式PID计算
 */
bool pid_cal(pid_controller *pid, float target, float measure, float dt, float *out)
{
    if (out == NULL) {
        return false;
    }

    *out = 0.0f;

    if (pid == NULL || !pid->ready) {
        return false;
    }

    const pid_config *c = &pid->config;

    if (dt <= 0.0f ||
        dt > c->max_dt ||
        !isfinite(target) ||
        !isfinite(measure) ||
        !isfinite(dt)) {
        pid->has_history = false;
        return false;
    }

    const float error = target - measure;

    const float p = c->kp * error;

    float d = 0.0f;
    //积分增量
    float increment = 0.0f;

    if (pid->has_history) {
        //测量值微分
        if (c->kd > 0.0f) {
            const float change = pid->last_measure - measure;

            //微分计算与一阶低通滤波合并
            d = (c->d_tau * pid->d + c->kd * change)/(c->d_tau + dt);
        }

        //梯形积分
        if (c->ki > 0.0f) {
            increment = c->ki * (0.5f * error + 0.5f * pid->last_error) * dt;
        }
    }

    const float base = p + d + pid->i;

    //正方向积分
    if (increment > 0.0f) {
        const float room = c->out_limit - base;

        if (room <= 0.0f) {
            increment = 0.0f;
        }
        else if (increment > room) {
            increment = room;
        }
    }
    //负方向积分
    else if (increment < 0.0f) {
        const float room = -c->out_limit - base;

        if (room >= 0.0f) {
            increment = 0.0f;
        }
        else if (increment < room) {
            increment = room;
        }
    }

    //积分限幅
    const float i = sym_limit(pid->i + increment, c->i_limit);

    //计算PID总输出
    const float sum = p +i +d;

    pid->p = p;
    pid->i = i;
    pid->d = d;

    pid->out = sym_limit(sum, c->out_limit);

    pid->last_error = error;
    pid->last_measure = measure;
    pid->has_history = true;

    *out = pid->out;

    return true;
}
