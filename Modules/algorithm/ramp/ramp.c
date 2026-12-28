#include "ramp.h"

#include <math.h>
#include <stddef.h>

static float ramp_clamp(float value, float min, float max)
{
    if (value < min) {
        value = min;
    }
    if (value > max) {
        value = max;
    }

    return value;
}

/**
 *@brief 初始化一阶速度斜坡器
 */
bool ramp_vel_init(ramp_vel_t *r, float max_rate, float max_dt)
{
    if (r == NULL) {
        return false;
    }

    *r = (ramp_vel_t){0};

    if (!isfinite(max_rate)||
        !isfinite(max_dt)||
        max_rate <= 0.0f ||
        max_dt <= 0.0f) {
        return false;
    }

    r->max_rate = max_rate;
    r->max_dt = max_dt;
    r->out = 0.0f;
    r->ready = true;

    return true;
}

/**
 *@brief 复位一阶速度斜坡器输出
 */
void ramp_vel_reset(ramp_vel_t *r, float init_value)
{
    if (r == NULL) {
        return;
    }

    r->out = isfinite(init_value) ? init_value : 0.0f;
}

/**
 *@brief 计算一步一阶速度斜坡输出
 */
bool ramp_vel_cal(ramp_vel_t *r, float target, float dt, float *out)
{
    if (out == NULL) {
        return false;
    }

    if (r == NULL ||
        !r->ready ||
        !isfinite(target) ||
        !isfinite(dt)||
        dt <= 0.0f ||
        (r->max_dt > 0.0f && dt > r->max_dt)) {
        if (r == NULL || out != &r->out) {
            *out = 0.0f;
        }
        return false;
    }

    float max_step = r->max_rate * dt;
    float diff = target - r->out;

    if (fabsf(diff) <= max_step) {
        r->out = target;
    }
    else if (diff > 0.0f) {
        r->out += max_step;
    }
    else {
        r->out -= max_step;
    }

    *out = r->out;

    return true;
}

/**
 *@brief 初始化二阶梯形位置-速度规划器
 */
bool ramp_pos_init(ramp_pos_t *r, const ramp_pos_config *config)
{
    if (r == NULL ||
        config == NULL) {
        return false;
    }

    *r = (ramp_pos_t){0};

    if (!isfinite(config->max_vel) ||
        config->max_vel <= 0.0f ||
        !isfinite(config->max_acc) ||
        config->max_acc <= 0.0f ||
        !isfinite(config->arrive_tol) ||
        config->arrive_tol < 0.0f ||
        !isfinite(config->max_dt) ||
        config->max_dt <= 0.0f) {
        return false;
        }

    r->config = *config;
    r->ready = true;
    r->arrived = true;

    return true;
}

/**
 *@brief 同步复位二阶位置规划器状态
 */
void ramp_pos_reset(ramp_pos_t *r, float init_pos, float init_vel)
{
    if (r == NULL) {
        return;
    }

    r->pos = isfinite(init_pos) ? init_pos : 0.0f;
    r->vel = isfinite(init_vel) ? init_vel : 0.0f;
    r->target = r->pos;
    r->arrived = (fabsf(r->vel) <= 1e-6f);
}

/**
 *@brief 执行一步二阶梯形位置-速度规划
 *@details
 *离散防超调公式推导：
 *  用梯形积分 pos_new = pos + 0.5*(v_old + v_new)*dt 时，
 *  从速度 v 减速到 0 所需距离 d = v^2/(2a) + 0.5*|v|*dt（多出来半个步长是离散延迟余量）。
 *  反解出当前剩余距离 |d| 允许的最大不超调速度：
 *    v_brake = (-a*dt + sqrt((a*dt)^2 + 8*a*|d|)) / 2
 *  当 |d| 很大时它退化为连续物理公式 sqrt(2*a*|d|)；
 *  当 |d| 很小（接近终点）时比连续公式更保守，能保证最后一步稳稳停住不过冲、不反复震荡。
 */
bool ramp_pos_cal(ramp_pos_t *r, float target, float dt, float *out_pos, float *out_vel)
{
    if (out_pos == NULL) {
        return false;
    }

    if (r == NULL ||
        !r->ready ||
        !isfinite(target) ||
        !isfinite(dt) ||
        dt <= 0.0f ||
        dt > r->config.max_dt) {
        if (r == NULL || out_pos != &r->pos) {
            *out_pos = 0.0f;
        }
        if (out_vel != NULL && (r == NULL || out_vel != &r->vel)) {
            *out_vel = 0.0f;
        }
        return false;
    }

    r->target = target;

    const float a = r->config.max_acc;
    const float adt = a * dt;
    const float dist = target - r->pos;
    const float v_old = r->vel;

    //已经在到位容差内且一步内能刹停：直接吸附到目标并清零速度，避免微小抖动
    if (fabsf(dist) <= r->config.arrive_tol && fabsf(v_old) <= adt) {
        r->pos = target;
        r->vel = 0.0f;
        r->arrived = true;
        *out_pos = r->pos;
        if (out_vel != NULL) {
            *out_vel = r->vel;
        }
        return true;
    }

    r->arrived = false;

    //1.根据剩余距离计算当前最大允许趋近速度（兼具最大速度限幅与刹车曲线限幅）
    const float abs_dist = fabsf(dist);
    const float v_brake = 0.5f * (-adt + sqrtf(adt * adt + 8.0f * a * abs_dist));
    const float v_lim = (v_brake < r->config.max_vel) ? v_brake : r->config.max_vel;
    const float v_des = (dist >= 0.0f) ? v_lim : -v_lim;

    //2.受最大加速度限制，将规划速度从 v_old 平滑拉向 v_des
    const float dv = ramp_clamp(v_des - v_old, -adt, adt);
    float v_new = v_old + dv;

    //3.梯形积分推进参考位置
    float pos_new = r->pos + 0.5f * (v_old + v_new) * dt;

    //4.步末二次吸附判断：若本步刚好落入终点死区，直接锁死到精确终点
    if (fabsf(target - pos_new) <= r->config.arrive_tol && fabsf(v_new) <= adt) {
        pos_new = target;
        v_new = 0.0f;
        r->arrived = true;
    }

    r->pos = pos_new;
    r->vel = v_new;

    *out_pos = r->pos;
    if (out_vel != NULL) {
        *out_vel = r->vel;
    }

    return true;
}

/**
 *@brief 查询是否已到位停稳
 */
bool ramp_pos_arrived(const ramp_pos_t *r)
{
    if (r == NULL || !r->ready) {
        return false;
    }

    return r->arrived;
}
