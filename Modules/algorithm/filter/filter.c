#include "filter.h"

#include <math.h>
#include <stddef.h>

/**
 *@brief 初始化一阶低通滤波器
 */
bool filter_lpf1_init(filter_lpf1 *f, float tau)
{
    if (f == NULL) {
        return false;
    }

    *f = (filter_lpf1){0};

    if (tau < 0.0f) {
        return false;
    }

    f->tau = tau;
    f->ready = true;

    return true;
}

/**
 *@brief 复位一阶低通滤波器
 */
void filter_lpf1_reset(filter_lpf1 *f)
{
    if (f == NULL) {
        return;
    }

    f->first_sample = false;
    f->output = 0.0f;
    //不清除tau和ready，复位后无需再初始化参数
}

/**
 *@brief 执行一次一阶低通滤波
 */
bool filter_lpf1_cal(filter_lpf1 *f, float input, float dt, float *out)
{
    if (out == NULL) {
        return false;
    }

    *out = 0.0f;

    //滤波器地址不能为空；滤波器必须完成初始化；时间间隔必须大于0
    if (f == NULL ||
        !f->ready ||
        dt <= 0.0f ||
        !isfinite(dt) ||
        !isfinite(input)) {
        if (f == NULL || out != &f->output) {
            *out = 0.0f;
        }
        return false;
    }

    //第一次采样直接采用当前输入作为滤波初始值
    float output = input;

    if (f->first_sample && f->tau > 0.0f) {
        //α=Δt/(τ+Δt)
        const float alpha = dt / (f->tau + dt);
        //y(k)=αx(k)+(1-α)y(k-1);α=Δt/(τ+Δt)
        output = alpha * input + (1-alpha) * (f->output);
    }

    f->first_sample = true;
    f->output = output;
    *out = output;

    return true;
}

