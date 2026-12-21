#include "kinematics.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define TWO_PI    6.283185307f
#define COS_45    0.707106781f

/**
 *@brief 四全向轮逆运动学解算
 */
bool kinematics_inverse(const kinematics_config *c, const body_speed *speed, float rpm[WHEEL_NUM])
{
    const float k = COS_45 * 60.0f / (TWO_PI * c->radius);
    const float vx = speed->vx;
    const float vy = speed->vy;
    const float turn = (c->half_length + c->half_width) * speed->wz;

    //四个车轮目标转速解算
    rpm[WHEEL_LF] = k * (-vx + vy + turn);    //左前轮
    rpm[WHEEL_RF] = k * (vx + vy + turn);    //右前轮
    rpm[WHEEL_LB] = k * (-vx - vy + turn);    //左后轮
    rpm[WHEEL_RB] = k * (vx - vy + turn);    //右后轮

    //对四轮转速进行等比例限幅
    float max_rpm = 0.0f;

    for (int i = 0; i < WHEEL_NUM; i++) {
        max_rpm = fmaxf(max_rpm, fabsf(rpm[i]));
    }

    if (max_rpm > c->rpm_limit) {
        const float scale = c->rpm_limit / max_rpm;
        for (int i = 0; i < WHEEL_NUM; i++) {
            rpm[i] *= scale;
        }
    }

    return true;
}

/**
 *@brief 四全向轮正运动学解算
 */
bool kinematics_forward(const kinematics_config *c, const float rpm[WHEEL_NUM], body_speed *speed) {
    const float lf = rpm[WHEEL_LF];
    const float rf = rpm[WHEEL_RF];
    const float lb = rpm[WHEEL_LB];
    const float rb = rpm[WHEEL_RB];

    const float k = TWO_PI * c->radius / (4.0f *COS_45 * 60.0f);

    speed->vx = k * (-lf + rf - lb + rb);
    speed->vy = k * (lf + rf - lb - rb);
    speed->wz = k * (lf + rf + lb + rb) / (c->half_length + c->half_width);

    return true;
}
