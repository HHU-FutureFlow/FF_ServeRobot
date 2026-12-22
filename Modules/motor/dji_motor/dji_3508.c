#include "dji_3508.h"
#include "daemon.h"
#include "bsp_can.h"

#include <stddef.h>

/**
 *@brief 电机内部管理结构体
 *每一个电机都有独立的：注册状态、离线检测实例、电机反馈数据
 */
typedef struct {
    bool is_registered;
    daemon_t monitor;
    dji_3508_feedback feedback;
}motor_3508_t;

static motor_3508_t motor_3508[8];

/**
 *@brief 读取大端格式无符号16位数据
 *p[0] 高8位
 *p[1] 低8位
 */
static uint16_t read_uint16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] << 8 | p[1]);
}

/**
 *@brief 读取大端格式有符号16位数据
 * 用来解析电机转速和电流反馈
 */
static int16_t read_int16(const uint8_t *p)
{
    int32_t v = read_uint16(p);

    if (v >= 32768) {
        v -= 65536;
    }

    return (int16_t)v;
}

/**
 *@brief 3508反馈接收回调函数
 */
static void motor_3508_rx(uint16_t can_id, const uint8_t *data, uint8_t length)
{
    if (data == NULL ||
        length != 8 ||
        can_id < 0x201 ||
        can_id > 0x208) {
        return;
    }

    motor_3508_t *m = &motor_3508[can_id - 0x201];

    //解析转子机械角度
    uint16_t angle = read_uint16(data);

    if (!m->is_registered||
        angle > 8191) {
        return;
    }

    uint32_t now_time = HAL_GetTick();

    m->feedback.angle = angle;

    //解析电机转速：byte2（高8位）；byte3（低8位）
    m->feedback.rpm = read_int16(data + 2);

    //解析实际电流反馈：byte4（高8位）；byte5（低8位）
    m->feedback.current_raw = read_int16(data + 4);

    //解析电机温度
    m->feedback.temp = data[6];

    //更新反馈时间
    m->feedback.rx_time = now_time;

    m->feedback.cnt++;

    daemon_feed(&m->monitor,now_time);
}

/**
 *@brief 注册一个3508电机
 */
bool dji_3508_init(uint8_t id, uint32_t overtime)
{
    if (id < 1 || id > 8) {
        return false;
    }

    //获取对应电机管理实例
    motor_3508_t *m = &motor_3508[id - 1];

    if (m->is_registered) {
        return false;
    }

    if (!daemon_init(&m->monitor, overtime)) {
        return false;
    }

    uint16_t rx_id = (uint16_t)(0x200 + id);

    if (!bsp_can_register(rx_id, motor_3508_rx)) {
        return false;
    }

    m->is_registered = true;

    return true;
}

/**
 *@brief获取指定电机的反馈数据
 */
bool dji_3508_get(uint8_t id, dji_3508_feedback *out)
{
    if (out == NULL) {
        return false;
    }

    *out = (dji_3508_feedback){0};

    if (id < 1 || id > 8) {
        return false;
    }

    motor_3508_t *m = &motor_3508[id - 1];

    uint32_t key = __get_PRIMASK();

    //临时关闭中断，防止复制数据的过程中can接收中断突然更新电机数据
    __disable_irq();

    bool ok = m->is_registered && daemon_online(&m->monitor, HAL_GetTick());

    if (ok) {
        *out = m->feedback;
    }

    __set_PRIMASK(key);

    return ok;
}

/**
 *@brief 发送一组电机电流控制指令
 */
dji_tx_t dji_3508_send(uint8_t group, const int16_t cmd[4], uint16_t limit, bool enable)
{
    if (group >1 ||
        limit > 16384 ||
        (enable && (cmd == NULL || limit == 0))) {
        return DJI_TX_ERROR;
    }

    uint8_t first = (uint8_t)(group * 4);

    //判断当前组是否存在已注册电机
    bool has_registered = false;

    //是否允许输出
    bool allow = enable;

    uint32_t key = __get_PRIMASK();

    __disable_irq();

    uint32_t now_time = HAL_GetTick();

    //检查组内所有已经注册电机的在线状态
    for (unsigned i = 0; i < 4; i++) {
        motor_3508_t *m = &motor_3508[first + i];

        if (!m->is_registered) {
            continue;
        }

        has_registered = true;

        if (!daemon_online(&m->monitor, now_time)) {
            allow = false;
        }
    }

    __set_PRIMASK(key);

    if (!has_registered) {
        return DJI_TX_ERROR;
    }

    //创建8字节can发送数据
    uint8_t frame[8] = {0};

    //判断当前报文是否有非零的指令
    bool no_zero = false;

    if (allow) {
        for (unsigned i = 0; i < 4; i++) {
            if (!motor_3508[first + i].is_registered) {
                continue;
            }

            int32_t v = cmd[i];

            if (v > (int32_t)limit) {
                v = (int32_t)limit;
            }

            if (v < -(int32_t)limit) {
                v = -(int32_t)limit;
            }

            if (v != 0) {
                no_zero = true;
            }

            //转换为16位无符号数
            uint16_t raw = (uint16_t)v;

            frame[2 * i] = (uint8_t)(raw >> 8);

            frame[2 * i + 1] = (uint8_t)raw;
        }
    }

    uint16_t tx_id = group == 0 ? 0x200 : 0x1FF;

    HAL_StatusTypeDef status = bsp_can_send(tx_id, frame, 8);

    if (status == HAL_BUSY) {
        return DJI_TX_BUSY;
    }

    if (status != HAL_OK) {
        return DJI_TX_ERROR;
    }

    return no_zero ? DJI_TX_CMD : DJI_TX_ZERO;
}
