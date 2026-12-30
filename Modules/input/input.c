#include "input.h"

#include "bsp_usart.h"
#include "crc.h"
#include "daemon.h"
#include "parameter.h"

#include <math.h>
#include <string.h>

static bsp_usart_t *rc_usart = NULL;
static daemon_t rc_daemon;
static rc_input_t rc_state;
static bool input_ready = false;

/**
 *@brief 进入临界区，防止uart7接收中断与主循环同时读写rc_state/rc_daemon
 */
static uint32_t enter_critical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
 *@brief 退出临界区
 */
static void exit_critical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
 *@brief 按小端序读取16位无符号整数
 */
static uint16_t read_u16_le(const uint8_t *buf)
{
    return (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
}

/**
 *@brief 按小端序读取16位有符号整数
 */
static int16_t read_i16_le(const uint8_t *buf)
{
    return (int16_t)read_u16_le(buf);
}

/**
 *@brief 将int16摇杆原始值归一化到[-1.0,1.0]并做连续死区映射
 */
static float norm_stick(int16_t raw, float deadzone)
{
    float value = (float)raw / 32767.0f;

    //int16_t的最小值是-32768，除以32767会超过范围，需要进行限幅
    if (value > 1.0f) {
        value = 1.0f;
    }
    else if (value < -1.0f) {
        value = -1.0f;
    }

    float abs_value = fabsf(value);

    if (abs_value <= deadzone || deadzone >= 1.0f) {
        return 0.0f;
    }

    //扣除死区后按照比例重新映射到[0.0,1.0]避免刚出死区的时候速度突变
    float scaled = (abs_value - deadzone) / (1.0f - deadzone);

    return (value >= 0.0f) ? scaled : -scaled;
}

/**
 *@brief 将uint8扳机原始值归一化到[0.0, 1.0]
 */
static float norm_trigger(uint8_t raw, float deadzone)
{
    float value = (float)raw / 255.0f;

    if (value <= deadzone || deadzone >= 1.0f) {
        return 0.0f;
    }

    return (value - deadzone) / (1.0f - deadzone);
}

/**
 *@brief uart7 dma空闲接收回调函数
 */
static void input_rx_func(bsp_usart_t *dev, const uint8_t *data, uint16_t length, void *ctx)
{
    (void)ctx;
    (void)dev;

    if (data == NULL ||
        length < RC_FRAME_LEN) {
        return;
    }

    uint16_t i = 0U;
    uint32_t now = HAL_GetTick();

    //查找0xAA 0x55帧头，兼容粘包连发或前导错位字节
    while ((uint16_t)(i + RC_FRAME_LEN) <= length) {
        if (data[i] == RC_FRAME_HEAD0 && data[i + 1U] == RC_FRAME_HEAD1) {
            uint16_t crc_cal = crc16_ccitt(&data[i], RC_FRAME_LEN - 2U);
            uint16_t crc_rx = read_u16_le(&data[i + 14U]);

            if (crc_cal == crc_rx) {
                int16_t raw_lx = read_i16_le(&data[i + 2U]);
                int16_t raw_ly = read_i16_le(&data[i + 4U]);
                int16_t raw_rx = read_i16_le(&data[i + 6U]);
                int16_t raw_ry = read_i16_le(&data[i + 8U]);
                uint8_t raw_lt = data[i + 10U];
                uint8_t raw_rt = data[i + 11U];
                uint16_t raw_btn = read_u16_le(&data[i + 12U]);

                rc_state.lx = norm_stick(raw_lx, RC_STICK_DEADZONE);
                rc_state.ly = norm_stick(raw_ly, RC_STICK_DEADZONE);
                rc_state.rx = norm_stick(raw_rx, RC_STICK_DEADZONE);
                rc_state.ry = norm_stick(raw_ry, RC_STICK_DEADZONE);
                rc_state.lt = norm_trigger(raw_lt, RC_TRIG_DEADZONE);
                rc_state.rt = norm_trigger(raw_rt, RC_TRIG_DEADZONE);
                rc_state.buttons = raw_btn;
                rc_state.rx_time = now;
                rc_state.cnt++;

                daemon_feed(&rc_daemon, now);

                i += RC_FRAME_LEN;
                continue;
            }
        }

        //帧头不匹配或CRC校验失败，逐字节后移继续搜索正确帧头
        i++;
    }
}

/**
 *@brief 初始化并注册遥控串口接收通道
 */
bool input_init(UART_HandleTypeDef *huart, uint32_t overtime)
{
    if (input_ready ||
        huart == NULL ||
        overtime == 0) {
        return false;
    }

    memset(&rc_state, 0, sizeof(rc_state));

    if (!daemon_init(&rc_daemon, overtime)) {
        return false;
    }

    const bsp_usart_config config = {
        .huart = huart,
        .rx_buf_size = BSP_USART_RX_SIZE,
        .rx_func = input_rx_func,
        .tx_func = NULL,
        .ctx = NULL
    };

    rc_usart = bsp_usart_register(&config);

    if (rc_usart == NULL) {
        return false;
    }

    input_ready = true;
    return true;
}

/**
 *@brief 获取最新遥控器状态与归一化数值
 */
bool input_get(rc_input_t *out)
{
    if (out == NULL ||
        !input_ready) {
        return false;
    }

    uint32_t now = HAL_GetTick();
    uint32_t primask = enter_critical();

    bool online = daemon_online(&rc_daemon, now);
    rc_state.online = online;

    if (!online) {
        rc_state.lx = 0.0f;
        rc_state.ly = 0.0f;
        rc_state.rx = 0.0f;
        rc_state.ry = 0.0f;
        rc_state.lt = 0.0f;
        rc_state.rt = 0.0f;
        rc_state.buttons = 0U;
    }

    *out = rc_state;
    exit_critical(primask);

    return online;
}
