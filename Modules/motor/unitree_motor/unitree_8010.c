#include "unitree_8010.h"

#include "bsp_dwt.h"
#include "bsp_usart.h"
#include "crc.h"
#include "daemon.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define TWO_PI     6.283185307f
#define UNITREE_TX_LEN    17U
#define UNITREE_RX_LEN    16U

#define UNITREE_TX_HEAD0    0xFEU
#define UNITREE_TX_HEAD1    0xEEU
#define UNITREE_RX_HEAD0    0xFDU
#define UNITREE_RX_HEAD1    0xEEU

//按照宇树官方协议的各物理量定标因子
#define UNITREE_TORQUE_SCALE    256.0f
#define UNITREE_VEL_SCALE       256.0f
#define UNITREE_POS_SCALE       32768.0f
#define UNITREE_K_SCALE         1280.0f

//485半双工轮询总线状态
typedef enum {
    UNITREE_BUS_IDLE = 0,    //总线空闲，等待下一轮周期到达
    UNITREE_BUS_WAIT_RX      //已发送指令，正在等待当前电机回包
}unitree_bus_state_t;

//单个8010电机控制
typedef struct {
    bool used;
    uint8_t id;
    unitree_8010_cmd cmd;
    unitree_8010_feedback feedback;
    daemon_t daemon;
}unitree_8010_dev_t;

static unitree_8010_dev_t motor[UNITREE_8010_MAX_NUM];
static int8_t id_map[UNITREE_8010_MAX_ID + 1U];
static uint8_t motor_num = 0U;
static bool map_inited = false;

//总线调度控制
static struct {
    bool ready;
    bsp_usart_t *usart_dev;
    unitree_bus_state_t bus_state;
    uint8_t current_id;    //当前正在通信的电机槽位下标
    uint64_t poll_start;    //本轮轮询开始时间（us）
    uint64_t wait_start;    //当前电机发出指令开始等待的时刻（us）
}bus;

//串口收发诊断计数（可在调试器Live Expressions直接观察，用于定位硬件接线/4M失真/CRC问题）
static volatile struct {
    uint32_t tx_ok_cnt;          //DMA发送提交成功次数
    uint32_t tx_fail_cnt;        //DMA发送返回BUSY/ERROR次数
    uint32_t rx_irq_cnt;         //进入串口接收回调次数
    uint32_t rx_last_len;        //最近一次回调收到的字节数
    uint32_t rx_head_err_cnt;    //帧内未匹配到0xFD 0xEE帧头的次数
    uint32_t rx_crc_err_cnt;     //匹配到0xFD 0xEE但CRC校验失败的次数
    uint8_t rx_last_bytes[16];   //最近一次收到数据的前16字节快照
}unitree_diag;

/**
 *@brief 进入临界区：保存primask并关闭中断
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
 *@brief 浮点限幅
 */
static float clamp_f(float value, float min, float max)
{
    if (value < min) {
        return min;
    }
    if (value > max) {
        return max;
    }

    return value;
}

//小端序读写
static void write_u16_le(uint8_t *buf, uint16_t value)
{
    buf[0] = (uint8_t)(value & 0xFFU);
    buf[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static void write_i16_le(uint8_t *buf, int16_t value)
{
    write_u16_le(buf, (uint16_t)value);
}

static void write_i32_le(uint8_t *buf, int32_t value)
{
    uint32_t u = (uint32_t)value;
    buf[0] = (uint8_t)(u & 0xFFU);
    buf[1] = (uint8_t)((u >> 8U) & 0xFFU);
    buf[2] = (uint8_t)((u >> 16U) & 0xFFU);
    buf[3] = (uint8_t)((u >> 24U) & 0xFFU);
}

static uint16_t read_u16_le(const uint8_t *buf)
{
    return (uint16_t)buf[0] | ((uint16_t)buf[1] << 8U);
}

static int16_t read_i16_le(const uint8_t *buf) {
    return (int16_t)read_u16_le(buf);
}

static int32_t read_i32_le(const uint8_t *buf) {
    uint32_t u = (uint32_t)buf[0] |
        ((uint32_t)buf[1] << 8U) |
            ((uint32_t)buf[2] << 16U) |
                ((uint32_t)buf[3] << 24U);
    return (int32_t)u;
}

/**
 *@brief 按官方 17 字节协议打包单个电机的发送帧
 *@details
 *输出轴物理量 -> 转子侧协议定标换算关系：
 *  tor_des = (torque_out / 6.33) * 256
 *  spd_des = (vel_out * 6.33 / 2pi) * 256
 *  pos_des = (pos_out * 6.33 / 2pi) * 32768
 *  k_pos   = clamp(kp, 0, 25.599) * 1280
 *  k_spd   = clamp(kd, 0, 25.599) * 1280
 */
static void unitree_pack_cmd(const unitree_8010_dev_t *dev, uint8_t tx[UNITREE_TX_LEN])
{
    unitree_8010_cmd cmd = dev->cmd;
    uint8_t mode = (uint8_t)cmd.mode;

    //模式合法性兜底：异常模式强制降级为锁定模式
    if (mode > (uint8_t)UNITREE_MODE_CALI) {
        mode = (uint8_t)UNITREE_MODE_LOCK;
    }

    tx[0] = UNITREE_TX_HEAD0;
    tx[1] = UNITREE_TX_HEAD1;
    //byte2：bit[3:0]=id，bit[6:4]=mode，bit[7]=0
    tx[2] = (uint8_t)(((mode & 0x07U) << 4U) | (dev->id & 0x0FU));

    //锁定模式下显式将所有力位参数清零，防止残留值误触发
    if (mode == (uint8_t)UNITREE_MODE_LOCK) {
        memset(&tx[3], 0, 12U);
    } else {
        float tor_f = clamp_f((cmd.torque / UNITREE_8010_GEAR_RATIO) * UNITREE_TORQUE_SCALE,
                              -32768.0f, 32767.0f);
        float vel_f = clamp_f(((cmd.vel * UNITREE_8010_GEAR_RATIO) / TWO_PI) * UNITREE_VEL_SCALE,
                              -32768.0f, 32767.0f);
        //单精度float到2147483520.0f为止可精确表示，避免上溢int32_t最大值
        float pos_f = clamp_f(((cmd.pos * UNITREE_8010_GEAR_RATIO) / TWO_PI) * UNITREE_POS_SCALE,
                              -2147483520.0f, 2147483520.0f);
        float kp_f = clamp_f(cmd.kp, 0.0f, UNITREE_8010_KP_MAX) * UNITREE_K_SCALE;
        float kd_f = clamp_f(cmd.kd, 0.0f, UNITREE_8010_KD_MAX) * UNITREE_K_SCALE;

        write_i16_le(&tx[3], (int16_t)lroundf(tor_f));
        write_i16_le(&tx[5], (int16_t)lroundf(vel_f));
        write_i32_le(&tx[7], (int32_t)lroundf(pos_f));
        write_u16_le(&tx[11], (uint16_t)lroundf(kp_f));
        write_u16_le(&tx[13], (uint16_t)lroundf(kd_f));
    }

    //末尾2字节为前15字节的CRC16/KERMIT小端校验码
    uint16_t crc = crc16_ccitt(tx, UNITREE_TX_LEN - 2U);
    write_u16_le(&tx[15], crc);
}

/**
 *@brief 解析校验通过的16字节回包，写入对应电机反馈并喂狗
 */
static void unitree_parse_feedback(const uint8_t frame[UNITREE_RX_LEN])
{
    uint8_t id = frame[2] & 0x0FU;
    if (id > UNITREE_8010_MAX_ID || !map_inited) {
        return;
    }

    int8_t slot = id_map[id];
    if (slot < 0 || (uint8_t)slot >= motor_num) {
        return;
    }

    unitree_8010_dev_t *dev = &motor[slot];
    uint32_t now_time = HAL_GetTick();

    int16_t tor_raw = read_i16_le(&frame[3]);
    int16_t vel_raw = read_i16_le(&frame[5]);
    int32_t pos_raw = read_i32_le(&frame[7]);
    uint16_t err_force = read_u16_le(&frame[12]);

    dev->feedback.mode = (frame[2] >> 4U) & 0x07U;
    dev->feedback.error = (uint8_t)(err_force & 0x07U);
    dev->feedback.foot_force = (uint16_t)((err_force >> 3U) & 0x0FFFU);
    dev->feedback.temp = (int8_t)frame[11];

    //转子侧原始值 -> 输出轴物理量
    dev->feedback.torque = ((float)tor_raw / UNITREE_TORQUE_SCALE) * UNITREE_8010_GEAR_RATIO;
    dev->feedback.vel = (((float)vel_raw / UNITREE_VEL_SCALE) * TWO_PI) / UNITREE_8010_GEAR_RATIO;
    dev->feedback.pos = (((float)pos_raw / UNITREE_POS_SCALE) * TWO_PI) / UNITREE_8010_GEAR_RATIO;

    dev->feedback.rx_time = now_time;
    dev->feedback.cnt++;
    daemon_feed(&dev->daemon, now_time);
}

/**
 *@brief 在临界区内准备指定槽位电机的发送帧并切换等待状态
 */
static void unitree_prepare_tx(uint8_t idx, uint8_t tx_buf[UNITREE_TX_LEN])
{
    bus.current_id = idx;
    bus.bus_state = UNITREE_BUS_WAIT_RX;
    bus.wait_start = bsp_dwt_get_us();
    unitree_pack_cmd(&motor[idx], tx_buf);
}

/**
 *@brief 串口dma空闲接收回调（在中断上下文运行）
 */
static void unitree_rx_callback(bsp_usart_t *dev, const uint8_t *data, uint16_t length, void *ctx)
{
    (void)dev;
    (void)ctx;

    if (data == NULL || length == 0U) {
        return;
    }

    unitree_diag.rx_irq_cnt++;
    unitree_diag.rx_last_len = length;
    uint16_t copy_len = (length > 16U) ? 16U : length;
    for (uint16_t i = 0U; i < copy_len; i++) {
        unitree_diag.rx_last_bytes[i] = data[i];
    }

    if (length < UNITREE_RX_LEN) {
        unitree_diag.rx_head_err_cnt++;
        return;
    }

    uint8_t tx_buf[UNITREE_TX_LEN];
    bool kick_next = false;
    bool found_head = false;

    //滑动匹配0xFD 0xEE帧头并校验crc16，容忍485方向切换时前面可能出现的毛刺字节
    for (uint16_t offset = 0U; offset + UNITREE_RX_LEN <= length; offset++) {
        if (data[offset] != UNITREE_RX_HEAD0 || data[offset + 1U] != UNITREE_RX_HEAD1) {
            continue;
        }
        found_head = true;

        uint16_t rx_crc = read_u16_le(&data[offset + 14U]);
        uint16_t cal_crc = crc16_ccitt(&data[offset], UNITREE_RX_LEN - 2U);
        if (rx_crc != cal_crc) {
            unitree_diag.rx_crc_err_cnt++;
            continue;
        }

        uint8_t rx_id = data[offset + 2U] & 0x0FU;

        uint32_t primask = enter_critical();
        unitree_parse_feedback(&data[offset]);

        //若回包恰好来自当前正在等待的电机，则立即在临界区内备好下一帧，避免临界区外竞态
        if (!kick_next &&
            bus.bus_state == UNITREE_BUS_WAIT_RX &&
            bus.current_id < motor_num &&
            rx_id == motor[bus.current_id].id) {
            uint8_t next_idx = (uint8_t)(bus.current_id + 1U);
            if (next_idx < motor_num) {
                unitree_prepare_tx(next_idx, tx_buf);
                kick_next = true;
            } else {
                bus.bus_state = UNITREE_BUS_IDLE;
            }
        }
        exit_critical(primask);

        //跳过本帧长度，继续检查缓存内是否跟着下一帧
        offset += (uint16_t)(UNITREE_RX_LEN - 1U);
    }

    if (!found_head) {
        unitree_diag.rx_head_err_cnt++;
    }

    if (kick_next && bus.usart_dev != NULL) {
        if (bsp_usart_send(bus.usart_dev, tx_buf, UNITREE_TX_LEN) == HAL_OK) {
            unitree_diag.tx_ok_cnt++;
        } else {
            unitree_diag.tx_fail_cnt++;
        }
    }
}

/**
 *@brief 初始化宇树8010通信总线
 */
bool unitree_8010_bus_init(UART_HandleTypeDef *huart)
{
    if (huart == NULL || bus.ready) {
        return false;
    }

    bsp_usart_config cfg = {
        .huart = huart,
        .rx_buf_size = BSP_USART_RX_SIZE,
        .rx_func = unitree_rx_callback,
        .tx_func = NULL,
        .ctx = NULL
    };

    bsp_usart_t *dev = bsp_usart_register(&cfg);
    if (dev == NULL) {
        return false;
    }

    bus.usart_dev = dev;
    bus.bus_state = UNITREE_BUS_IDLE;
    bus.current_id = 0U;
    bus.poll_start = 0U;
    bus.wait_start = 0U;
    bus.ready = true;

    return true;
}

/**
 *@brief 注册一个8010电机实例
 */
bool unitree_8010_init(uint8_t id, uint32_t overtime)
{
    if (id > UNITREE_8010_MAX_ID ||
        motor_num >= UNITREE_8010_MAX_NUM ||
        overtime == 0U) {
        return false;
    }

    if (!map_inited) {
        memset(id_map, -1, sizeof(id_map));
        map_inited = true;
    }

    //不允许重复注册同一个id
    if (id_map[id] >= 0) {
        return false;
    }

    unitree_8010_dev_t *dev = &motor[motor_num];
    memset(dev, 0, sizeof(*dev));

    if (!daemon_init(&dev->daemon, overtime)) {
        return false;
    }

    dev->used = true;
    dev->id = id;
    dev->cmd.mode = UNITREE_MODE_LOCK;

    id_map[id] = (int8_t)motor_num;
    motor_num++;

    return true;
}

/**
 *@brief 更新指定8010的目标控制指令
 */
bool unitree_8010_set(uint8_t id, const unitree_8010_cmd *cmd)
{
    if (cmd == NULL || id > UNITREE_8010_MAX_ID || !map_inited) {
        return false;
    }

    int8_t slot = id_map[id];
    if (slot < 0 || (uint8_t)slot >= motor_num) {
        return false;
    }

    uint32_t primask = enter_critical();
    motor[slot].cmd = *cmd;
    exit_critical(primask);

    return true;
}

/**
 *@brief 读取指定8010的最新反馈并判断在线状态
 */
bool unitree_8010_get(uint8_t id, unitree_8010_feedback *out)
{
    if (out == NULL) {
        return false;
    }

    *out = (unitree_8010_feedback){0};

    if (id > UNITREE_8010_MAX_ID || !map_inited) {
        return false;
    }

    int8_t slot = id_map[id];
    if (slot < 0 || (uint8_t)slot >= motor_num) {
        return false;
    }

    uint32_t primask = enter_critical();
    *out = motor[slot].feedback;
    bool online = daemon_online(&motor[slot].daemon, HAL_GetTick());
    exit_critical(primask);

    return online;
}

/**
 *@brief 8010总线非阻塞轮询状态机
 */
void unitree_8010_poll(void)
{
    if (!bus.ready || bus.usart_dev == NULL || motor_num == 0U) {
        return;
    }

    uint64_t now_us = bsp_dwt_get_us();
    uint8_t tx_buf[UNITREE_TX_LEN];
    bool need_kick = false;

    uint32_t primask = enter_critical();

    if (bus.bus_state == UNITREE_BUS_IDLE) {
        //首次启动（poll_start == 0）或距离上一轮轮询超过UNITREE_8010_POLL(1000us)时发起新一轮
        if (bus.poll_start == 0U || (now_us - bus.poll_start) >= UNITREE_8010_POLL) {
            bus.poll_start = now_us;
            unitree_prepare_tx(0U, tx_buf);
            need_kick = true;
        }
    } else {
        //等待回包超过UNITREE_8010_OVERTIME(300us)，累计超时次数并跳过当前电机
        if ((now_us - bus.wait_start) >= UNITREE_8010_OVERTIME) {
            if (bus.current_id < motor_num) {
                motor[bus.current_id].feedback.overtime_cnt++;
            }
            uint8_t target_idx = (uint8_t)(bus.current_id + 1U);
            if (target_idx < motor_num) {
                unitree_prepare_tx(target_idx, tx_buf);
                need_kick = true;
            } else {
                bus.bus_state = UNITREE_BUS_IDLE;
            }
        }
    }

    exit_critical(primask);

    if (need_kick) {
        if (bsp_usart_send(bus.usart_dev, tx_buf, UNITREE_TX_LEN) == HAL_OK) {
            unitree_diag.tx_ok_cnt++;
        } else {
            unitree_diag.tx_fail_cnt++;
        }
    }
}
