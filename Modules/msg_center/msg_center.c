#include "msg_center.h"

#include <stddef.h>
#include <string.h>
#include "stm32f4xx_hal.h"

typedef struct {
    bool registered;    //是否已经注册
    uint16_t size;      //注册时确定的消息结构体长度
    uint32_t seq;       //发布递增序号
    uint8_t buf[MSG_CENTER_MAX_BYTES];    //真正存消息的数组
}topic_slot_t;

//静态的话题槽
static topic_slot_t topic_slots[MSG_CENTER_MAX_TOPICS];

/**
 *@brief 进入临界区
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
 *@brief 初始化消息中心，清空全部话题槽位
 */
void msg_center_init(void)
{
    uint32_t primask = enter_critical();
    memset(topic_slots, 0, sizeof(topic_slots));
    exit_critical(primask);
}

/**
 *@brief 注册一个消息话题
 */
bool msg_center_register(uint16_t topic_id, uint16_t size)
{
    if (topic_id >= MSG_CENTER_MAX_TOPICS ||
        size == 0U ||
        size > MSG_CENTER_MAX_BYTES) {
        return false;
    }

    uint32_t primask = enter_critical();
    topic_slot_t *slot = &topic_slots[topic_id];

    //幂等保护：如果发布端和订阅端都调用了register，只要尺寸一直直接放行
    if (slot->registered) {
        bool same_size = (slot->size == size);
        exit_critical(primask);
        return same_size;
    }

    slot->registered = true;
    slot->size = size;
    slot->seq = 0U;
    memset(slot->buf, 0, sizeof(slot->buf));

    exit_critical(primask);
    return true;
}

/**
 *@brief 发布一帧新消息
 */
bool msg_center_pub(uint16_t topic_id, const void *data, uint16_t size)
{
    if (data == NULL ||
        topic_id >= MSG_CENTER_MAX_TOPICS) {
        return false;
    }

    uint32_t primask = enter_critical();
    topic_slot_t *slot = &topic_slots[topic_id];

    if (!slot->registered ||
        slot->size != size) {
        exit_critical(primask);
        return false;
    }

    memcpy(slot->buf, data, size);

    //直接跳过0，要保证0始终表示从未受到过有效数据
    slot->seq++;
    if (slot->seq == 0U) {
        slot->seq = 1U;
    }

    exit_critical(primask);
    return true;
}

/**
 *@brief 读新消息
 */
bool msg_center_sub(uint16_t topic_id, void *out, uint16_t size, uint32_t *last_seq)
{
    if (out  == NULL ||
        last_seq == NULL ||
        topic_id >= MSG_CENTER_MAX_TOPICS) {
        return false;
    }

    uint32_t primask = enter_critical();
    const topic_slot_t *slot = &topic_slots[topic_id];

    if (!slot->registered ||
        slot->size != size ||
        slot->seq == 0U ||
        slot->seq == *last_seq) {
        exit_critical(primask);
        return false;
    }

    memcpy(out, slot->buf, size);
    *last_seq = slot->seq;

    exit_critical(primask);
    return true;
}

/**
 *@brief 无条件读当前话题快照
 */
bool msg_center_snap(uint16_t topic_id, void *out, uint16_t size, uint32_t *seq_out)
{
    if (out == NULL ||
        topic_id >= MSG_CENTER_MAX_TOPICS) {
        return false;
    }

    uint32_t primask = enter_critical();
    const topic_slot_t *slot = &topic_slots[topic_id];

    if (!slot->registered ||
        slot->size != size ||
        slot->seq == 0U) {
        exit_critical(primask);
        return false;
    }

    memcpy(out, slot->buf, size);
    if (seq_out != NULL) {
        *seq_out = slot->seq;
    }

    exit_critical(primask);
    return true;
}
