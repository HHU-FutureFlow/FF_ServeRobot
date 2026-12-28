#ifndef MSG_CENTER_H
#define MSG_CENTER_H

#include <stdbool.h>
#include <stdint.h>

#define MSG_CENTER_MAX_TOPICS    16U    //最大支持的话题数量
#define MSG_CENTER_MAX_BYTES     64U    //单个话题消息体最大字节数

/**
 *@brief 初始化消息中心，清空所有的话题槽位，早于所有模块初始化
 */
void msg_center_init(void);

/**
 *@brief 注册一个消息话题
 *@param topic_id 话题id，需要小于MSG_CENTER_MAX_TOPICS
 *@param size 消息结构体字节数，1~MSG_CENTER_MAX_BYTES
 *@return true 注册成功
 *        false 注册失败
 */
bool msg_center_register(uint16_t topic_id, uint16_t size);

/**
 *@brief 向指定话题发布一帧新的消息
 *@param topic_id 话题id
 *@param data 待拷贝的源消息结构体指针
 *@param size 源消息结构体字节数
 *@return true 发布成功
 *        false 发布失败，话题没注册，字节数不匹配
 */
//内部使用PRIMASK临界区保护拷贝
bool msg_center_pub(uint16_t topic_id, const void *data, uint16_t size);

/**
 *@brief 当话题有未读时读消息
 *@param topic_id 话题id
 *@param out 接收拷贝的目标结构体指针
 *@param size 目标结构体字节数
 *@param last_seq 上次的已读序号，第一次初始化为0，读取成功后更新
 *@return true 读取到新的消息并且拷贝到了out中
 *        false 没有未读消息
 */
bool msg_center_sub(uint16_t topic_id, void *out, uint16_t size, uint32_t *last_seq);

/**
 *@brief 无条件读取当前话题的最新快照（即使上次读取后没有更新消息）
 *@param topic_id 话题id
 *@param out 接收拷贝的目标结构体指针
 *@param size 目标结构体字节数
 *@param seq_out 输出当前最新序号
 *@return true 该话题已被至少发表过一次并且拷贝成功
 *        false 从没发布过话题
 */
bool msg_center_snap(uint16_t topic_id, void *out, uint16_t size, uint32_t *seq_out);

#endif
