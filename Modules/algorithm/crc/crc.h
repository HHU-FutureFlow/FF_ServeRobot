//CRC相关部分基本由AI指导完成

#ifndef CRC_H
#define CRC_H

#include <stdint.h>
#include <stddef.h>

/**
 *@brief 计算CRC16/KERMIT，使用CCITT多项式的反射形式
 *@param data 待校验数据的首地址，长度非零时必须有效
 *@param length 参与计算的字节数，不包括末尾的CRC
 *@return 16位校验值，字节排列由具体通信协议决定
 */
uint16_t crc16_ccitt(const uint8_t *data, size_t length);

#endif
