#include "crc.h"

#define CRC16_POLY    0x8408U    //0x1021按16位反转后的结果

/**
 *@brief 按最低位优先的顺序计算CRC16
 */
uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
    if (data == NULL && length > 0U) {
        return 0x0000U;
    }
    uint16_t crc = 0x0000U;

    for (size_t i = 0; i < length; i++) {
        //将当前字节与CRC的低8位异或
        crc ^= data[i];

        //每个字节有8位，因此需要处理8次
        for (uint8_t j = 0; j < 8; j++) {
            //先判断移位前的最低位
            if (crc & 0x0001U) {
                crc = (uint16_t)((crc >> 1) ^ CRC16_POLY);
            }
            else {
                crc >>= 1;
            }
        }
    }

    //本算法无需再对结果取反或交换高低字节
    return crc;
}
