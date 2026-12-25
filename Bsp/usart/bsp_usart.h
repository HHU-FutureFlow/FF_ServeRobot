#ifndef BSP_USART_H
#define BSP_USART_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

//最大支持注册的串口设备数量（当前覆盖usart6、usart3、uart7并且预留一路）
#define BSP_USART_NUM    4U

//单次串口单次dma发送缓冲区大小
#define BSP_USART_TX_SIZE    128U

//单路串口单帧dma接收缓冲区大小
#define BSP_USART_RX_SIZE    128U

//声明串口实例类型
typedef struct bsp_usart_s bsp_usart_t;

/**
 *@brief 串口接收完成回调函数类型（idle空闲或者收满缓冲区时触发）
 *@param dev 触发回调的串口实例指针
 *@param data 接收到的数据首地址
 *@param length 本次实际接收到的字节数
 *@param ctx 注册时传入的上下文指针（可以是空指针）
 */
typedef void (*BSP_USART_RX)(bsp_usart_t *dev, const uint8_t *data, uint16_t length, void *ctx);

/**
 *@brief 串口DMA发送完成回调函数类型
 *@param dev 发送完成的串口实例指针
 *@param ctx 注册时传入的上下文指针（可以是空指针）
 */
typedef void (*BSP_USART_TX)(bsp_usart_t *dev, void *ctx);

/**
 *@brief 串口实例注册配置结构体
 */
typedef struct {
    UART_HandleTypeDef *huart;
    uint16_t rx_buf_size;
    BSP_USART_RX rx_func;    //接收回调函数
    BSP_USART_TX tx_func;    //发送完成回调函数
    void *ctx;    //用户上下文指针
}bsp_usart_config;

/**
 *@brief 注册一个串口设备实例
 *@details
 *需要在bsp_start()启动外设前完成所有串口的注册；
 *如果配置了rx_func,那么对应的uart在cubemx需要开启rx dma；
 *如果后续会调用bsp_usart_send,则必须开启tx dma。
 *@param config 串口配置结构体指针
 *@return 注册成功返回实例指针，参数非法之类的返回NULL
 */
bsp_usart_t *bsp_usart_register(const bsp_usart_config *config);

/**
 *@brief 启动单个已注册串口的DMA空闲接收
 *@param dev 串口实例指针
 *@return HAL_OK 启动成功
 */
HAL_StatusTypeDef bsp_usart_start(bsp_usart_t *dev);

/**
 *@brief 启动所有已注册串口的dma空闲接收
 *@return true 全部启动成功
 *        false 存在串口启动失败
 */
bool bsp_usart_start_all(void);

/**
 *@brief 使用DMA异步发送串口数据
 *@param dev 串口实例指针
 *@param data 待发送数据的首地址
 *@param length 待发送数据的字节数（1~BSP_USART_TX_SIZE（128））
 *@return HAL_OK 已成功提交DMA发送
 *        HAL_BUSY 上一次发送尚未完成
 *        HAL_ERROR 参数非法或该串口未配置tx dma
 */
HAL_StatusTypeDef bsp_usart_send(bsp_usart_t *dev, const uint8_t *data, uint16_t length);

#endif