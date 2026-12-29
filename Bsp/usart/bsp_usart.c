//多串口实例管理：DMA异步发送+双缓冲接收+异常自动恢复

#include "bsp_usart.h"

#include <string.h>

/**
 *@brief 串口内部管理结构体
 */
struct bsp_usart_s{
    bool is_used;    //实例槽位占用的标志
    bool is_started;    //是否已经启动接收
    UART_HandleTypeDef *huart;
    uint16_t rx_buf_size;    //单个接收缓冲区的容量
    uint8_t rx_idx;    //当前dma正在写入的缓冲区下标
    uint8_t rx_buf[2][BSP_USART_RX_SIZE];    //双缓冲接收，防止解析期间被下一帧覆盖
    uint8_t tx_buf[BSP_USART_TX_SIZE];    //异步发送缓冲
    BSP_USART_RX rx_func;    //接收回调
    BSP_USART_TX tx_func;    //发送完成回调
    void *ctx;    //上下文指针
};

//静态分配串口实例
static bsp_usart_t list[BSP_USART_NUM];
static uint8_t used;
static bool all_started;

/**
 *@brief 按照句柄查找已经注册的串口实例
 */
static bsp_usart_t *by_huart(const UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return NULL;
    }

    for (uint8_t i = 0; i < used; i++) {
        if (list[i].is_used && list[i].huart == huart) {
            return &list[i];
        }
    }

    return NULL;
}

/**
 *@brief 启动指定实例的ReceiveToIdle_DMA接收
 */
static HAL_StatusTypeDef start_rx_dma(bsp_usart_t *dev)
{
    if (dev == NULL || dev->huart == NULL) {
        return HAL_ERROR;
    }

    //没有注册接收回调的纯发送串口无需开启接收DMA
    if (dev->rx_func == NULL) {
        return HAL_OK;
    }

    if (dev->huart->hdmarx == NULL) {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(dev->huart, dev->rx_buf[dev->rx_idx], dev->rx_buf_size);

    return status;
}

/**
 *@brief 注册一个串口设备实例
 */
bsp_usart_t *bsp_usart_register(const bsp_usart_config *config)
{
    if (all_started ||
        config == NULL ||
        config->huart == NULL ||
        config->huart->Instance == NULL ||
        used >= BSP_USART_NUM) {
        return NULL;
    }

    //如果注册了接收回调，那么必须配置rx dma
    if (config->rx_func != NULL &&config->huart->hdmarx == NULL) {
        return NULL;
    }

    //防止重复
    if (by_huart(config->huart) != NULL) {
        return NULL;
    }

    uint16_t rx_size = config->rx_buf_size;

    if (rx_size == 0U || rx_size > BSP_USART_RX_SIZE) {
        rx_size = BSP_USART_RX_SIZE;
    }

    bsp_usart_t *dev = &list[used];

    *dev = (bsp_usart_t){0};

    dev->is_used = true;
    dev->huart = config->huart;
    dev->rx_buf_size = rx_size;
    dev->rx_func = config->rx_func;
    dev->tx_func = config->tx_func;
    dev->ctx = config->ctx;

    used++;

    return dev;
}

/**
 *@brief 启动单个已注册串口的dma空闲接收
 */
HAL_StatusTypeDef bsp_usart_start(bsp_usart_t *dev)
{
    if (dev == NULL || !dev->is_used) {
        return HAL_ERROR;
    }

    if (dev->is_started) {
        return HAL_OK;
    }

    HAL_StatusTypeDef status = start_rx_dma(dev);

    if (status == HAL_OK) {
        dev->is_started = true;
    }

    return status;
}

/**
 *@brief 启动所有已注册串口的dma空闲接收
 */
bool bsp_usart_start_all(void)
{
    for (uint8_t i = 0; i < used; i++) {
        if (bsp_usart_start(&list[i]) != HAL_OK) {
            return false;
        }
    }

    all_started = true;

    return true;
}

/**
 *@brief 使用dma异步发送串口数据
 */
HAL_StatusTypeDef bsp_usart_send(bsp_usart_t *dev, const uint8_t *data, uint16_t length)
{
    if (dev == NULL ||
        !dev->is_used ||
        dev->huart == NULL ||
        dev->huart->hdmatx == NULL ||
        data == NULL ||
        length == 0U ||
        length > sizeof(dev->tx_buf)) {
        return HAL_ERROR;
    }

    //对上次发送是否完成判断，防止正在发送的缓冲区被覆盖
    if (dev->huart->gState != HAL_UART_STATE_READY) {
        return HAL_BUSY;
    }

    memcpy(dev->tx_buf, data, length);

    return HAL_UART_Transmit_DMA(dev->huart, dev->tx_buf, length);
}

/**
 *@brief hal库弱函数：串口空闲或满帧接收事件回调
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    bsp_usart_t *dev = by_huart(huart);

    if (dev == NULL ||
        dev->rx_func == NULL) {
        return;
    }

    //HAL_UARTEx_RxEventCallback()可以由HT事件完成（半传输），不进行判断会读错缓冲区导致数据丢失
    //增加对半传输事件的判断
    if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) {
        return;
    }

    //取出刚刚接收完的缓冲区，切换到另一块并重启dma
    const uint8_t *old_buf = dev->rx_buf[dev->rx_idx];

    dev->rx_idx ^=1U;

    (void)start_rx_dma(dev);

    if (Size > 0U) {
        dev->rx_func(dev, old_buf, Size, dev->ctx);
    }
}

/**
 *@brief hal库弱函数：串口发送完成回调
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    bsp_usart_t *dev = by_huart(huart);

    if (dev != NULL && dev->tx_func != NULL) {
        dev->tx_func(dev, dev->ctx);
    }
}

/**
 *@brief hal库串口错误回调
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    bsp_usart_t *dev = by_huart(huart);

    if (dev == NULL ||
        !dev->is_started ||
        dev->rx_func == NULL) {
        return;
    }

    //必须使用阻塞式AbortReceive确保RxState立即回到READY，否则紧接着重启DMA会返回HAL_BUSY导致接收永久卡死
    (void)HAL_UART_AbortReceive(huart);
    (void)start_rx_dma(dev);
}