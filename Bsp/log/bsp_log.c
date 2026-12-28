#include "bsp_log.h"
#include "bsp_usart.h"

#include <math.h>
#include <string.h>

//当前绑定的串口实例指针（暂时只用于usart3波形输出与调参接收）
static bsp_usart_t *log_uart;
static UART_HandleTypeDef *log_huart;
static bsp_log_rx_t user_rx_func;
static void *user_rx_ctx;

//justfloat协议固定帧尾
static const uint8_t justfloat_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

/**
 *@brief bsp_usart内部接收回调跳板，转发给上层注册的vofa+接收回调
 */
static void log_rx_trampoline(bsp_usart_t *dev, const uint8_t *data, uint16_t length, void *ctx)
{
    (void)dev;
    (void)ctx;

    if (user_rx_func != NULL) {
        user_rx_func(data, length, user_rx_ctx);
    }
}

/**
 *@brief 初始化vofa+波形输出通道
 */
bool bsp_log_init(UART_HandleTypeDef * huart)
{
    if (log_uart != NULL ||
        huart == NULL ||
        huart->hdmatx == NULL) {
        return false;
    }

    const bool has_rx = (huart->hdmarx != NULL);
    const bsp_usart_config config = {
        .huart = huart,
        .rx_buf_size = has_rx ? BSP_USART_RX_SIZE : 0U,
        .rx_func = has_rx ? log_rx_trampoline : NULL,
        .tx_func = NULL,
        .ctx = NULL
    };

    log_uart = bsp_usart_register(&config);
    if (log_uart != NULL) {
        log_huart = huart;
    }

    return log_uart != NULL;
}

/**
 *@brief 注册vofa+调试串口接收回调
 */
bool bsp_log_set_rx(bsp_log_rx_t rx_func, void *ctx)
{
    if (log_uart == NULL || log_huart == NULL || log_huart->hdmarx == NULL) {
        return false;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    user_rx_func = rx_func;
    user_rx_ctx = ctx;
    __set_PRIMASK(primask);

    return true;
}

/**
 *@brief 发送一帧vofa+justfloat浮点波形数据
 */
bool bsp_log_vofa(const float *ch, uint8_t cnt)
{
    if (log_uart == NULL ||
        ch == NULL ||
        cnt == 0U ||
        cnt > BSP_LOG_CH) {
        return false;
    }

    for (uint8_t i = 0U; i < cnt; i++) {
        if (!isfinite(ch[i])) {
            return false;
        }
    }

    uint8_t frame[BSP_LOG_CH * sizeof(float) + sizeof(justfloat_tail)];    //按照最大通道数预留

    const uint16_t data_len = (uint16_t)(cnt * sizeof(float));

    memcpy(frame, ch, data_len);
    memcpy(frame + data_len, justfloat_tail, sizeof(justfloat_tail));

    const uint16_t total_len = (uint16_t)(data_len + sizeof(justfloat_tail));

    return bsp_usart_send(log_uart, frame, total_len) == HAL_OK;
}
