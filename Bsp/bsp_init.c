#include "bsp_init.h"

#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_usart.h"

#include "can.h"

/**
 *@brief 初始化bsp驱动
 */
bool bsp_init(void)
{
    //初始化dwt计时器
    return bsp_dwt_init();
}

/**
 *@brief 在电机注册完成后启动的bsp
 */
bool bsp_start(void) {
    //启动所有已注册的串口的dma空闲接收
    if (!bsp_usart_start_all()) {
        return false;
    }

    return bsp_can_start(&hcan1) == HAL_OK;
}
