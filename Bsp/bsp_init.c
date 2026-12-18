#include "bsp_init.h"

#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_usart.h"

#include "usart.h"
#include "can.h"

/**
 *@brief 初始化bsp驱动
 */
bool bsp_init(void)
{
    //初始化dwt
    if (!bsp_dwt_init()) {
        return false;
    }

    //检查usart6 dma
    if (huart6.hdmarx == NULL) {
        return false;
    }

    //启动串口dma接收
    return bsp_usart_start(&huart6) == HAL_OK;
}

/**
 *@brief 在电机注册完成后启动的bsp
 */
bool bsp_start(void) {
    //启动can1
    return bsp_can_start(&hcan1) == HAL_OK;
}
