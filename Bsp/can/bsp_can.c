//第一版只支持can1通信

#include "bsp_can.h"
#include <string.h>

#define RX_NUM 8

//CAN设备注册
typedef struct {
    uint16_t id;
    BSP_CAN_RX rx;
}RxLog;

//注册表静态分配
static RxLog list[RX_NUM];

//当前注册设备的数量
static uint8_t used;

static CAN_HandleTypeDef *can_handle;

bool bsp_can_register(uint16_t id, BSP_CAN_RX rx)
{
    //can_handle不为空则表示can已经启动，所有的设备都在can启动前完成注册
    if (can_handle != NULL ||
        id > 0x7FF ||
        rx == NULL ||
        used >= RX_NUM) {
        return false;
    }

    for (uint8_t i = 0; i < used; i++) {
        if (list[i].id == id) {
            return false;
        }
    }

    list[used].id = id;
    list[used].rx = rx;

    used++;

    return true;
}

HAL_StatusTypeDef bsp_can_start(CAN_HandleTypeDef *hcan) {
    if (hcan == NULL ||
        hcan->Instance != CAN1 ||
        can_handle != NULL) {
        return HAL_ERROR;
    }

    CAN_FilterTypeDef filter = {0};

    filter.FilterBank = 0;
    filter.SlaveStartFilterBank = 14;    //0~13
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = ENABLE;

    //接收所有的标准数据帧，拒绝远程帧和扩展帧，具体筛选交给list
    //bit2为IDE，bit1为RTR，均需要为0
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdLow = 0x0006;

    HAL_StatusTypeDef status;
    status = HAL_CAN_ConfigFilter(hcan, &filter);

    if (status != HAL_OK) {
        return status;
    }

    status = HAL_CAN_Start(hcan);

    if (status != HAL_OK) {
        return status;
    }

    can_handle = hcan;

    status = HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);

    if (status != HAL_OK) {
        HAL_CAN_Stop(hcan);
        can_handle = NULL;
    }

    return status;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan != can_handle) {
        return;
    }

    //can硬件fifo的深度为3，限制单次中断最多处理3帧
    //放宽上限为16，读空fifo;发送前检查空闲邮箱数
    for (uint8_t i = 0; i < 16 && HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0; i++) {
        if (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) == 0) {
            break;
        }

        CAN_RxHeaderTypeDef rx_header;

        uint8_t data[8];

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, data) != HAL_OK) {
            break;
        }

        if (rx_header.IDE != CAN_ID_STD ||
            rx_header.RTR != CAN_RTR_DATA ||
            rx_header.DLC != 8) {
            continue;
        }

        for (uint8_t j = 0; j < used; j++) {
            if (list[j].id == rx_header.StdId) {
                list[j].rx(list[j].id, data, rx_header.DLC);
                break;
            }
        }
    }
}

HAL_StatusTypeDef bsp_can_send(uint16_t id, const uint8_t *data, uint8_t length)
{
    if (can_handle == NULL ||
        id > 0x7FF ||
        data == NULL ||
        length > 8) {
        return HAL_ERROR;
    }

    CAN_TxHeaderTypeDef tx = {0};

    tx.IDE = CAN_ID_STD;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = length;
    tx.StdId = id;
    tx.TransmitGlobalTime = DISABLE;

    uint8_t frame[8] = {0};

    memcpy(frame, data, length);

    if (HAL_CAN_GetState(can_handle) == HAL_CAN_STATE_LISTENING &&
        HAL_CAN_GetTxMailboxesFreeLevel(can_handle) == 0) {
        return HAL_BUSY;
    }

    uint32_t mailbox;

    return HAL_CAN_AddTxMessage(can_handle, &tx, frame, &mailbox);
}
