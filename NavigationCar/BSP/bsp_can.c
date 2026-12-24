#include "bsp_can.h"
#include "can.h"
static uint32_t tx_failures;
int BSP_CANStart(void) { tx_failures = 0; return HAL_CAN_Start(&hcan1) == HAL_OK; }
void BSP_CANPoll(NavMotor motors[4], uint32_t now)
{
    unsigned budget = 32;
    while (budget-- && HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0)) {
        CAN_RxHeaderTypeDef h;
        uint8_t data[8];
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &h, data) != HAL_OK) break;
        if (h.IDE == CAN_ID_STD && h.RTR == CAN_RTR_DATA && h.DLC == 8 &&
            h.StdId >= 0x201U && h.StdId <= 0x204U)
            Nav_MotorFeedback(&motors[h.StdId - 0x201U], data, now);
    }
}
int BSP_CANSend(const int16_t current[4])
{
    CAN_TxHeaderTypeDef h = {0};
    uint8_t data[8]; uint32_t mailbox; unsigned i;
    h.StdId = 0x200; h.IDE = CAN_ID_STD; h.RTR = CAN_RTR_DATA; h.DLC = 8;
    for (i = 0; i < 4; ++i) {
        uint16_t raw = (uint16_t)current[i];
        data[i * 2] = (uint8_t)(raw >> 8); data[i * 2 + 1] = (uint8_t)raw;
    }
    if (!HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) ||
        HAL_CAN_AddTxMessage(&hcan1, &h, data, &mailbox) != HAL_OK) {
        ++tx_failures; return 0;
    }
    return 1;
}
void BSP_CANStopPending(void)
{
    HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}
int BSP_CANHealthy(void)
{
    return tx_failures == 0 && !(hcan1.Instance->ESR & (CAN_ESR_BOFF | CAN_ESR_EPVF));
}
