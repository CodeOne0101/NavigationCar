#include "bsp_can.h"
#include "can.h"
#include "main.h"

static volatile uint32_t tx_failures;
static NavMotor rx_motors[4];

static void drain_fifo0(uint32_t now)
{
    unsigned budget = 32;
    while (budget-- && HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0)) {
        CAN_RxHeaderTypeDef h;
        uint8_t data[8];
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &h, data) != HAL_OK) break;
        if (h.IDE == CAN_ID_STD && h.RTR == CAN_RTR_DATA && h.DLC == 8 &&
            h.StdId >= 0x201U && h.StdId <= 0x204U)
            Nav_MotorFeedback(&rx_motors[h.StdId - 0x201U], data, now);
    }
}

int BSP_CANStart(void)
{
    tx_failures = 0;
    if (HAL_CAN_Start(&hcan1) != HAL_OK) return 0;
    return HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) == HAL_OK;
}

void BSP_CANPoll(NavMotor motors[4], uint32_t now)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    drain_fifo0(now);
    __set_PRIMASK(saved);
    BSP_CANReadFeedback(motors);
}

void BSP_CANReadFeedback(NavMotor motors[4])
{
    unsigned i;
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    for (i = 0; i < 4; ++i) {
        motors[i].angle = rx_motors[i].angle;
        motors[i].rpm = rx_motors[i].rpm;
        motors[i].current = rx_motors[i].current;
        motors[i].temperature = rx_motors[i].temperature;
        motors[i].seen = rx_motors[i].seen;
        motors[i].feedback_ms = rx_motors[i].feedback_ms;
    }
    __set_PRIMASK(saved);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        drain_fifo0(HAL_GetTick());
    }
}

void CAN1_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan1);
}

int BSP_CANSend(const int16_t current[4])
{
    CAN_TxHeaderTypeDef h = {0};
    uint8_t data[8];
    uint32_t mailbox;
    unsigned i;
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
