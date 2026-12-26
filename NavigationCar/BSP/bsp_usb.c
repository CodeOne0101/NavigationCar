#include "bsp_usb.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "main.h"
#include <string.h>
#define RX_CAPACITY 512U
static uint8_t rx[RX_CAPACITY], tx[64];
static uint32_t arrival[RX_CAPACITY];
static volatile uint16_t head, tail;
static volatile uint32_t epoch;
int BSP_USBConnected(void) { return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED; }
uint32_t BSP_USBEpoch(void) { return epoch; }
__attribute__((weak)) void BSP_USBOnRxISR(void) {}
__attribute__((weak)) void BSP_USBOnEventISR(void) {}
void BSP_USBEvent(void) { ++epoch; BSP_USBOnEventISR(); }
void BSP_USBReceive(const uint8_t *data, uint32_t len, uint32_t now)
{
    uint32_t i;
    for (i = 0; i < len; ++i) {
        uint16_t next = (uint16_t)((head + 1U) % RX_CAPACITY);
        if (next == tail) { BSP_USBEvent(); return; }
        rx[head] = data[i]; arrival[head] = now;
        __DMB(); head = next;
    }
    if (len > 0U) BSP_USBOnRxISR();
}
int BSP_USBRead(uint8_t *byte, uint32_t *arrival_ms)
{
    if (tail == head) return 0;
    __DMB(); *byte = rx[tail]; *arrival_ms = arrival[tail];
    __DMB(); tail = (uint16_t)((tail + 1U) % RX_CAPACITY);
    return 1;
}
void BSP_USBFlush(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq(); tail = head; __set_PRIMASK(saved);
}
int BSP_USBSend(const uint8_t *data, uint16_t len)
{
    uint32_t saved = __get_PRIMASK();
    USBD_CDC_HandleTypeDef *cdc;
    int sent = 0;
    __disable_irq();
    cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (len <= sizeof(tx) && BSP_USBConnected() && cdc && !cdc->TxState) {
        memcpy(tx, data, len);
        USBD_CDC_SetTxBuffer(&hUsbDeviceFS, tx, len);
        sent = USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK;
    }
    __set_PRIMASK(saved);
    return sent;
}
