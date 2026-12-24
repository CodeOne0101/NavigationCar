#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_cdc.h"
#include "usbd_desc.h"
#include "bsp_usb.h"
#include "main.h"
#include <string.h>
USBD_HandleTypeDef hUsbDeviceFS;
static uint8_t rx_buffer[CDC_DATA_FS_MAX_PACKET_SIZE];
static uint8_t initial_tx[16];
static uint8_t line_coding[7] = {0x00, 0xc2, 0x01, 0x00, 0, 0, 8};
static int8_t cdc_init(void)
{
    BSP_USBEvent();
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, initial_tx, 0);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rx_buffer);
    return USBD_OK;
}
static int8_t cdc_deinit(void) { BSP_USBEvent(); return USBD_OK; }
static int8_t cdc_control(uint8_t cmd, uint8_t *buf, uint16_t len)
{
    if (len == 7U && cmd == CDC_SET_LINE_CODING) memcpy(line_coding, buf, 7);
    if (len == 7U && cmd == CDC_GET_LINE_CODING) memcpy(buf, line_coding, 7);
    return USBD_OK;
}
static int8_t cdc_receive(uint8_t *buf, uint32_t *len)
{
    BSP_USBReceive(buf, *len, HAL_GetTick());
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rx_buffer);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return USBD_OK;
}
static int8_t cdc_tx_complete(uint8_t *buf, uint32_t *len, uint8_t ep)
{
    (void)buf; (void)len; (void)ep; return USBD_OK;
}
static USBD_CDC_ItfTypeDef cdc_ops = {cdc_init, cdc_deinit, cdc_control, cdc_receive, cdc_tx_complete};
void MX_USB_DEVICE_Init(void)
{
    if (USBD_Init(&hUsbDeviceFS, &FS_Desc, 0) != USBD_OK ||
        USBD_RegisterClass(&hUsbDeviceFS, USBD_CDC_CLASS) != USBD_OK ||
        USBD_CDC_RegisterInterface(&hUsbDeviceFS, &cdc_ops) != USBD_OK ||
        USBD_Start(&hUsbDeviceFS) != USBD_OK) Error_Handler();
}
