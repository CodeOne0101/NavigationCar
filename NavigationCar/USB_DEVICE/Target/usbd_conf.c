#include "usbd_core.h"
#include "usbd_cdc.h"
#include "bsp_usb.h"
#include "main.h"
PCD_HandleTypeDef hpcd_USB_OTG_FS;
static uint32_t cdc_storage[(sizeof(USBD_CDC_HandleTypeDef) + 3U) / 4U];
static uint8_t allocated;
void *Nav_USBAlloc(uint32_t size)
{
    if (allocated || size > sizeof(cdc_storage)) return NULL;
    allocated = 1; return cdc_storage;
}
void Nav_USBFree(void *ptr) { if (ptr == cdc_storage) allocated = 0; }
void HAL_PCD_MspInit(PCD_HandleTypeDef *pcd)
{
    GPIO_InitTypeDef io = {0};
    if (pcd->Instance != USB_OTG_FS) return;
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_USB_OTG_FS_CLK_ENABLE();
    io.Pin = GPIO_PIN_11 | GPIO_PIN_12; io.Mode = GPIO_MODE_AF_PP;
    io.Pull = GPIO_NOPULL; io.Speed = GPIO_SPEED_FREQ_VERY_HIGH; io.Alternate = GPIO_AF10_OTG_FS;
    HAL_GPIO_Init(GPIOA, &io);
    HAL_NVIC_SetPriority(OTG_FS_IRQn, 5, 0); HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}
void HAL_PCD_MspDeInit(PCD_HandleTypeDef *pcd)
{
    if (pcd->Instance != USB_OTG_FS) return;
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn); __HAL_RCC_USB_OTG_FS_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11 | GPIO_PIN_12);
}
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *p) { USBD_LL_SetupStage(p->pData, (uint8_t *)p->Setup); }
void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *p, uint8_t ep)
{ USBD_LL_DataOutStage(p->pData, ep, p->OUT_ep[ep].xfer_buff); }
void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *p, uint8_t ep)
{ USBD_LL_DataInStage(p->pData, ep, p->IN_ep[ep].xfer_buff); }
void HAL_PCD_SOFCallback(PCD_HandleTypeDef *p) { USBD_LL_SOF(p->pData); }
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *p)
{ BSP_USBEvent(); USBD_LL_SetSpeed(p->pData, USBD_SPEED_FULL); USBD_LL_Reset(p->pData); }
void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *p) { BSP_USBEvent(); USBD_LL_Suspend(p->pData); }
void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *p) { BSP_USBEvent(); USBD_LL_Resume(p->pData); }
void HAL_PCD_ISOOUTIncompleteCallback(PCD_HandleTypeDef *p, uint8_t ep) { USBD_LL_IsoOUTIncomplete(p->pData, ep); }
void HAL_PCD_ISOINIncompleteCallback(PCD_HandleTypeDef *p, uint8_t ep) { USBD_LL_IsoINIncomplete(p->pData, ep); }
void HAL_PCD_ConnectCallback(PCD_HandleTypeDef *p) { BSP_USBEvent(); USBD_LL_DevConnected(p->pData); }
void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *p) { BSP_USBEvent(); USBD_LL_DevDisconnected(p->pData); }
static USBD_StatusTypeDef result(HAL_StatusTypeDef value) { return value == HAL_OK ? USBD_OK : USBD_FAIL; }
USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *dev)
{
    PCD_HandleTypeDef *p = &hpcd_USB_OTG_FS;
    p->Instance = USB_OTG_FS; p->Init.dev_endpoints = 4;
    p->Init.speed = PCD_SPEED_FULL; p->Init.dma_enable = DISABLE;
    p->Init.phy_itface = PCD_PHY_EMBEDDED; p->Init.Sof_enable = DISABLE;
    p->Init.low_power_enable = DISABLE; p->Init.lpm_enable = DISABLE;
    p->Init.vbus_sensing_enable = DISABLE; p->Init.use_dedicated_ep1 = DISABLE;
    p->pData = dev; dev->pData = p;
    if (HAL_PCD_Init(p) != HAL_OK || HAL_PCDEx_SetRxFiFo(p, 0x80) != HAL_OK ||
        HAL_PCDEx_SetTxFiFo(p, 0, 0x40) != HAL_OK ||
        HAL_PCDEx_SetTxFiFo(p, 1, 0x60) != HAL_OK ||
        HAL_PCDEx_SetTxFiFo(p, 2, 0x20) != HAL_OK) return USBD_FAIL;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *d) { return result(HAL_PCD_DeInit(d->pData)); }
USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *d) { return result(HAL_PCD_Start(d->pData)); }
USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *d) { return result(HAL_PCD_Stop(d->pData)); }
USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *d, uint8_t ep, uint8_t type, uint16_t mps)
{ return result(HAL_PCD_EP_Open(d->pData, ep, mps, type)); }
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *d, uint8_t ep) { return result(HAL_PCD_EP_Close(d->pData, ep)); }
USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *d, uint8_t ep) { return result(HAL_PCD_EP_Flush(d->pData, ep)); }
USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *d, uint8_t ep) { return result(HAL_PCD_EP_SetStall(d->pData, ep)); }
USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *d, uint8_t ep) { return result(HAL_PCD_EP_ClrStall(d->pData, ep)); }
uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *d, uint8_t ep)
{
    PCD_HandleTypeDef *p = d->pData;
    return (ep & 0x80U) ? p->IN_ep[ep & 0x7fU].is_stall : p->OUT_ep[ep & 0x7fU].is_stall;
}
USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *d, uint8_t address)
{ return result(HAL_PCD_SetAddress(d->pData, address)); }
USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *d, uint8_t ep, uint8_t *buf, uint32_t size)
{ return result(HAL_PCD_EP_Transmit(d->pData, ep, buf, size)); }
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *d, uint8_t ep, uint8_t *buf, uint32_t size)
{ return result(HAL_PCD_EP_Receive(d->pData, ep, buf, size)); }
uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *d, uint8_t ep) { return HAL_PCD_EP_GetRxCount(d->pData, ep); }
void USBD_LL_Delay(uint32_t ms) { HAL_Delay(ms); }
