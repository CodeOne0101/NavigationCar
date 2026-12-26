#ifndef NAV_BSP_USB_H
#define NAV_BSP_USB_H
#include <stdint.h>
int BSP_USBConnected(void);
uint32_t BSP_USBEpoch(void);
void BSP_USBEvent(void);
void BSP_USBReceive(const uint8_t *data, uint32_t len, uint32_t now);
int BSP_USBRead(uint8_t *byte, uint32_t *arrival_ms);
void BSP_USBFlush(void);
int BSP_USBSend(const uint8_t *data, uint16_t len);
void BSP_USBOnRxISR(void);
void BSP_USBOnEventISR(void);
#endif
