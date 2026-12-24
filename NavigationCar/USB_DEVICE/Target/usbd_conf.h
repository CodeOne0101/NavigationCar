#ifndef NAV_USBD_CONF_H
#define NAV_USBD_CONF_H
#include "stm32f4xx_hal.h"
#include <string.h>
#define USBD_MAX_NUM_INTERFACES 1U
#define USBD_MAX_NUM_CONFIGURATION 1U
#define USBD_MAX_STR_DESC_SIZ 128U
#define USBD_MAX_SUPPORTED_CLASS 1U
#define USBD_SELF_POWERED 1U
#define USBD_DEBUG_LEVEL 0U
#define USBD_LPM_ENABLED 0U
#define USBD_CLASS_BOS_ENABLED 0U
#define USBD_CLASS_USER_STRING_DESC 0U
#define USBD_SUPPORT_USER_STRING_DESC 0U
#define USBD_USER_REGISTER_CALLBACK 0U
#define USBD_CDC_INTERVAL 2000U
void *Nav_USBAlloc(uint32_t size);
void Nav_USBFree(void *ptr);
#define USBD_malloc Nav_USBAlloc
#define USBD_free Nav_USBFree
#define USBD_memset memset
#define USBD_memcpy memcpy
#define USBD_Delay HAL_Delay
#endif
