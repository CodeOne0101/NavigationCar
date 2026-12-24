#include "usbd_desc.h"
#include "usbd_ctlreq.h"
#include "main.h"
/* ST VCP VID/PID for local development only; production requires assigned IDs. */
__ALIGN_BEGIN static uint8_t device_desc[18] __ALIGN_END = {
    18, USB_DESC_TYPE_DEVICE, 0x00, 0x02, 0x02, 0x02, 0x00, USB_MAX_EP0_SIZE,
    0x83, 0x04, 0x40, 0x57, 0x00, 0x01, 1, 2, 3, 1
};
__ALIGN_BEGIN static uint8_t lang_desc[4] __ALIGN_END = {4, USB_DESC_TYPE_STRING, 0x09, 0x04};
__ALIGN_BEGIN static uint8_t string_desc[USBD_MAX_STR_DESC_SIZ] __ALIGN_END;
static uint8_t *device(USBD_SpeedTypeDef speed, uint16_t *len)
{ (void)speed; *len = sizeof(device_desc); return device_desc; }
static uint8_t *lang(USBD_SpeedTypeDef speed, uint16_t *len)
{ (void)speed; *len = sizeof(lang_desc); return lang_desc; }
static uint8_t *text(const char *s, uint16_t *len)
{ USBD_GetString((uint8_t *)s, string_desc, len); return string_desc; }
static uint8_t *manufacturer(USBD_SpeedTypeDef speed, uint16_t *len)
{ (void)speed; return text("NavigationCar development", len); }
static uint8_t *product(USBD_SpeedTypeDef speed, uint16_t *len)
{ (void)speed; return text("NavigationCar USB CAN", len); }
static uint8_t *serial(USBD_SpeedTypeDef speed, uint16_t *len)
{
    static const char hex[] = "0123456789ABCDEF";
    char value[25]; unsigned i;
    const uint8_t *uid = (const uint8_t *)UID_BASE;
    (void)speed;
    for (i = 0; i < 12; ++i) { value[2*i] = hex[uid[i] >> 4]; value[2*i+1] = hex[uid[i] & 15]; }
    value[24] = 0;
    return text(value, len);
}
static uint8_t *configuration(USBD_SpeedTypeDef speed, uint16_t *len)
{ (void)speed; return text("CDC configuration", len); }
static uint8_t *interface_desc(USBD_SpeedTypeDef speed, uint16_t *len)
{ (void)speed; return text("Chassis protocol", len); }
USBD_DescriptorsTypeDef FS_Desc = {device, lang, manufacturer, product, serial, configuration, interface_desc};
