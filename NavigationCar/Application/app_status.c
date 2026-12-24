#include "app_status.h"
#include "bsp_usb.h"
int App_SendStatus(const NavSession *s, int arm, uint8_t motors, uint16_t fault)
{
    static uint16_t sequence;
    NavStatus status = {0}; uint8_t frame[NAV_FRAME_SIZE];
    status.seq = sequence; status.mode = arm ? 2U : 0U;
    status.flags = s->enabled ? 2U : 0U;
    status.motors = motors; status.grant = s->grant;
    status.fault = fault | (s->timed_out ? 8U : 0U);
    status.ack = s->enabled ? s->ack : 0;
    Nav_EncodeStatus(&status, frame);
    if (!BSP_USBSend(frame, sizeof(frame))) return 0;
    ++sequence;
    return 1;
}
