#ifndef NAV_CONTROL_SESSION_H
#define NAV_CONTROL_SESSION_H
#include "usb_protocol.h"
typedef struct {
    NavCommand target;
    uint16_t grant, counter, ack, last_seq;
    uint32_t last_valid_ms;
    uint8_t enabled, have_seq, previous_arm, connected, timed_out;
} NavSession;
void Nav_SessionInit(NavSession *s);
void Nav_Revoke(NavSession *s);
void Nav_SessionTick(NavSession *s, uint32_t now, int connected, int arm, int healthy);
int Nav_AcceptCommand(NavSession *s, const NavCommand *c, uint32_t now);
#endif
