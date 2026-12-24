#ifndef NAV_APP_STATUS_H
#define NAV_APP_STATUS_H
#include "control_session.h"
int App_SendStatus(const NavSession *s, int arm, uint8_t motors, uint16_t fault);
#endif
