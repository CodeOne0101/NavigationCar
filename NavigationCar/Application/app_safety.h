#ifndef NAV_APP_SAFETY_H
#define NAV_APP_SAFETY_H
#include "motor.h"
#include "chassis_kinematics.h"
uint16_t App_Safety(const NavMotor motors[4], const NavGeometry *g, uint32_t now, uint8_t *mask);
#endif
