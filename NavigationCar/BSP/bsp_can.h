#ifndef NAV_BSP_CAN_H
#define NAV_BSP_CAN_H
#include "motor.h"
int BSP_CANStart(void);
void BSP_CANPoll(NavMotor motors[4], uint32_t now);
void BSP_CANReadFeedback(NavMotor motors[4]);
int BSP_CANSend(const int16_t currents[4]);
void BSP_CANStopPending(void);
int BSP_CANHealthy(void);
#endif
