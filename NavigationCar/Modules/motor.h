#ifndef NAV_MOTOR_H
#define NAV_MOTOR_H
#include <stdint.h>
#include "pid.h"
typedef struct {
    uint16_t angle;
    int16_t rpm, current;
    uint8_t temperature, seen;
    uint32_t feedback_ms;
    NavPID pid;
} NavMotor;
void Nav_MotorFeedback(NavMotor *m, const uint8_t data[8], uint32_t now);
int Nav_MotorReady(const NavMotor *m, uint32_t now);
#endif
