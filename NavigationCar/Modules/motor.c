#include "motor.h"
#include "chassis_config.h"
void Nav_MotorFeedback(NavMotor *m, const uint8_t d[8], uint32_t now)
{
    m->angle = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);
    m->rpm = (int16_t)(((uint16_t)d[2] << 8) | d[3]);
    m->current = (int16_t)(((uint16_t)d[4] << 8) | d[5]);
    m->temperature = d[6]; m->feedback_ms = now; m->seen = 1;
}
int Nav_MotorReady(const NavMotor *m, uint32_t now)
{
    return m->seen && (uint32_t)(now - m->feedback_ms) < NAV_FEEDBACK_TIMEOUT_MS &&
           m->temperature < NAV_MOTOR_MAX_TEMP && m->angle < 8192U;
}
