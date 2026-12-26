#include "pid.h"
#include "chassis_config.h"
static float limit(float v, float max) { return v > max ? max : (v < -max ? -max : v); }
void Nav_PIDReset(NavPID *p) { p->integral = 0; p->previous = 0; p->initialized = 0; }
float Nav_PIDStep(NavPID *p, const NavPIDGains *gains, float target, float measured, float dt)
{
    float e = target - measured, candidate, output, derivative;
    if (dt <= 0.0f) return 0;
    candidate = limit(p->integral + gains->ki * e * dt, NAV_MAX_INTEGRAL);
    derivative = p->initialized ? (e - p->previous) / dt : 0.0f;
    output = gains->kp * e + candidate + gains->kd * derivative;
    if ((output <= NAV_MAX_CURRENT && output >= -NAV_MAX_CURRENT) || output * e < 0)
        p->integral = candidate;
    p->previous = e; p->initialized = 1;
    return limit(gains->kp * e + p->integral + gains->kd * derivative, NAV_MAX_CURRENT);
}
