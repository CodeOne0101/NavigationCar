#include "pid.h"
#include "chassis_config.h"
static float limit(float v, float max) { return v > max ? max : (v < -max ? -max : v); }
void Nav_PIDReset(NavPID *p) { p->integral = 0.0f; p->previous = 0.0f; p->filtered_d = 0.0f; p->initialized = 0U; }
float Nav_PIDStep(NavPID *p, const NavPIDGains *gains, float target, float measured, float dt)
{
    float e = target - measured, candidate, output;
    if (dt <= 0.0f) return 0.0f;
    candidate = limit(p->integral + gains->ki * e * dt, NAV_MAX_INTEGRAL);
    if (p->initialized) {
        float alpha = (NAV_SPEED_D_TAU_S > 0.0f) ? dt / (NAV_SPEED_D_TAU_S + dt) : 1.0f;
        float raw_d = (e - p->previous) / dt;
        p->filtered_d += alpha * (raw_d - p->filtered_d);
    } else {
        p->filtered_d = 0.0f;
    }
    output = gains->kp * e + candidate + gains->kd * p->filtered_d;
    if ((output <= NAV_MAX_CURRENT && output >= -NAV_MAX_CURRENT) || output * e < 0.0f)
        p->integral = candidate;
    p->previous = e; p->initialized = 1U;
    return limit(gains->kp * e + p->integral + gains->kd * p->filtered_d, NAV_MAX_CURRENT);
}
