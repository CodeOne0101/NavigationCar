#ifndef NAV_PID_H
#define NAV_PID_H
typedef struct { float integral, previous, filtered_d; unsigned initialized; } NavPID;
typedef struct { float kp, ki, kd; } NavPIDGains;
void Nav_PIDReset(NavPID *p);
float Nav_PIDStep(NavPID *p, const NavPIDGains *gains, float target, float measured, float dt);
#endif
