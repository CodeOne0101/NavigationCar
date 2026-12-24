#ifndef NAV_PID_H
#define NAV_PID_H
typedef struct { float integral, previous; unsigned initialized; } NavPID;
void Nav_PIDReset(NavPID *p);
float Nav_PIDStep(NavPID *p, float target, float measured, float dt);
#endif
