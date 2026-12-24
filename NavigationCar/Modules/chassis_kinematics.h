#ifndef NAV_KINEMATICS_H
#define NAV_KINEMATICS_H
typedef struct {
    float radius, half_length, half_width, ratio, max_rpm;
    float sign[4];
    unsigned model;
} NavGeometry;
int Nav_KinematicsValid(const NavGeometry *g);
int Nav_Kinematics(const NavGeometry *g, float vx, float vy, float wz, float rpm[4]);
#endif
