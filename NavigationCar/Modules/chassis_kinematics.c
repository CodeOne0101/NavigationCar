#include "chassis_kinematics.h"
#include <math.h>
int Nav_KinematicsValid(const NavGeometry *g)
{
    unsigned i;
    if ((g->model != 1U && g->model != 2U) || !isfinite(g->radius) || g->radius <= 0.0f ||
        !isfinite(g->half_length) || g->half_length <= 0.0f ||
        !isfinite(g->half_width) || g->half_width <= 0.0f ||
        !isfinite(g->ratio) || g->ratio <= 0.0f ||
        !isfinite(g->max_rpm) || g->max_rpm <= 0.0f) return 0;
    for (i = 0; i < 4; ++i)
        if (g->sign[i] != 1.0f && g->sign[i] != -1.0f) return 0;
    return 1;
}
int Nav_Kinematics(const NavGeometry *g, float vx, float vy, float wz, float rpm[4])
{
    float k, rotation, peak = 0.0f, forward = vx, lateral = vy;
    unsigned i;
    for (i = 0; i < 4; ++i) rpm[i] = 0.0f;
    if (!Nav_KinematicsValid(g) || !isfinite(vx) || !isfinite(vy) || !isfinite(wz)) return 0;
    k = 60.0f * g->ratio / (6.28318530718f * g->radius);
    rotation = (g->half_length + g->half_width) * wz;
    if (g->model == 2U) {
        /* Radial axles and tangential omni rolling, FL/FR/RR/RL. */
        float distance = hypotf(g->half_length, g->half_width);
        if (!isfinite(distance) || distance <= 0.0f) return 0;
        forward = vx * (g->half_width / distance);
        lateral = vy * (g->half_length / distance);
        rotation = distance * wz;
    }
    /* Wheel-positive means its rolling direction with a forward component. */
    rpm[0] = forward - lateral - rotation; rpm[1] = forward + lateral + rotation;
    rpm[2] = forward - lateral + rotation; rpm[3] = forward + lateral - rotation;
    for (i = 0; i < 4; ++i) {
        rpm[i] *= k * g->sign[i];
        if (!isfinite(rpm[i])) {
            unsigned j;
            for (j = 0; j < 4; ++j) rpm[j] = 0.0f;
            return 0;
        }
        if (fabsf(rpm[i]) > peak) peak = fabsf(rpm[i]);
    }
    if (peak > g->max_rpm)
        for (i = 0; i < 4; ++i) rpm[i] *= g->max_rpm / peak;
    return 1;
}
