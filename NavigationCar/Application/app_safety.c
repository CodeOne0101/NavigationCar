#include "app_safety.h"
#include "bsp_board.h"
#include "bsp_can.h"
uint16_t App_Safety(const NavMotor m[4], const NavGeometry *g, uint32_t now, uint8_t *mask)
{
    uint16_t fault = 0; unsigned i;
    *mask = 0;
    for (i = 0; i < 4; ++i) if (Nav_MotorReady(&m[i], now)) *mask |= (uint8_t)(1U << i);
    if (BSP_ProtectionActive() || !Nav_KinematicsValid(g)) fault |= 1U;
    if (*mask != 0x0fU || !BSP_CANHealthy()) fault |= 2U;
    /* No power monitor fitted: never pretend feedback loss proves a power fault. */
    return fault;
}
