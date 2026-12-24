#include "app_chassis.h"
#include "app_safety.h"
#include "app_status.h"
#include "bsp_board.h"
#include "bsp_can.h"
#include "bsp_usb.h"
#include "control_session.h"
#include "chassis_config.h"
#include "main.h"
static NavMotor motors[4];
static NavSession session;
static NavParser parser;
static const NavGeometry geometry = {
    NAV_WHEEL_RADIUS_M, NAV_HALF_LENGTH_M, NAV_HALF_WIDTH_M, NAV_GEAR_RATIO,
    NAV_MAX_RPM, NAV_MOTOR_SIGNS, NAV_KINEMATICS_MODEL
};
static uint32_t control_ms, status_ms, usb_epoch;
static uint8_t had_output;
#if NAV_COMMISSIONED && NAV_SOFTWARE_ONLY_ARM && !NAV_ARM_INPUT_CONFIGURED && !NAV_ESTOP_INPUT_CONFIGURED
extern volatile uint8_t nav_sw_arm;
static uint32_t sw_disarm_ms;
static void sw_arm_update(uint32_t now, int connected, int healthy)
{
    if (!connected || !healthy) {
        nav_sw_arm = 0U;
        sw_disarm_ms = now;
    } else if (!session.grant) {
        if (session.timed_out) {
            if ((uint32_t)(now - session.last_valid_ms) >= NAV_COMMAND_TIMEOUT_MS * 2U) {
                nav_sw_arm = 0U;
                sw_disarm_ms = now;
            }
        } else if (nav_sw_arm) {
            nav_sw_arm = 0U;
            sw_disarm_ms = now;
        } else if (session.connected && !session.previous_arm &&
                   (uint32_t)(now - sw_disarm_ms) >= NAV_COMMAND_TIMEOUT_MS) {
            nav_sw_arm = 1U;
        }
    }
}
#endif
static float axis_scale(float vx, float vy, float wz)
{
    float scale = 1.0f;
    float ax = vx < 0 ? -vx : vx, ay = vy < 0 ? -vy : vy, az = wz < 0 ? -wz : wz;
    if (ax > NAV_MAX_VX) scale = NAV_MAX_VX / ax;
    if (ay * scale > NAV_MAX_VY) scale = NAV_MAX_VY / ay;
    if (az * scale > NAV_MAX_WZ) scale = NAV_MAX_WZ / az;
    return scale;
}
static void reset_transport(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    Nav_Revoke(&session);
    session.connected = 0;
    session.previous_arm = (uint8_t)BSP_ArmRequested();
    BSP_USBFlush(); Nav_ParserReset(&parser); usb_epoch = BSP_USBEpoch();
    __set_PRIMASK(saved);
}
void App_ChassisInit(void)
{
    BSP_BoardInit(); Nav_SessionInit(&session); Nav_ParserReset(&parser);
    if (!BSP_CANStart()) Error_Handler();
    control_ms = status_ms = HAL_GetTick(); usb_epoch = BSP_USBEpoch();
#if NAV_COMMISSIONED && NAV_SOFTWARE_ONLY_ARM && !NAV_ARM_INPUT_CONFIGURED && !NAV_ESTOP_INPUT_CONFIGURED
    nav_sw_arm = 0U; sw_disarm_ms = control_ms;
#endif
}
void App_ChassisPoll(void)
{
    uint32_t now = HAL_GetTick(), arrived;
    uint8_t mask, byte;
    uint16_t fault, grant;
    int arm;
    unsigned budget = 256, i;
    NavCommand command;
    BSP_CANPoll(motors, now);
    if (usb_epoch != BSP_USBEpoch()) reset_transport();
    fault = App_Safety(motors, &geometry, now, &mask);
#if NAV_COMMISSIONED && NAV_SOFTWARE_ONLY_ARM && !NAV_ARM_INPUT_CONFIGURED && !NAV_ESTOP_INPUT_CONFIGURED
    sw_arm_update(now, BSP_USBConnected(), fault == 0);
#endif
    arm = BSP_ArmRequested();
    grant = session.grant;
    Nav_SessionTick(&session, now, BSP_USBConnected(), arm, fault == 0);
    if (grant != session.grant) { BSP_USBFlush(); Nav_ParserReset(&parser); }
    while (budget-- && BSP_USBRead(&byte, &arrived)) {
        if (usb_epoch != BSP_USBEpoch()) { reset_transport(); break; }
        if (Nav_ParseByte(&parser, byte, &command)) {
            now = HAL_GetTick();
            Nav_SessionTick(&session, now, BSP_USBConnected(), BSP_ArmRequested(), fault == 0);
            if ((uint32_t)(now - arrived) < NAV_COMMAND_TIMEOUT_MS)
                Nav_AcceptCommand(&session, &command, arrived);
        }
    }
    now = HAL_GetTick();
    if ((uint32_t)(now - control_ms) >= NAV_CONTROL_MS || (had_output && !session.enabled)) {
        int16_t current[4] = {0}; float rpm[4] = {0};
        uint32_t saved;
        float dt = (float)(now - control_ms) * 0.001f;
        control_ms = now;
        fault = App_Safety(motors, &geometry, now, &mask);
        Nav_SessionTick(&session, now, BSP_USBConnected(), BSP_ArmRequested(), fault == 0);
        if (session.enabled) {
            float vx = session.target.vx * 0.001f, vy = session.target.vy * 0.001f;
            float wz = session.target.wz * 0.001f, scale = axis_scale(vx, vy, wz);
            if (!Nav_Kinematics(&geometry, vx * scale, vy * scale, wz * scale, rpm)) Nav_Revoke(&session);
        }
        for (i = 0; i < 4; ++i) {
            if (session.enabled) current[i] = (int16_t)Nav_PIDStep(&motors[i].pid, rpm[i], motors[i].rpm, dt);
            else Nav_PIDReset(&motors[i].pid);
        }
        saved = __get_PRIMASK(); __disable_irq();
        /* A USB reset arriving during PID computation must not leave one extra live command. */
        if (usb_epoch != BSP_USBEpoch() || !BSP_USBConnected() || BSP_ProtectionActive() || !BSP_ArmRequested()) {
            Nav_Revoke(&session);
            for (i = 0; i < 4; ++i) { current[i] = 0; Nav_PIDReset(&motors[i].pid); }
        }
        if (!session.enabled) BSP_CANStopPending();
        if (!BSP_CANSend(current)) {
            int16_t zero[4] = {0};
            Nav_Revoke(&session); BSP_CANStopPending(); BSP_CANSend(zero);
        }
        had_output = session.enabled;
        __set_PRIMASK(saved);
    }
    if ((uint32_t)(now - status_ms) >= NAV_STATUS_MS) {
        status_ms = now;
        fault = App_Safety(motors, &geometry, now, &mask);
        App_SendStatus(&session, BSP_ArmRequested(), mask, fault);
    }
}
