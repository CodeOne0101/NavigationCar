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
static const NavPIDGains motor_speed_gains[4] = NAV_MOTOR_SPEED_GAINS;
static NavSession session;
static NavParser parser;
static const NavGeometry geometry = {
    NAV_WHEEL_RADIUS_M, NAV_HALF_LENGTH_M, NAV_HALF_WIDTH_M, NAV_GEAR_RATIO,
    NAV_MAX_RPM, NAV_MOTOR_SIGNS, NAV_KINEMATICS_MODEL
};
static uint32_t control_ms, status_ms, usb_epoch;
static uint8_t had_output;
#if NAV_SW_ARM_ACTIVE
extern volatile uint8_t nav_sw_arm;
static uint8_t sw_waiting;
static uint32_t sw_ready_ms;
static void sw_arm_reset(void)
{
    nav_sw_arm = 0U;
    sw_waiting = 0U;
}
static void sw_arm_update(uint32_t now, int connected, int healthy)
{
    if (!connected || !healthy) {
        sw_arm_reset();
        return;
    }
    if (session.grant) return;
    /* 超时已撤权，保留一段故障上报时间，再拉低使能。 */
    if (session.timed_out &&
        (uint32_t)(now - session.last_valid_ms) < NAV_COMMAND_TIMEOUT_MS * 2U) return;
    /* 从本次 USB 会话首次就绪开始计时，断连或故障期间不累计。 */
    if (!sw_waiting) {
        nav_sw_arm = 0U;
        sw_ready_ms = now;
        sw_waiting = 1U;
    } else if (session.connected && !session.previous_arm &&
               (uint32_t)(now - sw_ready_ms) >= NAV_COMMAND_TIMEOUT_MS) {
        nav_sw_arm = 1U;
        sw_waiting = 0U;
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
#if NAV_SW_ARM_ACTIVE
    sw_arm_reset();
#endif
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
#if NAV_SW_ARM_ACTIVE
    sw_arm_reset();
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
#if NAV_SW_ARM_ACTIVE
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
            if (session.enabled) current[i] = (int16_t)Nav_PIDStep(&motors[i].pid, &motor_speed_gains[i], rpm[i], motors[i].rpm, dt);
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
