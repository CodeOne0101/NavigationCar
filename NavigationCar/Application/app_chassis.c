#include "app_chassis.h"
#include "app_safety.h"
#include "app_status.h"
#include "bsp_board.h"
#include "bsp_can.h"
#include "bsp_usb.h"
#include "control_session.h"
#include "chassis_config.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#define CONTROL_TASK_PRIORITY  (tskIDLE_PRIORITY + 4U)
#define COMM_TASK_PRIORITY     (tskIDLE_PRIORITY + 3U)
#define CONTROL_TASK_STACK     384U
#define COMM_TASK_STACK        384U
#define COMM_WAIT_MS           5U

static NavMotor control_motors[4];
static NavMotor comm_motors[4];
static const NavPIDGains motor_speed_gains[4] = NAV_MOTOR_SPEED_GAINS;
static NavSession session;
static NavParser parser;
static const NavGeometry geometry = {
    NAV_WHEEL_RADIUS_M, NAV_HALF_LENGTH_M, NAV_HALF_WIDTH_M, NAV_GEAR_RATIO,
    NAV_MAX_RPM, NAV_MOTOR_SIGNS, NAV_KINEMATICS_MODEL
};

static uint32_t usb_epoch;
static uint16_t last_grant;
static TaskHandle_t control_task_handle;
static TaskHandle_t comm_task_handle;
static volatile uint8_t rtos_ready;
static volatile uint32_t control_hb;
static uint32_t last_control_hb;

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
    taskENTER_CRITICAL();
    Nav_Revoke(&session);
#if NAV_SW_ARM_ACTIVE
    sw_arm_reset();
#endif
    session.connected = 0;
    session.previous_arm = (uint8_t)BSP_ArmRequested();
    BSP_USBFlush();
    Nav_ParserReset(&parser);
    usb_epoch = BSP_USBEpoch();
    last_grant = session.grant;
    taskEXIT_CRITICAL();
}

static void notify_comm_from_isr(void)
{
    if (rtos_ready && comm_task_handle != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(comm_task_handle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void BSP_USBOnRxISR(void) { notify_comm_from_isr(); }
void BSP_USBOnEventISR(void) { notify_comm_from_isr(); }

static void control_task(void *arg)
{
    const TickType_t period = pdMS_TO_TICKS(NAV_CONTROL_MS);
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t prev_tick = last_wake;
    (void)arg;

    for (;;) {
        int16_t current[4] = {0};
        float rpm[4] = {0};
        uint8_t mask;
        uint16_t fault;
        uint32_t now;
        TickType_t tick_now;
        float dt;
        uint8_t enabled;
        float vx = 0.0f, vy = 0.0f, wz = 0.0f;
        unsigned i;

        vTaskDelayUntil(&last_wake, period);
        tick_now = xTaskGetTickCount();
        dt = (float)(tick_now - prev_tick) * (1.0f / (float)configTICK_RATE_HZ);
        prev_tick = tick_now;

        /* Snapshot feedback before sampling now so now >= feedback_ms always holds. */
        BSP_CANReadFeedback(control_motors);
        now = HAL_GetTick();
        fault = App_Safety(control_motors, &geometry, now, &mask);

        taskENTER_CRITICAL();
        Nav_SessionTick(&session, now, BSP_USBConnected(), BSP_ArmRequested(), fault == 0);
        enabled = session.enabled;
        if (enabled) {
            vx = session.target.vx * 0.001f;
            vy = session.target.vy * 0.001f;
            wz = session.target.wz * 0.001f;
        }
        taskEXIT_CRITICAL();

        if (enabled) {
            float scale = axis_scale(vx, vy, wz);
            if (!Nav_Kinematics(&geometry, vx * scale, vy * scale, wz * scale, rpm)) {
                taskENTER_CRITICAL();
                Nav_Revoke(&session);
                enabled = 0;
                taskEXIT_CRITICAL();
            }
        }
        for (i = 0; i < 4; ++i) {
            if (enabled) current[i] = (int16_t)Nav_PIDStep(&control_motors[i].pid, &motor_speed_gains[i], rpm[i], control_motors[i].rpm, dt);
            else Nav_PIDReset(&control_motors[i].pid);
        }

        taskENTER_CRITICAL();
        /* A USB reset or revoke arriving during PID computation must not emit one extra live command. */
        if (usb_epoch != BSP_USBEpoch() || !BSP_USBConnected() ||
            BSP_ProtectionActive() || !BSP_ArmRequested() || !session.enabled) {
            if (usb_epoch != BSP_USBEpoch() || !BSP_USBConnected() ||
                BSP_ProtectionActive() || !BSP_ArmRequested()) {
                Nav_Revoke(&session);
            }
            for (i = 0; i < 4; ++i) {
                current[i] = 0;
                Nav_PIDReset(&control_motors[i].pid);
            }
            enabled = 0;
        }
        if (!enabled) BSP_CANStopPending();
        if (!BSP_CANSend(current)) {
            int16_t zero[4] = {0};
            Nav_Revoke(&session);
            BSP_CANStopPending();
            BSP_CANSend(zero);
            enabled = 0;
        }
        taskEXIT_CRITICAL();

        ++control_hb;
    }
}

static void comm_task(void *arg)
{
    uint32_t status_ms = HAL_GetTick();
    (void)arg;
    rtos_ready = 1U;

    for (;;) {
        uint32_t now, arrived, epoch_snap;
        uint8_t mask, byte;
        uint16_t fault;
        int connected, arm;
        unsigned budget = 256;
        NavCommand command;
        NavSession session_snap;

        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(COMM_WAIT_MS));

        taskENTER_CRITICAL();
        epoch_snap = usb_epoch;
        taskEXIT_CRITICAL();
        if (epoch_snap != BSP_USBEpoch()) reset_transport();

        BSP_CANReadFeedback(comm_motors);
        now = HAL_GetTick();
        fault = App_Safety(comm_motors, &geometry, now, &mask);
        connected = BSP_USBConnected();

        taskENTER_CRITICAL();
#if NAV_SW_ARM_ACTIVE
        sw_arm_update(now, connected, fault == 0);
#endif
        arm = BSP_ArmRequested();
        Nav_SessionTick(&session, now, connected, arm, fault == 0);
        if (last_grant != session.grant) {
            last_grant = session.grant;
            BSP_USBFlush();
            Nav_ParserReset(&parser);
        }
        taskEXIT_CRITICAL();

        while (budget-- && BSP_USBRead(&byte, &arrived)) {
            taskENTER_CRITICAL();
            epoch_snap = usb_epoch;
            taskEXIT_CRITICAL();
            if (epoch_snap != BSP_USBEpoch()) {
                reset_transport();
                break;
            }
            if (Nav_ParseByte(&parser, byte, &command)) {
                BSP_CANReadFeedback(comm_motors);
                now = HAL_GetTick();
                fault = App_Safety(comm_motors, &geometry, now, &mask);
                taskENTER_CRITICAL();
                Nav_SessionTick(&session, now, BSP_USBConnected(), BSP_ArmRequested(), fault == 0);
                if ((uint32_t)(now - arrived) < NAV_COMMAND_TIMEOUT_MS)
                    Nav_AcceptCommand(&session, &command, arrived);
                if (last_grant != session.grant) {
                    last_grant = session.grant;
                    BSP_USBFlush();
                    Nav_ParserReset(&parser);
                }
                taskEXIT_CRITICAL();
            }
        }

        now = HAL_GetTick();
        if ((uint32_t)(now - status_ms) >= NAV_STATUS_MS) {
            status_ms = now;
            BSP_CANReadFeedback(comm_motors);
            now = HAL_GetTick();
            fault = App_Safety(comm_motors, &geometry, now, &mask);
            taskENTER_CRITICAL();
            session_snap = session;
            arm = BSP_ArmRequested();
            taskEXIT_CRITICAL();
            App_SendStatus(&session_snap, arm, mask, fault);
        }

        /* Feed IWDG only while both ControlTask and CommTask keep making progress. */
        if (control_hb != last_control_hb) {
            last_control_hb = control_hb;
            IWDG->KR = 0xaaaa;
        }
    }
}

void App_ChassisInit(void)
{
    BSP_BoardInit();
    Nav_SessionInit(&session);
    Nav_ParserReset(&parser);
    if (!BSP_CANStart()) Error_Handler();
    usb_epoch = BSP_USBEpoch();
    last_grant = 0U;
    rtos_ready = 0U;
    control_hb = 0U;
    last_control_hb = 0U;
#if NAV_SW_ARM_ACTIVE
    sw_arm_reset();
#endif
}

void App_ChassisStart(void)
{
    if (xTaskCreate(control_task, "control", CONTROL_TASK_STACK, NULL,
                    CONTROL_TASK_PRIORITY, &control_task_handle) != pdPASS ||
        xTaskCreate(comm_task, "comm", COMM_TASK_STACK, NULL,
                    COMM_TASK_PRIORITY, &comm_task_handle) != pdPASS) {
        Error_Handler();
    }
    vTaskStartScheduler();
    Error_Handler();
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    __disable_irq();
    BSP_CANStopPending();
    while (1) { }
}

void vApplicationMallocFailedHook(void)
{
    __disable_irq();
    BSP_CANStopPending();
    while (1) { }
}
