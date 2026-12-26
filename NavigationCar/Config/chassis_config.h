#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* 当前为架空联调配置。只读检查时设 NAV_COMMISSIONED=0，禁止授权。 */
#define NAV_COMMISSIONED 1
#define NAV_ARM_INPUT_CONFIGURED 0
#define NAV_ESTOP_INPUT_CONFIGURED 0
/* Software-only bench mode: no physical arm/E-stop GPIO inputs. */
#define NAV_SOFTWARE_ONLY_ARM 1
#define NAV_SW_ARM_ACTIVE (NAV_COMMISSIONED && NAV_SOFTWARE_ONLY_ARM && \
                           !NAV_ARM_INPUT_CONFIGURED && !NAV_ESTOP_INPUT_CONFIGURED)
#define NAV_CONTROL_MS 2U
#define NAV_STATUS_MS 50U
#define NAV_COMMAND_TIMEOUT_MS 200U
#define NAV_FEEDBACK_TIMEOUT_MS 100U
#define NAV_MOTOR_MAX_TEMP 80U
#define NAV_MAX_RPM 2000.0f
#define NAV_MAX_VX 0.80f
#define NAV_MAX_VY 0.80f
#define NAV_MAX_WZ 1.50f
/* Confirmed: diameter 150 mm; opposite-wheel center spacing 400 mm. */
#define NAV_WHEEL_RADIUS_M 0.075f
#define NAV_OPPOSITE_WHEEL_SPACING_M 0.40f
/* Omni wheels confirmed; radial-axle/tangential layout inferred from the photo. */
#define NAV_WHEEL_TYPE_OMNI 1
/* PROVISIONAL: centered square at 45 degrees, 400 mm wheel-center diagonal.
 * Verify both projections and the measurement baseline before commissioning. */
#define NAV_HALF_LENGTH_M (NAV_OPPOSITE_WHEEL_SPACING_M * 0.35355339059f)
#define NAV_HALF_WIDTH_M (NAV_OPPOSITE_WHEEL_SPACING_M * 0.35355339059f)
#define NAV_GEAR_RATIO 19.0f
/* 0 = unknown, 1 = mecanum X, 2 = radial-axle tangential omni. */
#define NAV_KINEMATICS_MODEL 2
/* ID order: front-left, front-right, rear-right, rear-left. Verify individually. */
#define NAV_MOTOR_SIGNS {1.0f, -1.0f, -1.0f, 1.0f}
/* Kp, Ki, Kd with dt in seconds. Initial values are from Motor-control-1. */
#define NAV_MOTOR_SPEED_GAINS { \
    {2.5f, 25.0f, 0.020f}, /* ID 1: front-left */ \
    {2.5f, 25.0f, 0.020f}, /* ID 2: front-right */ \
    {2.5f, 25.0f, 0.020f}, /* ID 3: rear-right */ \
    {2.5f, 25.0f, 0.020f}  /* ID 4: rear-left */ \
}
/* First-order low-pass filter time constant for the speed PID derivative term. */
#define NAV_SPEED_D_TAU_S 0.010f
/* Keep the commissioning current cap; the reference cap was 16000. */
#define NAV_MAX_CURRENT 3000.0f
#define NAV_MAX_INTEGRAL (0.5f * 5000.0f)
/* USB FS: PA11 D-, PA12 D+, no VBUS sensing. Confirm against the actual board. */
#endif
