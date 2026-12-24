#include "bsp_board.h"
#include "chassis_config.h"
#include "main.h"
#if NAV_SOFTWARE_ONLY_ARM && !NAV_ARM_INPUT_CONFIGURED
volatile uint8_t nav_sw_arm = 0U;
#endif
void BSP_BoardInit(void)
{
    /* Define verified ports/pins in chassis_config.h before enabling either input. */
#if NAV_ARM_INPUT_CONFIGURED || NAV_ESTOP_INPUT_CONFIGURED
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE(); __HAL_RCC_GPIOF_CLK_ENABLE(); __HAL_RCC_GPIOG_CLK_ENABLE();
    io.Mode = GPIO_MODE_INPUT; io.Pull = GPIO_PULLDOWN;
#if NAV_ARM_INPUT_CONFIGURED
    io.Pin = NAV_ARM_PIN; HAL_GPIO_Init(NAV_ARM_PORT, &io);
#endif
#if NAV_ESTOP_INPUT_CONFIGURED
    io.Pin = NAV_ESTOP_PIN; HAL_GPIO_Init(NAV_ESTOP_PORT, &io);
#endif
#endif
}
int BSP_ArmRequested(void)
{
#if NAV_ARM_INPUT_CONFIGURED
    return HAL_GPIO_ReadPin(NAV_ARM_PORT, NAV_ARM_PIN) == GPIO_PIN_SET;
#elif NAV_SOFTWARE_ONLY_ARM
    return nav_sw_arm != 0U;
#else
    return 0;
#endif
}
int BSP_ProtectionActive(void)
{
#if NAV_COMMISSIONED && NAV_ARM_INPUT_CONFIGURED && NAV_ESTOP_INPUT_CONFIGURED
    /* Fail-closed: high means a verified, normally-closed safety loop is healthy. */
    return HAL_GPIO_ReadPin(NAV_ESTOP_PORT, NAV_ESTOP_PIN) != GPIO_PIN_SET;
#elif NAV_COMMISSIONED && NAV_SOFTWARE_ONLY_ARM && !NAV_ARM_INPUT_CONFIGURED && !NAV_ESTOP_INPUT_CONFIGURED
    /* Software-only bench mode: hardware E-stop GPIO explicitly omitted. */
    return 0;
#else
    return 1;
#endif
}
