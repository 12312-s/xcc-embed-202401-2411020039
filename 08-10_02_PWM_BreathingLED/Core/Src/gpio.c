/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   GPIO initialization.
  *
  *          NOTE: PF6 (TIM10_CH1) alternate-function config is done in
  *                HAL_TIM_MspPostInit() inside stm32f4xx_hal_msp.c.
  *                PE0 (key) is configured in APP_LED_InitKey() in main.c.
  *                This function only enables the related GPIO port clocks.
  ******************************************************************************
  */

#include "gpio.h"

void MX_GPIO_Init(void)
{
  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();   /* PF6 -> TIM10_CH1 (LED PWM) */
  __HAL_RCC_GPIOE_CLK_ENABLE();   /* PE0 -> key input (re-enabled in main.c) */
}
