/**
  ******************************************************************************
  * @file    stm32f4xx_hal_msp.c
  * @brief   MSP Initialization and de-Initialization functions
  *          This file configures the peripherals clocks, GPIOs, DMA and NVIC
  *          used by the HAL drivers (MCU Support Package).
  *          STM32F407ZET6 PWM breathing lamp: TIM10_CH1 -> PF6.
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/**
  * @brief  TIM base MSP Init.
  * @note   使能 TIM10 时钟。
  * @param  timBaseHandle: TIM handle pointer
  */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* timBaseHandle)
{
  if(timBaseHandle->Instance == TIM10)
  {
    __HAL_RCC_TIM10_CLK_ENABLE();
  }
}

/**
  * @brief  TIM MSP Post Init.
  * @note   配置 PWM 输出引脚：PF6 -> TIM10_CH1（复用推挽，AF3）。
  *         该函数由 HAL_TIM_PWM_Init 内部调用。
  * @param  timHandle: TIM handle pointer
  */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if(timHandle->Instance == TIM10)
  {
    __HAL_RCC_GPIOF_CLK_ENABLE();

    /**TIM10 GPIO Configuration
      PF6 ------> TIM10_CH1
      */
    GPIO_InitStruct.Pin       = GPIO_PIN_6;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF3_TIM10;
    HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
  }
}

/**
  * @brief  TIM base MSP De-Init.
  * @param  timBaseHandle: TIM handle pointer
  */
void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* timBaseHandle)
{
  if(timBaseHandle->Instance == TIM10)
  {
    __HAL_RCC_TIM10_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOF, GPIO_PIN_6);
  }
}
