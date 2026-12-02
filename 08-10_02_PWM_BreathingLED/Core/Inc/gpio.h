/**
  ******************************************************************************
  * @file    gpio.h
  * @brief   Header for GPIO configuration.
  *          PF6 = TIM10_CH1 (LED PWM), PE0 = key input (handled in main.c)
  ******************************************************************************
  */
#ifndef __GPIO_H
#define __GPIO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void MX_GPIO_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __GPIO_H */
