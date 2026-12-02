/**
  ******************************************************************************
  * @file    tim.h
  * @brief   Header for TIM10 PWM configuration.
  *          TIM10_CH1 -> PF6, used for LED breathing (breath lamp).
  ******************************************************************************
  */
#ifndef __TIM_H
#define __TIM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern TIM_HandleTypeDef htim10;

void MX_TIM10_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H */
