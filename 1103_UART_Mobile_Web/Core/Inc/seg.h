/**
  ******************************************************************************
  * @file    seg.h
  * @brief   6-digit 7-segment display driver (TIM7 scan).
  *
  *          Hardware mapping taken from the teacher's chapter-11 project
  *          "1101 USARTLCD": the digit latch sits on FSMC Bank1 sector3
  *          (NE3 / PG10) at 0x68000000. One 16-bit write carries the digit
  *          select in the high byte and the segment code in the low byte:
  *
  *              *SEG_ADDR = (smgwei[i] << 8) | smgduan[value]
  *
  *          The display shows HH.MM.SS; index 1 and 3 also light the decimal
  *          point, reproducing the "10.10.04" pattern in the lab photo.
  *
  *          TIM7 fires at 1 kHz; one digit is refreshed per interrupt, so the
  *          whole display is refreshed every 6 ms (~167 Hz, no flicker).
  ******************************************************************************
  */
#ifndef __SEG_H
#define __SEG_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* FSMC Bank1 sector3 (NE3) base - must match LCD_FSMC_Init() in lcd.c.
   Also declared in lcd.h; guarded so both headers can be included.            */
#ifndef SEG_FSMC_BASE
#define SEG_FSMC_BASE   0x68000000u
#endif
#ifndef SEG_ADDR
#define SEG_ADDR        (*(volatile uint16_t *)(SEG_FSMC_BASE))
#endif

void SEG_Init(void);
void SEG_SetTime(uint8_t hour, uint8_t min, uint8_t sec);
void SEG_Scan(void);          /* called from TIM7 period-elapsed callback */

#ifdef __cplusplus
}
#endif

#endif /* __SEG_H */
