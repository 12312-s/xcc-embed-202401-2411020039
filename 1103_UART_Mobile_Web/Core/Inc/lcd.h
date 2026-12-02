/**
  ******************************************************************************
  * @file    lcd.h
  * @brief   Generic 16-bit FSMC parallel LCD driver (320x240 landscape) for the
  *          UMT experiment. Pin/FSMC mapping is centralized in macros below so
  *          it can be adapted to the actual board wiring.
  ******************************************************************************
  */
#ifndef __LCD_H
#define __LCD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* ---------------- color definitions (RGB565) -------------------------------- */
#define LCD_COLOR_WHITE     0xFFFFu
#define LCD_COLOR_BLACK     0x0000u
#define LCD_COLOR_BLUE      0x001Fu
#define LCD_COLOR_RED       0xF800u
#define LCD_COLOR_GREEN     0x07E0u
#define LCD_COLOR_YELLOW    0xFFE0u

/* ---------------- FSMC mapping ---------------------------------------------- */
/* Two mappings are supported.  The default (0) is the mapping already used by
   the working UartDhtLab / EnvTelemetryKeil projects on this PC.  Set
   LCD_USE_TEACHER_MAP to 1 to use the exact wiring of the teacher's chapter-11
   project "1101 USARTLCD" (Bank1 sector4 / NE4=PG12, A6=PF12 as RS).
   Pick whichever makes the panel light up on your board; do NOT change pins,
   crystal or library versions by trial and error.                              */
#ifndef LCD_USE_TEACHER_MAP
#define LCD_USE_TEACHER_MAP 0u
#endif

#if LCD_USE_TEACHER_MAP
/* teacher project: LCD_BASE = 0x6C000000 | 0x0000007E, A6 selects REG/RAM */
#define LCD_FSMC_BASE       0x6C000000u
#define LCD_REG_ADDR        (*(volatile uint16_t *)(LCD_FSMC_BASE | 0x0000007Eu))
#define LCD_DATA_ADDR       (*(volatile uint16_t *)(LCD_FSMC_BASE | 0x00000080u))
#else
/* NE1 -> 0x60000000; A16 used as RS in 8080 mode */
#define LCD_FSMC_BASE       0x60000000u
#define LCD_REG_ADDR        (*(volatile uint16_t *)(LCD_FSMC_BASE))
#define LCD_DATA_ADDR       (*(volatile uint16_t *)(LCD_FSMC_BASE + (1u << 17)))
#endif

/* 6-digit 7-segment latch: FSMC Bank1 sector3 (NE3 = PG10) @0x68000000.
   16-bit write = (digit_select << 8) | segment_code. See seg.c / seg.h.      */
#define SEG_FSMC_BASE       0x68000000u
#define SEG_ADDR            (*(volatile uint16_t *)(SEG_FSMC_BASE))

/* ---------------- API -------------------------------------------------------- */
void     LCD_Init(void);
void     LCD_Clear(uint16_t color);
void     LCD_Fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);
void     LCD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fc, uint16_t bc, uint8_t size);
void     LCD_ShowString(uint16_t x, uint16_t y, const char *str, uint16_t fc, uint16_t bc, uint8_t size);
uint16_t LCD_GetWidth(void);
uint16_t LCD_GetHeight(void);
void     LCD_DisplayOn(void);

#ifdef __cplusplus
}
#endif

#endif /* __LCD_H */
