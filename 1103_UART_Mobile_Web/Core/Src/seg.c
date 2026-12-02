/**
  ******************************************************************************
  * @file    seg.c
  * @brief   6-digit 7-segment display, TIM7 1 kHz multiplexed scan.
  *          Ported from the teacher's "1101 USARTLCD" project, with the
  *          main loop / ISR split made explicit (no busy-wait loops).
  ******************************************************************************
  */
#include "seg.h"

/* common-anode segment codes, D7 = decimal point (active low) */
static const uint8_t s_seg_code[10] =
    {0xC0u, 0xF9u, 0xA4u, 0xB0u, 0x99u, 0x92u, 0x82u, 0xF8u, 0x80u, 0x90u};

/* digit select, active low, one hot among 6 digits */
static const uint8_t s_seg_sel[6] =
    {0xFEu, 0xFDu, 0xFBu, 0xF7u, 0xEFu, 0xDFu};

/* show buffer: HH MM SS, written by main loop, read by TIM7 ISR */
static volatile uint8_t s_show[6];
static volatile uint8_t s_index;

void SEG_Init(void)
{
    uint8_t i;
    for (i = 0u; i < 6u; i++) s_show[i] = 0u;
    s_index = 0u;
    SEG_ADDR = 0xFFFFu;              /* all digits off */
}

void SEG_SetTime(uint8_t hour, uint8_t min, uint8_t sec)
{
    s_show[0] = (uint8_t)(hour / 10u);
    s_show[1] = (uint8_t)(hour % 10u);
    s_show[2] = (uint8_t)(min  / 10u);
    s_show[3] = (uint8_t)(min  % 10u);
    s_show[4] = (uint8_t)(sec  / 10u);
    s_show[5] = (uint8_t)(sec  % 10u);
}

/* One digit per TIM7 tick. Digits 1 and 3 carry a decimal point:
   HH.MM.SS -> "10.10.04" as in the reference photo. */
void SEG_Scan(void)
{
    uint8_t i   = s_index;
    uint8_t val = s_show[i];
    uint8_t seg = s_seg_code[val > 9u ? 0u : val];

    if (i == 1u || i == 3u) seg = (uint8_t)(seg & 0x7Fu);   /* light DP */

    SEG_ADDR = (uint16_t)(((uint16_t)s_seg_sel[i] << 8) | seg);

    i++;
    if (i >= 6u) i = 0u;
    s_index = i;
}
