/**
  ******************************************************************************
  * @file    main.h
  * @brief   1103_UART_Mobile_Web - combined lab: 7-byte time sync + DHT11 + LCD
  *          + USART1 text uplink to a PC HTTP gateway with a phone web page.
  *          Target: STM32F407ZET6, HSE 8MHz -> SYSCLK 168MHz, HAL.
  ******************************************************************************
  */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* ---------------- UART receive queue (interrupt -> main loop) ---------------- */
#define UART_RX_QUEUE_SIZE   128u
#define UART_RX_QUEUE_MASK   (UART_RX_QUEUE_SIZE - 1u)   /* usable bytes = 127 */

/* ---------------- UART transmit queue (main loop -> TX-complete IRQ) -------- */
#define UART_TX_QUEUE_SIZE   512u
#define UART_TX_QUEUE_MASK   (UART_TX_QUEUE_SIZE - 1u)
#define UART_TX_CHUNK_SIZE   64u

/* ---------------- seven-byte time packet ------------------------------------ */
#define TIME_PACKET_LEN      7u

/* ---------------- lost-boundary recovery (text build only) ------------------ */
#define UART_RX_GROUP_TIMEOUT_MS  3000u

/* ---------------- protocol build switch ------------------------------------- */
/*
 * The two course labs require DIFFERENT byte-answer formats:
 *   - base lab (T8) : exactly 1 raw cumulative-count byte per received byte,
 *                     40 groups x 7 bytes = 280 answer bytes, wraps 255 -> 0;
 *   - web lab       : text lines "ACK,<n>", "TIME,OK/INVALID", "ENV", "ERR",
 *                     because the PC gateway must separate messages from data.
 *
 * Both builds share the same cumulative uint8_t counter; only its wire format
 * changes. Keep BOTH HEX files in the submission and explain the difference.
 *
 *   0 = text protocol   (default, use with host/server.py and the phone page)
 *   1 = legacy binary   (use for the base lab's strict 280-byte ACK check)
 *
 * Override in Keil: Options for Target -> C/C++ -> Define:
 *   USE_HAL_DRIVER,STM32F407xx,UART_LEGACY_BINARY_ACK=1
 */
#ifndef UART_LEGACY_BINARY_ACK
#define UART_LEGACY_BINARY_ACK 0
#endif

/* ---------------- UART application interface -------------------------------- */
void App_RxIRQ(uint8_t byte);   /* called from USART1 RX callback (IRQ context)  */
void App_Task(void);            /* main loop: parse + ACK + DHT11 + LCD + SEG   */

/* ---------------- Debug ------------------------------------------------------ */
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
