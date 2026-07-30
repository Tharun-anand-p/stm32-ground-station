/**
 ******************************************************************************
 * @file    uart.h
 * @brief   Two UARTs: USART1 = binary link to the AUV, USART2 = debug/VCP.
 *
 * PURPOSE        : USART1 sends the 16-byte control packet to the AUV at 50 Hz
 *                  and (optionally) receives return telemetry via interrupt.
 *                  USART2 prints human-readable joystick values to the ST-LINK
 *                  Virtual COM Port so you can watch them on a serial monitor.
 * EXECUTION FREQ : USART1 TX 50 Hz, USART2 debug 10 Hz.
 * INTERRUPTS     : USART1 RXNE -> ring buffer (reserved for AUV -> GS link).
 * TIMING         : 115200 baud, 8N1. BRR = round(PCLK/baud).
 *
 * PIN MAP
 * -------
 *   USART3: PC10 (TX) / PC11 (RX), AF7  -> AUV link (moved off USART1/PA9-PA10
 *           because the D2 pin path was unreliable; PD8/PD9 don't exist on the
 *           LQFP64 F446RE, so PC10/PC11 are used). Functions keep the uart1_*
 *           prefix as the primary inter-board link UART.
 *   USART2: PA2 (TX)  / PA3 (RX),  AF7  -> ST-LINK VCP (USB)
 ******************************************************************************
 */
#ifndef UART_H
#define UART_H

#include <stdint.h>

/* ---- USART1 : binary link to the AUV ---- */
void    uart1_init(void);
void    uart1_write(const uint8_t *data, uint16_t len);
uint8_t uart1_available(void);          /* bytes waiting in RX ring buffer */
uint8_t uart1_read(void);               /* pop one RX byte (0 if empty)    */

/* ---- USART2 : debug console over the ST-LINK VCP ---- */
void uart2_init(void);
void uart2_write_char(char c);
void uart2_print(const char *s);        /* NUL-terminated string           */
void uart2_print_int(int32_t value);    /* signed decimal, no newline      */

#endif /* UART_H */
