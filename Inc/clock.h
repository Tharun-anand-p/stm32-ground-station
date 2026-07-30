/**
 ******************************************************************************
 * @file    clock.h
 * @brief   System clock configuration (HSI 16 MHz -> PLL -> 84 MHz).
 *
 * PURPOSE          : bring the CPU and buses to a known, documented frequency
 *                    so every downstream timing (SysTick, USART baud, ADC clk)
 *                    is deterministic.
 * EXECUTION FREQ   : once, at boot (before the super-loop).
 * INTERRUPTS       : none.
 * TIMING           : PLL lock typically < 200 us.
 *
 * Resulting clock tree:
 *   SYSCLK = HCLK = 84 MHz   (CPU, SysTick)
 *   APB1 (PCLK1)   = 42 MHz  (USART2, PWR)      APB1 timers x2 = 84 MHz
 *   APB2 (PCLK2)   = 42 MHz  (USART1, ADC1)     APB2 timers x2 = 84 MHz
 *   ADCCLK         = 21 MHz  (PCLK2 / 2, <= 36 MHz limit)
 ******************************************************************************
 */
#ifndef CLOCK_H
#define CLOCK_H

#include <stdint.h>

#define SYSCLK_HZ   84000000UL
#define HCLK_HZ     84000000UL
#define PCLK1_HZ    42000000UL
#define PCLK2_HZ    42000000UL

/**
 * @brief Configure flash latency, voltage scaling and the PLL, then switch
 *        SYSCLK to the PLL. Call once, first thing in main().
 */
void clock_init(void);

#endif /* CLOCK_H */
