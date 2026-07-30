/**
 ******************************************************************************
 * @file    systick.h
 * @brief   1 kHz millisecond timebase built on the Cortex-M4 SysTick timer.
 *
 * PURPOSE        : provide a single monotonic millisecond counter that the
 *                  cooperative scheduler in main() uses to run tasks at
 *                  100 Hz / 50 Hz / 10 Hz / 2 Hz.
 * EXECUTION FREQ : ISR fires 1000x per second.
 * INTERRUPTS     : SysTick_Handler (increments the tick).
 * TIMING         : reload = HCLK/1000 - 1 = 83999 -> exactly 1.000 ms.
 ******************************************************************************
 */
#ifndef SYSTICK_H
#define SYSTICK_H

#include <stdint.h>

/** @brief Start SysTick as a 1 kHz interrupt source. */
void systick_init(void);

/** @brief Milliseconds elapsed since systick_init(). Wraps after ~49 days. */
uint32_t millis(void);

/** @brief Busy-wait delay in milliseconds (used only during init/calibration).*/
void delay_ms(uint32_t ms);

#endif /* SYSTICK_H */
