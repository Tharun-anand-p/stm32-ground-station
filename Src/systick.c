/**
 ******************************************************************************
 * @file    systick.c
 * @brief   Millisecond timebase.
 *
 * REGISTER CONFIGURATION OVERVIEW
 * -------------------------------
 * SysTick->LOAD : reload value. Counter counts DOWN from LOAD to 0, then
 *                 reloads and (if TICKINT) raises the SysTick exception.
 *                 84 MHz / 1000 Hz - 1 = 83999 -> 1 ms period.
 * SysTick->VAL  : write any value to clear the current count and the COUNTFLAG.
 * SysTick->CTRL : CLKSOURCE=1 (use HCLK, not HCLK/8), TICKINT=1 (enable IRQ),
 *                 ENABLE=1 (start counting).
 ******************************************************************************
 */
#include "systick.h"
#include "clock.h"
#include "stm32f446_regs.h"

/* 'volatile' because it is written in the ISR and read in the main loop. */
static volatile uint32_t s_millis = 0;

void systick_init(void)
{
    SysTick->LOAD = (HCLK_HZ / 1000UL) - 1UL;   /* 1 ms tick */
    SysTick->VAL  = 0;                           /* clear current value */
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE |
                    SysTick_CTRL_TICKINT   |
                    SysTick_CTRL_ENABLE;
}

uint32_t millis(void)
{
    return s_millis;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = s_millis;
    while ((s_millis - start) < ms) { /* wait */ }
}

/**
 * @brief SysTick interrupt handler (overrides the weak symbol in the startup
 *        file). Kept minimal: a single increment, no floating point, no calls.
 */
void SysTick_Handler(void)
{
    s_millis++;
}
