/**
 ******************************************************************************
 * @file    gpio.c
 * @brief   Buttons and status LEDs.
 *
 * REGISTER CONFIGURATION OVERVIEW
 * -------------------------------
 * RCC_AHB1ENR : enable GPIOA and GPIOB clocks (a peripheral with no clock
 *               ignores all register writes).
 * GPIOx_MODER : 2 bits per pin. 00 = input, 01 = general-purpose output.
 *               PB4/PB5 -> input, PA5/PA6/PA7 -> output.
 * GPIOx_PUPDR : 2 bits per pin. 01 = pull-up. Enabled on PB4/PB5 so the
 *               open button reads 1 and a press (which shorts SW to GND) reads
 *               0. KY-023 switches are active-low.
 * GPIOx_OTYPER: 0 = push-pull. LEDs are push-pull so they can source current.
 * GPIOx_BSRR  : atomic set (low 16 bits) / reset (high 16 bits). Used to drive
 *               LEDs without a read-modify-write race.
 *
 * DEBOUNCE: a press must be seen for N consecutive samples before the state
 * flips. At 100 Hz and N=3 that is a 30 ms filter -> rejects contact bounce
 * while staying responsive.
 ******************************************************************************
 */
#include "gpio.h"
#include "stm32f446_regs.h"

#define BTN_ARM_PIN     4U   /* PB4 */
#define BTN_ESTOP_PIN   5U   /* PB5 */

#define LED_HB_PIN      5U   /* PA5 */
#define LED_ARMED_PIN   6U   /* PA6 */
#define LED_FAULT_PIN   7U   /* PA7 */

#define DEBOUNCE_COUNT  3U

static uint8_t s_arm_stable   = 0, s_arm_cnt   = 0;
static uint8_t s_estop_stable = 0, s_estop_cnt = 0;

void gpio_init(void)
{
    /* Enable clocks for port A (LEDs) and port B (buttons). */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;

    /* --- Buttons on PB4, PB5: input + pull-up --------------------------- */
    GPIOB->MODER &= ~((3UL << (BTN_ARM_PIN * 2)) |
                      (3UL << (BTN_ESTOP_PIN * 2)));           /* 00 = input */
    GPIOB->PUPDR &= ~((3UL << (BTN_ARM_PIN * 2)) |
                      (3UL << (BTN_ESTOP_PIN * 2)));
    GPIOB->PUPDR |=  ((1UL << (BTN_ARM_PIN * 2)) |
                      (1UL << (BTN_ESTOP_PIN * 2)));           /* 01 = pull-up */

    /* --- LEDs on PA5, PA6, PA7: output push-pull ------------------------ */
    GPIOA->MODER &= ~((3UL << (LED_HB_PIN * 2)) |
                      (3UL << (LED_ARMED_PIN * 2)) |
                      (3UL << (LED_FAULT_PIN * 2)));
    GPIOA->MODER |=  ((1UL << (LED_HB_PIN * 2)) |
                      (1UL << (LED_ARMED_PIN * 2)) |
                      (1UL << (LED_FAULT_PIN * 2)));           /* 01 = output */
    GPIOA->OTYPER &= ~((1UL << LED_HB_PIN) |
                       (1UL << LED_ARMED_PIN) |
                       (1UL << LED_FAULT_PIN));                /* push-pull */

    /* Start with all LEDs off (reset via upper half of BSRR). */
    GPIOA->BSRR = (1UL << (LED_HB_PIN + 16)) |
                  (1UL << (LED_ARMED_PIN + 16)) |
                  (1UL << (LED_FAULT_PIN + 16));
}

void gpio_buttons_update(void)
{
    /* Active-low: pressed pin reads 0, so invert with '== 0'. */
    uint8_t arm_raw   = (GPIOB->IDR & (1UL << BTN_ARM_PIN))   ? 0U : 1U;
    uint8_t estop_raw = (GPIOB->IDR & (1UL << BTN_ESTOP_PIN)) ? 0U : 1U;

    if (arm_raw != s_arm_stable) {
        if (++s_arm_cnt >= DEBOUNCE_COUNT) { s_arm_stable = arm_raw; s_arm_cnt = 0; }
    } else {
        s_arm_cnt = 0;
    }

    if (estop_raw != s_estop_stable) {
        if (++s_estop_cnt >= DEBOUNCE_COUNT) { s_estop_stable = estop_raw; s_estop_cnt = 0; }
    } else {
        s_estop_cnt = 0;
    }
}

uint8_t gpio_button_arm(void)   { return s_arm_stable; }
uint8_t gpio_button_estop(void) { return s_estop_stable; }

static uint32_t led_pin(led_t led)
{
    switch (led) {
        case LED_HEARTBEAT: return LED_HB_PIN;
        case LED_ARMED:     return LED_ARMED_PIN;
        default:            return LED_FAULT_PIN;
    }
}

void gpio_led_set(led_t led, uint8_t on)
{
    uint32_t pin = led_pin(led);
    /* BSRR: bit n sets the pin, bit n+16 resets it (atomic, no RMW). */
    GPIOA->BSRR = on ? (1UL << pin) : (1UL << (pin + 16));
}

void gpio_led_toggle(led_t led)
{
    uint32_t pin = led_pin(led);
    GPIOA->ODR ^= (1UL << pin);
}
