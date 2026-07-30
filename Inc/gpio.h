/**
 ******************************************************************************
 * @file    gpio.h
 * @brief   Digital I/O: joystick push-buttons (inputs) and status LEDs.
 *
 * PURPOSE        : read the two KY-023 push-buttons (ARM / E-STOP) and drive
 *                  the three status LEDs (heartbeat / armed / fault).
 * EXECUTION FREQ : buttons sampled at 100 Hz (from the ADC task), LEDs updated
 *                  by the scheduler / on state change.
 * INTERRUPTS     : none (polled + software debounce -> deterministic).
 *
 * PIN MAP (Ground Station, matches the wiring table exactly)
 * ----------------------------------------------------------
 *   PB4  D5  : Left SW  -> ARM    (input, internal pull-up, active-low)
 *   PB5  D4  : Right SW -> E-STOP (input, internal pull-up, active-low)
 *   PA5  D13 : Heartbeat LED (LD2 onboard)   output push-pull
 *   PA6  D12 : Armed LED     (external +330R) output push-pull
 *   PA7  D11 : Fault LED     (external +330R) output push-pull
 ******************************************************************************
 */
#ifndef GPIO_H
#define GPIO_H

#include <stdint.h>

typedef enum {
    LED_HEARTBEAT = 0,   /* PA5 */
    LED_ARMED     = 1,   /* PA6 */
    LED_FAULT     = 2    /* PA7 */
} led_t;

/** @brief Configure button inputs (pull-up) and LED outputs. */
void gpio_init(void);

/** @brief Debounced state of the Left/ARM button. 1 = pressed. */
uint8_t gpio_button_arm(void);

/** @brief Debounced state of the Right/E-STOP button. 1 = pressed. */
uint8_t gpio_button_estop(void);

/** @brief Sample + debounce both buttons. Call at a fixed rate (100 Hz). */
void gpio_buttons_update(void);

void gpio_led_set(led_t led, uint8_t on);
void gpio_led_toggle(led_t led);

#endif /* GPIO_H */
