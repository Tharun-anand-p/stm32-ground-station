/**
 ******************************************************************************
 * @file    adc.h
 * @brief   ADC1 driver: reads the four joystick axes as raw 12-bit values.
 *
 * PURPOSE        : convert the four analog joystick wipers to 0..4095 counts.
 * EXECUTION FREQ : sampled at 100 Hz by the joystick task.
 * INTERRUPTS     : none (polled single conversions, EOC flag).
 * TIMING         : sample time 480 cycles @ 21 MHz ADCCLK ~= 23 us/channel,
 *                  4 channels ~= 92 us -> well inside the 10 ms budget.
 *
 * CHANNEL MAP (matches wiring table)
 * ----------------------------------
 *   ADC_CH_LEFT_VRX  = IN0  (PA0)  -> Roll
 *   ADC_CH_LEFT_VRY  = IN1  (PA1)  -> Heave
 *   ADC_CH_RIGHT_VRX = IN4  (PA4)  -> Yaw
 *   ADC_CH_RIGHT_VRY = IN8  (PB0)  -> Surge
 ******************************************************************************
 */
#ifndef ADC_H
#define ADC_H

#include <stdint.h>

#define ADC_CH_LEFT_VRX     0U   /* PA0 / IN0 */
#define ADC_CH_LEFT_VRY     1U   /* PA1 / IN1 */
#define ADC_CH_RIGHT_VRX    4U   /* PA4 / IN4 */
#define ADC_CH_RIGHT_VRY    8U   /* PB0 / IN8 */

/** @brief Configure the analog pins and ADC1 for polled single conversions. */
void adc_init(void);

/**
 * @brief Perform one blocking 12-bit conversion on the given channel.
 * @param channel one of the ADC_CH_* constants.
 * @return raw result 0..4095.
 */
uint16_t adc_read(uint8_t channel);

#endif /* ADC_H */
