/**
 ******************************************************************************
 * @file    adc.c
 * @brief   ADC1 four-channel joystick reader (polled, no DMA).
 *
 * REGISTER CONFIGURATION OVERVIEW
 * -------------------------------
 * RCC_AHB1ENR  : enable GPIOA + GPIOB (analog pins live on both ports).
 * RCC_APB2ENR  : enable the ADC1 peripheral clock.
 * GPIOx_MODER  : set the four joystick pins to 11 = analog mode. In analog mode
 *                the digital input buffer is disconnected, avoiding leakage and
 *                giving the sample capacitor a clean path.
 * ADC_CCR      : ADCPRE = /2  -> ADCCLK = PCLK2/2 = 21 MHz (spec max 36 MHz).
 * ADC_SMPR2    : per-channel sample time. 111 = 480 cycles. Joystick pots have
 *                ~10 k source impedance; a long sample time lets the internal
 *                sampling capacitor fully charge, so the reading is accurate.
 * ADC_SQR1.L   : regular sequence length. We convert ONE channel per call, so
 *                L = 0 (length 1).
 * ADC_SQR3.SQ1 : which channel that single conversion uses.
 * ADC_CR2.ADON : power on the ADC. SWSTART begins a regular conversion.
 * ADC_SR.EOC   : set when the conversion finishes; reading ADC_DR clears it.
 *
 * We deliberately use polled, one-channel-at-a-time conversions instead of
 * scan+DMA: it is simpler, fully deterministic, and 4x23 us is negligible.
 ******************************************************************************
 */
#include "adc.h"
#include "stm32f446_regs.h"

/* Set 480-cycle sample time (0b111) for a channel that lives in SMPR2 (0..9).
 * Each channel occupies 3 bits: SMPx field starts at bit (channel*3).        */
static void adc_set_sample_time_480(uint8_t channel)
{
    ADC1->SMPR2 |= (0x7UL << (channel * 3U));
}

void adc_init(void)
{
    /* --- GPIO analog mode ---------------------------------------------- */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;

    /* PA0, PA1, PA4 -> analog (MODER bits = 11) */
    GPIOA->MODER |= (3UL << (0 * 2)) | (3UL << (1 * 2)) | (3UL << (4 * 2));
    /* PB0 -> analog */
    GPIOB->MODER |= (3UL << (0 * 2));

    /* --- ADC clock ----------------------------------------------------- */
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC123_COMMON->CCR = ADC_CCR_ADCPRE_DIV2;   /* 21 MHz ADCCLK */

    /* --- ADC1 core: 12-bit, right aligned (reset defaults), single conv - */
    ADC1->CR1 = 0;                              /* 12-bit res, scan off      */
    ADC1->CR2 = 0;                              /* single conv, right align  */
    ADC1->SQR1 = 0;                             /* sequence length = 1       */

    adc_set_sample_time_480(ADC_CH_LEFT_VRX);
    adc_set_sample_time_480(ADC_CH_LEFT_VRY);
    adc_set_sample_time_480(ADC_CH_RIGHT_VRX);
    adc_set_sample_time_480(ADC_CH_RIGHT_VRY);

    /* Power on the ADC. A short settle time is required before first use;
     * the first conversion after ADON is discarded by the caller's warm-up. */
    ADC1->CR2 |= ADC_CR2_ADON;
    for (volatile uint32_t i = 0; i < 10000; i++) { /* ~ tSTAB */ }
}

uint16_t adc_read(uint8_t channel)
{
    /* Program the single-conversion sequence: SQ1 = channel. */
    ADC1->SQR3 = (channel & 0x1FUL);

    /* Start a regular conversion. */
    ADC1->CR2 |= ADC_CR2_SWSTART;

    /* Wait for End Of Conversion. */
    while ((ADC1->SR & ADC_SR_EOC) == 0) { /* spin */ }

    /* Reading DR returns the 12-bit result and clears EOC. */
    return (uint16_t)(ADC1->DR & 0x0FFFUL);
}
