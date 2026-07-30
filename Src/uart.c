/**
 ******************************************************************************
 * @file    uart.c
 * @brief   USART1 (AUV link) and USART2 (debug VCP) drivers.
 *
 * REGISTER CONFIGURATION OVERVIEW
 * -------------------------------
 * RCC_APB2ENR.USART1EN / RCC_APB1ENR.USART2EN : enable each peripheral clock.
 * RCC_AHB1ENR.GPIOAEN : all four UART pins are on port A.
 * GPIOA_MODER : set the pins to 10 = alternate function.
 * GPIOA_AFRL/AFRH : select AF7 (USART1..3) for each pin. PA2/PA3 use AFRL,
 *                   PA9/PA10 use AFRH.
 * USART_BRR   : baud divider. For oversampling-by-16 the register simply holds
 *               round(fPCLK / baud). PCLK1 = PCLK2 = 42 MHz, baud = 115200
 *               -> BRR = 365 (0x16D), actual baud 115068 (0.11% error, OK).
 * USART_CR1   : UE (enable), TE (transmitter), RE (receiver). On USART1 we also
 *               set RXNEIE so an incoming byte raises an interrupt.
 * USART_SR.TXE: transmit data register empty -> safe to write the next byte.
 * USART_SR.RXNE: a byte has been received in DR.
 ******************************************************************************
 */
#include "uart.h"
#include "clock.h"
#include "stm32f446_regs.h"

/* BRR for oversampling-by-16: value = round(PCLK / baud). */
#define UART_BRR(pclk, baud)   (((pclk) + (baud) / 2U) / (baud))
#define UART_BAUD              115200U

/* --------------------------------------------------- USART3 : link to AUV */
/* The inter-board link runs on USART3 (PC10=TX, PC11=RX, AF7). It was moved
 * off USART1/PA9-PA10 (Arduino D8/D2) because the D2 pin path was unreliable
 * on this board. USART3 lives on APB1, so its baud divider uses PCLK1.
 * NOTE: PD8/PD9 (the classic USART3 pins) do NOT exist on the LQFP64
 * STM32F446RE - only PB10/11 or PC10/11 are bonded out; we use PC10/PC11. */

/* RX ring buffer for AUV -> GS telemetry (power-of-two size for cheap mask). */
#define RX_BUF_SIZE  64U
static volatile uint8_t  s_rx_buf[RX_BUF_SIZE];
static volatile uint16_t s_rx_head = 0;   /* written by ISR  */
static volatile uint16_t s_rx_tail = 0;   /* read by main    */

void uart1_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    /* PC10, PC11 -> alternate function (MODER = 10) */
    GPIOC->MODER &= ~((3UL << (10 * 2)) | (3UL << (11 * 2)));
    GPIOC->MODER |=  ((2UL << (10 * 2)) | (2UL << (11 * 2)));

    /* AF7 for PC10 (AFRH pin 10 -> bits [11:8]) and PC11 (bits [15:12]). */
    GPIOC->AFR[1] &= ~((0xFUL << ((10 - 8) * 4)) | (0xFUL << ((11 - 8) * 4)));
    GPIOC->AFR[1] |=  ((7UL   << ((10 - 8) * 4)) | (7UL   << ((11 - 8) * 4)));

    USART3->BRR = UART_BRR(PCLK1_HZ, UART_BAUD);   /* USART3 is on APB1 */
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    USART3->CR1 |= USART_CR1_UE;              /* enable last */

    nvic_enable_irq(USART3_IRQn);
}

void uart1_write(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        while ((USART3->SR & USART_SR_TXE) == 0) { /* wait for room */ }
        USART3->DR = data[i];
    }
}

uint8_t uart1_available(void)
{
    return (uint8_t)((s_rx_head - s_rx_tail) & (RX_BUF_SIZE - 1U));
}

uint8_t uart1_read(void)
{
    if (s_rx_head == s_rx_tail) {
        return 0;                            /* empty */
    }
    uint8_t b = s_rx_buf[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1U) & (RX_BUF_SIZE - 1U);
    return b;
}

/**
 * @brief USART3 interrupt: push received bytes into the ring buffer.
 *        Also clears an overrun (ORE) by reading SR then DR, which keeps the
 *        receiver from locking up after a burst -> "recover from framing".
 */
void USART3_IRQHandler(void)
{
    uint32_t sr = USART3->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t b = (uint8_t)USART3->DR;     /* reading DR clears RXNE/ORE */
        uint16_t next = (s_rx_head + 1U) & (RX_BUF_SIZE - 1U);
        if (next != s_rx_tail) {             /* drop byte if buffer full */
            s_rx_buf[s_rx_head] = b;
            s_rx_head = next;
        }
    }
}

/* ------------------------------------------------------------------ USART2 */

void uart2_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA2, PA3 -> alternate function (MODER = 10) */
    GPIOA->MODER &= ~((3UL << (2 * 2)) | (3UL << (3 * 2)));
    GPIOA->MODER |=  ((2UL << (2 * 2)) | (2UL << (3 * 2)));

    /* AF7 for PA2 (AFRL bits [11:8]) and PA3 (bits [15:12]). */
    GPIOA->AFR[0] &= ~((0xFUL << (2 * 4)) | (0xFUL << (3 * 4)));
    GPIOA->AFR[0] |=  ((7UL   << (2 * 4)) | (7UL   << (3 * 4)));

    USART2->BRR = UART_BRR(PCLK1_HZ, UART_BAUD);
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE;
    USART2->CR1 |= USART_CR1_UE;
}

void uart2_write_char(char c)
{
    while ((USART2->SR & USART_SR_TXE) == 0) { /* wait */ }
    USART2->DR = (uint8_t)c;
}

void uart2_print(const char *s)
{
    while (*s) {
        uart2_write_char(*s++);
    }
}

void uart2_print_int(int32_t value)
{
    char buf[12];                            /* enough for -2147483648 + NUL */
    uint8_t i = 0;
    uint32_t mag;

    if (value < 0) {
        uart2_write_char('-');
        mag = (uint32_t)(-(value + 1)) + 1U; /* safe negate of INT32_MIN */
    } else {
        mag = (uint32_t)value;
    }

    do {                                     /* extract digits reversed */
        buf[i++] = (char)('0' + (mag % 10U));
        mag /= 10U;
    } while (mag && i < sizeof(buf));

    while (i) {
        uart2_write_char(buf[--i]);
    }
}
