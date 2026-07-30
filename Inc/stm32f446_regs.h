/**
 ******************************************************************************
 * @file    stm32f446_regs.h
 * @brief   Minimal bare-metal register map for STM32F446RE.
 *
 * This header REPLACES the ST CMSIS device header (stm32f446xx.h). It defines
 * only the peripherals and registers used by the Ground Station firmware, as
 * memory-mapped structs plus the bit masks we touch. Writing our own map keeps
 * the project self-contained (no CMSIS / HAL / LL) and makes every register
 * access explicit, which is exactly what "direct register programming" means.
 *
 * All peripheral registers are declared `volatile` so the compiler never caches
 * or reorders hardware accesses.
 *
 * Reference: RM0390 (STM32F446xx Reference Manual).
 ******************************************************************************
 */
#ifndef STM32F446_REGS_H
#define STM32F446_REGS_H

#include <stdint.h>

/* ===========================================================================
 * Bus base addresses (RM0390 Table 1 "Memory map")
 * ===========================================================================*/
#define PERIPH_BASE        (0x40000000UL)
#define APB1PERIPH_BASE    (PERIPH_BASE + 0x00000000UL)
#define APB2PERIPH_BASE    (PERIPH_BASE + 0x00010000UL)
#define AHB1PERIPH_BASE    (PERIPH_BASE + 0x00020000UL)

/* ===========================================================================
 * RCC - Reset and Clock Control
 * ===========================================================================*/
typedef struct {
    volatile uint32_t CR;         /* 0x00 clock control            */
    volatile uint32_t PLLCFGR;    /* 0x04 PLL configuration        */
    volatile uint32_t CFGR;       /* 0x08 clock configuration      */
    volatile uint32_t CIR;        /* 0x0C clock interrupt          */
    volatile uint32_t AHB1RSTR;   /* 0x10 */
    volatile uint32_t AHB2RSTR;   /* 0x14 */
    volatile uint32_t AHB3RSTR;   /* 0x18 */
    uint32_t          RESERVED0;  /* 0x1C */
    volatile uint32_t APB1RSTR;   /* 0x20 */
    volatile uint32_t APB2RSTR;   /* 0x24 */
    uint32_t          RESERVED1[2];
    volatile uint32_t AHB1ENR;    /* 0x30 AHB1 peripheral clock en */
    volatile uint32_t AHB2ENR;    /* 0x34 */
    volatile uint32_t AHB3ENR;    /* 0x38 */
    uint32_t          RESERVED2;  /* 0x3C */
    volatile uint32_t APB1ENR;    /* 0x40 APB1 peripheral clock en */
    volatile uint32_t APB2ENR;    /* 0x44 APB2 peripheral clock en */
} RCC_TypeDef;

#define RCC_BASE           (AHB1PERIPH_BASE + 0x3800UL)
#define RCC                ((RCC_TypeDef *)RCC_BASE)

/* RCC_CR bits */
#define RCC_CR_HSION       (1UL << 0)
#define RCC_CR_HSIRDY      (1UL << 1)
#define RCC_CR_HSEON       (1UL << 16)
#define RCC_CR_HSERDY      (1UL << 17)
#define RCC_CR_PLLON       (1UL << 24)
#define RCC_CR_PLLRDY      (1UL << 25)

/* RCC_PLLCFGR bit positions */
#define RCC_PLLCFGR_PLLM_Pos   0
#define RCC_PLLCFGR_PLLN_Pos   6
#define RCC_PLLCFGR_PLLP_Pos   16
#define RCC_PLLCFGR_PLLSRC_HSI (0UL << 22)
#define RCC_PLLCFGR_PLLQ_Pos   24

/* RCC_CFGR bits */
#define RCC_CFGR_SW_PLL    (0x2UL << 0)   /* select PLL as system clock  */
#define RCC_CFGR_SWS_PLL   (0x2UL << 2)   /* system clock is PLL (status) */
#define RCC_CFGR_SWS_MASK  (0x3UL << 2)
#define RCC_CFGR_HPRE_DIV1 (0x0UL << 4)   /* AHB  = SYSCLK / 1 */
#define RCC_CFGR_PPRE1_DIV2 (0x4UL << 10) /* APB1 = HCLK   / 2 */
#define RCC_CFGR_PPRE2_DIV2 (0x4UL << 13) /* APB2 = HCLK   / 2 */

/* RCC_AHB1ENR bits */
#define RCC_AHB1ENR_GPIOAEN (1UL << 0)
#define RCC_AHB1ENR_GPIOBEN (1UL << 1)
#define RCC_AHB1ENR_GPIOCEN (1UL << 2)

/* RCC_APB1ENR bits */
#define RCC_APB1ENR_USART2EN (1UL << 17)
#define RCC_APB1ENR_USART3EN (1UL << 18)
#define RCC_APB1ENR_PWREN    (1UL << 28)

/* RCC_APB2ENR bits */
#define RCC_APB2ENR_USART1EN (1UL << 4)
#define RCC_APB2ENR_ADC1EN   (1UL << 8)

/* ===========================================================================
 * PWR - Power control (needed to set the voltage scaling before high SYSCLK)
 * ===========================================================================*/
typedef struct {
    volatile uint32_t CR;   /* 0x00 */
    volatile uint32_t CSR;  /* 0x04 */
} PWR_TypeDef;

#define PWR_BASE           (APB1PERIPH_BASE + 0x7000UL)
#define PWR                ((PWR_TypeDef *)PWR_BASE)
#define PWR_CR_VOS_SCALE1  (0x3UL << 14)  /* Scale 1: supports up to 180 MHz */

/* ===========================================================================
 * FLASH - embedded flash interface (wait states / caches)
 * ===========================================================================*/
typedef struct {
    volatile uint32_t ACR;   /* 0x00 access control */
} FLASH_TypeDef;

#define FLASH_R_BASE       (AHB1PERIPH_BASE + 0x3C00UL)
#define FLASH              ((FLASH_TypeDef *)FLASH_R_BASE)
#define FLASH_ACR_LATENCY_2WS (0x2UL << 0)
#define FLASH_ACR_PRFTEN   (1UL << 8)
#define FLASH_ACR_ICEN     (1UL << 9)
#define FLASH_ACR_DCEN     (1UL << 10)

/* ===========================================================================
 * GPIO - general purpose I/O
 * ===========================================================================*/
typedef struct {
    volatile uint32_t MODER;    /* 0x00 mode (00 in,01 out,10 AF,11 analog) */
    volatile uint32_t OTYPER;   /* 0x04 output type (0 push-pull,1 open-drn)*/
    volatile uint32_t OSPEEDR;  /* 0x08 output speed                        */
    volatile uint32_t PUPDR;    /* 0x0C pull-up/down (00 none,01 up,10 down)*/
    volatile uint32_t IDR;      /* 0x10 input data (read pins)              */
    volatile uint32_t ODR;      /* 0x14 output data                         */
    volatile uint32_t BSRR;     /* 0x18 atomic bit set/reset                */
    volatile uint32_t LCKR;     /* 0x1C */
    volatile uint32_t AFR[2];   /* 0x20 alternate function low/high         */
} GPIO_TypeDef;

#define GPIOA_BASE         (AHB1PERIPH_BASE + 0x0000UL)
#define GPIOB_BASE         (AHB1PERIPH_BASE + 0x0400UL)
#define GPIOC_BASE         (AHB1PERIPH_BASE + 0x0800UL)
#define GPIOA              ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB              ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC              ((GPIO_TypeDef *)GPIOC_BASE)

/* ===========================================================================
 * ADC - 12-bit analog to digital converter
 * ===========================================================================*/
typedef struct {
    volatile uint32_t SR;      /* 0x00 status                */
    volatile uint32_t CR1;     /* 0x04 control 1             */
    volatile uint32_t CR2;     /* 0x08 control 2             */
    volatile uint32_t SMPR1;   /* 0x0C sample time ch 10..18 */
    volatile uint32_t SMPR2;   /* 0x10 sample time ch 0..9   */
    volatile uint32_t JOFR[4]; /* 0x14 */
    volatile uint32_t HTR;     /* 0x24 */
    volatile uint32_t LTR;     /* 0x28 */
    volatile uint32_t SQR1;    /* 0x2C regular sequence 1 (length) */
    volatile uint32_t SQR2;    /* 0x30 */
    volatile uint32_t SQR3;    /* 0x34 regular sequence 3 (1st conv)*/
    volatile uint32_t JSQR;    /* 0x38 */
    volatile uint32_t JDR[4];  /* 0x3C */
    volatile uint32_t DR;      /* 0x4C regular data          */
} ADC_TypeDef;

typedef struct {
    volatile uint32_t CSR;     /* 0x00 common status  */
    volatile uint32_t CCR;     /* 0x04 common control */
    volatile uint32_t CDR;     /* 0x08 */
} ADC_Common_TypeDef;

#define ADC1_BASE          (APB2PERIPH_BASE + 0x2000UL)
#define ADC123_COMMON_BASE (APB2PERIPH_BASE + 0x2300UL)
#define ADC1               ((ADC_TypeDef *)ADC1_BASE)
#define ADC123_COMMON      ((ADC_Common_TypeDef *)ADC123_COMMON_BASE)

#define ADC_SR_EOC         (1UL << 1)
#define ADC_CR2_ADON       (1UL << 0)
#define ADC_CR2_SWSTART    (1UL << 30)
#define ADC_CCR_ADCPRE_DIV2 (0x0UL << 16)  /* ADCCLK = PCLK2 / 2 */

/* ===========================================================================
 * USART - universal synchronous/asynchronous receiver transmitter
 * ===========================================================================*/
typedef struct {
    volatile uint32_t SR;    /* 0x00 status  */
    volatile uint32_t DR;    /* 0x04 data    */
    volatile uint32_t BRR;   /* 0x08 baud    */
    volatile uint32_t CR1;   /* 0x0C control1*/
    volatile uint32_t CR2;   /* 0x10 control2*/
    volatile uint32_t CR3;   /* 0x14 control3*/
    volatile uint32_t GTPR;  /* 0x18 */
} USART_TypeDef;

#define USART1_BASE        (APB2PERIPH_BASE + 0x1000UL)
#define USART2_BASE        (APB1PERIPH_BASE + 0x4400UL)
#define USART3_BASE        (APB1PERIPH_BASE + 0x4800UL)
#define USART1             ((USART_TypeDef *)USART1_BASE)
#define USART2             ((USART_TypeDef *)USART2_BASE)
#define USART3             ((USART_TypeDef *)USART3_BASE)

#define USART_SR_RXNE      (1UL << 5)
#define USART_SR_TC        (1UL << 6)
#define USART_SR_TXE       (1UL << 7)
#define USART_SR_ORE       (1UL << 3)
#define USART_CR1_RE       (1UL << 2)
#define USART_CR1_TE       (1UL << 3)
#define USART_CR1_RXNEIE   (1UL << 5)
#define USART_CR1_UE       (1UL << 13)

/* ===========================================================================
 * Cortex-M4 core peripherals: SysTick, NVIC, SCB (FPU)
 * (Cortex-M4 Generic User Guide)
 * ===========================================================================*/
typedef struct {
    volatile uint32_t CTRL;   /* 0x00 control and status */
    volatile uint32_t LOAD;   /* 0x04 reload value       */
    volatile uint32_t VAL;    /* 0x08 current value      */
    volatile uint32_t CALIB;  /* 0x0C */
} SysTick_TypeDef;

#define SysTick_BASE       (0xE000E010UL)
#define SysTick            ((SysTick_TypeDef *)SysTick_BASE)
#define SysTick_CTRL_ENABLE    (1UL << 0)
#define SysTick_CTRL_TICKINT   (1UL << 1)
#define SysTick_CTRL_CLKSOURCE (1UL << 2)  /* use processor clock (HCLK) */

/* NVIC interrupt set-enable registers (write 1 to enable an IRQ line) */
#define NVIC_ISER          ((volatile uint32_t *)0xE000E100UL)
#define USART1_IRQn        37
#define USART3_IRQn        39

/* SCB Coprocessor Access Control Register (enables the FPU) */
#define SCB_CPACR          (*(volatile uint32_t *)0xE000ED88UL)

static inline void nvic_enable_irq(uint32_t irqn)
{
    NVIC_ISER[irqn >> 5] = (1UL << (irqn & 0x1F));
}

#endif /* STM32F446_REGS_H */
