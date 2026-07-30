/**
 ******************************************************************************
 * @file    clock.c
 * @brief   Bare-metal system clock bring-up for STM32F446RE.
 *
 * REGISTER CONFIGURATION OVERVIEW
 * -------------------------------
 * 1. FLASH_ACR  : 2 wait states + prefetch + I/D cache. At 84 MHz the flash
 *                 cannot be read in a single CPU cycle, so wait states MUST be
 *                 raised BEFORE increasing the clock or the core would fetch
 *                 corrupt instructions.
 * 2. PWR_CR.VOS : voltage scale 1. Selects the internal regulator output that
 *                 guarantees correct operation at high frequency.
 * 3. RCC_CR     : turn HSI on (it already is after reset) and wait HSIRDY.
 * 4. RCC_PLLCFGR: PLLM=8, PLLN=84, PLLP=2, source HSI.
 *                 VCOin  = 16 MHz / PLLM(8)  = 2 MHz  (must be 1..2 MHz)
 *                 VCOout = 2 MHz  * PLLN(84) = 168 MHz (must be 100..432 MHz)
 *                 SYSCLK = 168 MHz / PLLP(2) = 84 MHz
 * 5. RCC_CFGR   : AHB/1, APB1/2, APB2/2 prescalers, then select PLL as SYSCLK.
 * 6. RCC_CR.PLLON + wait PLLRDY, then RCC_CFGR.SW=PLL + wait SWS=PLL.
 ******************************************************************************
 */
#include "clock.h"
#include "stm32f446_regs.h"

/*
 * SystemInit() is called by the startup file BEFORE main() and before the C
 * runtime init. The vendor startup declares it `weak` with no default body, so
 * we MUST provide it or the "bl SystemInit" branch jumps to address 0.
 *
 * Here it only enables the FPU. The project is built with hard-float
 * (-mfloat-abi=hard, fpv4-sp-d16); without enabling CP10/CP11 the first float
 * instruction would trigger a UsageFault. Clock setup is done later from
 * clock_init() once we are safely in main().
 */
void SystemInit(void)
{
    /* CPACR: grant full access to coprocessors CP10 and CP11 (the FPU).
     * bits [23:22] = CP11, bits [21:20] = CP10. 0b11 = full access. */
    SCB_CPACR |= (0xFUL << 20);
    __asm volatile ("dsb");
    __asm volatile ("isb");
}

void clock_init(void)
{
    /* --- 1. Flash: raise wait states and enable caches/prefetch --------- */
    FLASH->ACR = FLASH_ACR_LATENCY_2WS | FLASH_ACR_PRFTEN |
                 FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    /* --- 2. Power: enable PWR clock and select voltage Scale 1 --------- */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;                 /* dummy read: ensure clock is up   */
    PWR->CR |= PWR_CR_VOS_SCALE1;

    /* --- 3. HSI on and stable ------------------------------------------ */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0) { /* wait for HSI ready */ }

    /* --- 4. Configure the PLL (must be OFF while writing PLLCFGR) ------- */
    RCC->CR &= ~RCC_CR_PLLON;
    RCC->PLLCFGR =
          (8UL   << RCC_PLLCFGR_PLLM_Pos)   /* PLLM = 8   -> 2 MHz VCO input */
        | (84UL  << RCC_PLLCFGR_PLLN_Pos)   /* PLLN = 84  -> 168 MHz VCO     */
        | (0UL   << RCC_PLLCFGR_PLLP_Pos)   /* PLLP = /2  -> 84 MHz SYSCLK   */
        | RCC_PLLCFGR_PLLSRC_HSI            /* PLL source = HSI              */
        | (4UL   << RCC_PLLCFGR_PLLQ_Pos);  /* PLLQ = 4 (USB unused here)    */

    /* --- 5. Bus prescalers: AHB/1, APB1/2, APB2/2 ---------------------- */
    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV2;

    /* --- 6. Start the PLL and wait for lock ---------------------------- */
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0) { /* wait for PLL lock */ }

    /* --- 7. Switch SYSCLK to the PLL and confirm ----------------------- */
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS_MASK) != RCC_CFGR_SWS_PLL) { /* wait */ }
}
