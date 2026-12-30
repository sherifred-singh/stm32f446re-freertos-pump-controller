#include "stm32f4xx.h"

uint32_t SystemCoreClock = 16000000UL;

const uint8_t AHBPrescTable[16] = {
    0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
    1U, 2U, 3U, 4U, 6U, 7U, 8U, 9U
};

const uint8_t APBPrescTable[8] = {
    0U, 0U, 0U, 0U, 1U, 2U, 3U, 4U
};

void SystemInit(void)
{
#if defined(__FPU_PRESENT) && (__FPU_PRESENT == 1U)
    /* Grant full CP10/CP11 coprocessor access before FreeRTOS FPU context switch runs */
    SCB->CPACR |= ((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
#endif

    /* Reset RCC clock configuration to predictable HSI reset state */
    RCC->CR |= RCC_CR_HSION;
    RCC->CFGR = 0x00000000UL;
    RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_CSSON | RCC_CR_PLLON);
    RCC->PLLCFGR = 0x24003010UL;
    RCC->CR &= ~RCC_CR_HSEBYP;
    RCC->CIR = 0x00000000UL;

    /* Vector table resides in internal Flash at 0x08000000 */
    SCB->VTOR = 0x08000000UL;
}

void SystemCoreClockUpdate(void)
{
    uint32_t tmp = RCC->CFGR & RCC_CFGR_SWS;
    uint32_t pllvco;
    uint32_t pllp;
    uint32_t pllsource;
    uint32_t pllm;

    switch (tmp) {
        case RCC_CFGR_SWS_HSI:
            SystemCoreClock = 16000000UL;
            break;
        case RCC_CFGR_SWS_HSE:
            SystemCoreClock = 8000000UL;
            break;
        case RCC_CFGR_SWS_PLL:
            pllsource = (RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC) >> RCC_PLLCFGR_PLLSRC_Pos;
            pllm = RCC->PLLCFGR & RCC_PLLCFGR_PLLM;
            if (pllm == 0U) {
                pllm = 1U;
            }
            if (pllsource != 0U) {
                pllvco = (8000000UL / pllm) * ((RCC->PLLCFGR & RCC_PLLCFGR_PLLN) >> RCC_PLLCFGR_PLLN_Pos);
            } else {
                pllvco = (16000000UL / pllm) * ((RCC->PLLCFGR & RCC_PLLCFGR_PLLN) >> RCC_PLLCFGR_PLLN_Pos);
            }
            pllp = (((RCC->PLLCFGR & RCC_PLLCFGR_PLLP) >> RCC_PLLCFGR_PLLP_Pos) + 1U) * 2U;
            SystemCoreClock = pllvco / pllp;
            break;
        default:
            SystemCoreClock = 16000000UL;
            break;
    }

    tmp = AHBPrescTable[((RCC->CFGR & RCC_CFGR_HPRE) >> RCC_CFGR_HPRE_Pos)];
    SystemCoreClock >>= tmp;
}
