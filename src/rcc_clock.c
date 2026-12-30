#include "pump_bsp.h"
#include "stm32f4xx.h"

void bsp_rcc_init_180mhz(void)
{
    uint32_t pllm = 16U;
    uint32_t pll_src = 0U;
    uint32_t timeout = 200000UL;

    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;

    /* Select Voltage Scale 1 before scaling PLL toward 180 MHz */
    PWR->CR |= PWR_CR_VOS;

    /* Attempt 8 MHz HSE MCO bypass from ST-LINK; fall back cleanly to 16 MHz HSI */
    RCC->CR |= (RCC_CR_HSEON | RCC_CR_HSEBYP);
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (timeout > 0U)) {
        timeout--;
    }

    if ((RCC->CR & RCC_CR_HSERDY) != 0U) {
        pllm = 8U;
        pll_src = RCC_PLLCFGR_PLLSRC_HSE;
    } else {
        RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_HSEBYP);
        RCC->CR |= RCC_CR_HSION;
        while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
        }
        pllm = 16U;
        pll_src = 0U;
    }

    /* VCO = 1 MHz * 360 = 360 MHz; SYSCLK = 360 / 2 = 180 MHz; PLLQ = 7; PLLR = 2 */
    RCC->PLLCFGR = pll_src |
                   (pllm << RCC_PLLCFGR_PLLM_Pos) |
                   (360UL << RCC_PLLCFGR_PLLN_Pos) |
                   (0UL << RCC_PLLCFGR_PLLP_Pos) |
                   (7UL << RCC_PLLCFGR_PLLQ_Pos) |
                   (2UL << RCC_PLLCFGR_PLLR_Pos);

    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {
    }

    /* Enable Over-Drive mode required for 180 MHz operation on STM32F446 */
    PWR->CR |= PWR_CR_ODEN;
    while ((PWR->CSR & PWR_CSR_ODRDY) == 0U) {
    }
    PWR->CR |= PWR_CR_ODSWEN;
    while ((PWR->CSR & PWR_CSR_ODSWRDY) == 0U) {
    }

    /* 5 Flash wait states + prefetch + instruction/data caches before clock switch */
    FLASH->ACR = FLASH_ACR_LATENCY_5WS |
                 FLASH_ACR_PRFTEN |
                 FLASH_ACR_ICEN |
                 FLASH_ACR_DCEN;

    /* AHB = 180 MHz (/1), APB1 = 45 MHz (/4), APB2 = 90 MHz (/2) */
    RCC->CFGR = RCC_CFGR_HPRE_DIV1 |
                RCC_CFGR_PPRE1_DIV4 |
                RCC_CFGR_PPRE2_DIV2 |
                RCC_CFGR_SW_PLL;

    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }

    SystemCoreClock = BSP_SYSCLK_HZ;
}

bsp_reset_cause_t bsp_read_and_clear_reset_cause(void)
{
    uint32_t csr = RCC->CSR;
    bsp_reset_cause_t cause = BSP_RST_POWER_ON;

    if ((csr & RCC_CSR_IWDGRSTF) != 0U) {
        cause = BSP_RST_IWDG;
    } else if ((csr & RCC_CSR_WWDGRSTF) != 0U) {
        cause = BSP_RST_WWDG;
    } else if ((csr & RCC_CSR_SFTRSTF) != 0U) {
        cause = BSP_RST_SOFTWARE;
    } else if ((csr & RCC_CSR_BORRSTF) != 0U) {
        cause = BSP_RST_BROWNOUT;
    } else if ((csr & RCC_CSR_PORRSTF) != 0U) {
        cause = BSP_RST_POWER_ON;
    } else if ((csr & RCC_CSR_PINRSTF) != 0U) {
        cause = BSP_RST_PIN;
    }

    RCC->CSR |= RCC_CSR_RMVF;
    return cause;
}

const char *bsp_reset_cause_str(bsp_reset_cause_t cause)
{
    switch (cause) {
        case BSP_RST_IWDG:     return "IWDG";
        case BSP_RST_WWDG:     return "WWDG";
        case BSP_RST_PIN:      return "NRST_PIN";
        case BSP_RST_SOFTWARE: return "SW_RESET";
        case BSP_RST_BROWNOUT: return "BOR";
        case BSP_RST_POWER_ON:
        default:               return "POR";
    }
}
