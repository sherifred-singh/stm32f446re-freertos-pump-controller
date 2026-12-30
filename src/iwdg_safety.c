#include "pump_bsp.h"
#include "stm32f4xx.h"

#define IWDG_KEY_RELOAD  (0xAAAAU)
#define IWDG_KEY_ENABLE  (0xCCCCU)
#define IWDG_KEY_UNLOCK  (0x5555U)
#define IWDG_PR_DIV32    (3U)

void bsp_iwdg_init_250ms(void)
{
    uint32_t guard = 200000UL;

    RCC->CSR |= RCC_CSR_LSION;
    while (((RCC->CSR & RCC_CSR_LSIRDY) == 0U) && (guard > 0U)) {
        guard--;
    }

    IWDG->KR = IWDG_KEY_UNLOCK;
    IWDG->PR = IWDG_PR_DIV32; /* 32 kHz / 32 = 1 kHz */
    IWDG->RLR = 249U;         /* 250 ms timeout window */

    guard = 100000UL;
    while ((IWDG->SR != 0U) && (guard > 0U)) {
        guard--;
    }

    IWDG->KR = IWDG_KEY_RELOAD;
    IWDG->KR = IWDG_KEY_ENABLE;
}

void bsp_iwdg_kick(void)
{
    IWDG->KR = IWDG_KEY_RELOAD;
}
