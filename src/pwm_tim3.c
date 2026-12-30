#include "pump_bsp.h"
#include "stm32f4xx.h"

#define PIN_LED_PA5        (5U)
#define PIN_PWM_PA6        (6U)
#define PIN_CONTACTOR_PB0  (0U)
#define PIN_BTN_PC13       (13U)
#define TIM3_PWM_ARR       (4499U) /* 90 MHz / 4500 = 20.000 kHz */

static void gpio_set_mode(GPIO_TypeDef *port, uint32_t pin, uint32_t mode)
{
    uint32_t shift = pin * 2U;
    port->MODER = (port->MODER & ~(3UL << shift)) | ((mode & 3UL) << shift);
}

static void gpio_set_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    uint32_t reg_idx = pin >> 3U;
    uint32_t shift = (pin & 7U) * 4U;
    port->AFR[reg_idx] = (port->AFR[reg_idx] & ~(0xFUL << shift)) | ((af & 0xFUL) << shift);
}

void bsp_gpio_pwm_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    /* Force contactor OFF before configuring PB0 as output */
    GPIOB->BSRR = (1UL << (PIN_CONTACTOR_PB0 + 16U));
    gpio_set_mode(GPIOB, PIN_CONTACTOR_PB0, 1U);

    /* Nucleo LD2 status LED on PA5 */
    GPIOA->BSRR = (1UL << (PIN_LED_PA5 + 16U));
    gpio_set_mode(GPIOA, PIN_LED_PA5, 1U);

    /* PA6 -> TIM3_CH1 (AF2) 20 kHz PWM output */
    gpio_set_mode(GPIOA, PIN_PWM_PA6, 2U);
    GPIOA->OSPEEDR |= (2UL << (PIN_PWM_PA6 * 2U));
    gpio_set_af(GPIOA, PIN_PWM_PA6, 2U);

    TIM3->PSC = 0U;
    TIM3->ARR = TIM3_PWM_ARR;
    TIM3->CCR1 = 0U;
    TIM3->CCMR1 = (6UL << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM3->CCER = TIM_CCER_CC1E;
    TIM3->CR1 = TIM_CR1_ARPE;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 |= TIM_CR1_CEN;

    /* PC13 -> User Button B1 input with pull-up + EXTI13 falling edge */
    gpio_set_mode(GPIOC, PIN_BTN_PC13, 0U);
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3UL << (PIN_BTN_PC13 * 2U))) | (1UL << (PIN_BTN_PC13 * 2U));

    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~SYSCFG_EXTICR4_EXTI13_Msk) | SYSCFG_EXTICR4_EXTI13_PC;
    EXTI->IMR |= (1UL << PIN_BTN_PC13);
    EXTI->RTSR &= ~(1UL << PIN_BTN_PC13);
    EXTI->FTSR |= (1UL << PIN_BTN_PC13);
    EXTI->PR = (1UL << PIN_BTN_PC13);

    NVIC_SetPriority(EXTI15_10_IRQn, 7U);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void bsp_pwm_set_permille(uint16_t duty_permille)
{
    if (duty_permille > 1000U) {
        duty_permille = 1000U;
    }
    TIM3->CCR1 = ((uint32_t)duty_permille * (TIM3_PWM_ARR + 1UL)) / 1000UL;
}

void bsp_contactor_set(bool energized)
{
    GPIOB->BSRR = energized ? (1UL << PIN_CONTACTOR_PB0) : (1UL << (PIN_CONTACTOR_PB0 + 16U));
}

void bsp_led_set(bool on)
{
    GPIOA->BSRR = on ? (1UL << PIN_LED_PA5) : (1UL << (PIN_LED_PA5 + 16U));
}

void bsp_led_toggle(void)
{
    uint32_t mask = (1UL << PIN_LED_PA5);
    GPIOA->BSRR = ((GPIOA->ODR & mask) != 0U) ? (mask << 16U) : mask;
}

bool bsp_button_is_pressed(void)
{
    return (GPIOC->IDR & (1UL << PIN_BTN_PC13)) == 0U;
}
