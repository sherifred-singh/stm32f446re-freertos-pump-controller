#include "pump_bsp.h"
#include "stm32f4xx.h"

#define PIN_UART2_TX  (2U)
#define PIN_UART2_RX  (3U)

static void uart_putc_blocking(char ch)
{
    while ((USART2->SR & USART_SR_TXE) == 0U) {
    }
    USART2->DR = (uint8_t)ch;
}

void bsp_uart_init(uint32_t baudrate)
{
    uint32_t shift_tx = PIN_UART2_TX * 2U;
    uint32_t shift_rx = PIN_UART2_RX * 2U;

    if (baudrate == 0U) {
        baudrate = 115200UL;
    }

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    GPIOA->MODER = (GPIOA->MODER & ~((3UL << shift_tx) | (3UL << shift_rx))) |
                   (2UL << shift_tx) | (2UL << shift_rx);
    GPIOA->OSPEEDR |= (2UL << shift_tx) | (2UL << shift_rx);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~((0xFUL << (PIN_UART2_TX * 4U)) | (0xFUL << (PIN_UART2_RX * 4U)))) |
                    (7UL << (PIN_UART2_TX * 4U)) | (7UL << (PIN_UART2_RX * 4U));

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;
    USART2->BRR = (BSP_APB1_HZ + (baudrate / 2U)) / baudrate;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void bsp_uart_write_str(const char *str)
{
    if (str == 0) {
        return;
    }
    while (*str != '\0') {
        if (*str == '\n') {
            uart_putc_blocking('\r');
        }
        uart_putc_blocking(*str++);
    }
}

void bsp_uart_write_u32(uint32_t val)
{
    char buf[11];
    uint32_t idx = 0U;

    if (val == 0U) {
        uart_putc_blocking('0');
        return;
    }
    while (val > 0U && idx < sizeof(buf)) {
        buf[idx++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (idx > 0U) {
        uart_putc_blocking(buf[--idx]);
    }
}

void bsp_uart_write_i32(int32_t val)
{
    uint32_t mag;

    if (val < 0) {
        uart_putc_blocking('-');
        /* Avoid signed overflow on INT32_MIN */
        mag = (uint32_t)(-(val + 1)) + 1U;
    } else {
        mag = (uint32_t)val;
    }
    bsp_uart_write_u32(mag);
}
