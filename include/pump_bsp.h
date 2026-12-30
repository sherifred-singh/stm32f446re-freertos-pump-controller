#ifndef PUMP_BSP_H
#define PUMP_BSP_H

#include <stdbool.h>
#include <stdint.h>
#include "pump_protection.h"

#define BSP_SYSCLK_HZ      (180000000UL)
#define BSP_APB1_HZ        (45000000UL)
#define BSP_APB2_HZ        (90000000UL)

typedef enum {
    BSP_RST_POWER_ON = 0,
    BSP_RST_IWDG,
    BSP_RST_WWDG,
    BSP_RST_PIN,
    BSP_RST_SOFTWARE,
    BSP_RST_BROWNOUT
} bsp_reset_cause_t;

/* Clock & boot diagnostics */
void bsp_rcc_init_180mhz(void);
bsp_reset_cause_t bsp_read_and_clear_reset_cause(void);
const char *bsp_reset_cause_str(bsp_reset_cause_t cause);

/* GPIO, Safety Contactor (PB0), LD2 LED (PA5), User Button (PC13 EXTI), TIM3 CH1 PWM (PA6) */
void bsp_gpio_pwm_init(void);
void bsp_pwm_set_permille(uint16_t duty_permille);
void bsp_contactor_set(bool energized);
void bsp_led_set(bool on);
void bsp_led_toggle(void);
bool bsp_button_is_pressed(void);

/* ADC1 (PA0/PA1/PA4) + TIM2 1 kHz TRGO + DMA2 Stream 0 Circular Ping-Pong */
void bsp_adc_dma_init(void);
void bsp_adc_get_latest_frame(pump_adc_frame_t *out_frame);
bool bsp_adc_dma_irq_process(void);

/* USART2 Diagnostic Telemetry (PA2/PA3, 115200 8N1) */
void bsp_uart_init(uint32_t baudrate);
void bsp_uart_write_str(const char *str);
void bsp_uart_write_u32(uint32_t val);
void bsp_uart_write_i32(int32_t val);

/* Independent Watchdog (250 ms timeout) */
void bsp_iwdg_init_250ms(void);
void bsp_iwdg_kick(void);

#endif /* PUMP_BSP_H */
