#include "pump_bsp.h"
#include "stm32f4xx.h"

#define ADC_CH_COUNT  (3U)

/* Double-buffered circular DMA storage: half [0] then half [1] */
static volatile uint16_t s_dma_pingpong[2][ADC_CH_COUNT];
static volatile uint16_t s_latest_raw[ADC_CH_COUNT] = { 0U, 0U, 0U };
static volatile uint32_t s_dma_seq = 0U;

void bsp_adc_dma_init(void)
{
    uint32_t all_if_mask = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 |
                           DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 |
                           DMA_LIFCR_CFEIF0;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA2EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    /* PA0 (IN0 current), PA1 (IN1 temp), PA4 (IN4 pressure) -> Analog mode (11b) */
    GPIOA->MODER |= (3UL << (0U * 2U)) | (3UL << (1U * 2U)) | (3UL << (4U * 2U));
    GPIOA->PUPDR &= ~((3UL << (0U * 2U)) | (3UL << (1U * 2U)) | (3UL << (4U * 2U)));

    /* Configure DMA2 Stream 0 (Channel 0 = ADC1), 16-bit circular ping-pong */
    DMA2_Stream0->CR &= ~DMA_SxCR_EN;
    while ((DMA2_Stream0->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA2->LIFCR = all_if_mask;

    DMA2_Stream0->PAR = (uint32_t)&ADC1->DR;
    DMA2_Stream0->M0AR = (uint32_t)&s_dma_pingpong[0][0];
    DMA2_Stream0->NDTR = (uint32_t)(2U * ADC_CH_COUNT);
    DMA2_Stream0->FCR = 0U;
    DMA2_Stream0->CR = (0UL << DMA_SxCR_CHSEL_Pos) |
                       DMA_SxCR_PL_1 |
                       DMA_SxCR_MSIZE_0 |
                       DMA_SxCR_PSIZE_0 |
                       DMA_SxCR_MINC |
                       DMA_SxCR_CIRC |
                       DMA_SxCR_HTIE |
                       DMA_SxCR_TCIE;
    DMA2_Stream0->CR |= DMA_SxCR_EN;

    NVIC_SetPriority(DMA2_Stream0_IRQn, 6U);
    NVIC_EnableIRQ(DMA2_Stream0_IRQn);

    /* APB2 = 90 MHz -> ADCPRE /4 = 22.5 MHz ADCCLK (< 36 MHz spec max) */
    ADC->CCR = ADC_CCR_ADCPRE_0;

    /* 480 ADC clock cycles sampling time per channel for clean sensor acquisition */
    ADC1->SMPR2 = (7UL << ADC_SMPR2_SMP0_Pos) |
                  (7UL << ADC_SMPR2_SMP1_Pos) |
                  (7UL << (4U * 3U));

    /* 3 regular conversions in scan sequence: CH0 -> CH1 -> CH4 */
    ADC1->SQR1 = (2UL << ADC_SQR1_L_Pos);
    ADC1->SQR3 = (0UL << ADC_SQR3_SQ1_Pos) |
                 (1UL << (1U * 5U)) |
                 (4UL << (2U * 5U));

    ADC1->CR1 = ADC_CR1_SCAN;
    /* EXTSEL = 0110 (TIM2_TRGO), EXTEN = 01 (rising edge) */
    ADC1->CR2 = ADC_CR2_DMA |
                ADC_CR2_DDS |
                ADC_CR2_EXTEN_0 |
                (6UL << ADC_CR2_EXTSEL_Pos) |
                ADC_CR2_ADON;

    /* TIM2 at 1 kHz (90 MHz / 90 = 1 MHz tick; ARR 999 -> 1.000 ms TRGO) */
    TIM2->PSC = 89U;
    TIM2->ARR = 999U;
    TIM2->CR2 = (2UL << TIM_CR2_MMS_Pos); /* TRGO on Update Event */
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
}

bool bsp_adc_dma_irq_process(void)
{
    uint32_t lisr = DMA2->LISR;
    bool frame_ready = false;

    if ((lisr & DMA_LISR_HTIF0) != 0U) {
        s_latest_raw[0] = s_dma_pingpong[0][0];
        s_latest_raw[1] = s_dma_pingpong[0][1];
        s_latest_raw[2] = s_dma_pingpong[0][2];
        s_dma_seq++;
        DMA2->LIFCR = DMA_LIFCR_CHTIF0;
        frame_ready = true;
    }

    if ((lisr & DMA_LISR_TCIF0) != 0U) {
        s_latest_raw[0] = s_dma_pingpong[1][0];
        s_latest_raw[1] = s_dma_pingpong[1][1];
        s_latest_raw[2] = s_dma_pingpong[1][2];
        s_dma_seq++;
        DMA2->LIFCR = DMA_LIFCR_CTCIF0;
        frame_ready = true;
    }

    /* Clear any transfer/FIFO error flags if latched */
    if ((lisr & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_FEIF0)) != 0U) {
        DMA2->LIFCR = DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;
    }

    return frame_ready;
}

void bsp_adc_get_latest_frame(pump_adc_frame_t *out_frame)
{
    uint32_t primask;

    if (out_frame == 0) {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    out_frame->raw_current = s_latest_raw[0];
    out_frame->raw_temp = s_latest_raw[1];
    out_frame->raw_pressure = s_latest_raw[2];
    out_frame->dma_seq = s_dma_seq;
    if (primask == 0U) {
        __enable_irq();
    }
}
