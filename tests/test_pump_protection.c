#include "pump_protection.h"
#include <assert.h>
#include <stdio.h>

static pump_adc_frame_t make_nominal_frame(uint32_t seq)
{
    /* Current ~10A (1365), Temp ~35C (1501), Pressure ~4.5 bar (1843) */
    pump_adc_frame_t f = {
        .raw_current = 1365U,
        .raw_temp = 1501U,
        .raw_pressure = 1843U,
        .dma_seq = seq
    };
    return f;
}

int main(void)
{
    printf("=== Test Suite: STM32F446RE Pump Protection & RTOS Safety ===\n");

    pump_ctx_t ctx;
    pump_ctx_init(&ctx);
    ctx.state = PUMP_STATE_RUN;

    /* 1. Nominal operation + soft-start ramp */
    pump_adc_frame_t nom = make_nominal_frame(1U);
    assert(pump_protection_step(&ctx, &nom, 1U) == FAULT_NONE);
    for (int i = 0; i < 12; i++) {
        pump_control_ramp_step(&ctx, 600U);
    }
    assert(ctx.contactor_closed && ctx.actual_duty_permille == 600U);
    printf("[PASS] Soft-start PWM ramp and nominal protection verified\n");

    /* 2. Overcurrent deglitch (single transient ignored, 3rd sample trips) */
    pump_adc_frame_t oc = nom;
    oc.raw_current = 3200U; /* ~23.4 A > 22 A limit */
    oc.dma_seq = 2U;
    assert(pump_protection_step(&ctx, &oc, 1U) == FAULT_NONE);
    oc.dma_seq = 3U;
    assert(pump_protection_step(&ctx, &oc, 1U) == FAULT_NONE);
    oc.dma_seq = 4U;
    assert(pump_protection_step(&ctx, &oc, 1U) == FAULT_OVERCURRENT);
    assert(ctx.state == PUMP_STATE_FAULT && !ctx.contactor_closed && ctx.actual_duty_permille == 0U);
    printf("[PASS] Overcurrent 3-sample deglitch and hard shutdown verified\n");

    /* 3. Fault acknowledge rejected while still overcurrent, accepted after clearing */
    assert(pump_try_clear_fault(&ctx, &oc) == false);
    nom.dma_seq = 4U;
    assert(pump_try_clear_fault(&ctx, &nom) == true);
    assert(ctx.state == PUMP_STATE_STOPPED);
    printf("[PASS] Fault latch recovery guard verified\n");

    /* 4. Open/short sensor rail break trips immediately */
    ctx.state = PUMP_STATE_RUN;
    pump_control_ramp_step(&ctx, 500U);
    pump_adc_frame_t broken = make_nominal_frame(5U);
    broken.raw_temp = 10U; /* Open sensor (< 40 ADC counts) */
    assert(pump_protection_step(&ctx, &broken, 1U) == FAULT_SENSOR_RANGE);
    assert(ctx.state == PUMP_STATE_FAULT && !ctx.contactor_closed);
    pump_adc_frame_t nom6 = make_nominal_frame(6U);
    assert(pump_try_clear_fault(&ctx, &nom6) == true);
    printf("[PASS] Sensor wire-break rail fault caught immediately\n");

    /* 5. Dry-run cavitation grace window (1500 ms) */
    ctx.state = PUMP_STATE_RUN;
    for (int i = 0; i < 6; i++) {
        pump_control_ramp_step(&ctx, 400U);
    }
    pump_adc_frame_t dry = make_nominal_frame(7U);
    dry.raw_pressure = 120U; /* ~0.29 bar < 0.8 bar */
    assert(pump_protection_step(&ctx, &dry, 1000U) == FAULT_NONE);
    dry.dma_seq = 8U;
    assert(pump_protection_step(&ctx, &dry, 500U) == FAULT_DRY_RUN);
    assert(ctx.state == PUMP_STATE_FAULT);
    pump_adc_frame_t nom9 = make_nominal_frame(9U);
    assert(pump_try_clear_fault(&ctx, &nom9) == true);
    printf("[PASS] Dry-run cavitation grace timer verified\n");

    /* 6. DMA sequence overrun detection */
    ctx.state = PUMP_STATE_RUN;
    pump_adc_frame_t gap = make_nominal_frame(15U); /* Skipped frames 10..14 */
    assert(pump_protection_step(&ctx, &gap, 1U) == FAULT_DMA_OVERRUN);
    assert(ctx.dma_overrun_count == 5U);
    printf("[PASS] Circular DMA sequence overrun caught\n");

    /* 7. Supervisor watchdog holds off IWDG kick if any task starves */
    uint32_t alive = TASK_BIT_PROTECTION | TASK_BIT_CONTROL; /* Missing TelemetryTask */
    assert(supervisor_can_kick_iwdg(&alive, 64U) == false);
    alive |= TASK_BIT_TELEMETRY;
    assert(supervisor_can_kick_iwdg(&alive, 16U) == false); /* Low stack margin */
    assert(supervisor_can_kick_iwdg(&alive, 64U) == true && alive == 0U);
    printf("[PASS] Task starvation and low-stack IWDG holdoff verified\n");

    return 0;
}
