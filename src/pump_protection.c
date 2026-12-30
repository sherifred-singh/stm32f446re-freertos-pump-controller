#include "pump_protection.h"
#include <stddef.h>

static bool is_raw_in_range(uint16_t raw)
{
    return (raw >= PUMP_ADC_RAIL_MIN) && (raw <= PUMP_ADC_RAIL_MAX);
}

static void latch_fault(pump_ctx_t *ctx, pump_fault_t fault)
{
    ctx->state = PUMP_STATE_FAULT;
    ctx->active_fault = fault;
    ctx->actual_duty_permille = 0U;
    ctx->contactor_closed = false;
}

void pump_ctx_init(pump_ctx_t *ctx)
{
    if (ctx == NULL) return;
    ctx->state = PUMP_STATE_STOPPED;
    ctx->active_fault = FAULT_NONE;
    ctx->units.current_ma = 0U;
    ctx->units.temp_c10 = 250;
    ctx->units.pressure_mbar = 0U;
    ctx->target_duty_permille = 0U;
    ctx->actual_duty_permille = 0U;
    ctx->contactor_closed = false;
    ctx->last_dma_seq = 0U;
    ctx->dma_overrun_count = 0U;
    ctx->deadline_miss_count = 0U;
    ctx->overcur_streak = 0U;
    ctx->overtemp_streak = 0U;
    ctx->dryrun_elapsed_ms = 0U;
}

pump_eng_units_t pump_scale_adc(const pump_adc_frame_t *raw)
{
    pump_eng_units_t u = { 0U, 250, 0U };
    if (raw == NULL) return u;

    /* 0..4095 -> 0..30000 mA */
    u.current_ma = ((uint32_t)raw->raw_current * 30000UL) / 4095UL;
    /* 0..4095 -> -20.0 C .. +130.0 C (span 1500 tenths of degC) */
    u.temp_c10 = (int16_t)(((int32_t)raw->raw_temp * 1500L) / 4095L - 200L);
    /* 0..4095 -> 0..10000 mbar */
    u.pressure_mbar = ((uint32_t)raw->raw_pressure * 10000UL) / 4095UL;
    return u;
}

pump_fault_t pump_protection_step(pump_ctx_t *ctx,
                                  const pump_adc_frame_t *raw,
                                  uint32_t dt_ms)
{
    if (ctx == NULL || raw == NULL) {
        return FAULT_SENSOR_RANGE;
    }

    /* Check DMA sequence continuity */
    if (ctx->last_dma_seq != 0U && raw->dma_seq > (ctx->last_dma_seq + 1U)) {
        ctx->dma_overrun_count += (raw->dma_seq - ctx->last_dma_seq - 1U);
        if (ctx->dma_overrun_count >= 3U) {
            latch_fault(ctx, FAULT_DMA_OVERRUN);
            return ctx->active_fault;
        }
    }
    ctx->last_dma_seq = raw->dma_seq;

    ctx->units = pump_scale_adc(raw);

    if (ctx->state == PUMP_STATE_FAULT) {
        ctx->actual_duty_permille = 0U;
        ctx->contactor_closed = false;
        return ctx->active_fault;
    }

    /* 1. Sensor wire-break or short-to-rail detection */
    if (!is_raw_in_range(raw->raw_current) ||
        !is_raw_in_range(raw->raw_temp) ||
        !is_raw_in_range(raw->raw_pressure)) {
        latch_fault(ctx, FAULT_SENSOR_RANGE);
        return ctx->active_fault;
    }

    /* 2. Motor overcurrent (deglitched across 3 consecutive samples) */
    if (ctx->units.current_ma > PUMP_TRIP_CURRENT_MA) {
        ctx->overcur_streak++;
        if (ctx->overcur_streak >= PUMP_OVERCUR_DEGLITCH) {
            latch_fault(ctx, FAULT_OVERCURRENT);
            return ctx->active_fault;
        }
    } else {
        ctx->overcur_streak = 0U;
    }

    /* 3. Bearing overtemperature */
    if (ctx->units.temp_c10 > PUMP_TRIP_TEMP_C10) {
        ctx->overtemp_streak++;
        if (ctx->overtemp_streak >= PUMP_OVERTEMP_DEGLITCH) {
            latch_fault(ctx, FAULT_OVERTEMP);
            return ctx->active_fault;
        }
    } else {
        ctx->overtemp_streak = 0U;
    }

    /* 4. Dry-run cavitation while pump is commanded active */
    if (ctx->state == PUMP_STATE_RUN &&
        ctx->actual_duty_permille > PUMP_DRYRUN_MIN_DUTY &&
        ctx->units.pressure_mbar < PUMP_DRYRUN_PRESS_MBAR) {
        ctx->dryrun_elapsed_ms += dt_ms;
        if (ctx->dryrun_elapsed_ms >= PUMP_DRYRUN_GRACE_MS) {
            latch_fault(ctx, FAULT_DRY_RUN);
            return ctx->active_fault;
        }
    } else {
        ctx->dryrun_elapsed_ms = 0U;
    }

    return FAULT_NONE;
}

void pump_control_ramp_step(pump_ctx_t *ctx, uint16_t requested_duty_permille)
{
    if (ctx == NULL) return;
    if (requested_duty_permille > 1000U) {
        requested_duty_permille = 1000U;
    }

    if (ctx->state != PUMP_STATE_RUN) {
        ctx->target_duty_permille = 0U;
        ctx->actual_duty_permille = 0U;
        ctx->contactor_closed = false;
        return;
    }

    ctx->contactor_closed = true;
    ctx->target_duty_permille = requested_duty_permille;

    if (ctx->actual_duty_permille + PUMP_RAMP_STEP_PERMILLE <= requested_duty_permille) {
        ctx->actual_duty_permille += PUMP_RAMP_STEP_PERMILLE;
    } else if (ctx->actual_duty_permille > requested_duty_permille + PUMP_RAMP_STEP_PERMILLE) {
        ctx->actual_duty_permille -= PUMP_RAMP_STEP_PERMILLE;
    } else {
        ctx->actual_duty_permille = requested_duty_permille;
    }
}

bool pump_try_clear_fault(pump_ctx_t *ctx, const pump_adc_frame_t *raw)
{
    if (ctx == NULL || raw == NULL || ctx->state != PUMP_STATE_FAULT) {
        return false;
    }
    if (!is_raw_in_range(raw->raw_current) ||
        !is_raw_in_range(raw->raw_temp) ||
        !is_raw_in_range(raw->raw_pressure)) {
        return false;
    }
    pump_eng_units_t u = pump_scale_adc(raw);
    if (u.current_ma > PUMP_TRIP_CURRENT_MA || u.temp_c10 > PUMP_TRIP_TEMP_C10) {
        return false;
    }

    ctx->active_fault = FAULT_NONE;
    ctx->state = PUMP_STATE_STOPPED;
    ctx->overcur_streak = 0U;
    ctx->overtemp_streak = 0U;
    ctx->dryrun_elapsed_ms = 0U;
    ctx->dma_overrun_count = 0U;
    ctx->last_dma_seq = raw->dma_seq;
    return true;
}

void pump_trip_estop(pump_ctx_t *ctx)
{
    if (ctx == NULL) return;
    latch_fault(ctx, FAULT_ESTOP);
}

bool supervisor_can_kick_iwdg(uint32_t *alive_mask, uint32_t min_free_stack_words)
{
    if (alive_mask == NULL || min_free_stack_words < 24U) {
        return false;
    }
    if ((*alive_mask & TASK_ALL_ALIVE_MASK) != TASK_ALL_ALIVE_MASK) {
        return false;
    }
    *alive_mask = 0U;
    return true;
}
