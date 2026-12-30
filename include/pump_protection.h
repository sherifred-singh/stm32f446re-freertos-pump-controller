#ifndef PUMP_PROTECTION_H
#define PUMP_PROTECTION_H

#include <stdbool.h>
#include <stdint.h>

#define PUMP_ADC_RAIL_MIN         40U
#define PUMP_ADC_RAIL_MAX         4060U
#define PUMP_TRIP_CURRENT_MA      22000U
#define PUMP_TRIP_TEMP_C10        850
#define PUMP_DRYRUN_PRESS_MBAR    800U
#define PUMP_DRYRUN_MIN_DUTY      200U
#define PUMP_DRYRUN_GRACE_MS      1500U
#define PUMP_OVERCUR_DEGLITCH     3U
#define PUMP_OVERTEMP_DEGLITCH    5U
#define PUMP_RAMP_STEP_PERMILLE   50U

#define TASK_BIT_PROTECTION       (1U << 0)
#define TASK_BIT_CONTROL          (1U << 1)
#define TASK_BIT_TELEMETRY        (1U << 2)
#define TASK_ALL_ALIVE_MASK       (TASK_BIT_PROTECTION | TASK_BIT_CONTROL | TASK_BIT_TELEMETRY)

typedef enum {
    PUMP_STATE_STOPPED = 0,
    PUMP_STATE_RUN     = 1,
    PUMP_STATE_FAULT   = 2
} pump_state_t;

typedef enum {
    FAULT_NONE         = 0,
    FAULT_SENSOR_RANGE = 1,
    FAULT_OVERCURRENT  = 2,
    FAULT_OVERTEMP     = 3,
    FAULT_DRY_RUN      = 4,
    FAULT_DMA_OVERRUN  = 5,
    FAULT_ESTOP        = 6
} pump_fault_t;

typedef enum {
    EVT_NONE           = 0,
    EVT_BTN_TOGGLE_RUN = 1,
    EVT_FAULT_TRIPPED  = 2,
    EVT_FAULT_CLEARED  = 3,
    EVT_QUEUE_OVERFLOW = 4
} pump_event_t;

typedef struct {
    uint16_t raw_current;
    uint16_t raw_temp;
    uint16_t raw_pressure;
    uint32_t dma_seq;
} pump_adc_frame_t;

typedef struct {
    uint32_t current_ma;
    int16_t  temp_c10;
    uint32_t pressure_mbar;
} pump_eng_units_t;

typedef struct {
    pump_state_t     state;
    pump_fault_t     active_fault;
    pump_eng_units_t units;
    uint16_t         target_duty_permille;
    uint16_t         actual_duty_permille;
    bool             contactor_closed;
    uint32_t         last_dma_seq;
    uint32_t         dma_overrun_count;
    uint32_t         deadline_miss_count;
    uint8_t          overcur_streak;
    uint8_t          overtemp_streak;
    uint32_t         dryrun_elapsed_ms;
} pump_ctx_t;

/** Initialize pump protection and control context cleanly. */
void pump_ctx_init(pump_ctx_t *ctx);

/** Convert raw 12-bit ADC readings (0..4095) into engineering units. */
pump_eng_units_t pump_scale_adc(const pump_adc_frame_t *raw);

/** Execute 1 protection cycle using latest DMA sample and elapsed dt_ms. */
pump_fault_t pump_protection_step(pump_ctx_t *ctx,
                                  const pump_adc_frame_t *raw,
                                  uint32_t dt_ms);

/** Advance soft-start PWM ramp toward target_duty_permille (50 ms control tick). */
void pump_control_ramp_step(pump_ctx_t *ctx, uint16_t requested_duty_permille);

/** Attempt to latch OFF fault and transition back to STOPPED when sensors are safe. */
bool pump_try_clear_fault(pump_ctx_t *ctx, const pump_adc_frame_t *raw);

/** Trigger manual run/stop toggle or hardware E-Stop. */
void pump_trip_estop(pump_ctx_t *ctx);

/** Supervisor health check: returns true only if all monitored tasks checked in & stack healthy. */
bool supervisor_can_kick_iwdg(uint32_t *alive_mask, uint32_t min_free_stack_words);

#endif /* PUMP_PROTECTION_H */
