#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"

#include "pump_protection.h"
#include "pump_bsp.h"
#include "stm32f4xx.h"

#include <stddef.h>

#define TASK_PRIO_SUPERVISOR       (1U)
#define TASK_PRIO_TELEMETRY        (2U)
#define TASK_PRIO_CONTROL          (3U)
#define TASK_PRIO_PROTECTION       (4U)

#define STACK_WORDS_PROTECTION     (512U)
#define STACK_WORDS_CONTROL        (512U)
#define STACK_WORDS_TELEMETRY      (768U)
#define STACK_WORDS_SUPERVISOR     (384U)

#define EVENT_QUEUE_LEN            (16U)
#define PUMP_NOMINAL_DUTY_PERMILLE (750U)
#define BTN_DEBOUNCE_TICKS         (pdMS_TO_TICKS(200U))

/* Static kernel objects (configSUPPORT_DYNAMIC_ALLOCATION == 0) */
static StaticTask_t s_idle_tcb;
static StackType_t  s_idle_stack[configMINIMAL_STACK_SIZE];

static StaticTask_t s_prot_tcb;
static StackType_t  s_prot_stack[STACK_WORDS_PROTECTION];
static TaskHandle_t s_prot_handle = NULL;

static StaticTask_t s_ctrl_tcb;
static StackType_t  s_ctrl_stack[STACK_WORDS_CONTROL];
static TaskHandle_t s_ctrl_handle = NULL;

static StaticTask_t s_telem_tcb;
static StackType_t  s_telem_stack[STACK_WORDS_TELEMETRY];
static TaskHandle_t s_telem_handle = NULL;

static StaticTask_t s_sup_tcb;
static StackType_t  s_sup_stack[STACK_WORDS_SUPERVISOR];
static TaskHandle_t s_sup_handle = NULL;

static StaticSemaphore_t s_state_mutex_buf;
static SemaphoreHandle_t s_state_mutex = NULL;

static StaticQueue_t s_event_queue_buf;
static uint8_t       s_event_queue_storage[EVENT_QUEUE_LEN * sizeof(pump_event_t)];
static QueueHandle_t s_event_queue = NULL;

/* Shared application state guarded by s_state_mutex */
static pump_ctx_t        s_pump_ctx;
static bsp_reset_cause_t s_boot_reset_cause = BSP_RST_POWER_ON;

/* Liveness bitmap updated under critical section and checked by SupervisorTask */
static volatile uint32_t s_alive_mask = 0U;
static volatile uint32_t s_last_btn_tick = 0U;
static volatile uint32_t s_isr_queue_drops = 0U;

static void mark_task_alive(uint32_t task_bit)
{
    taskENTER_CRITICAL();
    s_alive_mask |= task_bit;
    taskEXIT_CRITICAL();
}

static void apply_hardware_outputs(const pump_ctx_t *ctx)
{
    if ((ctx->state == PUMP_STATE_RUN) &&
        ctx->contactor_closed &&
        (ctx->active_fault == FAULT_NONE)) {
        bsp_contactor_set(true);
        bsp_pwm_set_permille(ctx->actual_duty_permille);
    } else {
        bsp_pwm_set_permille(0U);
        bsp_contactor_set(false);
    }
}

static const char *state_to_str(pump_state_t st)
{
    switch (st) {
        case PUMP_STATE_RUN:   return "RUN";
        case PUMP_STATE_FAULT: return "FAULT";
        case PUMP_STATE_STOPPED:
        default:               return "STOP";
    }
}

static const char *fault_to_str(pump_fault_t f)
{
    switch (f) {
        case FAULT_NONE:         return "NONE";
        case FAULT_SENSOR_RANGE: return "SENSOR_RANGE";
        case FAULT_OVERCURRENT:  return "OVERCURRENT";
        case FAULT_OVERTEMP:     return "OVERTEMP";
        case FAULT_DRY_RUN:      return "DRY_RUN";
        case FAULT_DMA_OVERRUN:  return "DMA_OVERRUN";
        case FAULT_ESTOP:
        default:                 return "ESTOP";
    }
}

static void log_event(pump_event_t evt, const pump_ctx_t *snap)
{
    const char *tag = "NONE";
    switch (evt) {
        case EVT_BTN_TOGGLE_RUN: tag = "BTN_ACK"; break;
        case EVT_FAULT_TRIPPED:  tag = "FAULT_TRIP"; break;
        case EVT_FAULT_CLEARED:  tag = "FAULT_CLR"; break;
        case EVT_QUEUE_OVERFLOW: tag = "Q_OVERFLOW"; break;
        case EVT_NONE:
        default:                 return;
    }

    bsp_uart_write_str("[EVT] ");
    bsp_uart_write_str(tag);
    bsp_uart_write_str(" st=");
    bsp_uart_write_str(state_to_str(snap->state));
    bsp_uart_write_str(" flt=");
    bsp_uart_write_str(fault_to_str(snap->active_fault));
    bsp_uart_write_str("\n");
}

static void log_telemetry_line(const pump_ctx_t *snap, TickType_t now)
{
    bsp_uart_write_str("[TEL t=");
    bsp_uart_write_u32((uint32_t)now);
    bsp_uart_write_str("ms] st=");
    bsp_uart_write_str(state_to_str(snap->state));
    bsp_uart_write_str(" flt=");
    bsp_uart_write_str(fault_to_str(snap->active_fault));
    bsp_uart_write_str(" I=");
    bsp_uart_write_u32(snap->units.current_ma);
    bsp_uart_write_str("mA T=");
    bsp_uart_write_i32((int32_t)(snap->units.temp_c10 / 10));
    bsp_uart_write_str("C P=");
    bsp_uart_write_u32(snap->units.pressure_mbar);
    bsp_uart_write_str("mbar duty=");
    bsp_uart_write_u32(snap->actual_duty_permille);
    bsp_uart_write_str("/1000 ovr=");
    bsp_uart_write_u32(snap->dma_overrun_count);
    bsp_uart_write_str("\n");
}

static void ProtectionTask(void *arg)
{
    TickType_t last_tick = xTaskGetTickCount();
    pump_fault_t prev_fault = FAULT_NONE;
    (void)arg;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5U));

        TickType_t now = xTaskGetTickCount();
        uint32_t dt_ms = (uint32_t)((now - last_tick) * portTICK_PERIOD_MS);
        if (dt_ms == 0U) {
            dt_ms = 1U;
        }
        last_tick = now;

        pump_adc_frame_t frame;
        bsp_adc_get_latest_frame(&frame);

        if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
            pump_fault_t fault = pump_protection_step(&s_pump_ctx, &frame, dt_ms);

            if ((fault != FAULT_NONE) || (s_pump_ctx.state != PUMP_STATE_RUN)) {
                apply_hardware_outputs(&s_pump_ctx);
            }

            if ((fault != FAULT_NONE) && (prev_fault == FAULT_NONE)) {
                pump_event_t evt = EVT_FAULT_TRIPPED;
                (void)xQueueSend(s_event_queue, &evt, 0U);
            }
            prev_fault = fault;
            (void)xSemaphoreGive(s_state_mutex);
        }

        mark_task_alive(TASK_BIT_PROTECTION);
    }
}

static void ControlTask(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t led_div = 0U;
    (void)arg;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50U));

        pump_state_t st = PUMP_STATE_STOPPED;
        if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
            uint16_t cmd_duty = (s_pump_ctx.state == PUMP_STATE_RUN)
                                    ? PUMP_NOMINAL_DUTY_PERMILLE
                                    : 0U;
            pump_control_ramp_step(&s_pump_ctx, cmd_duty);
            apply_hardware_outputs(&s_pump_ctx);
            st = s_pump_ctx.state;
            (void)xSemaphoreGive(s_state_mutex);
        }

        /* Fault: rapid 10 Hz LED toggle; Normal RUN/STOP: 1 Hz heartbeat */
        led_div++;
        if (st == PUMP_STATE_FAULT) {
            bsp_led_toggle();
        } else if (led_div >= 10U) {
            bsp_led_toggle();
            led_div = 0U;
        }

        mark_task_alive(TASK_BIT_CONTROL);
    }
}

static void TelemetryTask(void *arg)
{
    TickType_t last_log_tick = xTaskGetTickCount();
    (void)arg;

    bsp_uart_write_str("\n=== STM32F446RE Industrial Pump Controller Ready (rst=");
    bsp_uart_write_str(bsp_reset_cause_str(s_boot_reset_cause));
    bsp_uart_write_str(") ===\n");

    for (;;) {
        pump_event_t evt = EVT_NONE;
        if (xQueueReceive(s_event_queue, &evt, pdMS_TO_TICKS(100U)) == pdTRUE) {
            pump_ctx_t snap;
            bool have_snap = false;
            if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
                if (evt == EVT_BTN_TOGGLE_RUN) {
                    pump_adc_frame_t raw;
                    bsp_adc_get_latest_frame(&raw);

                    if (s_pump_ctx.state == PUMP_STATE_FAULT) {
                        if (pump_try_clear_fault(&s_pump_ctx, &raw)) {
                            evt = EVT_FAULT_CLEARED;
                        }
                    } else if (s_pump_ctx.state == PUMP_STATE_STOPPED) {
                        s_pump_ctx.state = PUMP_STATE_RUN;
                    } else {
                        s_pump_ctx.state = PUMP_STATE_STOPPED;
                    }
                    apply_hardware_outputs(&s_pump_ctx);
                }
                snap = s_pump_ctx;
                have_snap = true;
                (void)xSemaphoreGive(s_state_mutex);
            }
            if (have_snap) {
                log_event(evt, &snap);
            }
        }

        uint32_t drops = 0U;
        taskENTER_CRITICAL();
        if (s_isr_queue_drops > 0U) {
            drops = s_isr_queue_drops;
            s_isr_queue_drops = 0U;
        }
        taskEXIT_CRITICAL();
        if (drops > 0U) {
            bsp_uart_write_str("[EVT] Q_OVERFLOW drops=");
            bsp_uart_write_u32(drops);
            bsp_uart_write_str("\n");
        }

        TickType_t now = xTaskGetTickCount();
        if ((now - last_log_tick) >= pdMS_TO_TICKS(250U)) {
            pump_ctx_t snap;
            bool have_snap = false;
            last_log_tick = now;
            if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
                snap = s_pump_ctx;
                have_snap = true;
                (void)xSemaphoreGive(s_state_mutex);
            }
            if (have_snap) {
                log_telemetry_line(&snap, now);
            }
        }

        mark_task_alive(TASK_BIT_TELEMETRY);
    }
}

static void SupervisorTask(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)arg;

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100U));

        UBaseType_t wm_prot  = uxTaskGetStackHighWaterMark(s_prot_handle);
        UBaseType_t wm_ctrl  = uxTaskGetStackHighWaterMark(s_ctrl_handle);
        UBaseType_t wm_telem = uxTaskGetStackHighWaterMark(s_telem_handle);
        UBaseType_t wm_sup   = uxTaskGetStackHighWaterMark(s_sup_handle);

        UBaseType_t min_wm = wm_prot;
        if (wm_ctrl < min_wm)  min_wm = wm_ctrl;
        if (wm_telem < min_wm) min_wm = wm_telem;
        if (wm_sup < min_wm)   min_wm = wm_sup;

        taskENTER_CRITICAL();
        uint32_t alive_copy = s_alive_mask;
        if (supervisor_can_kick_iwdg(&alive_copy, (uint32_t)min_wm)) {
            s_alive_mask = alive_copy;
            taskEXIT_CRITICAL();
            bsp_iwdg_kick();
        } else {
            taskEXIT_CRITICAL();
        }
    }
}

/* ---------------- Hardware Interrupt Service Routines ---------------- */

void DMA2_Stream0_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;

    if (bsp_adc_dma_irq_process() && (s_prot_handle != NULL)) {
        vTaskNotifyGiveFromISR(s_prot_handle, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

void EXTI15_10_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;

    if ((EXTI->PR & (1UL << 13U)) != 0U) {
        EXTI->PR = (1UL << 13U);

        TickType_t now = xTaskGetTickCountFromISR();
        if ((uint32_t)(now - s_last_btn_tick) >= BTN_DEBOUNCE_TICKS) {
            s_last_btn_tick = (uint32_t)now;
            if (s_event_queue != NULL) {
                pump_event_t evt = EVT_BTN_TOGGLE_RUN;
                if (xQueueSendFromISR(s_event_queue, &evt, &woken) != pdPASS) {
                    s_isr_queue_drops++;
                }
            }
        }
    }
    portYIELD_FROM_ISR(woken);
}

/* ---------------- Required Static FreeRTOS Callbacks ---------------- */

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize)
{
    *ppxIdleTaskTCBBuffer = &s_idle_tcb;
    *ppxIdleTaskStackBuffer = s_idle_stack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    bsp_pwm_set_permille(0U);
    bsp_contactor_set(false);
    __disable_irq();
    for (;;) {
    }
}

void vPumpAssertFailed(void)
{
    bsp_pwm_set_permille(0U);
    bsp_contactor_set(false);
    __disable_irq();
    for (;;) {
    }
}

int main(void)
{
    /* Match Cortex-M4 FreeRTOS requirement: 4 preemption priority bits, 0 subpriority */
    NVIC_SetPriorityGrouping(3U);

    s_boot_reset_cause = bsp_read_and_clear_reset_cause();
    bsp_rcc_init_180mhz();
    bsp_gpio_pwm_init();
    bsp_uart_init(115200UL);

    pump_ctx_init(&s_pump_ctx);

    s_state_mutex = xSemaphoreCreateMutexStatic(&s_state_mutex_buf);
    s_event_queue = xQueueCreateStatic(EVENT_QUEUE_LEN,
                                       sizeof(pump_event_t),
                                       s_event_queue_storage,
                                       &s_event_queue_buf);
    configASSERT(s_state_mutex != NULL);
    configASSERT(s_event_queue != NULL);

    s_prot_handle = xTaskCreateStatic(ProtectionTask,
                                      "Protection",
                                      STACK_WORDS_PROTECTION,
                                      NULL,
                                      TASK_PRIO_PROTECTION,
                                      s_prot_stack,
                                      &s_prot_tcb);
    s_ctrl_handle = xTaskCreateStatic(ControlTask,
                                      "Control",
                                      STACK_WORDS_CONTROL,
                                      NULL,
                                      TASK_PRIO_CONTROL,
                                      s_ctrl_stack,
                                      &s_ctrl_tcb);
    s_telem_handle = xTaskCreateStatic(TelemetryTask,
                                       "Telemetry",
                                       STACK_WORDS_TELEMETRY,
                                       NULL,
                                       TASK_PRIO_TELEMETRY,
                                       s_telem_stack,
                                       &s_telem_tcb);
    s_sup_handle = xTaskCreateStatic(SupervisorTask,
                                     "Supervisor",
                                     STACK_WORDS_SUPERVISOR,
                                     NULL,
                                     TASK_PRIO_SUPERVISOR,
                                     s_sup_stack,
                                     &s_sup_tcb);
    configASSERT(s_prot_handle != NULL);
    configASSERT(s_ctrl_handle != NULL);
    configASSERT(s_telem_handle != NULL);
    configASSERT(s_sup_handle != NULL);

    bsp_adc_dma_init();
    bsp_iwdg_init_250ms();

    vTaskStartScheduler();

    /* Should never reach here under normal RTOS operation */
    vPumpAssertFailed();
    return 0;
}
