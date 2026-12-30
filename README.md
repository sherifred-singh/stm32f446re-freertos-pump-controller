# STM32F446RE Real-Time FreeRTOS Industrial Pump Controller

Deterministic **FreeRTOS V10.3.1 (Static-Allocation Only)** industrial pump monitoring, variable-speed PWM control, and fault protection firmware running on **STM32 NUCLEO-F446RE (ARM Cortex-M4 @ 180 MHz)**.

> Built purely with CMSIS register drivers + FreeRTOS kernel (zero dynamic `malloc()` heap, zero HAL bloat, deliberately excluding CAN to isolate real-time RTOS scheduling & fault timing).

---

## Real-Time Task & IPC Architecture

```text
  ADC1 (PA0 Current, PA1 Temp, PA4 Pressure)
       |
       v  [DMA2 Stream 0 Circular Ping-Pong]
  DMA2_Stream0_IRQHandler ---> vTaskNotifyGiveFromISR() ---> ProtectionTask (Prio 4, ~1ms)
                                                               | [Trips TIM3 PWM + PB0 Contactor]
  EXTI13 Button (E-Stop/Ack) -> xQueueSendFromISR() ---------> +
                                                               |
  ControlTask (Prio 3, 50ms) <---- xTelemetryMutex (Priority Inheritance) ----> TelemetryTask (Prio 2, 250ms) -> USART2
       |                                                                             |
       +------------------------------> SupervisorTask (Prio 1, 100ms) <-------------+
                                               |
                                               v  [Alive Bitmap + Stack Watermark]
                                         IWDG Watchdog (250 ms)
```

---

## Key Engineering Highlights
- **Zero-Heap Determinism:** `configSUPPORT_STATIC_ALLOCATION = 1`, `configSUPPORT_DYNAMIC_ALLOCATION = 0` with explicit static TCBs, stacks, queue storage, and stack overflow hook (`configCHECK_FOR_STACK_OVERFLOW = 2`).
- **Interrupt-to-Task Fast Path:** `DMA2_Stream0_IRQHandler` signals `ProtectionTask` via direct FreeRTOS Task Notification (`vTaskNotifyGiveFromISR`), bypassing heavy queue copies for millisecond-class overcurrent/overtemp shutdowns.
- **Priority Inversion Prevention:** Shared telemetry snapshot uses a FreeRTOS **Mutex** (enabling Priority Inheritance) instead of a binary semaphore.
- **Circular DMA Overrun & Sensor Fault Guards:** Sequence mismatch detection flags stalled tasks; out-of-range ADC rail checks (`< 40` or `> 4060` counts) detect open/shorted sensor wiring immediately.
- **Task-Aware Watchdog Supervision:** `SupervisorTask` feeds the `250 ms` `IWDG` only after every active task checks in (`TASK_BIT_PROTECTION | TASK_BIT_CONTROL | TASK_BIT_TELEMETRY`) and captures `RCC->CSR` reset flags on boot.

---

## Build & Verify

### 1. Run Host C99 Safety & RTOS Edge-Case Unit Tests
```bash
make test
```

### 2. Cross-Compile STM32F446RE Firmware (`.elf`, `.hex`, `.bin`)
```bash
make all
```

See [docs/01_FREERTOS_ARCHITECTURE_AND_TIMING.md](docs/01_FREERTOS_ARCHITECTURE_AND_TIMING.md) for pin mappings, task budgets, and failure test coverage.
