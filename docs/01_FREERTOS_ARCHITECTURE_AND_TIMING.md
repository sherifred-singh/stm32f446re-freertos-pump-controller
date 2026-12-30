# Real-Time FreeRTOS Architecture, Timing & Fault Protection Spec

**Target MCU:** STM32F446RET6 (ARM Cortex-M4F @ 180 MHz, APB1 = 45 MHz, APB2 = 90 MHz, 512 KB Flash, 128 KB SRAM)  
**RTOS Kernel:** FreeRTOS V10.3.1 (`ARM_CM4F` FPU port, static allocation only)

---

## 1. Hardware Pin Mapping (NUCLEO-F446RE)

| Pin | Peripheral | Signal Function | Scaling / Electrical Range |
| :--- | :--- | :--- | :--- |
| **`PA0`** | `ADC1_IN0` | Motor Phase Current Sense | `0-3.3 V -> 0-30,000 mA` (Circular DMA ch 0) |
| **`PA1`** | `ADC1_IN1` | Bearing Thermal Sensor | `0-3.3 V -> -20.0 C to +130.0 C` (Circular DMA ch 1) |
| **`PA4`** | `ADC1_IN4` | Discharge Line Pressure | `0-3.3 V -> 0-10,000 mbar` (Circular DMA ch 2) |
| **`PA6`** | `TIM3_CH1` | Motor Drive PWM Output | `20 kHz` PWM, `0-1000` permille duty (`AF2`) |
| **`PB0`** | `GPIO_OUT` | Safety Contactor Relay | `1` = Energized, `0` = Safe Open (Hard trip on fault) |
| **`PA5`** | `GPIO_OUT` | Nucleo LD2 Status LED | `1 Hz` normal heartbeat / rapid toggle on fault |
| **`PC13`** | `EXTI15_10` | User Button B1 (Active Low) | Software-debounced Fault Acknowledge / Run toggle |
| **`PA2`/`PA3`** | `USART2` | ST-LINK Virtual COM UART | `115200` baud 8N1 diagnostic telemetry (`AF7`) |

---

## 2. Task Priorities, Stack Allocation & Deadlines

| Task / ISR | Priority | Cadence / Trigger | Static Stack | Critical Deadline & Safety Role |
| :--- | :---: | :--- | :---: | :--- |
| `DMA2_Stream0_IRQHandler` | IRQ Prio 6 | Circular half/full DMA | ISR MSP | Updates sequence counter; `vTaskNotifyGiveFromISR` to `ProtectionTask` |
| `EXTI15_10_IRQHandler` | IRQ Prio 7 | Falling edge `PC13` | ISR MSP | Queues `EVT_BTN_TOGGLE_RUN` via `xQueueSendFromISR` |
| **`ProtectionTask`** | **4 (Highest)** | **1 ms** (Task Notification) | 512 Words | Evaluates sensor rail bounds, overcurrent, overtemp, dry-run; cuts `PB0` + `TIM3` |
| **`ControlTask`** | **3** | **50 ms** (`vTaskDelayUntil`) | 512 Words | Ramps PWM duty smoothly; updates mutex-protected telemetry snapshot |
| **`TelemetryTask`** | **2** | **100 ms** poll / **250 ms** TX | 768 Words | Acquires state mutex, drains event queue, prints diagnostics over `USART2` |
| **`SupervisorTask`** | **1 (Lowest)** | **100 ms** (`vTaskDelayUntil`) | 384 Words | Verifies all task check-in bits & stack watermarks; feeds `IWDG` (250 ms) |

### Why Preemptive FreeRTOS Instead of a `while(1)` Superloop?
* In a superloop, slow blocking formatting over `115200` baud `USART2` (`~8-12 ms` per line) delays fault evaluation. Under preemptive FreeRTOS, `ProtectionTask` (Prio 4) immediately preempts `TelemetryTask` (Prio 2) the moment `DMA2_Stream0` notifies new samples, keeping trip latency sub-millisecond regardless of UART activity.

---

## 3. Protection Thresholds & Fault Matrix

| Fault Condition | Trip Condition | Deglitch / Grace Window | Hardware Safe Action |
| :--- | :--- | :--- | :--- |
| **Sensor Open / Short** | `raw < 40` or `raw > 4060` (any channel) | Immediate (`1` cycle) | PWM = `0%`, `PB0 = 0`, latch `FAULT_SENSOR_RANGE` |
| **Motor Overcurrent** | `current_ma > 22000` (`22.0 A`) | `3` consecutive DMA cycles | PWM = `0%`, `PB0 = 0`, latch `FAULT_OVERCURRENT` |
| **Bearing Overtemp** | `temp_c10 > 850` (`85.0 C`) | `5` consecutive cycles | PWM = `0%`, `PB0 = 0`, latch `FAULT_OVERTEMP` |
| **Dry-Run Cavitation** | `duty > 200` permille AND `pressure_mbar < 800` | `1500 ms` sustained | PWM = `0%`, `PB0 = 0`, latch `FAULT_DRY_RUN` |
| **DMA Buffer Overrun** | `(dma_seq - last_seq) > 1` | Immediate | Increment `dma_overrun_count`, latch fault on sustained overrun |
| **Task Starvation** | Any monitored task misses `250 ms` check-in | `250 ms` `IWDG` hardware window | Supervisor withholds `IWDG` kick -> clean MCU hardware reset + logs `IWDGRSTF` |

---

## 4. Incremental Commit Plan

1. **Commit 1:** Repository skeleton, CMSIS/FreeRTOS kernel vendor layout, linker script, architecture spec.
2. **Commit 2:** Static `FreeRTOSConfig.h` + core protection logic (`src/pump_protection.c`) + host edge-case test suite.
3. **Commit 3:** STM32F446RE CMSIS bare-metal peripheral drivers (180 MHz RCC, Circular ADC+DMA, TIM3 PWM, USART2, IWDG).
4. **Commit 4:** FreeRTOS task wiring (`src/main.c` + ISR handlers + static hooks + startup `.s`).
5. **Commit 5:** Dual-target `Makefile` (`arm-none-eabi-gcc` + `gcc`) and GitHub Actions CI workflow.
