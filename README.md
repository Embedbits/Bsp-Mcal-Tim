# 🕒 TIM module

This repository provides the **MCAL (Microcontroller Abstraction Layer)** driver for **timer peripherals** (`TIMx`) used in **STM32 microcontrollers**.  
It offers a unified and portable interface for working with all general-purpose, basic, and advanced timers across different STM32 families.

Each STM32 family is supported in a **dedicated branch** of this repository:
- `STM32C0`
- `STM32G4`
- `STM32U5`
- `STM32L4`
- `STM32H5`
- and others as needed.

---

## 📘 Overview

The **TIM MCAL driver** abstracts the STM32 timer peripherals into a consistent, hardware-independent interface.  
It enables initialization, configuration, and runtime control of all timer channels and modes, such as:
- Input Capture / Output Compare  
- PWM Generation  
- One-pulse and Time-base operation  
- Encoder mode  
- DMA and interrupt-based operation  

All hardware-specific configurations (RCC setup, GPIO alternate functions, interrupt handling, etc.) are handled **internally** by this module.

> ✅ The user **does not need to include or use** any additional modules such as RCC, GPIO, or NVIC drivers.  
> Everything required for the timers to function is already included and automatically initialized by the TIM module.

---

## 🧩 Architecture

The architecture follows the standard MCAL layering used across all STM32 MCAL repositories:

```
┌────────────────────────────┐
│        Application         │
└────────────┬───────────────┘
             │
┌────────────▼───────────────┐
│           HAL              │
│(Hardware Abstraction Layer)│
└────────────┬───────────────┘
┌────────────▼───────────────┐
│       MCAL - Tim           │
│       ├── Tim_Port.h       │  
│       ├── Tim_Types.h      │  
│       └── Tim.c/.h         │  
└────────────┬───────────────┘
             │
┌────────────▼───────────────┐
│           RAL              │
│(Register Abstraction Layer)│
└────────────────────────────┘
```

---

## 🧠 Usage Guidelines

The user shall **only** interact with the following two public headers:

| File | Purpose |
|------|----------|
| `Tim_Port.h` | Contains all public API functions to control timers (init, start, stop, set duty cycle, read counter, etc.) |
| `Tim_Types.h` | Contains type definitions and enumerations used in the API (timer IDs, channel numbers, configuration structs, etc.) |

Everything else — configuration files, static tables, helper functions — is **internal** and must not be accessed directly.

---

## 🔧 STM32C0 specifics

- Public interface of the STM32H5 module, implementation based on the STM32G4 module (RM0490).
- Timers: TIM1 (advanced, 6 channels, complementary outputs CH1N - CH3N, break and break 2),
  TIM2 (32-bit, 4 channels, STM32C051 / C071 / C091 / C092), TIM3 (16-bit, 4 channels), TIM14
  (1 channel, no master / slave mode), TIM15 (2 channels, CH1N, break, STM32C091 / C092), TIM16 /
  TIM17 (1 channel, CH1N, break). STM32C0 has no basic timer (TIM6 / TIM7). Pin and peripheral
  enumerations of TIM2 / TIM15 exist only on the devices with the timer.
- Pin enumerations (`TIM_<n>_CH<k>_P<x><y>`, `..._CH<k>N_...`, `..._BKIN_...`, `..._BKIN2_...`,
  `..._ETR_...`) are generated from the STM32CubeMX database - pins missing on some device lines
  are guarded by the device line.
- NVIC lines: TIM1 break / update / trigger / commutation share the line `TIM1_BRK_UP_TRG_COM`
  (one handler processes the three interrupt groups), TIM1 capture / compare has `TIM1_CC`, every
  other timer has its own global line. No line is shared with another peripheral. Priority 0 - 3
  (Cortex-M0+); the handlers end without DSB - the Cortex-M0+ has no erratum 838869.
- DMA requests are routed by DMAMUX1 (Dma module), register addresses for DMA transfers are
  provided by `Tim_Get_DmaRegAddr()`. TIM14 has no DMA request (RM0490: TIM14_DIER has no DMA
  enable bit, DMAMUX has no TIM14 input - `IS_TIM_DMA_CC_INSTANCE` of the CMSIS header lists TIM14),
  `Tim_Set_DmaRequestActive()` refuses it. DMA burst: 1 - 18 transfers, no burst source selection
  (DBSS) - the burst is executed by any enabled DMA request of the timer, `burstSource` of
  `Tim_Set_DmaBurst()` is only validated; base registers TIMx_DTR2 / TIMx_ECR / TIMx_OR1 do not
  exist and are refused.
- Input selection (TIMx_TISEL) exists on every timer (RM0490); `IS_TIM_TISEL_INSTANCE` of the CMSIS
  header lacks TIM1 - TIM3, whose only item is the channel pin.
- Dead-time: one DTG field for both edges - `Tim_Set_DeadTime()` refuses a rising and falling
  dead-time that give different generator values.
- Features of the STM32H5 interface not available on STM32C0 (the functions return error):
  dithering, encoder index / direction / error interrupts, encoder modes X1 / clock plus direction
  / directional clock, pulse on compare and direction output modes, CH4N, asymmetric dead-time,
  combined gated + reset slave mode, encoder clock on TRGO.
- Device errata (ES0568 / ES0569 / ES0618 / ES0624 / ES0625 section 2.6, no workaround in the
  module - the application shall avoid the configurations):
  - 2.6.1 one-pulse mode trigger not detected in master-slave reset + trigger configuration - keep
    the master / slave mode (`Tim_Set_MasterSlaveModeActive()`, MSM) inactive unless cycle-accurate
    synchronization is required,
  - 2.6.2 consecutive compare event missed when CCR changes ARR -> 0 (edge-aligned) or at the crest
    / valley (center-aligned) - single-cycle pulses in toggle mode,
  - 2.6.3 output compare clear (ocref_clr) not working with external counter reset (reset, reset +
    trigger slave modes),
  - 2.6.4 bidirectional break / break 2 not working with pulses shorter than two kernel clock
    periods (STM32C051 / C071 / C091 / C092).

---

## 🔗 Trigger inputs and ETR sources

The trigger input of the slave mode controller / external clock mode 1 (`tim_ExtClkSource_t`, used by
`Tim_Set_SlaveMode()`, `Tim_Set_ClockSource()` and the members `ExtClockSource` / `SlaveTriggerInput` of
`tim_PeriphConfig_t`) is a list of the valid items of every timer, so a connection that the hardware does
not have cannot be selected:

- `TIM_TRIGGER_INPUT_<slave>_ITR<n>_<master timer>_<signal>` - internal trigger input named by the slave timer,
  the input and the master timer signal behind it (e.g. `TIM_TRIGGER_INPUT_TIM3_ITR1_TIM2_TRGO`),
- `TIM_TRIGGER_INPUT_<timer>_TI1F_ED` / `_TI1FP1` / `_TI2FP2` / `_ETRF` - inputs of the timer itself (`_ETRF` only
  on the timers with the ETR input),
- `TIM_TRIGGER_INPUT_UNUSED` - unused trigger input; an item of another timer is refused by the functions.

The connections come from the tables "TIMx internal trigger connection" of the reference manual (RM0490): an item is
active exactly on the device lines where the manual has the connection and the master exists (e.g. TIM1 ITR0 = TIM15
TRGO only on STM32C091 / C092, TIM1 ITR3 = TIM17 OC1, TIM3 ITR3 = TIM14 OC1; TIM15 has no ETRF).

The source of the external trigger input (`tim_EtrSource_t`, `Tim_Set_EtrSource()`) is a list in the same way:
`TIM_ETR_SOURCE_<timer>_PIN` (the ETR pin) and `TIM_ETR_SOURCE_<timer>_<signal>` from the tables "Interconnect to the
tim_etr input multiplexer" of RM0490: TIM1 ADC1 analog watchdogs 1 - 3, TIM2 LSE / MCO / MCO2; TIM3 has the pin only.

The source of a timer channel input (`tim_InputSource_t`, `Tim_Set_InputSource()` / `Tim_Get_InputSource()`) is a list
in the same way: `TIM_INPUT_SOURCE_<timer>_CH<n>_PIN` (the channel input pin) and
`TIM_INPUT_SOURCE_<timer>_CH<n>_<signal>` (e.g. `TIM_INPUT_SOURCE_TIM16_CH1_LSI`) from the tables "Interconnect to the
tim_tiX input multiplexer" of RM0490 (TIM14 RTC clock / HSE / 32 / MCO / MCO2, TIM15 TIM2 / TIM3 inputs, TIM16 LSI /
LSE / MCO2, TIM17 HSE / 32 / MCO / MCO2 and HSIUSB48 / 256 only on STM32C071). The functions refuse an item of another
timer or channel.

---

## ⚙️ Typical Usage Example

```c
#include "Tim_Port.h"

int main(void)
{
    // Initialize timer TIM2 for PWM mode on channel 1
    tim_PeriphConfig_t pwmConfig = 
    {
        .PeriphId               = TIM_PERIPH_1;
        .ClockSource            = TIM_CLOCKSOURCE_INT_CLK;
        .SlaveMode              = TIM_SLAVE_MODE_DISABLE;
        .TimerFrequency         = 10000000u;
        .AutoreloadPreloadState = TIM_FUNCTION_INACTIVE;
        .UpdateEventState       = TIM_FUNCTION_ACTIVE;
        .CounterDirection       = TIM_COUNTER_DIR_UP;
        ...
    };

    Tim_Init(&pwmConfig);
    Tim_Start(TIM_PERIPH_1);

    while (1)
    {
        // Change duty cycle dynamically
        Tim_Set_PwmMode_DutyCycle(TIM_PERIPH_1, TIM_CHANNEL_1, 75U);
    }
}
```

---

## 🧾 Branching Strategy

Each STM32 family has its own branch:

| Branch | Description |
|--------|--------------|
| `STM32C0` | MCAL driver for STM32C0 family |
| `STM32G4` | MCAL driver for STM32G4 family |
| `STM32U5` | MCAL driver for STM32U5 family |
| `STM32L4` | MCAL driver for STM32L4 family |
| `STM32H5` | MCAL driver for STM32H5 family |

These branches contain family-specific register definitions, channel mapping, and RCC/GPIO bindings while maintaining a common interface.

---

## 🧩 Dependencies

- **Nvic_Lib** – For core definitions and interrupt handling  
- **Rcc_Lib** – For clock definitions
- **Gpio_Lib** – For GPIO definitions
- **RAL (Register Abstraction Layer)** – Used internally to access low-level registers  

All mandatory RCC and GPIO configurations are handled internally.

---

## 🧱 Example Directory Structure

```
Tim/
├── Tim_Port.h
├── Tim_Types.h
├── Tim.c
├── Tim.h
├── CMakeLists.txt
└── README.md
```

---

## Integration Tests

`Tests/IntegrationTests` (EmBi_Platform `CMake/IntegrationTesting`, 33 test cases) need no external wiring: the output of TIM1 channel 1 (PA8, alternate function 2 - present on every STM32C0 line) is read back by the GPIO input data register. TIM3 (1 MHz, 16-bit, period 62.5 ms) is the reference time base and the master of TIM1 (ITR2 = TIM3_TRGO); every timer is stopped while the core is halted (DbgMcu module in `ItTarget_Tim.c`). They cover the time base read back, the prescaler of the first period, deinit, start / pause / stop, down-counting, the count ratio of two timers (TIM3 / TIM14), one pulse mode, the update event and flag, the UIF remapping, the update interrupt and its rate, the repetition counter, compare and software capture with the capture / compare interrupt, TIM1 clocked and started by TIM3, forced output, polarity, main output with idle level and PWM (0 / 25 / 100 %) on the pin, both interrupt lines of TIM1 (update, trigger and break on TIM1_BRK_UP_TRG_COM, capture / compare on TIM1_CC), TIM16 / TIM17 on their own lines with deinit of TIM16 keeping TIM17, the 32-bit counter of TIM2 (ignored on STM32C011 / C031) and the update interrupt of TIM15 (STM32C091 / C092 only, ignored on the other lines). The STM32G4 tests of a wired timer pair (input capture of a PWM, encoder interface) are not part of the set. The tests are compiled and linked for STM32C011x6 / C071xB / C092xC only - no STM32C0 board is available, they were never run on hardware. STM32C011x4 (16 KB flash) is too small for the test firmware (about 31 KB).

---

## 🛠 CMake Integration

1. Include `Tim_Lib` in your CMake library.
2. Include `Tim_Port.h` in your project.
3. Link against the Tim module implementation files.
4. Configure the module as needed for your hardware.

---

## License

This project is licensed under the **Creative Commons Attribution–NonCommercial 4.0 International (CC BY-NC 4.0)**.

You are free to use, modify, and share this work for **non-commercial purposes**, provided appropriate credit is given.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** — [embedbits.com](https://embedbits.com)

Contributions are welcome! Please open a pull request.

---

## 🌐 Useful Links

- [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html)
- [Azure DevOps](https://azure.microsoft.com/en-us/services/devops/)
- [Embedbits Github](https://github.com/Embedbits)
- [CC BY-NC 4.0 License](https://creativecommons.org/licenses/by-nc/4.0/)