# MOCO_SC1 FOC Firmware

Bare-metal (CMSIS register-level, no HAL) FOC implementation for the MOCO_SC1
Rev 1.1 ESC. Every design decision traces to **MC-01** (*Field-Oriented Control of a
PMSM on the MOCO_SC1 Controller*, PDF) and the *MOCO_SC1 FOC Hardware Reference* (md).
Pinout is **definitive**, extracted from `MOCO_SC1.kicad_sch` by netlist analysis.

## Files

| File | Contents | Doc sections |
|---|---|---|
| `board_moco_sc1.h` | All hardware constants, definitive pin map, errata E1–E4, driver registers | MC-01 Table 1, App. A |
| `foc_math.h` | Clarke/Park/iPark, PI + clamping anti-windup, min-max SVPWM, circle limiter | §3, §6, §7.2 |
| `periph.c/.h` | 170 MHz clocks, GPIO, OPAMP1–3, TIM1 center-aligned + dead-time + TRGO2, ADC1/2 injected, CORDIC, SPI1, I2C2, USART1, SysTick | §4, §5, §9, App. A |
| `ma702.c/.h` | MA702 angle read (SPI1) | §5.1 |
| `stspin32g4.c/.h` | STSPIN32G4 I2C register access + init (unlock→VCC=12 V→lock) | §5.1, HWREF §2 |
| `foc_core.c/.h` | 25 kHz FOC ISR, state machine IDLE→CAL→ALIGN→RUN→FAULT, offset cal, alignment, delay comp, speed loop, protections | §5.2, §7–§9, §11 |
| `main.c` | Safety-ordered bring-up per §11, driver fault polling, heartbeat | §11 |

## Definitive pinout (from netlist)

Current sense: OPAMP1 PA1/PA3→PA2 (ADC1_IN3, phase A), OPAMP2 PA7/PC5→PA6
(ADC2_IN3, phase B), OPAMP3 PB0/PB2→PB1 (ADC1_IN12, phase C). VBUS = PA4
(ADC2_IN17). MA702 on SPI1: SCK PB3, MISO PB4, MOSI PB5, ~CS PB6. Driver +
J2 on I2C2: SDA PA8, SCL PC4 (10k pull-ups fitted). USART1: TX PA9, RX PA10.
FDCAN1: RX PA11, TX PA12. Hall header J4: PC13/14/15 (EXTI only — no timer AF).
USER_LED PA0. Motor PWM: **no GPIO** — TIM1 CH1–3/CH1N–3N are internally bonded
to the gate driver.

## Board errata found during netlist extraction

- **E1:** "SWO" net routes to PA15/J5.6, but PA15 has no SWO function (SWO=PB3,
  used as SPI_SCLK). No ITM trace available; ISR profiling uses DWT->CYCCNT.
- **E2:** PB7 carries an orphan "SDA" label with no matching SCL — left unconfigured.
- **E3:** BOOT0/PB8 strapped low via R38 10k — boots from flash (OK).
- **E4:** SCREF divider 22k/10k → 1.03 V short-circuit comparator threshold.

## Build

Self-contained CMake project (no HAL, no CubeIDE needed). Startup file,
vector table, and linker script (128K flash / 22K SRAM) are included.

```
cmake -B build -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

Outputs: `build/moco_sc1_foc.{elf,bin,hex,map}` (~28 KB flash, ~2 KB RAM).
Flash: `STM32_Programmer_CLI -c port=SWD -w build/moco_sc1_foc.hex -v -rst`
or drag the .elf into CubeProgrammer / use openocd.

CI: `.github/workflows/build.yml` builds on every push and uploads
elf/bin/hex/map as a workflow artifact (90-day retention). PWM default is
40 kHz (minimum recommended for this motor's 79 uH inductance).

## Before first power-up — non-negotiable

1. Bench supply, 0.5 A current limit, motor disconnected (MC-01 §11).
2. Verify against DS13711: the STSPIN32G4 register addresses/bit values in
   `board_moco_sc1.h` (POWMNG/LOGIC/READY/NFAULT/LOCK — marked in code) and the
   NFAULT polarity check in `drv_fault()`. POWMNG/LOGIC/STBY/RESET are
   write-protected: `drv_init()` must unlock via `DRV_REG_LOCK` before writing
   them and re-lock after, or VCC silently stays at its 10 V POR default.
3. Verify RM0440 values marked in `periph.c`: TIM1 `MMS2=0b0111` (OC4REF→TRGO2)
   and ADC `JEXTSEL=8` (TIM1_TRGO2).
4. Confirm phase order OUT1/2/3 ↔ J6/J7/J8 during open-loop test (§11.6).
5. Alignment (`FOC_ALIGN`) is commented out in `main.c` — enable it only for
   commissioning with the rotor free and unloaded, then hard-code `theta0`.

## Not yet implemented (marked TODO)

- FDCAN1 message RAM init + command/telemetry protocol (pins configured).
- Sector-based two-phase selection at >95 % duty (reconstruction hook is in
  the ISR; required before high-speed operation, MC-01 §4.2).
- Parameter identification routines (§10) — run manually via debugger for now,
  then update `MOT_R_OHM`, `MOT_L_H`, `MOT_LAMBDA_WB`.
