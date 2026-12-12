# M4-S: Renode peripheral smoke test, report (2026-12-08)

Read-only spike (brief `m4-s.md`); the writer's report as returned (condensed by the writer: the harness refused
its report file), filed by the coordinator. Working files stayed in the session's scratch folder and are not in
the repository. For the owner's ruling on the STM32 part (M4-3; ruling 3 of 2026-12-08).

## Recommendation

Target the STM32 H7 Renode reference platform for emulated mode. The gantry team's part, the NUCLEO-G474RE, has no
Renode platform in the current release.

## Setup

Renode 1.17.1+20261207git9832d72f5, Linux portable, from
`https://builds.renode.io/renode-latest.linux-portable.tar.gz` (72.8 MB); it ran with no mono or dotnet installed.
The External Control C client's five examples (run_for, gpio, adc, sysbus, spi) built clean with
`-Wall -Wextra -Werror`.

## (a) STM32 H7: `platforms/boards/stm32h7_renode_reference_platform.repl`

Exercised with a 392-byte bare-metal test firmware (not the gantry firmware).

| Peripheral | Status | Evidence |
|---|---|---|
| GPIO in and out | works | set and read through the client |
| Timer in encoder mode | works | driven through the client with 4 edges per step; CNT 0xF9C after 1000 steps |
| PWM / pulse output | works | 1601 rising edges in 25 ms seen through a client callback on the timer output |
| ADC | works | set from the client, read by firmware (0x4D7F for 999 mV, 16-bit) |
| USART both ways | works | monitor `WriteChar` in, echo out to a file backend |
| I2C controller | works | LSM6DSO WHO_AM_I read 0x6C |
| Independent watchdog | model present | not run |
| SPI controller | model present | not run |

## (b) STM32G474RE

No G4 `.repl` or board file ships with this release. A hand-written platform from generic models proved GPIO, the
encoder timer and determinism only. Missing: the G4 ADC, HRTIM, CORDIC and the RCC, PWR and FLASH stubs. USART,
I2C, SPI, PWM and ADC were not run on it. The hand-written memory map was not checked against the reference
manual.

## External Control API

Typed calls: run_for, time, GPIO get, set and callback, ADC set and get, CPU, CAN, sysbus read and write, SPI
slave callbacks, custom commands. No UART, I2C or timer-specific calls. UART input goes through monitor commands
at about 100 ms each. Encoder counts reach the firmware as GPIO edges, so the runtime must expand each tick's
count into edges.

## Serial sensors

Built-in models include LSM6DSO, LSM9DS1, LSM330, LSM303, ICM20948, ADXL345 and 372, LIS2DS12 and DW12; no MPU,
BMI or ICM-42xxx. SPI from the client works through `ExternalControlSPIPeripheral` (not run).

## Lockstep and determinism

Two fresh runs of 1000 steps of 1 ms gave an identical output hash, identical virtual time and an identical
firmware loop count. Wall time 31 to 37 ms per 1 ms step, about 30 times slower than real time; the cause was not
isolated.

## Hosts

GitHub `ubuntu-24.04` runner: not run (the portable build needed nothing installed in the container).
`windows-2022`: not run.

## Open for the transport ADR (0019) and brief R2

1. The 30 times slowdown per 1 ms step: per-call socket cost against emulation cost; it must be understood before
   committing to 1 ms lockstep runs.
2. UART input at 100 ms per monitor command is unusable per tick: a sysbus write, a custom command or a small
   Renode-side peripheral is needed.
3. I2C sensor values from outside each tick: the LSM6DSO model's registers or a client-driven peripheral.
4. The G474RE would need its platform written from the reference manual (ADC, RCC, PWR, FLASH at least).
