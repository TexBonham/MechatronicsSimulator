# M4-S: Renode peripheral smoke test (read-only)

Agent: firmware-builder (Sonnet). Read-only for the repository: change no tracked file, make no commit. Work in a
scratch folder outside the repository (`/home/user/scratch-06-s/`). Read first: root `CLAUDE.md` (tables),
`core/controller/CLAUDE.md`, `chips/README.md`, `chips/stm32_placeholder/chip.yaml`, `board_interface/mechsim_board.h`,
spec rows CTL-008 to CTL-010, CTL-015 to CTL-017, CTL-019, CTL-022 (`docs/spec/ctl.md`), ruling C6
(`docs/rulings/2026-11-02-planning-rulings.md`), ruling M4-3 (`docs/queue.md`, search "M4-3"). Call cap 60.
Network access is unrestricted; install what you need with apt or by download (Renode portable, `gcc-arm-none-eabi`).

## Question

Can Renode run the gantry's firmware in lockstep with the kernel, and on which STM32 part? Two candidates, test both
(owner ruling 2026-12-08): (a) an STM32 H7 Nucleo on Antmicro's Renode reference platform (M4-3); (b) the gantry
team's part, NUCLEO-G474RE (STM32G474RE).

## What to establish, per part

1. Platform: which `.repl` platform and board files ship with the current Renode release for the part (path, Renode
   version, download URL and size); if none, the nearest and what is missing.
2. Peripheral models the gantry needs, each as present / partial / absent with the model's class or file and what you
   exercised: GPIO in and out; timer in encoder mode (quadrature counting); timer PWM or pulse output (step pulses);
   ADC (a value set from outside is read by firmware); USART both ways; independent watchdog; I2C controller; SPI
   controller.
3. External Control API (`tools/external_control_client` in the Renode tree; ruling C6 favours it): build the C
   client; list the calls it offers (run-for, get-time, GPIO get and set, ADC channel set, and anything for sysbus
   or peripherals); run its examples against each platform. State exactly which of the peripherals in 2 can be driven
   or read per tick through it, and for each that cannot, what the alternative is (a Renode Python peripheral, a
   monitor command over the same socket, pyrenode3).
4. Serial sensors: how a value computed outside Renode each tick can reach firmware over I2C or SPI (a built-in sensor
   model whose registers the client can set; a Python peripheral; other). List Renode's built-in IMU-class sensor
   models (for example LSM6DSO, ICM, BMI, MPU families) with their bus.
5. Lockstep and determinism: with a small firmware image (build one with `arm-none-eabi-gcc`, or use a prebuilt
   Zephyr or vendor sample for the board; say which), run 1000 steps of 1 ms virtual time through the client, setting
   one GPIO input and reading one output each step; repeat the run and compare every output and the virtual time
   (identical or not); report the wall time per 1 ms step.
6. Hosts: does the same setup install on a GitHub `ubuntu-24.04` runner (download time, dependencies such as mono or
   dotnet) and on `windows-2022` (from Renode's documentation only; do not guess).

## Report

Write the full report to `/tmp/claude-0/s/701120927851/scratchpad/reports/report-s.md`: one table per part
(peripheral, status, evidence), the External Control call list, the serial-sensor answer, the determinism result with
numbers, the host notes, every command you ran that a later brief must repeat, and a recommendation: which part
emulated mode should target and what would have to be written for the other. Mark anything you did not run as not
run. Final message under 200 words: the recommendation, the blockers, the report path.
