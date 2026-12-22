STM32 H7 (STM32H753) on Renode's reference platform: the part for emulated mode (owner 2026-12-12, ADR 0019, M4-3).
Renode version pinned in `tools/renode.lock` (1.17.1).

| File | What |
|---|---|
| `stm32h7_renode_reference_platform.repl` | Copied unchanged from the pinned release's `platforms/boards/stm32h7_renode_reference_platform.repl`; its `using "platforms/cpus/stm32h753.repl"` resolves against the Renode installation |
| `LICENSE-renode.txt` | The root `LICENSE` of the pinned release (MIT, Antmicro; from its source archive, the portable build carries only `licenses/`), which covers the copied platform file |
| `mechsim_overlay.repl` | The I2C target (0x5F000000) and the HX711 frame source (0x5F001000, PD_SCK PE2, DOUT PE3); load `models/*.cs` with the monitor's `include` first, and unregister the stock `i2c1` targets after it (below) |
| `models/` | The two peripheral models in C#, compiled by Renode at load (Renode's scripted peripheral is a bus peripheral only); register layouts in each file's header comment |
| `smoke/` | Overlay feasibility check (ADR 0019 decision 0): test firmware, client, `run_feasibility.sh <renode dir> <client source dir>`; not run by CI (R3 adds the job). Results: `docs/briefs/round-07/report-r1-feasibility.md` |
| SVD | Not here: the Renode release ships none; ST's STM32H753 SVD carries no licence notice where it was found (follow-up) |
| `chip.yaml` | The chip file on K1's schema (`chips/README.md`): the pins below, one mode each, with their Renode handles; I2C1 with its 1 MHz limit; the platform and overlay; the `emulation` block; status `placeholder` until the SVD lands. Check: `uv run python -m mechsim.design.chip --validate chips/stm32h7/chip.yaml` |

## Pin assignment (board layer `firmware/board/stm32h7/`)

Renode handle: the peripheral name in the platform and the line or channel the runtime addresses (the path form the
External Control client takes is R2's to confirm).

| Board interface field | Pin | Mode | Peripheral instance | Renode handle |
|---|---|---|---|---|
| `digital_in[0..15]` | PF0 to PF15 | digital_input | GPIOF, IDR | `gpioPortF` line 0 to 15 |
| `digital_in[16..31]` | none | | | reads low |
| `digital_out[0..15]` (direction and enable included) | PJ0 to PJ15 | digital_output | GPIOJ, BSRR | `gpioPortJ` line 0 to 15 |
| `digital_out[16..31]` | none | | | dropped: no pin |
| `direction[]`, `enable[]` | none | | | dropped: drivers take direction and enable from `digital_out` channels (invariant 1 ruling of 2026-11-04) |
| `step_count[0..7]` | PK0 to PK7 | pulse_output | GPIOK, BSRR (one burst per tick) | `gpioPortK` line 0 to 7 |
| `counter_delta[0]`, `[1]` (A, B) | PA15, PB3 | counter_input, AF1 | TIM2 CH1, CH2, encoder x4 | `gpioPortA` line 15, `gpioPortB` line 3 |
| `counter_delta[2]`, `[3]` | PA6, PA7 | counter_input, AF2 | TIM3 CH1, CH2 | `gpioPortA` lines 6, 7 |
| `counter_delta[4]`, `[5]` | PB6, PB7 | counter_input, AF2 | TIM4 CH1, CH2 | `gpioPortB` lines 6, 7 |
| `counter_delta[6]`, `[7]` | PH10, PH11 | counter_input, AF2 | TIM5 CH1, CH2 | `gpioPortH` lines 10, 11 |
| `adc_sample[0..3]` | PC0 to PC3 | adc_input | ADC1 INP10 to INP13, 16-bit | `adcM1S2` channel 10 to 13 |
| `adc_sample[4..15]` | none | | | read 0 |
| `uart_tx`, `uart_rx` | PA9, PA10 | uart_tx, uart_rx, AF7 | USART1 | `usart1`; TDR 0x40011028 |
| bus `MECHSIM_H7_I2C_BUS` (default 0; FW-050, FW-051) | PB8 SCL, PB9 SDA | i2c_scl, i2c_sda, AF4, open drain | I2C1, at most 1 MHz (Fast-mode Plus), built at `MECHSIM_H7_I2C_HZ` (default 400 kHz) | `mechsimI2CTarget` (on `i2c1`) |
| frame channel `MECHSIM_H7_FRAME_CHANNEL` (default 0; FW-052) | PE2 PD_SCK, PE3 DOUT | digital_output, digital_input | GPIOE, BSRR and IDR | `mechsimHx711` input 0 (PD_SCK), output 0 (DOUT) |

`chip.yaml`'s `emulation` block states this table for the wiring (DES-052, CTL-039): `channels` and `encoders` for the
channels, `bus` and `frame_pins` for the last two rows, `build_settings` for the `MECHSIM_H7_` names. This table, the
block and `board.c` change together; `tests/unit/test_chip_emulation.py`
(`test_the_h7_block_is_the_map_board_c_serves`) fails when the block and `board.c` differ.

A counter pin's handle in `chip.yaml` is the GPIO port and line the runtime drives, which the platform routes to the
timer (`chips/README.md` describes it as the timer and 0 or 1; R2 confirms which the client needs). The encoder pins
each feed one encoder timer only in the platform's routing (`stm32h7.repl`: PA0 and PA1 also feed
TIM5, so TIM2 uses PA15 and PB3). The counter is 16-bit on every encoder timer (ARR 0xFFFF; `counter_bits` 16).
Renode 1.17.1's STM32 timer cannot wrap in encoder mode: `HandleEncoderMode` sets Value - 1 at 0 and Value + 1 at ARR,
which `LimitTimer` rejects with an unhandled exception that ends Renode. The board layer therefore starts every encoder
timer at mid-scale 0x8000 after each reset (FW-039, round 7 ruling 22): a run's net count from reset is exact within
[-32768, 32767] (+-0.55 m at 60000 counts per metre), and the runtime ends a run whose net count would leave that range
with a `ControllerError` naming it, before driving the edge. Pins
the reference platform already uses are avoided: LEDs PD13 to PD15, PB1, PB4, PC7, PC8; buttons PG7 to PG10.

Renode 1.17.1's USART (`STM32F7_USART`, `IsReceiveEnabled` = UE and RE) drops a byte written while the firmware has not
yet enabled it, and logs the H7's FIFO enable (CR1 bit 29) as unhandled; the encoder timers count only once set up. A
run's first period boots the firmware, so the runtime holds the UART bytes and counter deltas given before the
firmware's first tick and delivers them in the period after it (CTL-029, brief M4-R2d): unheld, G1's command arrived
cut and was refused as `malformed` where native mode refuses it as `not_homed`, and G2 to G4's `home` at 0 s, its five bytes all in the first period, would have been lost whole.

Platform change: the reference platform puts five sensor models on `i2c1` (veml7700 0x10, iis2mdc 0x1E, tmp108 0x48,
lps25hb 0x5D, lsm6dso 0x6A). A repl cannot remove them, so the start-up script removes them after loading the overlay,
`machine UnregisterFromParent sysbus.i2c1.<name>` for each (as `smoke/feasibility.resc` does; the runtime's script takes
the list from `emulation.unregister` in `chip.yaml`). Every 7-bit address then belongs to the I2C target's image slots; the smoke run answers reads from slots
at 0x48 and 0x6A.

Clocks as seen by the board layer: SysTick at 64 MHz (HSI after reset; the layer sets no PLL), the CPU model at 100 MIPS
of virtual time, Renode quantum 100 microseconds. Renode charges a fixed 0.64 cycles per instruction, so the T/10 check
in emulation bounds instructions per tick (8000 at 5120 cycles) and says nothing about the real H7's time. Renode's
SysTick counts RELOAD cycles per period where the silicon counts RELOAD + 1; the board layer loads the period itself
(64000 at 1 kHz), so it is Renode-only: on silicon each tick would run one cycle long and a tick would be lost about
every 64 s. Constant block at 0x08000400, debug block at 0x20000000 (`firmware/board/stm32h7/board_blocks.h`).

Probes of record (the debug block's tick and burst cycles, the board flags) run an image built by the `stm32h7` preset,
at its flags (`-O2 -g`, fw.md Open parameters), never one built by hand at other flags: R1b's `-O2` probe hid an `-O0`
preset image whose every tick ran over e = T/10 (round 7 ruling 14).
