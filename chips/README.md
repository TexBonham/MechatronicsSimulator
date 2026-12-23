Chip definitions: platform description, SVD and pin-map template, one folder per chip.

Each folder holds `chip.yaml`, validated against `schemas/chip.json` (model `mechsim/design/chip.py`): name, family,
`status` (placeholder or verified), `platform_description` and `svd` (a file in the folder, or `placeholder`), and the
pin map (each pin with the peripheral modes it supports), and the chip's electrical facts, all required: `core_voltage`,
`brownout_threshold` (strictly below the core voltage), `adc` (`resolution_bits` 1 to 32, `reference_voltage`) and
`counter_bits` (timer encoder counter width, 1 to 64). Voltages are unit strings such as `"3.3 V"`. A design's pin-binding table may use only pins and modes its
chip lists (DES-029).

## Serial buses (DES-052, ADR 0018)

The bus modes are `i2c_scl`, `i2c_sda`, `spi_sck`, `spi_mosi`, `spi_miso` and `spi_cs`. A pin that lists one names,
in `peripherals`, the bus peripheral instances that carry that mode on it (a list, since a pin's alternate functions
often reach more than one instance); every instance is listed once in the chip's `bus_peripherals` with its `kind`
(`i2c` or `spi`, matching the mode) and `max_clock`, the highest clock the peripheral runs at (a frequency string such
as `"1 MHz"`). Both are optional, so a chip without buses is written as before. A design's bus may use only pins that
carry its modes on its one peripheral, at a clock no higher than that peripheral's limit (DES-053). The HX711 frame
channel needs no bus mode: its clock and data pins are `digital_output` and `digital_input`.

```yaml
bus_peripherals:
  - name: I2C1
    kind: i2c
    max_clock: "1 MHz"
pins:
  - name: PB8
    modes: [digital_input, digital_output, i2c_scl]
    peripherals:
      i2c_scl: [I2C1]
```

`stm32_placeholder/` stands in for the gantry's unselected STM32 part; its electrical facts are placeholders, each
marked in the file, owed by the gantry team. A real part replaces it by dropping in its SVD,
platform description and pin map and setting `status: verified`. The gantry team selected the NUCLEO-G474RE
(STM32G474RE, 2026-11-11): `stm32_placeholder/` stands in for the STM32G474RE until the milestone 4 peripheral smoke
test; no chip file changes before then.

## Emulated mode (ADR 0019)

A chip used in emulated mode holds, beside `chip.yaml`, what Renode needs to run its target build. The schema fields
(brief K1, all optional, so a chip for native mode only is written as before): `platform_description` (the `.repl`,
already required, `placeholder` until written), `platform_overlay` (the overlay `.repl`, a file in the chip folder or
`placeholder`), and per pin `renode`, a map from each of the pin's modes to its Renode handle `{peripheral, index}`:
the peripheral's name in the platform (for example `gpioPortA`, `adc1`, `usart1`) and the index the runtime passes
with it (the GPIO line, the ADC channel; for an encoder input the GPIO port and line, which the platform routes to the
timer's input, as `stm32h7/chip.yaml` has it; none for a USART, which ADR 0019 decision 3 reaches by its file backend
and `WriteChar`, so its transmit data register address is not needed). A mode with no handle is refused by name when
emulated mode is asked for (R2's check).

```yaml
platform_overlay: mechsim_overlay.repl
pins:
  - name: PA0
    modes: [digital_input, adc_input]
    renode:
      digital_input: {peripheral: gpioPortA, index: 0}
      adc_input: {peripheral: adc1, index: 16}
```

| Item | Content |
|---|---|
| Platform description | The `.repl` the chip runs on, copied from the pinned Renode version (`tools/renode.lock`) with its source path recorded in the file; for the planned STM32 H7 default, `platforms/boards/stm32h7_renode_reference_platform.repl` |
| Platform overlay | A second `.repl` adding what the stock platform lacks: the I2C target that answers the firmware's bus transactions from a register image the runtime writes and logs the firmware's register writes, and the HX711 frame source on two GPIO lines, each with its image and log mapped at system-bus addresses no firmware uses; scripted or compiled peripheral models, pinned with the Renode version |
| SVD | The part's register description, as for native mode |
| Renode handles per pin | In the pin map, `renode`: for each pin and mode, the Renode peripheral and index the runtime addresses (GPIO port and line, ADC and channel, the encoder timer's A and B lines, the USART) |
| Electrical facts | As above; `adc.resolution_bits` and `reference_voltage` also convert the signal layer's code to the voltage Renode is given |

The `emulation` block holds the chip's facts beyond its pins (DES-052). Emulated mode requires it and refuses a chip
without it by name (CTL-039); such a chip runs native only. A chip with the block also names its `platform_overlay`.
Every field but `unregister` and `encoders` is required; `stm32h7/chip.yaml` is the example.

| Field | Content | H7 |
|---|---|---|
| `machine` | Renode machine name | `h7` |
| `vector_table_offset` | Where the image's vector table sits | `0x08000000` |
| `firmware_preset` | CMake preset in `firmware/` that builds the target image | `stm32h7` |
| `bus_target` | Overlay peripheral that answers the I2C bus | `mechsimI2CTarget` |
| `bus` | The one I2C bus the board layer opens: `peripheral`, `scl`, `sda` | I2C1, PB8, PB9 |
| `frame_source` | Overlay peripheral that serves the frame channel | `mechsimHx711` |
| `frame_pins` | The pins the board layer clocks and reads: `clock`, `data` | PE2, PE3 |
| `unregister` | Platform peripherals the start-up removes | the five `sysbus.i2c1` sensors |
| `build_settings` | The board layer's CMake cache variables for the bus index, I2C clock and frame channel: `i2c_bus`, `i2c_clock`, `frame_channel`, all different | `MECHSIM_H7_...` |
| `channels` | The line map: per mode, the pins of channels 0, 1, ... in order | PF0 to PF15 for `digital_input`, ... |
| `encoders` | Per encoder timer, the counter channels of its line A and B (`a`, `b`) | (0, 1), (2, 3), (4, 5), (6, 7) |

The line map, `encoders`, `bus` and `frame_pins` must be the board layer's own assignment: a design whose binding, bus
or frame device is anywhere else is refused, as is a counter binding without a whole encoder timer (CTL-039).

The chip file never names a Renode path or version: the binary's path is run configuration and the version is pinned
in `tools/renode.lock`. A pin or mode with no Renode handle is refused by name when emulated mode is asked for. The
NUCLEO-G474RE has no Renode platform in the release the smoke test used (`docs/briefs/round-06/report-s.md`, (b)); its
platform would have to be written from the reference manual.
