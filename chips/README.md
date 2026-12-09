Chip definitions: platform description, SVD and pin-map template, one folder per chip.

Each folder holds `chip.yaml`, validated against `schemas/chip.json` (model `mechsim/design/chip.py`): name, family,
`status` (placeholder or verified), `platform_description` and `svd` (a file in the folder, or `placeholder`), and the
pin map (each pin with the peripheral modes it supports), and the chip's electrical facts, all required: `core_voltage`,
`brownout_threshold` (strictly below the core voltage), `adc` (`resolution_bits` 1 to 32, `reference_voltage`) and
`counter_bits` (timer encoder counter width, 1 to 64). Voltages are unit strings such as `"3.3 V"`. A design's pin-binding table may use only pins and modes its
chip lists (DES-029).

`stm32_placeholder/` stands in for the gantry's unselected STM32 part; its electrical facts are placeholders, each
marked in the file, owed by the gantry team. A real part replaces it by dropping in its SVD,
platform description and pin map and setting `status: verified`. The gantry team selected the NUCLEO-G474RE
(STM32G474RE, 2026-11-11): `stm32_placeholder/` stands in for the STM32G474RE until the milestone 4 peripheral smoke
test; no chip file changes before then.

## Emulated mode (ADR 0019)

A chip used in emulated mode holds, beside `chip.yaml`, what Renode needs to run its target build; the schema fields
for them come with brief R1.

| Item | Content |
|---|---|
| Platform description | The `.repl` the chip runs on, copied from the pinned Renode version (`tools/renode.lock`) with its source path recorded in the file; for the planned STM32 H7 default, `platforms/boards/stm32h7_renode_reference_platform.repl` |
| Platform overlay | A second `.repl` adding what the stock platform lacks: the I2C target that answers the firmware's bus transactions from a register image the runtime writes and logs the firmware's register writes, and the HX711 frame source on two GPIO lines, each with its image and log mapped at system-bus addresses no firmware uses; scripted or compiled peripheral models, pinned with the Renode version |
| SVD | The part's register description, as for native mode |
| Renode handles per pin | In the pin map: for each pin, the Renode peripheral and index the runtime addresses (GPIO port and line, ADC and channel, the encoder timer's A and B lines, the USART and its transmit data register address) |
| Electrical facts | As above; `adc.resolution_bits` and `reference_voltage` also convert the signal layer's code to the voltage Renode is given |

The chip file never names a Renode path or version: the binary's path is run configuration and the version is pinned
in `tools/renode.lock`. A pin or mode with no Renode handle is refused by name when emulated mode is asked for. The
NUCLEO-G474RE has no Renode platform in the release the smoke test used (`docs/briefs/round-06/report-s.md`, (b)); its
platform would have to be written from the reference manual.
