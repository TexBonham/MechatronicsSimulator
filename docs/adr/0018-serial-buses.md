# ADR 0018: Serial buses in the signal layer and the board interface

Date: 2026-12-08
Status: Proposed (owner reviews; the `board_interface/` header change comes back to the owner with brief K2)
Closes rulings: round 4 ruling 2 (the analog IMU placeholder), M4-4 (I2C and SPI peripheral modes)
Supersedes: none (extends ADR 0011 C3; the analog IMU stand-in in `mechsim/library/catalog/imu.yaml` is retired by it)

## Context
The chip vocabulary (`PeripheralMode`: digital_input, digital_output, counter_input, adc_input, pulse_output, uart_rx,
uart_tx) has no I2C or SPI mode, so the IMU is modelled with one analog output per axis as a placeholder (round 4
ruling 2). Native mode is polled (ADR 0011 C3): the runtime fills one plain C struct of inputs, calls
`mechsim_app_tick`, and reads one struct of outputs; levels are latched per tick, counters carry the tick's counts,
and UART already crosses as bounded byte buffers per tick (64 bytes each way, ASCII 8N1 at baud / 10 bytes per second,
SIG-038). Emulated mode (round 7, M4-3) has real bus peripherals in Renode. The IMU's role (M4-4) is to measure load
swing so the firmware can act against it (the anti-sway policy, plan ruling 4); the HX711 load-cell amplifier (Decisions
log row 7, "HX711-style protocols") is today an ADC stand-in. The firmware source must be the same in both modes
(CTL-015) and may include nothing but the board interface (invariant 8).

## Options

**A. Transaction mailbox.** Firmware queues bus transactions in the outputs struct (bus, device, bytes to write, bytes
to read, a tag); the runtime carries them over the modelled bus and returns the replies in a later tick's inputs, with
bounded sizes, as UART does.

**B. Register mirror.** The board interface exposes each bound device's latest sample as fields; no bus semantics.
Simplest, but firmware written against it reads fields no target has: the target build needs a different driver in the
application, against CTL-015 and invariant 8's intent, and no bus fault can be expressed.

**C. Bit-level bus signals at the pin level.** SCL and SDA (or SCK, MOSI, MISO, CS) as digital pins. A 400 kHz I2C
byte is 9 clocks, 22.5 microseconds; seeing every SCL edge needs 800,000 pin samples per second, 800 per 1 kHz tick,
where the polled interface latches one level per pin per tick. A 14-byte IMU burst read (156 clocks) would take 156
ticks. Not representable.

| Criterion | A. Mailbox | B. Register mirror | C. Bit-level |
|---|---|---|---|
| Same firmware source in both modes (CTL-015) | Yes: the application issues requests and polls replies; the target's board layer implements the same mailbox over its HAL (DMA or interrupt-driven transfers) | No: no target has the fields | Yes in principle, impossible at the tick |
| Invariant 1 (reply from the sensor's sampled registers) | Yes | Yes | Yes |
| Invariant 8 | Header only | Header only | Header only |
| Determinism | Integer clock arithmetic, request order | Trivial | n/a |
| Latency | One tick at least, more when the bus is slower than the tick | None (unphysical) | n/a |
| Fault injection (no acknowledge, stuck bus, corrupted byte) | Per transaction | None | n/a |

## Decision
Option A for I2C and SPI; a frame channel for clocked serial devices such as the HX711.

| Element | Decision |
|---|---|
| Board interface version | 2.2 to 3.0 (the structs' layout changes). A firmware library built against 2.2 is refused at load naming both versions (`ControllerConfigError`, the existing check). From 3.0 the runtime zero-fills the outputs struct before each tick, so a source that writes no bus fields issues no transactions and rebuilds unchanged |
| Size constants | `MECHSIM_BUS_COUNT` 4; `MECHSIM_BUS_TRANSACTION_COUNT` 8 (requests per tick, and replies per tick); `MECHSIM_BUS_WRITE_BYTES` 16; `MECHSIM_BUS_READ_BYTES` 32; `MECHSIM_FRAME_COUNT` 4 (fixed contract constants, `docs/spec/fw.md` Open parameters) |
| Outputs | `mechsim_bus_request bus_request[8]` with `uint8_t bus` (0 to 3, the binding's bus index), `uint8_t device` (I2C 7-bit address, or the SPI chip-select index), `uint8_t write_count` (0 to 16), `uint8_t read_count` (0 to 32), `uint8_t write[16]`, `uint16_t tag` (firmware's, echoed); `uint8_t bus_request_count` (0 to 8, requests issued this tick, oldest first); `uint8_t frame_select[4]` (HX711 pulses after the 24 data bits: 25 channel A gain 128, 26 channel B gain 32, 27 channel A gain 64, held until written) |
| Inputs | `mechsim_bus_reply bus_reply[8]` with `uint16_t tag`, `uint8_t bus`, `uint8_t device`, `uint8_t status`, `uint8_t read_count`, `uint8_t read[32]`; `uint8_t bus_reply_count` (replies completed since the last tick, in completion order); `uint8_t frame_ready[4]` (1 when a conversion completed during the tick just ended); `int32_t frame_value[4]` (the 24-bit two's complement word, sign-extended, valid when ready) |
| Status codes | `MECHSIM_BUS_OK` 0; `MECHSIM_BUS_NACK` 1 (address or a written byte not acknowledged; no read data); `MECHSIM_BUS_ERROR` 2 (bus stuck or timed out); `MECHSIM_BUS_REFUSED` 3 (the bus queue is full: more than 8 transactions outstanding on one bus) |
| Contract errors | `bus_request_count` above 8, a write or read count above its size, an unbound bus index or a device not bound on that bus ends the run (`ControllerError`, invariant 7), as an oversized UART buffer does today |
| Semantics per tick | Requests issued by the tick at time t_k are released to the bus at t_k (the polled tick takes no simulated time); transactions on one bus run one at a time in request order, each starting at the later of its request time and the previous one's end; buses run in parallel; a reply appears in the inputs of the first tick that starts at or after its transaction's end, so at least one tick after its request |
| Capacity rule (clocks per transaction) | I2C: 9 clocks per byte on the wire (8 bits and the acknowledge), address bytes included, plus 1 per START or repeated START and 1 per STOP: 9 (1 + w) + 1, plus 9 (1 + r) + 1 when r > 0, plus 1. About f_scl h / 9 bytes per tick (44 at 400 kHz and 1 ms, 11 at 100 kHz). SPI: 8 (w + r) + 2 (chip-select setup and hold), the read phase clocked after the write phase with chip select held (half-duplex register access); about f_sck h / 8 bytes per tick (125 at 1 MHz). Time is counted in integer bus clocks against the tick boundaries, no floating-point ties |
| Worked numbers | A 14-byte IMU burst read after a 1-byte register write on I2C: 156 clocks, 390 microseconds at 400 kHz (reply next tick), 1.56 ms at 100 kHz (reply two ticks later), 156 microseconds at 1 MHz; on SPI at 1 MHz 122 clocks, 122 microseconds |
| Latency and the control loop | The minimum is one tick: a driver issues the read each tick and uses the previous tick's reply (pipelined, as DMA does on the target). At the swing frequency sqrt(g / L) = 5.15 rad/s (L = 0.37 m) one tick at 1 kHz is 5.1e-3 rad of phase, below the IMU's own delay and sample period; the K4 brief carries it in the reachable settle-time derivation |
| Signal-layer bus component | `SerialBus` (one per bound bus, stage `sensor`, after the sensors it serves): takes the controller's requests from the pin outputs, runs the clock arithmetic and faults, and returns replies through the pin inputs (SIG-024 path); records each transaction (time, bus, device, counts, status) |
| Serial sensor interface | `SerialDevice` facet on a sensor component: a register map from catalog data (address width 8 bits; per register: address, width 1 to 4 bytes, byte order, signed or unsigned, scale in LSB per SI unit, source output name, or a constant such as WHO_AM_I, or writable with a reset value). Reads return the component's latest published sample (its noise, resolution, delay and sample rate apply, invariant 1) at the transaction's end, converted by the register's scale, saturated to its width; auto-increment across consecutive registers; writes to writable registers are stored and read back; a write to a read-only or unmapped register is a NACK. Configuration side effects of register writes (range select) are not modelled in v1 |
| Fault modes (signal layer, `FailureInjection`) | `bus_nack` on a device: every transaction to it in the window returns NACK; `bus_stuck` on a bus: every transaction in the window returns ERROR after its full clock time (SDA held low); `bus_corrupt` on a device: each reply byte is replaced, with probability `fraction`, by itself XOR a nonzero byte, both drawn from the component's seeded generator (invariant 4), and the transaction is recorded with the corrupted byte's index |
| HX711 representation | A frame device: conversions complete at the part's data rate (10 or 80 samples per second, part and design data); each completed conversion is delivered once, `frame_ready` 1 and `frame_value` the amplifier's output code as a 24-bit word, in the first tick after it completes; the next conversion uses the gain and channel of `frame_select` (an invalid value, not 25 to 27, ends the run). The amplifier model is today's `LoadCellAmplifier` with 24 bits and the HX711's full scale (plus or minus 0.5 AVDD / gain); the target's board layer bit-bangs PD_SCK and DOUT and fills the same fields. A word not consumed is overwritten by the next, as on the part |
| Chip vocabulary | New `PeripheralMode` values `i2c_scl`, `i2c_sda`, `spi_sck`, `spi_mosi`, `spi_miso`, `spi_cs`; a chip pin with a bus mode names its peripheral instance (for example `I2C1`, `SPI2`). HX711 pins stay `digital_output` (PD_SCK) and `digital_input` (DOUT) on the chip; the binding marks them as a frame device |
| Binding (design file, outline) | `buses: [{name, kind: i2c or spi, index 0 to 3, peripheral, pins {scl, sda} or {sck, mosi, miso}, clock (Hz, explicit unit), spi_mode 0 to 3 (SPI), devices: [{component, address (I2C, 7-bit) or chip_select pin and index (SPI)}]}]`; `frame_devices: [{component, channel 0 to 3, pins {clock, data}}]`. Build errors: two devices at one address or chip select on a bus, a pin whose chip modes lack the bus mode, pins of one bus on different peripheral instances, a clock above the chip's limit for the peripheral (chip data) |
| Emulated mode (decision level; detail in ADR 0019) | The chip's platform description supplies Renode's I2C and SPI controller models; each bound device is a Renode peripheral on that controller whose register image the runtime refreshes from the same `SerialDevice` every tick, so replies agree with native mode within CTL-015's tolerance; the HX711 is a GPIO-level device model clocking out the same frame word; the three fault modes map onto those models. Bus timing in emulated mode is the emulator's; the native rule above is native mode's approximation |

## Consequences
- `board_interface/mechsim_board.h`: the constants, the two transaction structs, the frame fields, version 3.0, the
  zero-fill sentence in the contract comment (brief K2; comes back to the owner).
- `core/signals/`: `SerialBus`, the `SerialDevice` facet on `Imu` and any later serial sensor, the frame device on
  `LoadCellAmplifier`, the three fault modes, `PeripheralMode`'s six values, the bus bindings in `PinBindingTable`.
- `core/controller/`: `PinInputs` and `PinOutputs` mirror the new fields; the native shim zero-fills outputs, copies
  the bus and frame fields, and checks the sizes; emulated mode follows ADR 0019.
- `mechsim/design/chip.py` and `schema.py`: the modes, the peripheral instance, `buses` and `frame_devices`; schemas
  regenerated (brief K1).
- Catalog: `imu.yaml` gains the register map and loses its analog outputs; `load_cell_amplifier.yaml` gains the HX711
  frame facet (24 bits, data rate, gain set).
- `firmware/`: an IMU driver and an HX711 reader written against the mailbox and frame fields (brief K3); the target's
  board layer implements both over the HAL under `firmware/board/<chip>/` (brief R1).
- Gantry: the IMU moves off its analog stand-in onto an I2C bus (M4-4) and the load amplifier onto a frame channel;
  the freed ADC channels go. Baselines that record those pins, and any case whose firmware reads them, are regenerated
  in K3 and listed; physics is unchanged.
- Determinism holds: transactions are ordered by request, timing is integer clock arithmetic, corruption draws come
  from the seeded component generator.

## Open items
- Renode side: controller models, device peripherals, the HX711 GPIO model, timing comparison (ADR 0019, after the
  smoke test S).
- Multi-controller buses, clock stretching, 10-bit I2C addresses, full-duplex SPI streams: out of scope.
- Register-write side effects (range and rate selection changing the sensor's model): a later facet, part data.
- HX711 settling after a gain or channel change and its power-down by holding PD_SCK high: part data, K1.
- Cross-mode tolerance for bus replies (CTL-015): owner, at the milestone 4 gate.
