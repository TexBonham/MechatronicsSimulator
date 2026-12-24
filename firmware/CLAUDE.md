# firmware/: controller source trees

Real firmware, the controller itself (Decisions log rows 3, 4; R-02). Rules per ADR 0011.

## Rules

| # | Rule |
|---|---|
| C1 | C11 for application code; C++ only inside a module behind a C interface |
| C1 | Board interface is the C header `board_interface/mechsim_board.h` |
| - | Fixed-width integer types |
| 8 | Application code includes nothing outside `board_interface/` and the freestanding headers |
| C5 | Vendor HAL only under `firmware/board/<chip>/` |
| C3 | Native tick is polled: init once, tick at a fixed rate, one input and one output struct, no interrupts |
| - | Curly braces on all control flow; no ternary operators |

## Where code lives

| Path | Holds |
|---|---|
| `app/main_tick.c` | Reference stub: NOT_HOMED (1) to READY (2) after `MECHSIM_APP_READY_TICKS` (10); heartbeat toggles on digital_out[0]; UART echo; zero steps; one tick event per tick plus one per echoed byte, fault 1 on log overflow |
| `app/gantry/gantry.c` | Gantry controller G1 to G14 and the anti-sway policy (FW-033: rate feedback from the hook's gyroscope, notched at the payload's 2.955 Hz pitch and low-passed by two 31.5 ms stages against the hook's 32.5 Hz mode, less its learned zero-rate offset (limited to 3 dps, event 10 at the limit), once an axis's profile has ended, plus a position loop on the policy's offset, riding on the profile within FW-022, FW-023 and the travel, the commanded position stopping before either travel end (`sway_end_caps`, FW-016), held at rest within 2 mm once the quiet measure (a third stage) stays within 2 d for a period; `reference_steps` is the profile's own position), library `mechsim_fw_gantry`; the simulator builds app target `mechsim_fw_<design name>` (DES-040). Status line `status <state> <fault>` (codes named in the design's `firmware.state_codes`/`fault_codes`, DES-045) |
| `app/gantry/channels.h` | The builder's generated header for `designs/gantry` (`MECHSIM_CH_<SIGNAL>`, per mode in pin-table order, the H7's pins; `MECHSIM_CH_IMU_BUS`, `MECHSIM_CH_IMU_ADDRESS`, `MECHSIM_CH_LOAD_AMP_FRAME`, BLD-043); `tests/unit/test_gantry_integration.py` asserts it equals the builder output (FW-031). Encoders: A + B edge counts per axis |
| `app/gantry/imu.c`, `imu.h` | LSM6DSO driver (FW-060): `gantry_imu_init`, `gantry_imu_receive(imu, inputs)` (this tick's replies and refusals, returns up to 3 events), `gantry_imu_request(imu, outputs)` (config writes CTRL3_C 0x44 (BDU), CTRL1_XL 0x68, CTRL2_G 0x60 when due, one 12-byte burst read from 0x22 when none outstanding); `gantry_imu` holds `gyro_urad_s[3]`, `accel_um_s2[3]`, `valid` (only from a non-zero burst with no configuration pending; an all-zero burst after a sample reconfigures), `faulted` for the anti-sway policy (FW-033); fault after `GANTRY_IMU_FAULT_REPLIES` consecutive failures, event 8, recovery event 9 |
| `app/gantry/gantry_config.h` | Placeholder parameters (`#ifndef`, overridable; the anti-sway gains `GANTRY_SWAY_*` with their derivation), state/fault/event/command codes, IMU registers, settings, scales and tags; values in fw.md Open parameters. `GANTRY_FRAME_LOAD`, `GANTRY_CH_*`, `GANTRY_IMU_BUS`/`_ADDRESS` alias the generated names. The load is read on its HX711 frame channel (FW-061: `frame_read` 25 on each ready tick, 429497 counts/kg) |
| `app/arm/arm.c` | Two-joint arm controller (second design, FW-062 to FW-070): homing with a back-off from an active switch, the elbow-up IK in integer fixed point (32-bit CORDIC, one atan2 per tick over the three ticks after a `target`), synchronised Q16 trapezoids, brakes released only while enabled, E-stop, encoder supervision |
| `app/arm/arm_config.h` | Placeholder parameters (`ARM_*`, `#ifndef`, overridable): steps and counts per joint turn, links, reach, ranges, home angles, lower limits, speeds, homing travel, mismatch, brake wait; state, fault, event and command codes |
| `app/arm/channels.h` | The builder's generated header for `designs/arm`, byte for byte (FW-071, `tests/unit/test_arm_integration.py`) |
| `board/<chip>/` | Vendor HAL and board layers; `board/stm32h7/`: the H7 layer for emulated mode (ADR 0019; FW-034 to FW-039, FW-050 to FW-052), `board_blocks.h` (block addresses, timing, the bus queue, I2C arithmetic and the HX711 channel; the blocks themselves are the header's), `board_core.c` (portable, host-tested by `test_board_stm32h7`), `board.c`, `startup.c`, `stm32h7.ld`, `board.cmake`, `vendor/` (CMSIS, Apache-2.0); pins in `chips/stm32h7/README.md` |
| `tests/` | Catch2 via `core/cmake/Catch2.cmake`; `test_fw_reference`, `test_fw_variant` (READY after 1, 250 Hz); `test_gantry` and `test_gantry_variant` (queue policies, 500 Hz, 64-byte TX queue) over the plant in `test_gantry_plant.cpp` (included, not compiled alone: X, Y, lift; frame-side encoders with `stalled`/`slip_permille`, the HX711 frame channel `load_word` at `conversion_hz` (0: every tick), the IMU on its bus with `imu_registers`, `imu_status`, `imu_refuse`, `rail_live`, per-axis switch overrides); `test_gantry_sensors` (the IMU driver direct and through the plant, the load frame channel); `test_gantry_sway` (the anti-sway policy through the plant against a double-precision model of its law, and closed on a small-angle pendulum model: damping, a 1 dps zero-rate offset, the hold's release, the pitch and the 32.5 Hz mode in the gyroscope, the bias gate's 0.08 rad case; a stuck reading at the offset limit; moves to either travel end started with offsets); include-check fixtures; `test_arm` (`tests/test_arm.cpp`: the arm against its host plant, FW-062 to FW-069) |

## Contracts

Header v3.0 (ADR 0018, FW-040): fixed sizes (fw.md Open parameters); outputs zero-filled before each tick, so a field not written reads 0; bus mailbox (`bus_request` out, `bus_reply` and `bus_refused_tag` in) and HX711 frame fields; the target board layer's `mechsim_board_constants` and `mechsim_board_debug` blocks (ADR 0019), never touched by application code; field units and semantics are in the header comments.

| Struct | Fields |
|---|---|
| `mechsim_board_inputs` | `digital_in[32]` u8, `counter_delta[8]` i32 (counts this tick), `adc_sample[16]` u16, `uart_rx[64]` u8 + `uart_rx_count` u16 |
| `mechsim_board_outputs` | `step_count[8]` u32, `direction[8]` u8, `enable[8]` u8, `digital_out[32]` u8, `uart_tx[64]` u8 + `uart_tx_count` u16, `state_code`, `fault_code` u8, `event_log[16]` (`mechsim_board_event`: `code` u8, `arg` u16) + `event_count` u8 |

| Entry point | Contract |
|---|---|
| `void mechsim_app_init(void)` | Once after each reset |
| `void mechsim_app_tick(const mechsim_board_inputs*, mechsim_board_outputs*)` | Once per tick; firmware writes every output field |
| `uint32_t mechsim_app_tick_hz(void)` | Returns `MECHSIM_APP_TICK_HZ` (header default 1000; cache var `MECHSIM_APP_TICK_HZ` sets it from the design); simulator errors on mismatch |
| `uint32_t mechsim_app_board_interface_version(void)` | Returns `MECHSIM_BOARD_INTERFACE_VERSION` as compiled; simulator errors on mismatch at load |

| Preset (run from `firmware/`) | Notes |
|---|---|
| `host` | Host C compiler, tests on, `build/host`; each app also gets a SHARED `<app>_native` target (native runtime loads it) |
| `arm-none-eabi` | `cmake/arm-none-eabi.cmake`; libraries only, generic `-mcpu=cortex-m4 -mthumb` (`MECHSIM_FW_CPU_FLAGS`) |
| `stm32h7` | Inherits `arm-none-eabi`; Cortex-M7 `-mfpu=fpv5-d16 -mfloat-abi=hard`, `-O2 -g` (`RelWithDebInfo`, no `NDEBUG`; round 7 ruling 14), `MECHSIM_FW_BOARD=stm32h7`: `build/stm32h7/<app>.elf` and `<app>.map` per app; cache variables `MECHSIM_H7_I2C_BUS`, `MECHSIM_H7_I2C_HZ`, `MECHSIM_H7_FRAME_CHANNEL` (empty: `board_blocks.h`'s defaults) become the image's compile definitions, so a caller never passes `CMAKE_C_FLAGS`, which would drop the preset's CPU flags |

Gantry controller: state machine NOT_HOMED, HOMING, READY, MOVING, FAULT; homes X, Y and the lift to the min switches;
per-axis Q16 trapezoid with end-of-travel slow zones (the profile's and the policy's speed caps take `isqrt64` only where
a cap may bind, `root_at_least` and `min_stop_speed_cap` deciding by squares; the tick within 80 % of the H7's T/10); ASCII line codec `target`, `home`, `lift`, `reset` (fw.md Open
parameters); UART and event output queued across ticks. Tick order: encoders and sensors, queued item, commands, E-stop,
then in MOVING the overload, encoder and limit supervisors (`begin_stop` shortens every profile to a stop at the
deceleration limit; `stop_reason` picks READY or the latched fault on arrival), then motion, outputs, heartbeat. Motion
start/end events bracket every profile per axis (FW-028). `mechsim_fw_add_app(name [sources...])` defaults to `main_tick.c`.

A design's own folder (FW-072, DES-059): `-DMECHSIM_FW_APPLICATION=<absolute folder>` builds every `*.c` below it as target
`mechsim_application`, by `mechsim_fw_add_app` and with an include check of its own (`application_include_check`,
`mechsim_fw_check_includes(name root)`). Empty, the default: the shipped applications alone. A design with a folder needs no
line in this tree. `OBJECT_DEPENDS` names every file of the folder, since Ninja loses the compiler's header list for a path
the shell must quote.

Arm controller: states 1 NOT_HOMED, 2 HOMING, 3 READY, 4 MOVING, 5 FAULT. Lines in: `target <x> <y>` (metres from the
shoulder axis), `joints <t1> <t2>` (rad), `home`, `reset`; out: `status <state> <fault>`, `current_joints <t1> <t2>`
(every 100 ticks in READY and MOVING, and on arrival). Faults 1 not_homed, 2 outside_workspace, 3 busy (homing, moving,
solving or pending), 4 malformed, 6 in_fault, 7 homing_failed, 8 event_overflow, 9 tx_overflow, 11 estop (leaves by
`reset` with the rail live), 12 encoder_mismatch (leaves by `home`; also the stall), 14 nothing_to_reset, 15 rx_overflow
(leaves by `home`). Input: at most one completed line a tick, the rest held in order in a 256-byte receive queue
(`ARM_RX_QUEUE_BYTES`, round 8 ruling 13), at most 49 queued bytes taken a tick; a tick's bytes that do not fit clear it
and latch rx_overflow (a refusal if already in FAULT), and a line they cut is discarded through its newline and refused
as malformed (`line_overflow`; none when the last lost byte is a newline). A homing back-off is bounded by the span from
the lower limit to the switch plus 0.02 rad (`ARM_HOMING_BACKOFF_*`; the build refuses one below `ARM_*_HOME_URAD` less
`ARM_*_LOWER_LIMIT_URAD`), the approach by the whole travel. Events 1 state,
2 command, 3 refused, 4 fault, 5 origin, 6 and 7 motion start and end (arg the joint). Tick order: encoders, rail,
pending start, solve stage, commands, E-stop, encoder supervision (READY, MOVING), homing or motion, status line,
outputs, brakes, queues, heartbeat. Host plant (`tests/test_arm.cpp`): joints in microsteps following step and
direction, joint encoders, switches active at or below their angle (`switches_work`, `switch_stuck_active`, `switch_release_lag`), the rail
feeding the E-stop input, no hard stops.

Direction and enable (invariant 1, review ruling 2026-11-04): the pin-table `digital_out` channels are the single source
of truth; the native shim fills the stepper `direction[]` and `enable[]` arrays from them, so firmware holds those low.
Firmware owns `step_count[]`.

| Section | File | Line |
|---|---|---|
| State | app/gantry/gantry.c | 70 |
| Fixed point | app/gantry/gantry.c | 170 |
| Queues | app/gantry/gantry.c | 285 |
| Status lines | app/gantry/gantry.c | 320 |
| State machine | app/gantry/gantry.c | 394 |
| Command parsing | app/gantry/gantry.c | 539 |
| Motion | app/gantry/gantry.c | 842 |
| Anti-sway | app/gantry/gantry.c | 1006 |
| Supervision | app/gantry/gantry.c | 1313 |
| Outputs | app/gantry/gantry.c | 1496 |
| Entry points | app/gantry/gantry.c | 1594 |
| Helpers | tests/test_gantry.cpp | 11 |
| G1 not homed | tests/test_gantry.cpp | 81 |
| G2 homing | tests/test_gantry.cpp | 137 |
| G3 moves | tests/test_gantry.cpp | 242 |
| G4 workspace | tests/test_gantry.cpp | 398 |
| Operator link | tests/test_gantry.cpp | 445 |
| Queues and event log | tests/test_gantry.cpp | 518 |
| Heartbeat, status, outputs | tests/test_gantry.cpp | 582 |
| Lift axis | tests/test_gantry.cpp | 664 |
| G5 and G6 overload | tests/test_gantry.cpp | 826 |
| G7 E-stop and G9 power loss | tests/test_gantry.cpp | 950 |
| G10 encoder mismatch and G11 limit trip | tests/test_gantry.cpp | 1096 |
| G13 and G14 command policies | tests/test_gantry.cpp | 1291 |
| IMU driver (FW-060) | tests/test_gantry_sensors.cpp | 13 |
| Load frame channel (FW-061) | tests/test_gantry_sensors.cpp | 431 |
| Anti-sway policy (FW-033) | tests/test_gantry_sway.cpp | 10 |
| State | app/arm/arm.c | 85 |
| Fixed point | app/arm/arm.c | 157 |
| Kinematics | app/arm/arm.c | 376 |
| Queues | app/arm/arm.c | 432 |
| Status lines | app/arm/arm.c | 467 |
| State machine | app/arm/arm.c | 542 |
| Command parsing | app/arm/arm.c | 698 |
| Motion | app/arm/arm.c | 1028 |
| Supervision | app/arm/arm.c | 1136 |
| Outputs | app/arm/arm.c | 1268 |
| Entry points | app/arm/arm.c | 1375 |
| Plant | tests/test_arm.cpp | 19 |
| Not homed and homing | tests/test_arm.cpp | 282 |
| Moves | tests/test_arm.cpp | 478 |
| Workspace | tests/test_arm.cpp | 663 |
| Operator link | tests/test_arm.cpp | 694 |
| E-stop | tests/test_arm.cpp | 946 |
| Encoder mismatch and stall | tests/test_arm.cpp | 984 |


Both: `-std=c11`, no extensions, `MECHSIM_FW_WARNINGS` from `cmake/FirmwareWarnings.cmake` (FW-008).

Include rule (FW-005, FW-006): `cmake/include_check.cmake`, at configure and as target `firmware_include_check`; the same
rule in Python for `mechsim validate` and a run is `mechsim/builder/include_rule.py`, and a change to either is made to
both (`tests/unit/test_include_rule.py` compares them); for a
design's own folder with that folder in the place of `app/`. Allowed:
`mechsim_board.h` resolving to `board_interface/` (a same-named file under `app/` fails), the C11 freestanding headers,
or a quoted header inside `app/` without `..`. Every file under `app/` is read, whatever its
suffix, after splices and comments are removed. Loose `.c`/`.h` directly in `board/` fail (C5).
