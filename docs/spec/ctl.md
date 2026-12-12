# Spec: Controller runtimes (CTL)

## Purpose

The controller runtime under `core/controller/` runs the real firmware behind one interface with two implementations:
native (the firmware built for the host and called each tick through the board-interface shim) and emulated (the real
.elf on Renode in lockstep). Freeze, reset and brownout are operations in both modes. The firmware itself and the board
interface header are FW's; the electrical models on the other side of the pins are SIG's.

Sources: "Architecture doc" is `docs/Mechatronic Simulator — Architecture and Technology Recommendation.md`;
"Requirements doc" is `docs/Mechatronic Simulator — Requirements.md`.

## Interfaces with

| Module | This spec's requirements | Their requirements |
|---|---|---|
| FW | CTL-002, CTL-003, CTL-004, CTL-005, CTL-016 | FW-003, FW-004, FW-009, FW-010, FW-011 |
| SIG | CTL-006, CTL-009, CTL-013, CTL-014 | SIG-021, SIG-022, SIG-023, SIG-024, SIG-026 |
| KER | CTL-002, CTL-008, CTL-011, CTL-014, CTL-019 | KER-005, KER-006, KER-009, KER-018, KER-020, KER-021 |
| REC | CTL-018 | REC-005, REC-007 |

## Requirements

Requirement: one shall-statement. Source: a document and section, an ADR, or a ruling ID. Milestone: M1 to M5,
spike, phase 1, or roadmap; "spike" is the calibration spike before phase 1 (R-12): engine packages 1 and 2 plus their
analytical references. Tier: unit, reference, acceptance or invariant. Tolerance: a value with its unit, "<value>
(<qualifier>)", "identical", "bitwise identical", "n/a", "not set (owed by <who>)", or "not set (owed by <who>,
proposed <value>)".

| ID | Requirement | Source | Milestone | Tier | Tolerance |
|---|---|---|---|---|---|
| CTL-001 | The controller runtime shall expose one runtime interface with a native and an emulated implementation. | Architecture doc, Modules: core (Controller runtime row) | M1 | unit | n/a |
| CTL-002 | The native runtime shall call the firmware's init entry point once after each reset and its tick entry point at the configured fixed control rate. | ADR 0011, C3; C3 | M1 | unit | n/a |
| CTL-003 | The native runtime shall pass inputs to the tick entry point and read outputs from it as a plain C struct. | ADR 0011, C3; C3 | M1 | unit | n/a |
| CTL-004 | The native runtime shall present inputs with polled semantics: counters as counts accumulated over the tick, levels as latched values, and no interrupts. | ADR 0011, C3; C3 | M1 | unit | n/a |
| CTL-005 | The native shim shall call the firmware entry points directly from the core runtime, with no cffi or other foreign-function layer. | ADR 0011, Consequences; ADR 0005, Supersedes | M1 | unit | n/a |
| CTL-006 | The native shim shall read the pin-binding table and present each bound signal as the board interface's value for its pin. | Architecture doc, Modules: core (Controller runtime row) | M1 | unit | n/a |
| CTL-007 | The native runtime shall build the firmware source for the host before the run starts. | Architecture doc, Data flows (one run, step 2); Architecture doc, Modules: inputs (Firmware row) | M1 | unit | n/a |
| CTL-008 | The emulated runtime shall run the firmware's compiled .elf on Renode in lockstep: for each kernel tick, apply pin inputs, run the emulator for the tick's virtual time, then read pin outputs. | Architecture doc, Technology recommendation ("MCU emulation"); Architecture doc, Data flows (within one physics tick, step 3); ADR 0019 | M4 | unit | n/a |
| CTL-009 | The emulated runtime shall wire the signal layer to the emulated peripherals: GPIO, timer encoder and pulse outputs, ADC and USART; a duty-cycle PWM binding is refused by name (ADR 0019 decision 3; the board interface has no duty-cycle field). | Architecture doc, Modules: core (Controller runtime row); ADR 0019 | M4 | unit | n/a |
| CTL-010 | Interrupt semantics shall exist only in emulated mode. | ADR 0011, C3; C3; ADR 0019 | M4 | unit | n/a |
| CTL-011 | A freeze operation shall stop the controller in both modes: in native mode the tick entry point is not called, in emulated mode Renode is not advanced (no `run_for`: the whole machine stops, ADR 0019 decision 4); in both, levels hold and per-tick buffers are empty. | Architecture doc, Data flows (fault fan-out, controller freeze); Architecture doc, Modules: core (Controller runtime row) | M2 | unit | n/a |
| CTL-012 | A reset operation shall restart the firmware from its reset state in both modes, with the power rail up at run start. | Architecture doc, Data flows (one run, step 2); Architecture doc, Modules: core (Controller runtime row) | M1 | unit | n/a |
| CTL-013 | When rail voltage falls below the chip's brownout threshold, the runtime shall hold the controller in reset, with its pin outputs at zero, until the voltage recovers, and then restart it from its reset state, in both modes. | Architecture doc, Data flows (fault fan-out, power loss and restore); Architecture doc, Modules: core (Controller runtime row) | M2 | unit | n/a |
| CTL-014 | The controller runtime shall receive only pin inputs and power rail state, never true physical state, in either mode. | Architecture doc, Repository starting point (invariant 1); Requirements doc, Controller requirements (realistic separation) | M1 | invariant | n/a |
| CTL-015 | The same firmware run in native and emulated mode shall agree on the G1 to G4 pass criteria and on recorded pin outputs within the cross-mode tolerance. | Architecture doc, Repository starting point (How to extend: a controller mode) | M4 | acceptance | not set (owed by owner) |
| CTL-016 | The emulated runtime shall reach Renode through the transport ruled by the milestone 4 ADR, from the core runtime directly. | ADR 0011, C6; C6; ADR 0019 | M4 | unit | n/a |
| CTL-017 | No Renode type shall cross the `core/controller/` runtime boundary. | Architecture doc, Repository starting point (invariant 5); ADR 0019 | M4 | invariant | n/a |
| CTL-018 | The runtime shall publish the controller's state and fault log each tick: in native mode through the shim, in emulated mode through a debug channel: the board layer's debug block (board interface 3.0) read over the system bus once per period, never true state (invariant 1). | Architecture doc, Modules: core (Controller runtime row, interface out); Requirements doc, Controller requirements (logging) | M1 | unit | n/a |
| CTL-019 | An emulator fault shall end the run with a report carrying the simulated time and the emulator's error. | Architecture doc, Repository starting point (invariant 7); ADR 0019 | M4 | unit | n/a |
| CTL-020 | The runtime shall delay the controller's pin outputs by a configurable input-to-output latency. | Requirements doc, Controller requirements (timing) | M2 | unit | n/a |
| CTL-021 | The runtime shall slow the controller on demand for a scheduled window by the slow-down factor in the run data. | Requirements doc, Controller requirements (timing) | M2 | unit | n/a |
| CTL-022 | An emulated run shall be deterministic, with Renode's virtual time driven only by the kernel. | Architecture doc, Technology recommendation ("MCU emulation"); Architecture doc, Repository starting point (invariant 4); ADR 0019 | M4 | invariant | identical |
| CTL-023 | The runtime interface shall admit a further implementation, such as hardware in the loop, without a change to its callers. | Architecture doc, Seams reserved for the roadmap (hardware in the loop) | roadmap | unit | n/a |
| CTL-024 | Both controller runtimes shall carry serial bus transactions: the native runtime through the board interface's per-tick transaction fields, the emulated runtime through the emulated I2C and SPI peripherals. | M4-3, M4-4 (`docs/queue.md`); ADR 0018; Architecture doc, Modules: core (controller runtime) | M4 | unit | n/a |
| CTL-025 | The native shim shall zero-fill the board outputs before each tick, copy the bus and frame fields both ways (requests only up to `bus_request_count`, replies only up to `bus_reply_count`), and end the run with `ControllerError` naming the field and value when the firmware writes a size the board structs cannot express: `bus_request_count` above 8, a request's `write_count` above 16 or `read_count` above 32, a `frame_read` other than 0, 25, 26 or 27; reply or refusal counts above 8 in the inputs are run errors as well. | ADR 0018 (Outputs are per tick, Contract errors); ADR 0011, C3 | M4 | unit | n/a |
| CTL-026 | The controller party shall deliver a step's bus replies, refusals and frame read-done flags to the firmware only on a step where it is ticked: on a frozen or skipped slow-down step they wait and arrive at the next tick that runs, in completion order (replies), request order (refusals); a reset, or a brownout that holds the controller, shall drop every waiting delivery and every delivery that arrives while held, each a row event (source the party, kind `bus_dropped`, the signal layer's kind for its drops, SIG-040; detail `dropped <reply or refusal> bus <b> device <d> tag <t> cause <reset or brownout>` or `dropped frame read channel <c> cause ...`), and count up the published `peripheral_epoch` so the signal layer drops the transactions in flight; more than 8 replies or refusals waiting for one tick end the run (capacity invariant). | ADR 0018 (Reset, brownout, freeze, slow-down; Capacity invariant) | M4 | unit | n/a |
| CTL-027 | The emulated runtime shall run only the pinned Renode release: at load it runs the binary's version query and refuses a missing binary, a path that is not executable, or a reported build other than `tools/renode.lock`'s `build`, with `ControllerConfigError` naming the path, the build found and the build pinned. | ADR 0019 decision 1 | M4 | unit | n/a |
| CTL-028 | At load the emulated runtime shall read the board layer's constant block over the system bus, at the address the chip file gives or else the image's symbol `mechsim_board_constants`, and refuse with `ControllerConfigError` naming both values an image whose magic, block layout version, board interface version or tick rate differs from the runtime's. | ADR 0019 decisions 1 and 5 | M4 | unit | n/a |
| CTL-029 | After each reset or brownout recovery the emulated runtime shall publish zero outputs until the debug block's tick counter leaves 0, end the run with `ControllerError` when that takes more periods than the startup limit or the first count is not 1, and from then on end the run unless the counter advances by exactly one per period. | ADR 0019 decision 2 | M4 | unit | n/a |
| CTL-030 | After each `run_for` the emulated runtime shall compare Renode's virtual time with the expected time (one control period per `run_for` since load, rebased if a reset moves Renode's time back) and end the run on any difference, and end the run when one `run_for` exceeds the run configuration's wall-clock limit or the Renode child has exited. | ADR 0019 decisions 2 and 4 | M4 | unit | n/a |
| CTL-031 | The emulated runtime shall end the run with `ControllerError` when the debug block holds a fault record (naming the kind, CFSR, HFSR, MMFAR, BFAR and the stacked PC, LR and xPSR) or any board flag (naming each flag set), and every such error and every Renode call error shall carry the cause, the period and Renode's log tail. | ADR 0019 decision 4; round 7 ruling 11 | M4 | unit | n/a |
| CTL-032 | The emulated runtime shall refuse at load, by name, a quantum that is not positive, exceeds a tenth of the control period or does not divide it, a bound channel the chip file gives no Renode handle, and emulated mode on a host other than Linux. | ADR 0019 decisions 2, 3 and 7 | M4 | unit | n/a |
| CTL-033 | The emulated runtime shall set Renode's random seed from the run seed, `derive_child_seed(run seed, "controller/renode")` masked to 31 bits, before the platform loads (the H7 platform draws the part's unique device ID from Renode's generator at load). | ADR 0019 decision 2 (determinism); invariant 4 | M4 | invariant | identical |
| CTL-034 | The emulated runtime shall end the run with `ControllerError` carrying the cause, the period and Renode's log tail, the host process continuing and no Renode process left once the runtime is destroyed, when Renode exits or is killed, closes the External Control connection, fails a socket call, or leaves a request unanswered past the run configuration's reply timeout; the vendored client returns each as an error, never exits the process, never waits without the limit for a reply and sends with `MSG_NOSIGNAL` (its patch 0001). | Round 7 ruling 19; ADR 0019 decision 4; invariant 7 | M4 | unit | n/a |
| CTL-035 | The emulated runtime shall map the pins as ADR 0019 decision 3 states: before each `run_for`, changed digital inputs, each encoder's count change as that many single-line changes on its A and B lines in Gray-code order (refusing a change beyond 32767 counts in one tick, and by name a net count since reset outside [-32768, 32767] from the board layer's mid-scale start, FW-039 and round 7 ruling 22, before Renode 1.17.1's STM32 timer would throw at the wrap; the quadrature phase restarts at 0 with every reset), each changed ADC code as the voltage at the code's centre, `k * Vref / (2^n - 1)`, rounded to whole millivolts (Renode's ADC path keeps whole millivolts, so a code arrives within `(2^n - 1) / (2 * Vref in mV) + 1/2` codes of `k`: 10 at 16 bits and 3.3 V; exact on whole millivolts), and received UART bytes through the USART's `WriteChar` (at most 512 per run, refused above by name); after it, waiting at most the callback timeout until each bound axis has counted, by rising-edge callbacks, the pulses the debug block says the board layer emitted (`ControllerError` on a shortfall, an excess, both direction levels in one period, or pulses signed with a direction other than the level the period ends at), the step counts, the transmitted bytes from the USART's file backend (more than 64 in a period a `ControllerError`), and the levels at the period's end; a bound encoder without both lines or an ADC channel without the chip's reference voltage is refused at load. | ADR 0019 decision 3; round 7 ruling 19 (the barrier) | M4 | unit | ADC within 10 codes at 16 bits and 3.3 V (derived, see text) |
| CTL-036 | In emulated mode the bus and frame traffic shall cross the signal layer as data (route 2): at each controller tick the signal layer publishes every bound serial device's register image as a read would return it after that tick's latch, flagged not acknowledging while the device is unpowered or a `bus_nack` window holds the tick, at most four devices (more refused by name at start); the runtime writes each image into the overlay's I2C target (changed words only, whole after a reset) and the frame channel's unread conversion word and ready flag into the HX711 frame source before `run_for`; after it the runtime reads and clears both logs and publishes the I2C target's accesses, writes and reads in order, as `bus_log` and the frame source's read as that period's `frame_read` code; the signal layer replays each logged access into its device at the step the hub executes that period's requests, so control-register writes act from the next tick and data reads clear their ready bits (SIG-044). A log overflow, more than one frame read in a period, a read of other than 25 to 27 pulses, an image for a bus the target does not answer, an image or a ready conversion with no target or source configured, a log entry naming no bound device, or a logged write over 28 bytes ends the run naming it. The target's and source's addresses come from the chip's overlay. | ADR 0019 decision 3; ADR 0018 (Emulated mode); brief M4-R2c | M4 | unit | n/a |

## Open parameters

| Parameter | Current value | Owed by |
|---|---|---|
| Native versus emulated cross-mode tolerance (CTL-015) | not set | owner |
| Renode transport: External Control socket or pyrenode3 (CTL-016) | External Control C client, vendored from the pinned release (`core/controller/renode/third_party/external_control_client/`), over the socket to a per-run Renode child process (ADR 0019 decisions 0, 1, 5); the in-process transport measured by R2 and held for the owner (decision 6) | owner, on review of ADR 0019 |
| Brownout threshold source in the chip definition (CTL-013) | the chip file's `brownout_threshold` (`chips/<chip>/chip.yaml`), handed to the runtime as `NativeRuntimeConfig::brownout_threshold_v` (M2-B); the driver wiring is the integration wave's | owner, with chips/ |
| STM32 part | not set | gantry team, after the peripheral smoke test |
| Latency granularity (CTL-020) | whole control ticks: `ControllerPartyConfig::latency_ticks` (default 0) delays every published output, events and state codes with them, zeros before the first delayed output (M2-B); the FIFO is transport latency and is not flushed on freeze or brownout | owner, to confirm |
| Slow-down mechanism (CTL-021): skipped ticks or stretched virtual time | skipped ticks: integer factor >= 2, the runtime ticks on the window's first control step and once per factor steps; between, levels hold and per-tick buffers are empty, as when frozen (M2-B) | owner, to confirm |
| Fault windows (CTL-011, CTL-021) | kernel ticks [start, end), scheduled before the run, acting at the party's first step at or after each bound (KER-023); overlapping windows of one kind are a configuration error; each start and end is a row event (source `kernel`, kind `fault`) | M2-B |
| Step pulses while frozen (CTL-011) | none: bit-banged pulses stop on a hang (M1); timer-driven pulses that continue are a milestone 2 option | owner, M2 |
| Native work-dir layout (CTL-007) | build in `<work_dir>/native-firmware/host`; per-load copies in `<work_dir>/native-controller/<pid>-<n>/` | owner |
| Private library copy (CTL-002, CTL-012) | every load, reset and brownout recovery opens a fresh copy, so no firmware static survives a reset | owner |
| Version entry point (CTL-003) | `mechsim_app_board_interface_version()` returns the header macro the app was compiled against (header 3.0, ADR 0018); mismatch rejects the load, so a library built against 2.2 is refused naming both versions | owner, with FW |
| Native build configuration (CTL-007) | `app_target` default `mechsim_fw_app` (runtime builds `<app_target>_native`); `cmake_command` default `cmake` | owner |
| Brownout threshold default (CTL-013) | placeholder 2.7 V until chips/ gives the chip's value; an unset threshold is a configuration error, never "no brownout" | owner, with chips/ |

Owner note: CTL-011 (levels hold, per-tick buffers empty) and CTL-013 (outputs zero while held, restart from reset state on recovery) were reworded in milestone 1 brief M1-E.

## Out of scope

| Item | Seam it belongs to |
|---|---|
| Firmware sources, board interface header and firmware build rules | FW |
| Peripheral smoke test and chip definitions | `chips/` |
| Sensor, rail, watchdog and E-stop models | SIG |
| Scheduling the controller party | KER |
