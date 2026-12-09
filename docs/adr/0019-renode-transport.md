# ADR 0019: The Renode transport for emulated-controller mode

Date: 2026-12-09
Status: Proposed (owner reviews)
Closes rulings: C6 (the Renode transport, deferred by ADR 0011); M4-3 (recorded here, ruled by the owner)
Supersedes: Architecture doc, Technology recommendation, "MCU emulation" paragraph in part (pyrenode3 is not used for
pin levels or UART bytes; every call goes through the External Control C client); ADR 0011 C6 (closed)

## Context
Emulated mode runs the same firmware, built for the target, on Renode in lockstep with the kernel (CTL-008, CTL-015,
architecture doc, Technology recommendation, "MCU emulation"). ADR 0011 left the transport open (C6) and favoured the
External Control C client called from the core runtime; ruling M4-3 confirmed it and chose an STM32 H7 on Antmicro's
Renode reference platform, with a read-only smoke test first. That spike (brief S, `docs/briefs/round-06/report-s.md`,
cited below as "S" with its section) ran Renode 1.17.1+20261207git9832d72f5 with the client on a 392-byte bare-metal
test firmware, not the gantry firmware. The runtime must implement `ControllerRuntime` (`load`, `reset`, `tick`,
`freeze`, `brownout`; `PinInputs`, `PinOutputs`; `core/controller/CLAUDE.md`) with no Renode type crossing it (CTL-017,
invariant 5), keep the controller on pins only (invariant 1), stay deterministic (invariant 4, CTL-022) and end the run
on any emulator fault (invariant 7, CTL-019).

Facts about the API that S did not hold come from Renode's "External control client" page
(`https://renode.readthedocs.io/en/latest/api-description/external-control.html`, read 2026-12-09; cited as "API
page"). The licence comes from the `LICENSE` file of the Renode repository on the opensecura mirror at commit
`edc0c89128de3646a0b1b7df797686c4cf449d09` (read 2026-12-09). Numbers marked [estimate] are derived here, with the
derivation beside them.

## Decision

### 0. The transport

| Option | What it is | For | Against | Evidence |
|---|---|---|---|---|
| A. External Control C client from the core runtime (ruled, M4-3) | A C library linked into `core/controller/`, talking to an External Control server inside Renode | Typed calls for time (`run_for`, current time), GPIO get, set and change callbacks, ADC set and get, sysbus read and write, SPI callbacks, CPU, machine reset; no Python on the per-tick path (ADR 0005) | No typed UART, I2C or timer call (S, External Control API); 31 to 37 ms wall per 1 ms step, cause not isolated (S, Lockstep) | All five client examples built with `-Wall -Wextra -Werror`; run_for, GPIO, ADC, sysbus and callbacks exercised (S, Setup and (a)) |
| B. Renode's monitor over a socket | Text monitor commands per tick | Everything the monitor can reach, including `WriteChar` on a USART | About 100 ms per command (S, External Control API): 100 s of wall time per simulated second if used every tick | UART input ran this way (S, (a)) |
| C. A GDB stub | Renode's GDB server, one connection per CPU | Registers and memory | No pin levels, no peripheral inputs, no time control beyond stepping the CPU; a second protocol beside A for no gain | Not run |
| D. A co-simulation plugin on Renode's side | Project code built against Renode's internals, loaded by Renode | Any peripheral behaviour, no per-call socket cost | Couples the project to Renode's internal API and its release cycle; a second language and build in the repository | Not run |
| E. pyrenode3 | Renode's internal API through Python.NET | Full access | Python on the per-tick path of the C++ core (against ADR 0005 and CTL-016 "from the core runtime directly") | Not run |

Option A stands: S found nothing against it except the slowdown, whose cause is not isolated, and the missing UART
and I2C calls, which are closed below without leaving A (UART input uses one monitor command only on ticks with
pending bytes; I2C uses a sysbus-mapped register image). The API page also documents an in-process transport
(`renode_connect_in_process`, Renode started inside the client's process, built with
`RENODE_API_TRANSPORT=in_process`); it is the same client and calls, so it is a measurement item for brief R2, not a
separate option (decision 6).

### 1. Process and lifecycle

| Aspect | Options weighed | Decision |
|---|---|---|
| Where Renode runs | Child process over the socket transport; in-process transport inside the core runtime's process | A child process of the run, one per run, started at `load` and stopped when the runtime is destroyed (RAII: the child is terminated on every exit path, exceptions included). The in-process transport would put Renode's .NET runtime inside the Python process that hosts the core extension, under ASan in the sanitize preset; it is held back unless R2's measurement shows the socket dominates (decision 6) |
| How Renode is found | Downloaded at run time; a path in the chip file; a path in the run configuration | A path in the run configuration (`controller.renode.path`, host-specific, so not the chip file, which is design data). Never a download at run time. The pinned version (exact version string, release URL, SHA-256) is held in one repository file, `tools/renode.lock` (brief R2 creates it) |
| Version check | None; warn; refuse | At `load` the runtime runs the binary's version query and compares it with the pin. A missing binary, a non-executable path or a different version is `ControllerConfigError` naming the path, the version found and the version pinned (invariant 7). The client is vendored from the same pinned commit (decision 5), so client and server match |
| Startup | Interactive monitor; a generated script | The runtime writes a script into `<work_dir>/renode-controller/<pid>-<n>/`: create the machine, load the platform description from `chips/<name>/`, load the `.elf`, set the quantum, create the External Control server on a port the runtime chose; starts Renode headless on it; connects with a wall-clock timeout from the run configuration. A start or connect failure is `ControllerConfigError` with Renode's log tail |
| Inputs | | The platform description (and its overlay, decision 3) from `chips/<name>/`; the firmware image from the target build (brief R1, the `arm-none-eabi` preset): `FirmwareImage{path, tick_hz}` names either a firmware tree, built for the target before the run as the native runtime builds the host library (CTL-007), or an `.elf` file |
| Load checks | | As native (`core/controller/CLAUDE.md`, `load`): the board interface version and the tick rate the image was built with, read through `renode_sysbus_read` from a constant block the target board layer places at a symbol the runtime finds in the `.elf`; a mismatch is `ControllerConfigError` naming both values |
| Parallel runs | | Each run owns its Renode and its port; no Renode is shared between runs or tests |

### 2. Time and lockstep

The kernel owns time (KER-005, KER-009). The runtime never calls `renode_start` (free running); Renode's virtual time
advances only through `renode_run_for` (CTL-022).

| Aspect | Decision |
|---|---|
| One `tick` at kernel time t_k | Apply the pin inputs latched at t_k (decision 3), call `renode_run_for` for exactly one control period T, collect the outputs, publish them in the same kernel step. Inputs hold constant over the period (zero-order hold), as the native shim's latched levels do (ADR 0011 C3) |
| Clock relation | After step k Renode's virtual time is t_k + T minus the frozen and held time (decision 4). The runtime keeps the expected value and compares it with `renode_get_current_time` after each `run_for`; a difference is a run error (drift, invariant 7). R2 measures the call's cost and may check every N ticks with N in the run configuration if it is significant |
| The firmware's own tick | The target board layer runs the application tick from its tick timer (SysTick) at `MECHSIM_APP_TICK_HZ`, as on the board; the image is the one a board would run. The board layer starts the timer so each firmware tick falls half a period after a boundary, away from the synchronization points where attribution is ambiguous (the API page: a change exactly at a synchronization point triggers its callbacks in the next run). The board layer counts ticks in its debug block; the runtime reads the count each period and ends the run if it did not advance by exactly one (a tick overrunning its period, or a clock configuration that disagrees with the model) |
| Within a period | Firmware interrupts (SysTick, timers, USART, I2C) run inside Renode's virtual time; the kernel sees none of it. Pulses are counted over the period; levels are read at its end; the kernel sees the period as one tick, the native runtime's semantics |
| Latency against native | The native tick computes at t_k in zero simulated time; the emulated firmware computes at about t_k + T / 2 and its outputs are published at step k. The tick count of input-to-output latency is the same; step pulses fall in [t_k, t_k + T) of Renode time rather than in the next tick. CTL-015's cross-mode tolerance (owner) absorbs this |
| Quantum | Renode's synchronization quantum (100 microseconds by default, API page, `renode_reset_machine`) is set by the runtime from the run configuration, at most T, and divides T. Callbacks run at synchronization points (API page), so the quantum bounds when the runtime learns of a change, not what is counted |
| What determinism rests on | Shown (S, Lockstep): two fresh runs of 1000 steps of 1 ms gave an identical output hash, identical virtual time and an identical firmware loop count, with the 392-byte test firmware, on one Linux host, with the inputs that run applied. Not shown: the gantry firmware; inputs changing every tick; callbacks, ADC writes and encoder edges in the same run; resets and brownouts mid-run; runs longer than 1 s; another host, CPU or Renode version; a loaded machine. CTL-022's invariant test (run twice, compare the recording) is R2's to write and the gate's evidence |

### 3. The pin map across the boundary

Cost per call is not measured (decision 6). The runtime writes an input only when it changed since the last tick and
reads outputs by change callbacks where the API has them.

| Signal class (board interface field) | External Control call | Evidence | Decision |
|---|---|---|---|
| Digital inputs (`digital_in`) | `renode_set_gpio_state` | Works (S, (a)) | Set on change, before `run_for` |
| Digital outputs, direction, enable (`digital_out`, `direction`, `enable`) | `renode_register_gpio_state_change_callback`; `renode_get_gpio_state` at load | Works (S, (a)) | The runtime holds each pin's last level from the callbacks; the level published is the one at the period's end. Read once at load for the initial levels |
| Encoder counts (`counter_delta`) | No timer call: `renode_set_gpio_state` on the A and B lines of a timer in encoder mode | Works with 4 edges per step: CNT 0xF9C (3996) after 1000 steps (S, (a)); 4 counts short of 4000, unexplained, R2 accounts for it | The runtime turns each tick's count into quadrature edges on the two lines, applied at the boundary before `run_for`, Gray-code order, direction from the sign. The firmware's timer counts them and its board layer reports the delta. Budget [estimate]: 60000 counts per metre (`GANTRY_COUNTS_PER_M_X`) at 0.1 m/s (`GANTRY_MAX_SPEED_UM_S`) is 6000 counts per second, 6 edges per axis per 1 ms tick, 18 for three axes, each one client call. The timer's input filter must be off in the board layer (edges at one instant) |
| Step pulses (`step_count`) | `renode_register_gpio_state_change_callback` on the step pin | 1601 rising edges in 25 ms counted through a callback (S, (a)) | Rising edges counted per period are the tick's step count. Budget [estimate]: 80000 steps per metre (`GANTRY_STEPS_PER_M_X`) at 0.1 m/s is 8 pulses per axis per tick, 16 level changes, 48 callbacks per tick for three axes |
| PWM with a duty cycle | None needed | Not run | Refused by name at milestone 4: the board interface (2.2, and 3.0 of ADR 0018) has no duty-cycle field, so no design can bind one. CTL-009's "PWM channels" are read as the pulse outputs above (proposed wording below) |
| ADC (`adc_sample`) | `renode_set_adc_channel_value` | Works: 999 mV set, firmware read 0x4D7F at 16 bits (S, (a)) | The signal layer's code is converted back to the voltage at the centre of that code with the chip file's `adc.resolution_bits` and `reference_voltage`, so the model's conversion returns the same code; R2 tests the round trip at code 0, full scale and both sides of a mid-scale step |
| UART transmit (`uart_tx`) | No typed call. Candidates: `renode_register_sysbus_access_callback` on the USART transmit data register; a file backend on the USART (S ran it); a socket terminal | Echo out to a file backend worked (S, (a)); the sysbus callback not run | Sysbus access callback on the transmit data register: synchronous with `run_for`, ordered, no file to poll. Fallback, if R2 finds the callback does not see CPU writes to that register: the file backend, read after each `run_for`. A socket terminal is rejected: bytes cross outside virtual time (invariant 4) |
| UART receive (`uart_rx`) | No typed call. Candidates: one monitor `WriteChar` command per tick with pending bytes; a socket terminal; a Renode-side peripheral fed by sysbus writes or a custom command | Monitor input worked at about 100 ms per command (S, External Control API) | Monitor command issued at the boundary while Renode is paused, only on ticks that carry bytes, at most the bytes SIG-038 delivers per tick. The gantry's operator traffic is a few lines per case (`target`, `home`, `lift`, `reset`; at most 48 bytes each, FW Open parameters), so at 115200 baud, for example (baud / 10 bytes per second, ADR 0018 Context: 11 bytes per tick), a line costs about 5 commands, 0.5 s of wall time [estimate]. A socket terminal is rejected for invariant 4. A Renode-side peripheral is R2's improvement if the measured per-case cost matters; S's "unusable per tick" holds for traffic on every tick, which the operator link does not have |
| I2C sensors (`bus_request`, `bus_reply`, ADR 0018) | No I2C call. Route 1: Renode's sensor models (LSM6DSO answered WHO_AM_I 0x6C, S, (a)) fed with values. Route 2: the signal layer's `SerialDevice` answers | Route 1 run for WHO_AM_I only; route 2 not run | Route 2. Route 1 would answer from Renode's register model, not the catalog's (rate and scale tables, power-down gate, noise, delay), only for parts Renode models (S, Serial sensors: no MPU, BMI or ICM-42xxx), and could not express ADR 0018's NACK, stuck-bus and corrupted-byte faults: the firmware would see Renode's defaults, against invariant 1. Mechanism: an I2C target peripheral in the chip's platform overlay that answers from a register image mapped on the system bus at an address no firmware uses; the runtime writes the image of every bound device (registers, the fault flags of the window, corrupted bytes drawn from the seeded child generator, D1) with `renode_sysbus_write` before each `run_for`. Replies come from the image as of the tick start. Whether a stock Renode peripheral can serve as that target, or R2 writes one, is R2's first I2C item |
| SPI sensors | `renode_spi_register_callbacks` through `ExternalControlSPIPeripheral` | Named, not run (S, Serial sensors) | Route 2 through the SPI callbacks, answering from `SerialDevice`. Open for R2: whether a callback can return a reply byte inside the same transfer, given that callbacks run at synchronization points (API page); if not, the sysbus register image used for I2C serves SPI too |
| Debug channel (`state_code`, `fault_code`, `event_log`, CTL-018) | `renode_sysbus_read` | Sysbus read and write work (S, External Control API) | The target board layer copies the tick's outputs struct fields that have no pin (state, fault, events) and its tick counter into a debug block at an `.elf` symbol; the runtime reads it once per period. This is the firmware's own reporting, not true state (invariant 1) |

CTL-009 coverage at milestone 4: GPIO in and out, timer encoder, step pulse outputs, ADC and USART are covered; I2C
and SPI by CTL-024 through route 2. Refused by name, each with a `ControllerConfigError` naming the mode and the
pin: duty-cycle PWM; any CAN binding (the API has CAN calls, the board interface has no field); a pin the chip file
does not map to a Renode GPIO, ADC or USART handle.

### 4. Faults

| Fault | Native today | Emulated decision | State that survives |
|---|---|---|---|
| Freeze (CTL-011) | Tick not called; levels hold, buffers empty | `run_for` not called while frozen: the whole machine stops, peripherals and timers included, matching native (levels hold, no pulses, buffers empty). The alternative, `renode_set_cpu_halted` with `run_for` continuing, lets timer-driven pulses and a watchdog run on; it is closer to a hung core but differs from native, and the watchdog was not run (S, (a)); proposed for a later milestone | Everything; Renode time falls behind kernel time by the frozen duration (decision 2) |
| Slow-down (CTL-021) | Tick on every factor-th step | `run_for(T)` on the steps the party ticks, none between: the firmware sees one period per factor periods, as the native firmware sees one tick | Everything |
| Reset (CTL-012) | Fresh library copy, init | `renode_reset_machine` with the machine's reset macro set to reload the `.elf`, so flash, `.data` and `.bss` match a cold start; the API page: memory is not changed by the reset itself, the reset takes effect at the next synchronization point, and the guest may run up to one quantum before it. The runtime issues it while paused, before the next `run_for`; R2 measures where the firmware's first tick then falls and keeps decision 2's tick-count check valid across the reset | No firmware state; the signal layer's devices on their own rails (ADR 0018) |
| Brownout (CTL-013) | Held, outputs zero; recovery: fresh copy, init | Held: `run_for` not called, published outputs zero (the runtime's, as native, whatever Renode's pins hold). Recovery: the reset above | As reset; Renode time falls behind by the held duration |
| Firmware hard fault | n/a | The target board layer's fault handlers write the fault kind, the fault status registers and the stacked PC to the debug block and stop; the runtime reads it each period and raises `ControllerError` | Run ends |
| Renode error | n/a | A non-null `renode_error_t` from any call, or `renode_set_fatal_error_callback` firing: `ControllerError` with the error code and message | Run ends |
| Lost connection or exited child | n/a | Not described on the API page. The runtime treats any call error after load, a child exit (with its exit code) and a `run_for` exceeding a wall-clock limit from the run configuration as `ControllerError` | Run ends |

Every emulator fault ends the run with the kernel time of the tick, the cause and Renode's log tail (CTL-019,
invariant 7); none is retried.

### 5. The boundary and licences

| Aspect | Decision |
|---|---|
| Public interface | `core/controller/renode/` exposes `RenodeControllerRuntime` and `RenodeRuntimeConfig` (path, platform description, firmware image, work directory, control rate, quantum, timeouts, the chip's pin handles) in standard types only. `renode_api.h` and every client type stay in `src/`, as `mechsim_board.h` does for native (CTL-017, invariant 5). The import-boundary hook and the invariant tier gain a rule: no include of the client outside `core/controller/renode/src/` |
| Client source | Options: build from the Renode package; fetch at configure time; vendor. Decision: vendor the client's `lib/` and `include/` from the pinned commit under `core/controller/renode/third_party/external_control_client/`, with the commit and the licence file beside it, built as a static library, excluded from clang-tidy, warnings as errors kept (S: the examples built clean with `-Wall -Wextra -Werror`) |
| Licence of Renode | MIT, copyright Antmicro: the repository's `LICENSE` file, read at commit `edc0c89` on the opensecura mirror |
| Licence of the client | Not verified separately: it lives in the same repository under `tools/external_control_client/`, and the header read (`include/renode_api.h` at the same commit) carries no licence notice. R2 confirms at the pinned commit |
| Licence of the portable package's bundled components | Not verified |

### 6. Performance

| Item | Value |
|---|---|
| Measured | 31 to 37 ms of wall time per 1 ms step, about 30 times slower than real time, cause not isolated (S, Lockstep) |
| A 26 s gantry case [estimate] | 26000 steps x 31 to 37 ms = 806 to 962 s, 13 to 16 minutes, against 80 to 110 s native today (`docs/queue.md`, engine step performance) |
| G1 to G4 emulated (CTL-015) | 31 to 37 s of wall time per simulated second [estimate, same rate]; each case runs once per CI run |
| R2 measures first, before the pin map | (1) `run_for(1 ms)` alone with an idle firmware against a busy one (emulation cost); (2) one `renode_set_gpio_state` and one `renode_get_current_time` round trip (per-call cost); (3) the quantum from 100 microseconds to T; (4) the socket transport against the in-process one; (5) a full gantry tick with decision 3's call count (about 18 encoder edges, 48 pulse callbacks, ADC and level changes, one debug read) |
| Batching levers | Change-only writes; callbacks instead of reads; one debug-block read per period; a larger quantum; the in-process transport (owner review, decision 1) |
| Proposed for the gate | G1 to G4 pass on emulated mode within CTL-015's tolerance, and the four cases finish in one CI job under 60 minutes; real-time speed is not a criterion. A rate that misses the job limit is reported with R2's breakdown, not hidden by shortening cases |

### 7. CI and hosts

| Aspect | Decision |
|---|---|
| Hosts at milestone 4 | Linux only: S ran the Linux portable build, which needed no mono or dotnet (S, Setup); `ubuntu-24.04` and `windows-2022` runners were not run (S, Hosts). On Windows the emulated runtime is not built, and asking for emulated mode is `ControllerConfigError` naming the host |
| How CI gets Renode | A pinned release (not `renode-latest`, which S used: a nightly) downloaded in the workflow, checked against the SHA-256 in `tools/renode.lock`, unpacked, cached with the version and checksum as the key |
| Size | 72.8 MB for the portable archive (S, Setup) |
| Where | A Linux job (R3), on `round/**`, main and pull requests; the C++ unit tests of the runtime that need Renode run in that job only and are labelled so other jobs skip them |
| Cloud sessions | The download host (`builds.renode.io`) must be reachable; if a session's network refuses it, Renode work runs through the workflow (plan, consequence (c)) |

### The part (M4-3)

The STM32 H7 on `platforms/boards/stm32h7_renode_reference_platform.repl` is the planned default while the owner's
choice is open. GPIO, encoder timer, pulse output, ADC, USART and I2C worked on it; the independent watchdog and SPI
models are present and were not run (S, (a)). Choosing the gantry team's NUCLEO-G474RE instead would cost a platform
written from the reference manual: no G4 platform or board file ships with the release; a hand-written platform from
generic models proved GPIO, the encoder timer and determinism only; the G4 ADC, HRTIM, CORDIC and the RCC, PWR and FLASH
stubs are missing; USART, I2C, SPI, PWM and ADC were not run on it; its memory map was not checked (S, (b)). That is at
least one model-writing brief (ADC, RCC, PWR, FLASH) plus the smoke test repeated on the result, before R2 can start.

## Consequences
- `core/controller/renode/` (brief R2): `RenodeControllerRuntime` implementing `ControllerRuntime`; the vendored
  client; the process lifecycle, version check, script and timeouts; the pin map and the debug-block reads; the fault
  handling of decision 4; Linux only.
- `chips/<part>/` (brief R1): the platform description at the pinned Renode version with its source path, an overlay
  with the I2C register-image target, and the chip file's Renode handles per pin (`chips/README.md`, Emulated mode).
- `firmware/board/<chip>/` (brief R1): SysTick at half-period phase, the per-tick zero fill (ADR 0018), the constant
  block (board interface version, tick rate), the debug block (state, fault, events, tick count) and fault handlers
  that write it; the encoder timer's input filter off.
- `tools/renode.lock`: version, URL, SHA-256 (R2); the CI job (R3).
- The import-boundary hook and the invariant tier: no client include outside `core/controller/renode/src/`.
- Determinism (CTL-022) rests on decision 2 and must be shown again with the gantry firmware by the invariant tier.
- Emulated runs cost about 30 times real time until R2's measurements say otherwise; CI time grows by the emulated
  job.
- Wording proposed for brief R2 (requirement text is not changed here):
  - CTL-009: "GPIO, timer encoder and pulse outputs, ADC and USART" in place of "PWM channels"; duty-cycle PWM refused
    by name.
  - CTL-011: emulated freeze as "Renode is not advanced" in place of "the core is halted".
  - CTL-018: the emulated debug channel as the board layer's debug block read over the system bus.
  - New rows: the Renode version check at load (`ControllerConfigError`); the image's board interface version and tick
    rate checked at load; one firmware tick per period, else a run error; Renode virtual time checked against the
    kernel's; a wall-clock limit per `run_for`; emulated mode refused on Windows by name at milestone 4.

## Open items
- The STM32 part: the owner's (M4-3); the H7 reference platform is the planned default.
- Windows hosts: not run; Linux only at milestone 4.
- UART: the transmit callback on the data register and the receive cost per case are R2's to confirm; a Renode-side
  receive peripheral if the measured cost matters.
- Not run by S: the independent watchdog, SPI (`ExternalControlSPIPeripheral`, and whether a reply byte can be
  returned within a transfer), the I2C register-image target, `renode_reset_machine` timing, connection-loss
  behaviour.
- The cause of the 30 times slowdown and the in-process transport (owner, if R2 proposes it).
- The encoder count shortfall (3996 for 4000 edges, S, (a)).
- Whether Renode holds a random seed that the run seed must set (D1): not read; R2 checks.
- Cross-mode tolerance (CTL-015): owner, at the milestone 4 gate.
- Freeze with the core halted and peripherals running (watchdog behaviour): a later milestone.
