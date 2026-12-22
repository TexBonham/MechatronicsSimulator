# ADR 0019: The Renode transport for emulated-controller mode

Date: 2026-12-09
Status: Accepted (owner 2026-12-12, at the round 6 gate; the part ruled: the STM32 H7 reference platform); amendment of 2026-12-13 (round 7, as built) accepted by the owner 2026-12-22, with round 8's two sentences on the held read
Closes rulings: C6 (the Renode transport, deferred by ADR 0011); M4-3 (recorded here, ruled by the owner)
Supersedes: Architecture doc, Technology recommendation, "MCU emulation" paragraph in part (pyrenode3 is not used for
pin levels or UART bytes; every call goes through the External Control C client); ADR 0011 C6 (closed)

## Context
Emulated mode runs the same firmware, built for the target, on Renode in lockstep with the kernel (CTL-008, CTL-015,
architecture doc, Technology recommendation, "MCU emulation"). ADR 0011 left the transport open (C6) and favoured the
External Control C client called from the core runtime; ruling M4-3 confirmed it and chose an STM32 H7 on Antmicro's
Renode reference platform, with a read-only smoke test first. That spike (brief S, `docs/briefs/round-06/report-s.md`,
cited below as "S" with its section) ran a nightly build, Renode 1.17.1+20261207git9832d72f5, with the client on a
392-byte bare-metal test firmware, not the gantry firmware. The runtime must implement `ControllerRuntime` (`load`,
`reset`, `tick`, `freeze`, `brownout`; `PinInputs`, `PinOutputs`; `core/controller/CLAUDE.md`) with no Renode type
crossing it (CTL-017, invariant 5), keep the controller on pins only (invariant 1), couple to the firmware only through
the board interface (invariant 8), stay deterministic (invariant 4, CTL-022) and end the run on any emulator fault
(invariant 7, CTL-019).

Facts about the API that S did not hold come from Renode's "External control client" page
(`https://renode.readthedocs.io/en/latest/api-description/external-control.html`, read 2026-12-09; cited as "API
page"). Renode's licence comes from the `LICENSE` file of the Renode repository on the opensecura mirror at commit
`edc0c89128de3646a0b1b7df797686c4cf449d09` (read 2026-12-09), not at the version this ADR pins. Numbers marked
[estimate] are derived here, with the derivation beside them; the gantry's figures come from
`firmware/app/gantry/gantry_config.h`.

## Decision

### 0. The transport

| Option | What it is | For | Against | Evidence |
|---|---|---|---|---|
| A. External Control C client from the core runtime (ruled, M4-3) | A C library linked into `core/controller/`, talking to an External Control server inside Renode | Typed calls for time (`run_for`, current time), GPIO get, set and change callbacks, ADC set and get, sysbus read and write, SPI callbacks, CPU, machine reset, monitor commands (`renode_run_monitor_command`); no Python on the per-tick path (ADR 0005) | No typed UART, I2C or timer call (S, External Control API); 31 to 37 ms wall per 1 ms step, cause not isolated (S, Lockstep) | All five client examples built with `-Wall -Wextra -Werror`; run_for, GPIO set, get and callback, and ADC set ran (S, Setup and (a)); sysbus read and write are listed by S, not reported as run |
| B. Renode's monitor over a socket as the transport | Text monitor commands for every exchange | Everything the monitor can reach, including `WriteChar` on a USART | About 100 ms per command (S, External Control API): 100 s of wall time per simulated second if used every tick | UART input ran this way (S, (a)) |
| C. A GDB stub | Renode's GDB server, one connection per CPU | Registers and memory | No pin levels, no peripheral inputs, no time control beyond stepping the CPU; a second protocol beside A for no gain | Not run |
| D. A co-simulation plugin on Renode's side as the transport | Project code inside Renode's process that owns the lockstep and the pin exchange, built against Renode's internals | Any behaviour, no per-call socket cost | The lockstep, pin map and fault handling move out of `core/controller/` into Renode's process and language, against CTL-016 ("from the core runtime directly"); couples all of it to Renode's internal API and release cycle | Not run |
| E. pyrenode3 | Renode's internal API through Python.NET | Full access | Python on the per-tick path of the C++ core (against ADR 0005 and CTL-016) | Not run |

Option A stands: S found nothing against it except the slowdown, whose cause is not isolated, and the missing UART,
I2C and timer calls, which decision 3 closes without leaving A. The API page also documents an in-process transport
(`renode_connect_in_process`, Renode started inside the client's process, built with
`RENODE_API_TRANSPORT=in_process`); it is the same client and calls, so it is a measurement item for brief R2, not a
separate option (decision 6).

Decision 3 does need Renode-side code, which is D's drawback at a smaller surface: two peripheral models, an I2C
target answering from a register image and an HX711 frame source, each described in the chip's platform overlay under
`chips/<part>/`. They are accepted where D is not because they are peripheral models on Renode's peripheral
interface, the kind of file a platform description already includes, with no part in the lockstep, the time
ownership, the pin map or the fault handling, which stay in `core/controller/`; they are pinned with the Renode
version (`tools/renode.lock`) and covered by the chip's smoke test. The cost is real: a second language in the
repository if they must be compiled (C#) rather than scripted, and a break when Renode's peripheral interface
changes. Whether Renode accepts a scripted peripheral as an I2C target or a GPIO-driven device, or only a compiled
one, is not verified. It is checked at the start of brief R1, which runs first and owns the overlay, before any
other R1 work; the gate risk if it fails is stated in decision 3. Pass criteria, on the pinned release, with a test
firmware (not the gantry's), through the External Control client:

| Model | Built | Test firmware | Must be observed | Wall time |
|---|---|---|---|---|
| I2C target with image and write log | The peripheral attached to the platform's I2C controller in an overlay, its image and log regions on the system bus | Each period: writes one control register of a 7-bit device, then reads 14 bytes from a data register (auto-increment) | The 14 bytes equal the image the client wrote before that `run_for`, in every period of 1000; the client reads the control write from the log after the same `run_for`, device, register and byte exact; a device flagged NACK is not acknowledged and the firmware sees the failure | 1000 periods of 1 ms in under 60 s |
| HX711 frame source | The peripheral on two GPIO lines (PD_SCK in, DOUT out) in an overlay, image and log on the system bus | Each period: waits for DOUT low, clocks 25, 26 or 27 pulses in turn by bit-banging, assembles the 24-bit word | The word equals the image's, sign-extended, in every period of 1000, including 0x800000 and 0x7FFFFF; DOUT is high when the image's ready flag is 0; the log holds each read's pulse count in order | 1000 periods of 1 ms in under 60 s |

The wall-time bound is S's rate (31 to 37 s per 1000 steps) with about 1.6 to 1.9 times headroom [estimate]; a pass
proves the route, not its cost, which R2 measures.

### 1. Process and lifecycle

| Aspect | Options weighed | Decision |
|---|---|---|
| Where Renode runs | Child process over the socket transport; in-process transport inside the core runtime's process | A child process of the run, one per run, started at `load` and stopped when the runtime is destroyed (RAII: the child is terminated on every exit path, exceptions included). The in-process transport would put Renode's .NET runtime inside the Python process that hosts the core extension, under ASan in the sanitize preset; it is held back unless R2's measurement shows the socket dominates (decision 6) |
| How Renode is found | Downloaded at run time; a path in the chip file; a path in the run configuration | A path in the run configuration (`controller.renode.path`, host-specific, so not the chip file, which is design data). Never a download at run time. The pinned version (a tagged release, its URL, SHA-256) is held in one repository file, `tools/renode.lock` (brief R2 creates it). S ran a nightly, so R2 reruns S's smoke test on the pinned release before anything else |
| Version check | None; warn; refuse | At `load` the runtime runs the binary's version query and compares it with the pin. A missing binary, a non-executable path or a different version is `ControllerConfigError` naming the path, the version found and the version pinned (invariant 7). The client is vendored from the same pinned release (decision 5), so client and server match |
| Startup | Interactive monitor; a generated script | The runtime writes a script into `<work_dir>/renode-controller/<pid>-<n>/`: create the machine, load the platform description and its overlay from `chips/<part>/`, load the `.elf`, set the quantum, create the External Control server on a port the runtime chose; starts Renode headless on it; connects with a wall-clock timeout from the run configuration. A start or connect failure is `ControllerConfigError` with Renode's log tail |
| Inputs | | The platform description and overlay (decision 3) from `chips/<part>/`; the firmware image from the target build (brief R1, the `arm-none-eabi` preset): `FirmwareImage{path, tick_hz}` names either a firmware tree, built for the target before the run as the native runtime builds the host library (CTL-007), or an `.elf` file |
| Load checks | | As native (`core/controller/CLAUDE.md`, `load`): the board interface version and the tick rate the image was built with, read through `renode_sysbus_read` from the board layer's constant block (decision 5: its layout belongs in the board interface header); a mismatch is `ControllerConfigError` naming both values |
| Parallel runs | | Each run owns its Renode and its port; no Renode is shared between runs or tests |

### 2. Time and lockstep

The kernel owns time (KER-005, KER-009). The runtime never calls `renode_start` (free running); Renode's virtual time
advances only through `renode_run_for` (CTL-022).

| Aspect | Decision |
|---|---|
| One `tick` at kernel time t_k | Apply the pin inputs latched at t_k (decision 3), call `renode_run_for` for exactly one control period T, collect the outputs, publish them in the same kernel step. Inputs hold constant over the period (zero-order hold), as the native shim's latched levels do (ADR 0011 C3) |
| Clock relation | The runtime assumes Renode's virtual time does not go back on `renode_reset_machine` (not verified: the API page does not say; R2 checks `renode_get_current_time` before and after a reset and a reload, and if it does go back, the offset is rebased at each reset). The runtime keeps an offset, Renode time minus kernel time: T after the first tick, reduced by every period not advanced (freeze, slow-down gaps, brownout hold, decision 4). It compares `renode_get_current_time` with the expected value after each `run_for`; a difference is a run error (drift, invariant 7). R2 measures the call's cost and may check every N ticks, N in the run configuration, if it is significant |
| The firmware's own tick | The target board layer runs the application tick from SysTick at `MECHSIM_APP_TICK_HZ`. The application layer above the board interface is the same code in both modes (CTL-015); the board layer under it is the emulated target's own and is shaped for emulation (the SysTick phase, the step burst below, the debug block). Emulated mode therefore exercises the real application on the target's instruction set, interrupts and peripheral models, not the board layer a physical board would run; a board's own layer is tested on hardware, outside this ADR |
| Phase at start and after a reset | The board layer's reset handler starts SysTick as its first action, before clock and peripheral init, with the first expiry half a period after reset and the reload T after it, so SysTick interrupts fall at reset + T/2 + nT whatever init takes; interrupts before init completes are counted and skipped. The runtime issues every reset while paused at a period boundary; the API page says the reset takes effect at the next synchronization point and the guest may run up to one quantum q first, so the phase is T/2 + delta with 0 <= delta <= q, and the tick starts in [T/2, T/2 + q] of its period. R2 measures delta |
| Startup rule | Until the firmware's first application tick (the debug block's tick counter leaving 0), the runtime publishes zero outputs, as a held controller does, and does not apply the one-tick check. The first application tick arms the check. If it has not come within a startup limit (run configuration, in periods), the run ends with `ControllerError` naming the limit. The same rule applies after every reset and brownout recovery |
| One tick per period | Once armed, the runtime reads the tick counter each period (decision 3, debug channel) and ends the run if it did not advance by exactly one: a tick overrunning its period, or a clock configuration that disagrees with the model |
| Within a period | Firmware interrupts (SysTick, timers, USART, I2C) run inside Renode's virtual time; the kernel sees none of it. Pulses are counted over the period; levels are read at its end; the kernel sees the period as one tick, the native runtime's semantics |
| Step-pulse contract (board layer) | The tick's step burst for an axis starts after the application tick has written its outputs and ends before T - q, so changes reach the callbacks in the same `run_for`. With the tick starting at up to T/2 + q and running for e (its execution time in virtual time), the burst window is W = T - q - (T/2 + q + e) = T/2 - 2q - e. Bounds: q at most T/10 and e at most T/10 (the board layer records e in the debug block; a tick over the bound ends the run), so W >= T/2 - 3T/10 = 2T/10, 200 microseconds at T = 1 ms (corrected 2026-12-13: first written 3T/10; R1 found the arithmetic wrong). The gantry's 8 pulses per axis per tick (80000 steps per metre at 0.1 m/s; 48 step and direction callbacks per tick over three axes, each axis on its own timer) at S's 64 kHz (1601 rising edges in 25 ms, S, (a)) take 125 microseconds, inside W with a margin of 75 microseconds [estimate: 8 / 64 kHz]; the board layer's burst rate must be at least 8 / W, 40 kHz (corrected 2026-12-13 from 175 microseconds and 27 kHz; FW-035). The board layer sets the direction level before the burst and does not change it within one. A pulse train spread over the period is not allowed: it would mix two kernel ticks and, at a direction change, sign pulses with the wrong direction; changes in the last quantum reach the callbacks only in the next `run_for` (API page) |
| Step-pulse rule (runtime) | Each rising-edge callback is signed with the axis's direction level as last reported by its direction callback before that edge (callbacks assumed to arrive in change order within a quantum: R2 tests it). The tick's step count is the edges counted in the period. Edges of both signs on one axis in one period cannot be expressed by the board interface (one count and one direction per tick): the run ends with `ControllerError` naming the axis and time, a board-layer contract violation. The board layer also writes the pulses it emitted per axis into the debug block; a count that differs from the edges counted ends the run the same way |
| Latency against native | The native tick computes at t_k in zero simulated time; the emulated firmware computes from T/2 to at most 7T/10 after t_k (decision 2's bounds on q and e), and its step pulses fall later in the same period. The tick count of input-to-output latency is the same, but emulated and native results differ by up to about half a control period of latency, plus the startup periods. Whether G1 to G4 "pass with the same firmware" tolerates that is CTL-015's cross-mode tolerance, which is not set: an open item for the owner |
| Quantum | Renode's synchronization quantum (100 microseconds by default, API page, `renode_reset_machine`) is set by the runtime from the run configuration, at most T/10 (the step-pulse window above), dividing T; a larger value is `ControllerConfigError` |
| What determinism rests on | Shown (S, Lockstep): two fresh runs of 1000 steps of 1 ms gave an identical output hash, identical virtual time and an identical firmware loop count, with the 392-byte test firmware, on one Linux host. Not shown: the gantry firmware; inputs changing every tick; callbacks, ADC writes and encoder edges in the same run; resets and brownouts mid-run; runs longer than 1 s; another host, CPU or Renode version (S ran a nightly); a loaded machine. CTL-022's invariant test (run twice, compare the recording) is R2's to write and the gate's evidence |

### 3. The pin map across the boundary

Cost per call is not measured (decision 6). The runtime writes an input only when it changed since the last applied
value, and reads outputs by change callbacks where the API has them. After every reset and image reload the runtime
clears its record of applied values and applies every input before the next `run_for`, since the reset returns the
models' inputs to their defaults.

| Signal class (board interface field) | External Control call | Evidence | Decision |
|---|---|---|---|
| Digital inputs (`digital_in`) | `renode_set_gpio_state` | Ran (S, (a)) | Set on change, before `run_for` |
| Digital outputs, direction, enable (`digital_out`, `direction`, `enable`) | `renode_register_gpio_state_change_callback`; `renode_get_gpio_state` at load | Ran (S, (a)) | The runtime holds each pin's last level from the callbacks; the level published is the one at the period's end. Read once at load and after each reset for the initial levels |
| Encoder counts (`counter_delta`) | No timer call: `renode_set_gpio_state` on the A and B lines of a timer in encoder mode | Ran with 4 edges per step: CNT 0xF9C (3996) after 1000 steps (S, (a)) | The runtime turns each tick's count into quadrature edges on the two lines, applied at the boundary before `run_for`, in Gray-code order, direction from the sign; the board layer reports the timer's delta. Budget [estimate]: 60000 counts per metre at 0.1 m/s is 6 edges per axis per 1 ms tick, 18 for three axes, each one client call. The timer's input filter must be off in the board layer (edges at one instant). The 4-count shortfall is carried; R2's exit criterion is an exact count (edges applied equal the firmware's counted delta, every tick, both directions, across the counter's wrap at the chip's `counter_bits`) |
| Step pulses (`step_count`) | `renode_register_gpio_state_change_callback` on the step and direction pins | 1601 rising edges in 25 ms counted through a callback (S, (a)) | As decision 2's step-pulse contract and rule. Budget [estimate]: 8 pulses per axis per tick, 16 level changes, 48 callbacks per tick for three axes |
| PWM with a duty cycle | None needed | Not run | Refused by name at milestone 4: the board interface (2.2, and 3.0 of ADR 0018) has no duty-cycle field, so no design can bind one. CTL-009's "PWM channels" are read as the pulse outputs above (proposed wording below) |
| ADC (`adc_sample`) | `renode_set_adc_channel_value` | Ran: S set "999 mV" and the firmware read 0x4D7F at 16 bits (S, (a)) | The signal layer's code is converted to the voltage at the centre of that code with the chip file's `adc.resolution_bits` and `reference_voltage`, so the model's conversion returns the same code. Open for R2: the value's unit (not on the API page; S's report says mV), and the resolution: S read 16 bits on the H7 model while the gantry's chip file says 12 (a placeholder); R2 settles which the firmware's board layer configures and tests the round trip at code 0, full scale and both sides of a mid-scale step |
| UART transmit (`uart_tx`) | No typed call. Candidates: a file backend on the USART (S ran it); a socket terminal; the sysbus access callback | File backend: echo out worked (S, (a)). The API page ties `renode_register_sysbus_access_callback` to a `Bus.ExternalControlBusPeripheral`, not to a USART register, so it does not see the firmware's writes to the USART | File backend on the USART, read after each `run_for`; bytes read after `run_for` k are the tick's transmitted bytes. R2 must show that every byte the firmware transmits in a period is in the file when `run_for` returns (the gantry's `current_position` line every 100 ticks, back-to-back lines, a 64-byte tick); if not, the route is replaced before R3. A socket terminal is rejected: bytes cross outside virtual time (invariant 4) |
| UART receive (`uart_rx`) | No typed call: `renode_run_monitor_command` with the USART's `WriteChar`, one byte per command | Monitor input ran at about 100 ms per command (S, External Control API) | One `WriteChar` per byte, issued at the boundary while Renode is paused, only on ticks that carry bytes, at most the bytes SIG-038 delivers per tick. Cost [estimate]: a 48-byte line (the operator protocol's maximum) is 48 commands, about 4.8 s of wall time; G1 to G4 carry six operator messages, at most 288 bytes, about 29 s, against 35 to 43 minutes of run (decision 6). Ceiling: an emulated run whose test case schedules more than 512 operator bytes (about 51 s of monitor time [estimate]) is refused by name at load until a Renode-side receive path replaces this one. Whether one monitor command can carry a string is R2's to check. A socket terminal is rejected for invariant 4. S's "unusable per tick" holds for traffic on every tick, which the operator link does not have |
| I2C sensors (`bus_request`, `bus_reply`, ADR 0018) | No I2C call. Route 1: Renode's sensor models (LSM6DSO answered WHO_AM_I 0x6C, S, (a)) fed with values. Route 2: the signal layer's `SerialDevice` answers | Route 1 ran for WHO_AM_I only; route 2 not run | Route 2. Route 1 would answer from Renode's register model, not the catalog's (rate and scale tables, power-down gate, noise, delay), only for parts Renode models (S, Serial sensors: no MPU, BMI or ICM-42xxx), and could not express ADR 0018's faults: the firmware would see Renode's defaults, against invariant 1. Mechanism: the I2C target peripheral in the chip's overlay, with two regions on the system bus at addresses no firmware uses. The image: the runtime writes each bound device's registers and the window's fault flags with `renode_sysbus_write` before each `run_for`. The write log: the target appends every register write the firmware makes (device, register, bytes, in order); the runtime reads it with `renode_sysbus_read` after `run_for` and replays it into the `SerialDevice`, so the firmware's rate and full-scale settings and the power-down gate act in the signal layer from the next tick. Reproduced at milestone 4: register reads from the device state as of the tick start; control-register writes, from the next tick; NACK (a device flagged in the window does not acknowledge). Not reproduced: ADR 0018's bus-clock timing and its "reply at least one tick later" rule (Renode's controller model sets the transfer time, not verified); `bus_stuck`'s full-clock-time delay (the transfer fails at once); `bus_corrupt`'s per-transaction draws (the image's bytes are drawn once per tick from the same seeded child generator, so corrupted bytes are deterministic within a mode but differ from native's). The board layer's own mailbox implementation gives the refused list and the capacity rule on the target (ADR 0018), so those are the firmware's. An emulated run whose test case schedules `bus_stuck` or `bus_corrupt` is refused by name at load; the timing difference falls under CTL-015 |
| SPI sensors | `renode_spi_register_callbacks` through `ExternalControlSPIPeripheral` | Named, not run (S, Serial sensors) | Route 2 through the SPI callbacks, answering each byte from `SerialDevice`. The API page has the callbacks fire during `run_for` and return each byte, which likely closes the route without Renode-side code; R2 confirms with a burst read |
| HX711 frame channel (`frame_read`, `frame_ready`, `frame_value`, ADR 0018) | None: the board layer bit-bangs PD_SCK and reads DOUT inside one `run_for`; GPIO callbacks arrive at synchronization points, too late to answer each clock | Not run | The HX711 frame source peripheral in the chip's overlay, connected to the two GPIO lines, with an image and a log on the system bus as for I2C. Before each `run_for` the runtime writes the signal layer's state: the unread conversion word (24 bits) and its ready flag; the source drives DOUT low while ready and shifts the word out on PD_SCK's rising edges. After `run_for` the runtime reads the log (each read's pulse count, 25 to 27) and hands it to the signal layer's frame device, which clears ready and selects the next channel and gain, from the next tick, as ADR 0018's frame device does. Without it the gantry cannot run emulated once K3 moves its load amplifier onto the frame channel (the firmware reads the load every tick for the overload check, `firmware/app/gantry/`), so G1 to G4 fail at load. If R2 finds no Renode-side peripheral route (decision 0), the frame channel and I2C are refused by name and the emulated gate needs the owner's ruling: a design variant without them, or the gate moved |
| Debug channel (`state_code`, `fault_code`, `event_log`, CTL-018) | `renode_sysbus_read` | Listed by S, not run | The board layer copies the outputs that have no pin (state, fault, events), its tick counter and its emitted pulse counts into the debug block; the runtime reads it once per period. The block's layout is a contract (decision 5). It is the firmware's own reporting, not true state (invariant 1) |

CTL-009 coverage at milestone 4: GPIO in and out, timer encoder, step pulse outputs, ADC and USART are covered; I2C
and SPI by CTL-024 through route 2; the HX711 frame channel through the frame source. Refused by name, each with a
`ControllerConfigError` naming the mode, the pin or the fault: duty-cycle PWM; any CAN binding (the API has CAN
calls, the board interface has no field); a pin the chip file does not map to a Renode handle; `bus_stuck` and
`bus_corrupt` windows; operator traffic above 512 bytes per run.
A held read is available through the I2C target's hold flag (FW-051, M5-K5); a write cannot be held, since Renode's
controller model completes it in one call, and that is why the `bus_stuck` window, which answers ERROR for writes as
well, stays refused.

### 4. Faults

| Fault | Native today | Emulated decision | State that survives |
|---|---|---|---|
| Freeze (CTL-011) | Tick not called; levels hold, buffers empty | `run_for` not called while frozen: the whole machine stops, peripherals and timers included, matching native (levels hold, no pulses, buffers empty). The alternative, `renode_set_cpu_halted` with `run_for` continuing, lets timer-driven pulses and a watchdog run on; it is closer to a hung core but differs from native, and the watchdog was not run (S, (a)); proposed for a later milestone | Everything; the offset grows by the frozen duration (decision 2) |
| Slow-down (CTL-021) | Tick on every factor-th step | `run_for(T)` on the steps the party ticks, none between: the firmware sees one period per factor periods, as the native firmware sees one tick | Everything |
| Reset (CTL-012) | Fresh library copy, init | `renode_reset_machine` with the machine's reset macro set to reload the `.elf`, so flash, `.data` and `.bss` match a cold start; the API page: memory is not changed by the reset itself, the reset takes effect at the next synchronization point, the guest may run up to one quantum before it. The runtime issues it while paused, then re-applies every input (decision 3) and follows decision 2's phase and startup rules. Renode's virtual time is assumed not to go back (not verified, decision 2); the offset rule carries it | No firmware state; the signal layer's devices on their own rails (ADR 0018). On a board the RTC and backup domain survive a system reset; what Renode's machine reset does to their models is not verified. The board layer uses neither at milestone 4, and R2 records what the reset does to them |
| Brownout (CTL-013) | Held, outputs zero; recovery: fresh copy, init | Held: `run_for` not called, published outputs zero (the runtime's, as native, whatever Renode's pins hold). Recovery: the reset above | As reset; the offset grows by the held duration |
| Firmware hard fault | n/a | The board layer's fault handlers write the fault kind, the fault status registers and the stacked PC to the debug block and stop; the runtime reads it each period and raises `ControllerError` | Run ends |
| Renode error | n/a | A non-null `renode_error_t` from any call, or `renode_set_fatal_error_callback` firing: `ControllerError` with the error code and message | Run ends |
| Lost connection or exited child | n/a | Not described on the API page. The runtime treats any call error after load, a child exit (with its exit code) and a `run_for` exceeding a wall-clock limit from the run configuration as `ControllerError` | Run ends |

Every emulator fault ends the run with the kernel time of the tick, the cause and Renode's log tail (CTL-019,
invariant 7); none is retried.

### 5. The boundary and licences

| Aspect | Decision |
|---|---|
| Public interface | `core/controller/renode/` exposes `RenodeControllerRuntime` and `RenodeRuntimeConfig` (path, platform description, firmware image, work directory, control rate, quantum, startup limit, timeouts, the chip's pin handles) in standard types only. `renode_api.h` and every client type stay in `src/`, as `mechsim_board.h` does for native (CTL-017, invariant 5). The import-boundary hook and the invariant tier gain a rule: no include of the client outside `core/controller/renode/src/` |
| Runtime-to-firmware contract | The constant block (board interface version, tick rate), the debug block (state, fault, events, tick counter, emitted pulse counts, fault record) and their symbol names are a contract between the runtime and the target board layer. Held anywhere but `board_interface/`, they would be a second coupling (invariant 8). Decision: their layout goes into the board interface header, in the same version change as ADR 0018's 3.0, as structs and symbol names the target board layer defines and the application never touches; it comes back to the owner with that header change (brief K2 or R1) |
| Client source | Options: build from the Renode package; fetch at configure time; vendor. Decision: vendor the client's `lib/` and `include/` from the pinned release under `core/controller/renode/third_party/external_control_client/`, with the release and the licence file beside it, built as a static library, excluded from clang-tidy, warnings as errors kept (S: the examples built clean with `-Wall -Wextra -Werror`). Gated: no client is vendored before both licences below are read at the pinned release. As built (amended 2026-12-13): vendored with two local patches recorded in its README, 0001 (failures return `ERR_FATAL` instead of exiting, a reply timeout, a clean close is an error, `MSG_NOSIGNAL`, `renode_connect_with_timeout`; round 7 ruling 19) and 0002 (the process-wide callback table locked, each entry owned by its connection and released on disconnect; ruling 26, CTL-037) |
| Licence of Renode | MIT, copyright Antmicro: the repository's `LICENSE` file, read on the opensecura mirror at commit `edc0c89`, not at the pinned release. R2 reads it at the pinned release |
| Licence of the client | Not verified: it lives in the same repository under `tools/external_control_client/`, and `include/renode_api.h` at commit `edc0c89` carries no licence notice. R2 reads it at the pinned release |
| Licence of the portable package's bundled components | Not verified; CI only downloads and runs the package, the repository does not redistribute it |

### 6. Performance

| Item | Value |
|---|---|
| Measured | 31 to 37 ms of wall time per 1 ms step, about 30 times slower than real time, cause not isolated (S, Lockstep), on the test firmware with no per-tick pin traffic reported |
| A 26 s gantry case [estimate] | Renode alone: 26000 steps x 31 to 37 ms = 806 to 962 s, a floor. With the physics side (80 to 110 s on the owner's machine, `docs/queue.md`, engine step performance): 886 to 1072 s, 15 to 18 minutes |
| G1 to G4 emulated (CTL-015) [estimate] | 62 s of simulated time in total: 62 x (31 to 37) s of Renode plus 62 x (3.1 to 4.2) s of physics (80 to 110 s per 26 s) = 2113 to 2556 s, 35 to 43 minutes |
| Uncosted calls | About 70 External Control calls per gantry tick at full speed (18 encoder edges, 48 step callbacks, direction, ADC and level changes, one debug read, one time check), none costed: S's rate had no such traffic. Each 0.1 ms of per-call cost adds 70 x 0.1 ms x 62000 ticks = 434 s, about 7 minutes, to G1 to G4 [estimate] |
| R2 measures first, before the pin map | (1) one `renode_set_gpio_state` and one `renode_get_current_time` round trip: the per-call cost; (2) `run_for(1 ms)` alone with an idle firmware against a busy one: the emulation cost; (3) the quantum from 100 microseconds down, within the T/10 bound; (4) the socket transport against the in-process one; (5) a full gantry tick with decision 3's calls |
| Batching levers | Change-only writes; callbacks instead of reads; one debug-block read per period; a quantum at decision 2's T/10 bound; the in-process transport (owner review, decision 1) |
| Proposed for the gate | G1 to G4 pass on emulated mode within CTL-015's tolerance, and the four cases finish in one CI job under 60 minutes. The headroom is at most 1.7 (60 / 35) and as little as 1.4 (60 / 43) before any per-call cost; a per-call cost of 0.23 to 0.35 ms would consume it [estimate: the 17 to 25 minutes left under 60, divided by 434 s per 0.1 ms per call]. The 60 minutes is not comfortable; R2 reports its measurement first, and the owner sets the job limit from it. A rate that misses the limit is reported with R2's breakdown, not hidden by shortening cases |

### 7. CI and hosts

| Aspect | Decision |
|---|---|
| Hosts at milestone 4 | Linux only: S ran the Linux portable build, which needed no mono or dotnet (S, Setup); `ubuntu-24.04` and `windows-2022` runners were not run (S, Hosts). On Windows the emulated runtime is not built, and asking for emulated mode is `ControllerConfigError` naming the host |
| How CI gets Renode | The pinned release (not `renode-latest`, the nightly S used) downloaded in the workflow, checked against the SHA-256 in `tools/renode.lock`, unpacked, cached with the version and checksum as the key |
| Size | 72.8 MB for the portable archive (S, Setup; the nightly; the release's size is R2's to record) |
| Where | A Linux job (R3), on `round/**`, main and pull requests; the C++ tests of the runtime that need Renode run in that job only and are labelled so other jobs skip them |
| Cloud sessions | The download host (`builds.renode.io`) must be reachable; if a session's network refuses it, Renode work runs through the workflow (plan, consequence (c)) |

### The part (M4-3)

The STM32 H7 on `platforms/boards/stm32h7_renode_reference_platform.repl`, ruled by the owner on 2026-12-12 after
report S. GPIO, encoder timer, pulse output, ADC, USART and I2C worked on it; the independent watchdog and SPI
models are present and were not run (S, (a)). Choosing the gantry team's NUCLEO-G474RE instead would cost a platform
written from the reference manual: no G4 platform or board file ships with the release; a hand-written platform from
generic models proved GPIO, the encoder timer and determinism only; the G4 ADC, HRTIM, CORDIC and the RCC, PWR and FLASH
stubs are missing; USART, I2C, SPI, PWM and ADC were not run on it; its memory map was not checked (S, (b)). That is at
least one model-writing brief (ADC, RCC, PWR, FLASH) plus the smoke test repeated on the result, before R2 can start.

## Consequences
- `core/controller/renode/` (brief R2): `RenodeControllerRuntime` implementing `ControllerRuntime`; the vendored
  client (after the licence gate); the process lifecycle, version check, script and timeouts; the phase, startup and
  one-tick rules; the pin map, the step-pulse rule and the debug-block reads; the fault handling of decision 4; Linux
  only. First, in order: S's smoke test on the pinned release; the per-call and emulation costs (decision 6).
- `chips/<part>/` (brief R1, first item: the feasibility check of decision 0 for the two overlay peripherals, with
  its pass criteria): the platform description at the pinned Renode version with its source path; the overlay
  with the I2C target and the HX711 frame source; the chip file's Renode handles per pin (`chips/README.md`, Emulated
  mode).
- `firmware/board/<chip>/` (brief R1): SysTick started first in the reset handler at half-period phase; the step burst
  within W = T/2 - 2q - e after the tick (decision 2) with the direction set before it; the per-tick zero fill (ADR 0018); the constant
  and debug blocks; fault handlers that write the debug block; the encoder timer's input filter off; no RTC or backup
  domain use.
- `board_interface/mechsim_board.h`: the constant and debug block layouts and symbol names, with ADR 0018's 3.0 (a
  contract change for the owner).
- `tools/renode.lock`: version, URL, SHA-256 (R2); the CI job (R3).
- The import-boundary hook and the invariant tier: no client include outside `core/controller/renode/src/`.
- Determinism (CTL-022) rests on decision 2 and must be shown again with the gantry firmware by the invariant tier.
- Emulated runs cost about 30 times real time until R2's measurements say otherwise; CI time grows by the emulated
  job.
- Proposed for brief R2 (no requirement text or open parameter is changed here):
  - CTL-009: "GPIO, timer encoder and pulse outputs, ADC and USART" in place of "PWM channels"; duty-cycle PWM refused
    by name.
  - CTL-011: emulated freeze as "Renode is not advanced" in place of "the core is halted".
  - CTL-018: the emulated debug channel as the board layer's debug block read over the system bus.
  - CTL Open parameters, "Renode transport" row: "External Control C client, vendored, from a per-run Renode child
    process (ADR 0019)", owed by the owner on review of this ADR.
  - New rows: the Renode version check at load (`ControllerConfigError`); the image's board interface version and tick
    rate checked at load; the startup limit and one firmware tick per period, else a run error; the step-pulse
    contract and the mixed-direction error; Renode virtual time checked against the kernel's with the offset rule;
    re-applying inputs after a reset; a wall-clock limit per `run_for`; the refusals by name (duty-cycle PWM, CAN,
    unmapped pins, `bus_stuck`, `bus_corrupt`, operator traffic above 512 bytes, Windows hosts).

## Amendment 2026-12-13: as built in round 7 (proposed, the owner confirms at the milestone 4 gate)

Briefs R1 to R3 built the transport (CTL-008, CTL-009, CTL-016, CTL-017, CTL-019, CTL-022, CTL-027 to CTL-037; FW-034
to FW-039, FW-051, FW-052). Decision 2's window and decision 5's client are amended in place where marked.
- Decision 0: both overlay models compiled C#, 1000 of 1000 periods each (R1).
- Decision 2: Renode's virtual time does not go back on a machine reset (R2); Renode's SysTick counts RELOAD cycles per
  period where silicon counts RELOAD + 1 (FW-034). Startup hold (CTL-029): UART bytes and counter deltas of the startup
  periods are held and delivered in the first period after the firmware's first tick. The H7 stays at its 64 MHz reset
  clock and a tick over T/10 (6400 cycles) is a firmware defect (round 7 ruling 32); worst ticks on G1 to G4 34.9 to
  64.0 percent of the bound, G12 68.8 percent measured once (K4d).
- Decision 3, deviations: output levels are read each period with `renode_get_gpio_state` (callbacks only for step and
  direction edges, through the step barrier); ADC codes from the centre voltage in whole millivolts (within 10 codes at
  16 bits); a restart is the `machine Reset` reload macro and UART receive a `WriteChar` script, both through
  `run_script` (512 bytes per run); Renode ignores the USART FIFO enable. The image's settings (`MECHSIM_H7_I2C_BUS`,
  `_I2C_HZ`, `_FRAME_CHANNEL`) are CMake cache variables of the `stm32h7` preset. A held read is available through the
  I2C target's hold flag (FW-051, M5-K5); a write is not, since the model completes it in one call, so `bus_stuck`
  stays refused.
- Decision 4: a lost connection, a call error and a reply past its timeout are each a `ControllerError` naming the
  cause with the Renode log tail; the child's process group is ended and reaped (CTL-034).
- Decision 5: licences read at the pinned release, MIT, Antmicro, for Renode and the client (R2). No SVD is vendored:
  none ships with Renode and the one found carries no licence, against the root `CLAUDE.md`'s "Chip" row.
- Decision 6, measured on the pinned release (R2): `run_for(1 ms)` 1.4 to 2.0 ms of wall time, socket calls 25 to 120
  microseconds, a full gantry tick 3.2 to 3.8 ms, the quantum without effect, so no batching lever was needed. G1 to G4
  emulated: 333 s on the session machine (R2c), 186.6 s on CI (4d66ec2), against 2113 to 2556 s estimated above. The
  job's limit stays at 60 minutes until the owner sets it.
- Decision 7: the `emulated` workflow (job `renode`, INV-020) runs on main, `round/**`, `claude/**`, `wip/**-land*` and
  every pull request, bookkeeping paths ignored (round 7 ruling 27), with `MECHSIM_REQUIRE_RENODE=1` so a skip fails.
- Chip data: the H7's facts sit in `mechsim/testing/core_wiring.py` (overlay peripheral names, the stock `i2c1` sensors
  removed, machine name, vector table offset, the preset, the image settings, the encoder timers' channels); they move
  into `chips/stm32h7/chip.yaml` before a second emulated chip (round 7 ruling 33, milestone 4 gate audit F1).

## Open items
- The STM32 part: closed, the H7 reference platform (owner 2026-12-12, M4-3).
- Cross-mode tolerance (CTL-015), owner: emulated and native results differ by up to about half a control period of
  latency plus the startup periods; whether G1 to G4 pass with the same firmware under that is the tolerance to set.
  Ruled 2026-12-22: every recorded pin equal row for row, G2 to G4 sending `home` at 10 ms, past the startup hold.
- The gate's CI limit: 60 minutes, the job's G1 to G4 measured at 186.6 s on CI (amendment); the owner sets it.
- Closed in round 7 (amendment): the Renode-side peripherals (compiled, decision 0 passed), virtual time on a reset
  (does not go back), the licences (MIT, read at the pinned release), the exact encoder count, the run seed (`emulation
  SetSeed` from the run seed, first in the start-up script).
- SPI in emulated mode: refused by name (CTL-024); the I2C timeout path on Renode (FW-051) not yet shown.
- The chip data's move out of `core_wiring.py` (round 7 ruling 33): before a second emulated chip.
- Windows hosts: not run; Linux only at milestone 4.
- UART: transmit by the file backend must be shown complete per `run_for`; receive is one monitor command per byte,
  capped at 512 bytes per run until a Renode-side receive path replaces it.
- Not run by S: the independent watchdog, SPI (`ExternalControlSPIPeripheral`), sysbus read and write, the I2C target
  and the frame source, `renode_reset_machine` timing and its effect on the RTC and backup domain, callback order
  within a quantum, connection-loss behaviour; and everything on the pinned release rather than the nightly.
- The ADC value's unit and resolution (16 bits read by S, 12 in the gantry's placeholder chip file).
- The cause of the 30 times slowdown and the in-process transport (owner, if R2 proposes it).
- The encoder count: 3996 for 4000 edges (S, (a)); an exact count is R2's exit criterion.
- Whether Renode holds a random seed that the run seed must set (D1): not read; R2 checks.
- Freeze with the core halted and peripherals running (watchdog behaviour): a later milestone.
