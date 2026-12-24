# core/controller: contract

Namespace `mechsim::controller`. Target `mechsim_controller` (links `${CMAKE_DL_LIBS}`); tests `mechsim_controller_tests`,
`mechsim_controller_native_tests`. Public headers include only `pins/pins.hpp` (target `mechsim_pins`), `signals/pin_binding.hpp`,
`kernel/party.hpp` and `kernel/time.hpp`, never a kernel physics header (CTL-014, invariant 1); `mechsim_board.h` only privately in `src/`.

## Headers (`include/mechsim/controller/`)

| Header | Items |
|---|---|
| `controller_runtime.hpp` | `PinInputs`, `PinOutputs` (no heartbeat; header v3.0: bus replies, refused tags, frame fields in; bus requests, frame reads out; runtime-side `bus_refused_bus/device`, `peripheral_epoch`, `peripheral_reset_cause`), `BusRequest`, `BusReply`, `EventLogEntry`, size constants, `FirmwareImage{path, tick_hz}`, `ControllerRuntime` (`load`, `reset`, `tick`, `freeze`, `brownout`, virtual `held_in_reset()` default false), `ControllerConfigError` (load), `ControllerError` (run), `NullControllerRuntime(Rate)` |
| `channel_map.hpp` | `PinSlot` (no direction/enable); `slot_capacity()`; `slot_accepts()`; `ChannelAssignment{signal, slot, channel}`; `ChannelMap`: `add()`, `find()`, `entries()`, `check_bindings()`, `assign_axis(axis, AxisChannels{dir_channel, enable_channel})`, `axis()`; `derive_axis_levels()` (CTL-006) |
| `controller_party.hpp` | `ControllerPartyConfig{name, rate, pin_inputs, rails, rail, latency_ticks}`; `ControllerParty(unique_ptr<ControllerRuntime>, config)`: role controller, publishes `<name>.pin_outputs`; a `ControllerError` from its step is rethrown as "controller party '<name>' at kernel time <s> s, tick <n>: <cause>" (CTL-019); with `rail`: reset on the first step, brownout on a voltage change; `schedule_freeze(start, end)`, `schedule_slowdown(start, end, factor)`; bus deliveries (CTL-026, below); `record` writes the state code, the fault events and the bus drop events |
| `native_controller_runtime.hpp` | `board_interface_version()`; `placeholder_brownout_threshold_v`; `HostBuildRequest` (`application`: absolute folder with the design's own C sources, `/` separators, empty for the tree's own; FW-072), `build_host_firmware()` -> `{library, log}`; `NativeRuntimeConfig{control_rate, work_dir, brownout_threshold_v, channels, app_target, cmake_command}`; `NativeControllerRuntime` + `channel_map()`, `library_path()`, `build_log()`, `ticks_run()`, `inits()`, `frozen()`, `held_in_reset()`, `supply_voltage()` |

## Emulated runtime (`renode/`, ADR 0019; CTL-008, CTL-009, CTL-016, CTL-017, CTL-027 to CTL-037)

Target `mechsim_controller_renode` (Linux; elsewhere `src/renode_unavailable.cpp` refuses by name), header
`renode/include/mechsim/controller/renode_controller_runtime.hpp` in standard types only; the vendored client
(`renode/third_party/external_control_client/`, static `mechsim_renode_client`, README holds the licence record and
local patch 0001: failures return `ERR_FATAL` instead of exiting, a reply timeout, a clean close is an error,
`MSG_NOSIGNAL`; `renode_connect_with_timeout`; local patch 0002, CTL-037: the process-wide table of 1024 callbacks
locked, an entry owned by its connection and released by `renode_disconnect`, `renode_callback_table_usage`) is
included only by `renode/src/` (`tools/check_imports.py` INCLUDE_RULES). Tests `mechsim_controller_renode_tests`
(label `renode`): Renode cases skip unless `MECHSIM_RENODE_PATH` names the pinned release, and fail instead with
`MECHSIM_REQUIRE_RENODE=1` (workflow `emulated`, job `renode`, INV-020); the image is
`firmware/build/stm32h7/mechsim_fw_app.elf` (stm32h7 preset) or `MECHSIM_RENODE_TEST_ELF`. `src/callback_table.hpp`
(`detail::renode_callback_table_use()` -> `{in_use, capacity}`, standard types) is for the tests.

| Item | Behavior |
|---|---|
| Free functions | `read_renode_lock(file)` -> `{version, build}`; `renode_reported_build(path)` (`--version`'s `build:` line); `elf_symbol_address(elf, name)` (ELF32 LE symtab); `renode_runtime_available()` |
| `RenodeRuntimeConfig` | rate, `renode_path`, `pinned_build`, `work_dir`, platform, overlay, models, `unregister_peripherals`, `machine_name`, `vector_table_offset`, `quantum_us` (<= T/10, divides T), `startup_limit_periods`, `connect_timeout_s`, `run_for_timeout_s`, `reply_timeout_s`, `callback_timeout_s` (each in (0, 3600] s), `run_seed`, block addresses (else ELF symbols), `brownout_threshold_v`, `adc_resolution_bits`, `adc_reference_v` (needed with an ADC channel), `channels`, `pins` (`RenodePinHandle{slot, channel, peripheral, index}`; a counter channel has two, A then B) |
| `load` | config checks (refusals by name) -> tick rate -> version check -> `<work_dir>/renode-controller/<pid>-<n>/` with `start.resc` (`emulation SetSeed` first, platform, models, overlay, unregisters, reload macro `reset`, quantum, External Control server on a free port), `reset.resc`; Renode headless (`--disable-gui --plain --port -1`: no Monitor port, own process group, log `renode.log`); connect with a wall-clock timeout; constant block check |
| `tick` | held: zeros; frozen: `held_levels`, no `run_for`; else (UART bytes and counter deltas of the startup periods held and delivered in the first period after the firmware's first tick, CTL-029) changed digital inputs, encoder edges (Gray code, `detail::Quadrature`, at most 32767 per tick, the net count since reset in [-32768, 32767] from the board layer's mid-scale start, FW-039), changed ADC codes (centre voltage in whole mV), UART rx (`WriteChar` script, 512 per run), `run_for(T)`, child alive, wall limit, virtual time = expected, debug block (36 words): fault record, board flags, startup rule, one tick per period, magic; the step barrier (callbacks counted per axis in `detail::StepTally` until they equal `emitted_pulses`, `callback_timeout_s`; both signs, excess, or a sign other than the period-end direction level: `ControllerError`); UART tx from the USART's file backend (`<session>/uart-<usart>.tx`, > 64 per period throws); levels by `renode_get_gpio_state`; state, fault, events from the debug block (CTL-035) |
| Failures (CTL-034) | a lost connection (`on_fatal` stores it; the next period names it), a call error (the child's exit appended when it has ended), a reply past `reply_timeout_s`: `ControllerError` "emulated controller: <cause> (after N periods, Renode virtual time X us expected); Renode log tail:"; the destructor closes the connection, then SIGTERM, SIGCONT, 2 s grace, SIGKILL to the process group, reaped; `renode_pid()` for tests |
| `worst_tick()` | `RenodeWorstTick{tick_cycles, tick_period, burst_end_cycles, burst_period}`: the largest tick and burst-end cycles read from the debug block since load (recorded before the board flags are judged), each with its period (run_for count); zeros before the first read; `<session>/worst-tick.txt` (four `<key> <value>` lines) written at load (zeros) and rewritten when one grows, for callers without the runtime; a failed write ends no run: reported once on stderr, the file removed, never stale (CTL-038) |
| `firmware_ticks()`, `firmware_skipped_ticks()` | the debug block's tick counter and its skipped SysTick expiries (before init completed, FW-034) as last read; their sum is the periods run since load or the last machine reset (CTL-010) |
| `reset`, `brownout` | as native; a restart after the first is `machine Reset` (reload macro) while paused, debug block zeroed, inputs re-applied (encoder phase back to 0), offset rebased if time went back |
| Buses and frames (route 2, CTL-036) | `RenodeRuntimeConfig::bus_target` `{peripheral, bus}` and `frame_source` `{peripheral, channel}`, addresses from the overlay (`repl_peripheral_address`); before `run_for` each `PinInputs::bus_image` (from a `SignalLayerConfig::serve_bus_images` layer) into the I2C target's slot (changed words; whole after a reset), `BusImage::hold` as the target's flag bit 2 (`target_flag_hold`: a read of that device returns no byte, FW-051's timeout; a test hook no signal-layer path sets), the frame word and ready flag into the HX711 source; after it both logs read and cleared: `PinOutputs::bus_log` (writes and reads in order; the layer replays them, `SignalLayer::replay_bus_log`) and `frame_read` from the pulse count (one read, 25 to 27). `src/step_tally.hpp` (`detail::StepTally`, `detail::Quadrature`, no client types) is also included by the tests; the probe image `firmware/app/probe/renode_probe.c` (`mechsim_fw_renode_probe`, target builds only, or `MECHSIM_RENODE_PROBE_ELF`; digital_in[9..11] drive a bus write, a 12-byte read and a frame read) drives the pin map and bus tests. Tests build on Linux only; elsewhere `tests/test_renode_unavailable.cpp` checks the refusal, and on Linux the same file also builds against `src/renode_unavailable.cpp` as `mechsim_controller_renode_refusing_tests` (no `renode` label) |

## Native runtime (CTL-002 to CTL-007, CTL-011 to CTL-013, CTL-018)

| Step | Behavior |
|---|---|
| `load`, directory | `cmake --preset host -S <tree> -B <work_dir>/native-firmware/host -DMECHSIM_APP_TICK_HZ=<tick_hz> -DMECHSIM_FW_BUILD_TESTS=OFF`, with `-DMECHSIM_FW_APPLICATION=<application>` when one is set, `cmake --build ... --target <app_target>_native` -> `lib<app_target>_native.so` |
| `load`, file | Loads a library built that way (or a fixture with the four entry points) |
| `load`, checks | `tick_hz` equals the control rate before building; `mechsim_app_board_interface_version()` equals the runtime's header version; `mechsim_app_tick_hz()` equals the control rate. Failures: `ControllerConfigError` with tool output or `dlerror` |
| Isolation | Each load copies the library to `<work_dir>/native-controller/<pid>-<n>/` and `dlopen`s it `RTLD_NOW|RTLD_LOCAL` (RAII), so runtimes never share firmware statics |
| `reset(rail)` | Rail (0 V when off) at or above threshold (optional; unset throws): fresh copy, init; below: held |
| `brownout(v)` | Below threshold: held, outputs zero; recovery after a reset: fresh copy, init |
| `tick` | rx count > 64, reply or refused count > 8 throw; frozen: `held_levels()` (levels hold, buffers empty), no call; held: zero outputs; else copy field for field (replies up to their count), call tick on zero-filled outputs, derive direction/enable, tx count > 64 or event count > 16 throws `ControllerError`; contract errors (CTL-025) name field and value: `bus_request_count` > 8, a request's `write_count` > 16 or `read_count` > 32, `frame_read` not 0/25/26/27; requests copied up to their count |

Polled (ADR 0011 C3): deltas and levels pass through unchanged; no threads, no interrupts.

Windows (`#ifdef _WIN32` branches; POSIX path unchanged): the host build runs through `CreateProcessW` (quoted command
line, stdout and stderr on one pipe, exit code from `GetExitCodeProcess`); loading is `LoadLibraryW` /
`GetProcAddress` / `FreeLibrary` on the same private copy; errors from `FormatMessageW`. The library name comes from
`native_library_name(app_target)`: `<app_target>_native.dll` on Windows. Firmware and mirror fixtures export through
`WINDOWS_EXPORT_ALL_SYMBOLS`. The MSVC environment (`cl`, Ninja) must be active wherever a host build runs.

## Tests

`tests/fixtures/mirror_app.cpp`: four shared fixtures (matching, version + 1, no version, 250 Hz). The
ctest fixture `mechsim_controller_native_reference_build` runs the hidden `[native-build]` case once (one real host
configure of `firmware/app/main_tick.c`); other native tests load its library from `native_work/reference/`.
`renode/tests/test_renode_runtime.cpp` adds "the image's SysTick handler runs once per period, from load and after a
reset" (CTL-010, FW-034: ticks plus skipped equal the periods at each of 20, from load and after a machine reset) and
"a held read answers ERROR after its timeout, no earlier, and the next transaction is clean" (FW-051, through
`BusImage::hold`); `ctest -R` matches these names, not the tags.

## Scheduled faults and latency (`ControllerParty`, CTL-011, CTL-013, CTL-020, CTL-021, KER-021)

| Item | Behavior |
|---|---|
| Windows | Kernel ticks [start, end), scheduled before `start()` (later: `KernelConfigError`); end <= start or start < 0: `KernelConfigError` at the call; act at the party's first step at or after each bound (KER-023); a window holding none of the party's steps at its nominal rate: `KernelConfigError` at `start()`; with windows, a step period other than the nominal one faults the first step |
| Freeze | `freeze(true)` at the window's first step, `freeze(false)` at the first step at or after its end; the runtime is still ticked and returns held levels; physics and signals keep stepping. Overlapping freeze windows: `KernelConfigError` at `start()`; adjacent ones stay frozen |
| Slow-down | Integer factor >= 2 (else `KernelConfigError`); runtime ticks on the window's first step, then every factor-th step; between, `held_levels` of the last output. Overlapping slow-down windows: `KernelConfigError` at `start()`; a freeze inside a slow-down is allowed |
| Events | Each start and end: `RecordedEvent{t, "kernel", "fault", "<freeze or slowdown> start <party>[ factor N]"}` / `"... end <party>"`, on the first row after the step |
| Latency | `latency_ticks` control ticks through a FIFO; zeros until the first delayed output; events and state codes delay with the pins; transport latency, not flushed on freeze or brownout; 0 publishes the runtime's output unchanged |
| Bus deliveries (CTL-026, ADR 0018) | A step's replies, refusals and frame read-done reach the firmware only on a ticked step; frozen or skipped slow-down steps carry them (replies in completion order, then this step's) to the next ticked step; more than 8 waiting: `ControllerError` (capacity invariant). `reset()`, or a `brownout()` that makes `held_in_reset()` true, counts `peripheral_epoch` up (published with `peripheral_reset_cause`), drops the carried deliveries, and every delivery arriving while held is dropped: `RecordedEvent{t, <party>, "bus_dropped", "dropped reply\|refusal bus B device D tag T cause reset\|brownout"}` or `"dropped frame read channel C cause ..."` |
| Brownout | Rail voltage from `signals.rails` (SIG-022); threshold is `NativeRuntimeConfig::brownout_threshold_v`, which the driver fills from the chip file's `brownout_threshold` (`chips/<chip>/chip.yaml`); default `placeholder_brownout_threshold_v` (2.7 V) |

`tests/test_controller_faults.cpp` (native test binary, mirror fixture) covers these through `CoSimKernel`.
`src/windows_text.hpp` (internal, Windows only): `detail::widen`, `narrow`, `error_text(DWORD)` shared by the host
build and the runtime.

## Per-tick use (KER-009)

Step 4: after sensors latch, `tick` runs once per control period; outputs then go to the signal layer. Physics and
signals keep stepping while frozen (KER-021). No Renode type crosses this interface (CTL-017).

## Section index

| Section | File | Line |
|---|---|---|
| Test party and harness | tests/test_controller_faults.cpp | 60 |
| Freeze and slow-down | tests/test_controller_faults.cpp | 208 |
| Schedule validation | tests/test_controller_faults.cpp | 313 |
| Output latency | tests/test_controller_faults.cpp | 410 |
| Brownout | tests/test_controller_faults.cpp | 470 |
