# M4-K2c: review fixes for K1, K2 and K2b (unbound buses, trusted counts, the frame word's path, eleven minors)

Group review of K1, K2, K2b (`docs/briefs/round-07/review-m4-k1-k2.md`; findings in `docs/queue.md`, round 7, K2):
accept with fixes, no blocker, two majors, minors. The reviewer's probe is `/home/user/scratch-07-k-review/probe.cpp`
and its oracle check `oracle.py`; the timing, capacity, device facet, shim and fault mechanics were found right and are
not to be reworked.

Agent: module-writer (Opus), FRESH (K2b's transcript is long; this brief is the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-k2` on `wip/07-k2` (tip 9054473, pushed; builds present). Read first: this brief;
`docs/briefs/round-07/m4-k2.md` and `m4-k2b.md`; ADR 0018; `core/signals/CLAUDE.md`; the files named below. Call cap 90.
One commit "M4-K2c: review fixes (unbound buses answer, counts checked, the frame word through the amplifier, minors)",
no trailer, no push; author the configured identity (check `git config user.name` gives Tex Bonham). K3 runs beside
you on `wip/07-k3` (the gantry onto the buses) and will merge this commit before its baseline regeneration: keep the
change set to what is listed.

## Majors

1. M1, a design with no bus or frame binding swallows requests (`core/signals/src/signal_layer.cpp:405-419` sets
   `controller_hz_` only when a bus or frame is bound; `:463-468` returns before the hub is built; `:963` never calls
   `step_buses`). Five ticks of requests on such a layer give 0 replies, refusals and events; SIG-042 and ADR 0018 say
   a bus index the design does not bind answers ERROR and nothing is dropped silently. Fix: build the hub whenever the
   controller rate is known; a test with no binding at all (ERROR at the next tick, as with one bound bus and an
   unbound index). Ruling 13 (round 7, planned default): a `frame_read` on a channel the design does not bind ends the
   run naming the channel (the frame fields have no status to carry an answer; invariant 7); a test.
2. M2, the hub trusts `write_count` and `read_count` (`serial_bus.cpp:574`, `:579`; the reviewer's probe with
   `write_count` 200: AddressSanitizer heap-buffer-overflow at `serial_bus.cpp:349`). Native mode's shim checks them,
   but R2's runtime publishes `PinOutputs` through the same layer path. Fix: check both counts where the layer checks
   `bus_request_count` (`signal_layer.cpp:566`) and end the run naming field and value (invariant 7); a test at the
   limits (16 and 17 written, 32 and 33 read), run once under `debug-sanitize`.

## The frame word's path (from the review's notes for K3; a behaviour fix here)

A frame-bound amplifier reads `input_voltage()`, so the amplifier's own offset, noise and injected faults never reach
the frame word. The HX711 is the amplifier and its converter: form the word from the amplifier component's modelled
path (its offset and noise as the analog output applies them, its injected faults, the gain of the channel and gain
selected by the last read: 128, 32 or 64), then the 24-bit two's complement conversion with the part's full scale
plus or minus 0.5 AVDD / gain. State the path in SIG-043 and test that an amplifier fault (stuck or offset, whichever
the component has) reaches the word.

## Minors

1. The HX711's power-up selection is sourced, not a placeholder: the Avia datasheet's "Reset and Power-Down"
   ("After a reset or power-down event, input selection is default to Channel A with a gain of 128"); confirm it in
   the V2.0 file the part cites and correct `load_cell_amplifier.yaml`'s `frame_device` (move 25 out of
   `placeholders`), SIG-043 and LIB-037. A power-down (rail drop) resets the selection to 25: native mode does that
   already through the device's rail; say so.
2. SIG-041 says the corruption fraction is (0, 1]; `SerialBusHub::add_fault` accepts [0, 1] (`serial_bus.cpp:466`):
   refuse 0, as the schema does.
3. Two `bus_corrupt` windows on one component draw the same sequence (a fresh `SignalRng` on the same seed,
   `serial_bus.cpp:478`, `signal_layer.cpp:542`): key the child seed by the window too (for example
   `component + "/bus_corrupt/" + the window's index in the case`), state it in SIG-041, test two windows differ.
4. A fractional bus clock passes design load and fails at run wiring (`mechsim/testing/core_wiring.py`,
   `_whole_hertz`): move the check into the design's validation with DES-053's other bus errors, with a test.
5. SIG-045: say the noise conversion sd = density x sqrt(ODR / 2) is the ideal anti-alias band (white noise behind a
   brick-wall filter at ODR / 2), and that a first-order low-pass at ODR / 2 would give about 25 percent more (noise
   bandwidth pi / 2 larger); the choice is recorded for the owner, the code unchanged.
6. NACK timing: a real address NACK ends after the address byte; a `bus_nack` fault or an absent device now takes the
   full transaction time. Make an address NACK take 1 + 9 + 1 clocks (START, address with its acknowledge, STOP), a
   data NACK end after the byte not acknowledged; spec line in SIG-042; the oracle numbers of K2's list for acknowledged
   transactions unchanged.
7. A frame channel completes a conversion on the first tick after its rail returns (`frame_channel.cpp:29-31, 41`).
   The part needs its settling time after power-up: start the conversion count from the rail's return, so the first
   conversion completes one conversion period after it, and cover the settling itself by ruling 6's approximation
   line (state it in SIG-043).
8. Two event vocabularies: the party records drops as kind `bus` ("dropped reply ..."), the layer as `bus_dropped`;
   a transaction executed but undelivered at a reset appears as `bus_transaction` then `bus_dropped`. Use one kind for
   drops across both (`bus_dropped`), and state the pair in SIG-040.
9. DES-043 still names the withdrawn `imu` type: correct it.
10. The LSM6DSO's CTRL3_C (0x12) is unmapped, so a driver's reset or BDU write is acknowledged and ignored and it reads
    0x00, where the part (and Renode's model) reads 0x04 (IF_INC set): add it to the catalog's register map as a
    control register with reset 0x04 and its writable fields from DS12140 (source the bits), so native and emulated
    agree (CTL-015).

## Commands

C++: `tools/locked_build.sh core debug -R 'serial|bus|frame|imu|controller|native'`, `MECHSIM_JOBS=4` (E12b2 shares the
lock); once at the end `tools/locked_build.sh core debug-sanitize -LE reference -R 'serial|bus|frame'`. Python after
the extension sync (`tools/locked_build.sh run uv sync`): `uv run pytest tests/unit/test_serial_bus.py
tests/unit/test_serial_catalog.py tests/unit/test_library_catalog.py tests/unit/test_test_case_schema.py
tests/unit/test_design_schema.py -q`; once at the end `uv run pytest tests/unit tests/invariant -q -n 4`. Before the
commit: ruff, format, mypy, `python3 tools/check_imports.py`, `python3 tools/traceability.py`.

## Report

Each item with file:line and its test; the sanitizer run; test counts; the commit.
