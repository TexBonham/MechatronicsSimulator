# M4-K2b: buses in the signal layer, continued (Part B wiring, Part C faults and recording)

K2 (`docs/briefs/round-07/m4-k2.md`, read it in full: its rulings, Part B and Part C, its oracles and commands bind
this brief) stopped at its 150-call cap after two commits on `wip/07-k2`: 05a7c2c Part A (board interface 3.0, the
native shim, `ControllerParty`'s freeze, slow-down, reset and brownout rules; FW-040, CTL-025, CTL-026) and c19ae4f
Part B1 (`SerialBusHub` with the clock arithmetic and capacity, the `SerialDevice` register-map facet, `FrameChannel`;
SIG-042 to SIG-044; every oracle of K2's list measured as derived). This brief finishes Part B and does Part C.

Agent: module-writer (Opus), FRESH, in the worktree `/home/user/MechatronicsSimulator-07-k2` on `wip/07-k2` (tip
c19ae4f; builds present). Read first: this brief; K2's brief; `git show --stat 05a7c2c c19ae4f` and the two commit
messages; the new headers and sources of those commits under `core/signals/` and `core/controller/`; ADR 0018;
`core/signals/CLAUDE.md`, `core/bindings/CLAUDE.md`, `mechsim/builder/CLAUDE.md`, `mechsim/testing/CLAUDE.md`. Call cap
150; at the cap stop with a handoff note. Commits per part, no trailer, no push; author the configured identity (check
`git config user.name` gives Tex Bonham).

## K2's handoff, the first step

Add `PeripheralMode`'s six bus values, and `BusBinding` and `FrameBinding` in `PinBindingTable`. Then wire
`SignalLayer`: an owned `SerialBusHub` stepped where the pin outputs are taken (`read_pin_outputs` with `fresh`);
`drop_all` with events when `peripheral_epoch` changes; one `SerialDevice` per bus-bound component, latched after the
sensor stage; `FrameChannel` on `LoadCellAmplifier` using `hx711_word`; each device's power from its component's rail
(device state returns to reset values only when that rail drops, ADR 0018). Then the bindings (`core/bindings/`) and
the builder (`mechsim/builder/`) feeding the design's `buses` and `frame_devices` (K1's schema) into the table. Then
the C++ `serial_imu` component (the LSM6DSO's six outputs from the IMU's sensing, noise, resolution and delay as the
analog `imu` applies them; convert the catalog's noise density to a standard deviation at the bandwidth the selected
output data rate gives, and state the conversion), the withdrawal of the analog `imu` type and component (LIB-036's
last clause), and the tests citing LIB-019 and LIB-025 moved onto `serial_imu`. Then the invariant-1 test of K2's
oracle list (the reply bytes are the published sample, not the true state) and SIG-040 converted. Then Part C as K2's
brief states it. Then the wide runs, once.

## Rulings this brief carries (round 7, coordinator, planned defaults)

- Ruling 8: SPI register access: whether a transaction reads is the part's convention, held as part data on the
  serial device (for the LSM6DSO, bit 7 of the first byte set means read); a part that declares none is refused for
  SPI at load. K2 assumed the LSM6DSO's convention in code: move it into the part data (K1's `serial_device`; a schema
  addition is fine, regenerate the schema) and state it in SIG-042's row.
- Ruling 9: devices latch their register image and execute transactions on controller-tick boundaries; exact when the
  signal layer runs at the controller rate, coarser when it runs faster. State it in the SIG row and publish one
  approximation line in the run's report when the layer's rate exceeds the controller's on a design with a bound
  bus.
- Ruling 6's report line (K2 applied the delivery at the new selection): wire the approximation line for the HX711's
  unmodelled settling here.
- Ruling 4: K2 put `mechsim_board_constant_block`, `mechsim_board_debug_block`, the fault record, magics, flags and
  fault kinds into the 3.0 header (not the H7 addresses). R1b (a separate brief) removes R1's copies; do not edit
  `firmware/board/`.

## Commands

As K2's brief. Filtered C++: `tools/locked_build.sh core debug -R '<pattern>'` with the tests you touch,
`MECHSIM_JOBS=4` (E12b's fix round shares the build lock); per part `debug-sanitize -LE reference -R '<pattern>'`. The
extension sync before Python tests that need the new bindings: `tools/locked_build.sh run uv sync` (see
`tools/CLAUDE.md` for the exact form). Once at the end: `uv run pytest tests/unit tests/invariant -q -n 4`, the
acceptance tier once (`uv run pytest tests/acceptance -q -n 4`: the analog IMU's withdrawal and the builder's new path
must leave every shipped case unchanged), and `tools/locked_build.sh core debug -LE 'reference|long'`. Before each
commit: ruff, format, mypy, `python3 tools/check_imports.py`, `python3 tools/traceability.py`.

## Report

As K2's brief: per part done or handed off; the oracle numbers; rulings 5, 6, 8, 9 as applied; any recording or
baseline that moved and why (none expected); the archive contract change, if Part C needed one; stubs converted
(SIG-040, SIG-041, CTL-024 if it is yours, LIB-036); test counts; commits; a handoff note if any.
