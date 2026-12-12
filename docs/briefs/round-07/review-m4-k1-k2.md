# Review brief: M4-K1, K2 and K2b as one group (serial buses in native mode; board interface 3.0)

Stage review from the spec and the diff (W-02), Fable, fresh, read-mostly; round 7 ruling 10 groups these three.
Subject: `wip/07-k2` in the worktree `/home/user/MechatronicsSimulator-07-k2`, on top of 82e7de5:
- b572fb8 K1: chip bus modes, peripheral instances, clock limits, Renode handles (`mechsim/design/chip.py`); `buses`
  and `frame_devices` (`mechsim/design/schema.py`); the `serial_device` and `frame_device` facets
  (`mechsim/library/schema.py`); the LSM6DSO part `serial_imu`; the HX711 frame facet; schemas regenerated.
- 05a7c2c K2 Part A: board interface 3.0 (`board_interface/mechsim_board.h`), the native shim, `ControllerParty`'s
  freeze, slow-down, reset and brownout rules for buses (FW-040, CTL-025, CTL-026).
- c19ae4f K2 Part B1: `SerialBusHub` (clock arithmetic, capacity), the `SerialDevice` register-map facet,
  `FrameChannel` (SIG-042 to SIG-044).
- 63e687e K2b Parts B2 and C: the pin table's bus and frame bindings, the layer's wiring, the builder's feed, the C++
  `serial_imu`, the analog `imu` withdrawn (LIB-036), the bus faults and their recording (SIG-040, SIG-041, SIG-045).
- 9054473 K2b fixes: `BusKind` in its own header (CTL-014's include check), `MECHSIM_BOARD_FLAG_CONTRACT_ERROR`.
Diff: `git diff 82e7de5..9054473` (76 files, about 8400 insertions; 52 under `board_interface`, `core`, `mechsim`).
Briefs of record: `docs/briefs/round-07/m4-k1.md`, `m4-k2.md`, `m4-k2b.md`; the mechanism ADR 0018 (accepted); round
7 rulings 5, 6, 8, 9, 11 in `docs/queue.md` (all in the coordinator's checkout `/home/user/MechatronicsSimulator`). The
writers' reports are condensed in your prompt. Your scratch: `/home/user/scratch-07-k-review`. Call cap 70.

## Check, in this order

1. The board interface 3.0 header against ADR 0018's "Size constants", "Outputs", "Inputs", "Status codes" rows and
   ADR 0019's "Runtime-to-firmware contract": field for field, types, sizes, the zero-fill sentence, the blocks and
   flags. This header goes to the owner as a contract change: list anything the ADRs do not state.
2. Timing and capacity (`SerialBusHub`): the I2C and SPI clock formulas, the delivery rule (first tick starting at or
   after the end, integers only, the tie at a boundary), the capacity invariant and the refusal list. Re-derive the
   oracles yourself: 156, 39, 29, 138, 174 clocks (I2C), 122 (SPI); delivery k+1 at 400 kHz and 1 MHz, k+2 at
   100 kHz; first refusal at tick 20 on a 100 kHz bus with a 14-byte burst every tick at 1 kHz; frame ready ticks 13,
   25, 38, 50 at 80 samples per second.
3. The device facet: register-map semantics (auto-increment, ruling 5's 0x00 for unmapped bytes, `write_policy`,
   NACK for no device), gating from power-down, rate and full-scale tables, saturation; ruling 8 (SPI read
   convention as part data); ruling 9 (latching on controller ticks, the approximation line, the configuration error
   when the controller is faster).
4. Invariant 1: the reply is the published sample, never true state. Check the test that claims it (a body turned
   90 degrees and spinning between latches) can fail, and that no path reads true state into a register.
5. The native shim and `ControllerParty`: zero fill, the copy of bus and frame fields, contract errors ending the run
   (invariant 7), freeze and slow-down holding deliveries, reset and brownout dropping them with events and the epoch,
   device state surviving a controller reset and resetting only on its own rail.
6. The analog IMU's withdrawal: nothing shipped used it (check `designs/`, `test_cases/`, `firmware/`); LIB-019 and
   LIB-025's tests now on `serial_imu` still test what those rows require. The serial IMU's noise conversion
   (density times sqrt(ODR / 2)): right for a first-order model, and stated in the spec?
7. Faults and recording: the window rule [start, end) in integers, the three modes, corruption draws from
   `derive_child_seed` (invariant 4), the events through the existing path with no archive contract change (check
   REC's rows and the archive version).
8. K1's schema and catalog: the validation errors listed in K1's report, the sourced LSM6DSO and HX711 values (spot
   check three against the datasheets' URLs), the placeholders marked.
9. Spec and stubs (R-18): each behaviour change with its spec edit; the stubs converted in full (SIG-040, SIG-041,
   LIB-036, DES-052, DES-053, LIB-037) and those kept (CTL-024) named; traceability.
10. Anything K3 (the firmware drivers and the gantry's move onto the buses) or R2 (emulated mode) will trip on.

Build and run (filtered): `tools/locked_build.sh core debug -R 'serial|bus|frame|imu|controller|native'` with
`MECHSIM_JOBS=4` (E12b2 shares the build lock); `uv run pytest tests/unit/test_serial_bus.py
tests/unit/test_serial_catalog.py tests/unit/test_library_catalog.py -q` (the worktree's extension is built).

## Verdict

Accept, accept with fixes, or reject, with findings by severity (blocker, major, minor) at file:line with evidence,
separating what these commits must fix from what belongs to K3, R2 or the owner. State the header's diff verdict on
its own line for the owner.
