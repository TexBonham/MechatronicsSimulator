# M4-K3c: review fixes for K3 and K3b (sensor fidelity on joints, the coupling digest's serial fields, test_phy_023)

Review of K3 and K3b (`docs/briefs/round-07/review-m4-k3.md`; findings in `docs/queue.md`, round 7, K3): accept with
fixes; K3's own diff has no blocker; two majors that predate K3 and that K3 exposed; minors. The reviewer's probes are
in `/home/user/scratch-07-k3-review`.

Agent: module-writer (Opus), FRESH (this brief is the handoff), in the worktree `/home/user/MechatronicsSimulator-07-k3`
on `wip/07-k3` (tip 0e53e04; extension synced). Read first: this brief; `docs/briefs/round-07/m4-k3.md` and `m4-k3b.md`;
`mechsim/testing/core_wiring.py` (`component_parameters`, the load-cell branch about line 452 and the joint-sensor branch
about 505 to 530); `core/bindings/src/canonical.cpp` (the `PinInputs` and `PinOutputs` text, about 367 to 390) and
`tests/unit/test_payload_digest.py` (the Python `_canonical` oracle); REC-028; `tests/reference/test_slow_path_reference.py`
(the G1 noise test, its last assert at about line 554); `firmware/app/gantry/imu.c`; `tests/invariant/test_run_twice_bus_corrupt.py`.
Call cap 80. Commits per item group, no trailer, no push; author the configured identity (check `git config user.name`
gives Tex Bonham). The machine is shared: `-n 2` for the wide Python runs, `MECHSIM_JOBS=2` for the core build.

## 1. Major M1: sensors on joints never receive noise, delay or sample rate

`component_parameters` builds a limit switch's, an incremental encoder's and a linear encoder's parameters without
`_fidelity(values, params)` (the load cell's branch calls it; the binding accepts the three names for both). It never did
(`git log -S'_fidelity(values, params)'` is empty). Evidence: G1 with `instance:x_encoder.noise=5 mm` leaves
`signals/pins/x_encoder.channel_a` all zero and every dataset equal to the quiet run; 200 mm on `x_min_switch` likewise.
So SIG-002, SIG-003 and SIG-005 on encoders and switches are unproven in whole runs on both paths. Fix: call `_fidelity`
in the joint-sensor branch; a unit test that an encoder's and a switch's noise, delay and sample rate reach the core
parameters. The shipped parts have noise and delay 0 at 1 kHz, so no baseline value should move: confirm on the unit tier
and on G1 and G3 (report any entry that moves, with its cause, before regenerating).

## 2. test_phy_023 passing again, its assert sharpened (SIG-030, LIB-009)

With item 1 the NOISY encoder (0.02 mm against a 16.7 micrometre count) changes `signals/pins/x_encoder.channel_a`,
which G1 records. Rerun `test_phy_023` and its child reference test. If the Python slow path and the C++ path now differ
at the dataset-equality assert, that is the test doing its job: find and fix the cause on the slow path (report it), never
weaken the assert. Then replace the last assert's "any signals dataset differs" by the datasets that must differ:
`signals/pins/x_encoder.channel_a` now, and `coupling/digest/signals.pin_inputs` (after item 3) for a load-cell-only
noisy run. The switch's noise cannot flip a switch 0.1 m from its trigger in G1: leave it to the digest. What the test
keeps proving: with noise and delay on at least one sensor of each slow-path type, every dataset is identical on the two
paths, and the noise demonstrably reached recorded data.

## 3. Major M2: the coupling digest's serial fields (ruling 20, round 7, planned default; REC-028)

The canonical `PinInputs` text holds `adc_sample`, `counter_delta`, `digital_in`, `uart_rx`, `uart_rx_count` and no
`bus_reply`, `bus_reply_count`, `bus_refused_*`, `frame_ready`, `frame_value`, `frame_read_done`; `PinOutputs` lacks
`bus_request`, `bus_request_count` and `frame_read`. REC-028 requires every coupling variable in the digest so run-twice
covers the co-simulation traffic. Add them to both canonical forms (C++ `canonical.cpp` and the Python oracle), in a
stated field order, with a test that a change in each field changes the digest. No dataset is added; every archive digest
changes (all designs, since the forms gain fields): regenerate the gantry baseline's 99 entries canonically with no
measured value moving (assert it: compare old and new entry by entry, only `archive_sha256` and hashes may differ), and
any other committed baseline or digest fixture the change touches. Then strengthen the run-twice test with bus
corruption: it now sees the reply bytes through the digest; assert its corrupted-byte counts within 1077 to 1323 (five
sigma of binomial(2400, 0.5), derived in its docstring) instead of `replaced > 0`. The canonical form is a contract: the
owner confirms at the gate.

## 4. Minors

1. FW-019's debounce: `gantry.c:1011` holds the over-limit flag between conversions, so one over-limit conversion
   satisfies `GANTRY_OVERLOAD_TICKS = 2`; the open parameter row in `docs/spec/fw.md` (rated load and overload limit)
   says both "one over-limit conversion held two ticks counts" and "a single tick is ignored": remove the stale clause
   (a conversion-count filter is the gantry team's parameter; add it to `docs/gantry-team-inputs.md`).
2. "The limit reads 2240256 counts": 5.216 kg x 429496.73 = 2240254.94 (2240255 counts); the firmware's threshold with the
   rounded 429497 is 2240256.35, so the trip is at 2240257 counts or more (about 5.216005 kg). Correct `fw.md`, the
   `load_amp` comment in `designs/gantry/design.yaml` and `firmware/app/gantry/gantry_config.h:130-134`.
3. `imu.c:153-156`: refusals matched by tag only while replies are matched on bus, device and tag. If board interface
   3.0 carries the refused bus and device, match on them; if it carries the tag only, say in FW-060 that the driver
   relies on tags unique to the IMU, and keep it.
4. The invariant audit's style note: `imu.c` about 196 passes `inputs->bus_reply[0].read` as the byte pointer for a
   refused reply; use a static zero buffer.

## Commands

Python, filtered: the files you touch, `tests/reference/test_slow_path_reference.py`, `tests/unit/test_payload_digest.py`,
`tests/invariant/test_run_twice_bus_corrupt.py`; `uv run pytest tests/acceptance -k phy_023 -q`. C++ for `canonical.cpp`:
`MECHSIM_JOBS=2 tools/locked_build.sh core debug -R 'canonical|digest|bindings'`, then the extension sync. Firmware
host for `imu.c` and `gantry_config.h`. The baseline: as K3b did (`mechsim suite ... --write-baseline`, then
`baseline_text(load_baseline(path))`). Once at the end: `uv run pytest tests/unit tests/invariant -q -n 2`. Before each
commit: ruff, format, mypy, `python3 tools/check_imports.py`, `python3 tools/traceability.py`.

## Report

Each item with file:line and its test; whether any baseline value moved (none expected) and the entry-by-entry check;
test_phy_023's result and any slow-path difference found; test counts; commits.
