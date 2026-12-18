# M4-K4b: K4's review fixes (the hook mode, the travel end, the gyroscope offset, G7's share)

Review of K4 (`docs/briefs/round-07/review-m4-k4.md`; findings in `docs/queue.md`, round 7, K4): accept with fixes, do
not land before this round and a re-review. The prediction's arithmetic re-derives and nothing was tuned; G12's settle
(0.206 s after arrival against 0.21 s) and the E-stop finding hold. Four majors. The reviewer's probes are in
`/home/user/scratch-07-k4-review` (a host probe linked against the built firmware library, G12 and G7 runs).

Agent: firmware-builder (Opus), FRESH (this brief and K4's are the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-k4` on `wip/07-k4` (tip 55cd45a; builds present). Read first: this brief;
`docs/briefs/round-07/m4-k4.md`; `docs/spec/fw.md` (FW-033, FW-060, the anti-sway open parameter rows); `firmware/app/gantry/`
(`gantry.c` about 900 to 1100: `sway_*`, `sway_room`; `gantry_config.h`; `imu.c`); `firmware/tests/test_gantry_sway.cpp`;
`tests/acceptance/test_acc_stubs.py` about 761 to 808; `tests/acceptance/test_phy_stubs.py` about 440 to 460;
`mechsim/library/catalog/serial_imu.yaml`; `core/signals/` (the `serial_imu` component, for item 3's model field).
Call cap 120; at the cap stop with a handoff note. Commits per item, no trailer, no push; author the configured identity
(check `git config user.name` gives Tex Bonham). `-n 2`, `MECHSIM_JOBS=2`.

## 1. M1: the hook's 32.5 Hz mode

The policy takes the raw gyroscope (`gantry.c:921`) and the budget assumes gyro = theta' (`fw.md:102`). The hook's rate
above 16 Hz (spectrum peak 32 to 33.5 Hz) grows while the x policy acts (rms 0.022 rad/s at 14 s, 0.089 at 16 s, 0.186 at
18 s) and in READY after homing (0.017 to 0.057 over 5 to 7 s); the swing's own rate is then 0.014 rad/s, c times the mode's
rate is about ten times a_max, and the cart's achieved acceleration regressed on the swing rate falls to 0.12 to 0.14 of
c. The swing peaks after arrival (0.0088, 0.00385, 0.0031, 0.0025, 0.0020, 0.0020, 0.0017, 0.0016, 0.0013 rad) miss the
law's (0.0101, 0.0042, 0.0037, 0.0011, 0.0007, then about 0.0006). First separate the candidates: G12 with the rate gain at
0 (is the mode there without the policy?); the loop's phase at 32.5 Hz (0.69 rad of sensing lag plus the belt) against
the slow return's step rate (35 to 230 steps/s) sweeping through it. Then: add the hook mode to the sensing budget,
filter the rate with a low-pass well under 32 Hz (a first or second order, its lag at omega_0 budgeted in the decrement
and the tail), re-predict the tail in the spec (a new prediction row, dated, beside the original, which stays as written),
and assert the tail in the acceptance test (the swing peaks after arrival against the re-predicted law within a stated
factor, derived, not fitted).

## 2. M2: the offset past the travel end (FW-016)

`sway_room` (`gantry.c:986`, `:1063`) only stops the offset growing; when a move to the workspace end starts with a
positive offset, the reference reaches the end while the loop is still returning it (offset 3.1, 7.8, 13.2 mm at the move's
start: peaks 500.137, 500.363, 500.587 mm against the 500.000 mm end; rests 500.050, 500.125, 500.200 mm). Fix it so the
commanded position never passes either end whatever the offset (both ends), and test it: host tests that start moves
toward each end with offsets 0, 3, 8 and 13 mm, asserting the position never passes the end and the rest is inside it;
tighten the acceleration check (`test_gantry_sway.cpp:191` allows 2 steps per tick change where the limit is 0.004 steps
per tick squared) so it can fail on acceleration.

## 3. M3: the gyroscope's zero-rate offset (ruling 23, round 7, planned default)

A constant rate b past the deadband commands c (b - d), which the position loop balances at an offset c (b - d) /
omega_p^2: 0.5 dps leaves the cart 11 mm off target, 1 dps 27.7 mm (the reviewer's host probe); the hold never engages.
Ruling 23: (a) the catalog's serial device gains a zero-rate offset per gyroscope axis (sourced from DS12140's zero-rate
level; the shipped `serial_imu` part keeps 0 as its default so no baseline moves; the gantry team owns the real value,
add its row to `docs/gantry-team-inputs.md`), applied by the C++ `serial_imu` before quantisation (a SIG or LIB row, R-18;
`core/signals/` touched minimally; this is the one core edit of this brief: `MECHSIM_JOBS=2`); (b) the firmware estimates
and removes the offset: learned while the axis is held and quiet (a slow average of the rate in the hold, or in READY with
the cart still), with its time constant and the residual offset it leaves derived; (c) a test with a 1 dps offset through
the model (a gantry case or a host closed-loop test) showing the cart ends within 1 cm and the hold engages.

## 4. M4: G7's efficiency share (ruling 24) and G7's end (ruling 25)

The recorded share's window (0.052 plus or minus 0.01, `test_phy_stubs.py:452`) is in no spec row (a T4 gap). Move it into
`docs/spec/phy.md` with its motion named: the share is the rule's output for G7's motion, 0.052 before the anti-sway policy;
after this round's firmware, record the measured share once as the window's centre (plus or minus 0.01 kept) with the
motion and the firmware named, and the test reading it from there. Correct the cause: it is not "the policy moves the cart
after G7's moves" (the rise is in READY after the homings, 5.24 to 8, 10 to 11 and 17.66 to 22 s, the reviewer's cumulative
sums); confirm with a G7 run with the policy compiled out, and state the cause in the README and the spec row. Ruling 25:
G7's `resumed_x` was baselined mid-return (moving 4.4 mm/s at 30 s); after item 1's fix, if the cart is still returning at
30 s, extend G7's end by the derived return time (a test-case data change, stated in its note), else leave it.

## 5. Minors

1. The move-settle tests (`test_acc_stubs.py:787`, `:793`) measure from 14.5 s; anchor on the axis's profile end (the
   `motion_end` event), so the test checks the policy's speed.
2. FW-033 (`fw.md:65`) still says "while moving and after a stop": the law acts on an axis only once its profile has ended.
3. The prediction row (`fw.md:102`) mixes the original prediction with later findings: keep the original as written, put
   the law's changes and the findings in their own dated rows.
4. README `move_swing_y` cause (`test_cases/gantry/README.md:393`): the new peak is at 8.599 s, in the first ramp; the cause
   is the state changed by the policy stepping x and y in READY between 5.3 and 8 s. Correct it.
5. Host tests: a closed loop on a pendulum model (the policy against a simulated swing, so the sign test no longer checks
   only its own constants), the hold's release, a move started with an offset.
6. `#error` for a gyroscope sign other than plus or minus 1 (`gantry_config.h:238`).

Then the gantry baseline regenerated once, canonically, every moved entry with its cause.

## Commands

Firmware: from `firmware/`, host build and `ctest --preset host`, `firmware_include_check`, the `stm32h7` preset with 0
warnings. Core (item 3 only): `MECHSIM_JOBS=2 tools/locked_build.sh core debug -R 'imu|serial'`, then the extension sync.
Python: `uv run pytest tests/acceptance -k 'G12 or acc_026 or acc_025 or g7_on_native' -q -n 0` while iterating; once at
the end the unit and invariant tiers and the acceptance tier with `-n 2`. Before each commit: ruff, format, mypy, `python3
tools/check_imports.py`, `python3 tools/traceability.py`.

## Report

Each item with file:line and its numbers; the re-prediction and the measured tail; the offset tests; G7's cause confirmed
and its recorded share; the baseline's moved entries; test counts; commits; owner and gantry-team items.
