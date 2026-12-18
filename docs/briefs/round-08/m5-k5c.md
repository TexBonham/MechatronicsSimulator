# M5-K5c: the arm emulated on the H7 (ACC-048, FW-070), and the emulated tests' carried lows

Round 8, milestone 5. A2 (`m5-a2.md`; `wip/08-a2`) ran the arm's ACC-048 case emulated on the pinned Renode and
stopped: the arm firmware's heartbeat output stays 0 from the first tick (the watchdog cuts the motor rail at 61 ms)
and its first command latches estop although the estop status pin (PF6) reads 1; the gantry on the same pins works.
FW-070 (the arm's worst tick within 80 % of the H7's bound, A1b counted at most 4874 instructions) waits on that run.
Plan decision 3: the emulated arm case is a stretch, dropped if it needs simulator code. This brief finds the cause and
converts FW-070 and ACC-048 emulated if the fix is data or firmware, and closes the cheapest carried lows of the
emulated tests.

Agent: firmware-builder (Opus), fresh, in its own worktree, already created: `/home/user/MechatronicsSimulator-08-k5c`
on `wip/08-k5c` (cut from landing 4: G1, C1, K5, the arm with A1b's last round). `MECHSIM_JOBS=2`, `-n 2` (other agents
build beside you). The pinned Renode:
`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`; kill every Renode child you start.
Call cap 100; past 75 calls write a handoff note and stop at a clean commit. Commits on `wip/08-k5c`, no trailer, no
push; check `git config user.name` gives Tex Bonham. `ctest -R` matches Catch2 case names, not tags.

## Read first

This brief; A2's report on the stretch (`docs/queue.md`, current checkpoint, the A2 entry) and its probe in
`/home/user/scratch-08-a2/probe/`; `tests/acceptance/emulated_support.py` (`mode_case`, `run_mode` now taking the
folder); `designs/arm/design.yaml` pin bindings against `designs/gantry/design.yaml`'s; `firmware/app/arm/channels.h`
against `firmware/app/gantry/channels.h`; `chips/stm32h7/chip.yaml` (the pin map) and `mechsim/testing/core_wiring.py`
at the H7 facts (round 7 ruling 33: these are tolerated there for milestone 4 and move to chip data before a second
chip); `firmware/board/stm32h7/` (how a channel index maps to a GPIO); `core/controller/CLAUDE.md` (Emulated runtime:
the pin map, startup hold CTL-029); `docs/spec/fw.md` FW-070, FW-035's tick-budget row.

## 1. The arm emulated (ACC-048, FW-070)

Find why the arm's heartbeat and estop pins do not work emulated while the gantry's do (candidates: the order of the
arm's pins within a mode against what the H7 board layer or the runtime's pin map assumes; a channel the arm uses that
the board layer does not route; an assumption in the emulated wiring that holds for the gantry's binding only). Show
the cause with evidence (file:line, a minimal probe). Then:
- if the fix is in the arm's data or firmware (`designs/arm/`, `firmware/app/arm/`) or in test code: make it, run
  ACC-048 emulated (its criteria passing in both modes), convert FW-070 with the measured worst tick against 5120
  cycles (the runtime's `worst_tick()`), and add the case to the `emulated` job under the `renode` marker with INV-020's
  row and exact strings updated;
- if it needs a change under `core/` or `mechsim/` (a generic defect in the emulated wiring that only the gantry's
  binding hid), stop that item, keep FW-070 a stub with the cause in its reason, and report the fix it would take (the
  coordinator decides; a generic defect is not arm-specific code, so it may be fixed in a later brief).

## 2. The carried lows (milestone 4 gate's carry list and K5b's re-review), cheapest first

2. The board-header check's false alarms (K5b re-review note A, `tests/unit/test_ctl_stubs.py:130`): join
   backslash-newlines before matching; treat `#define NAME` followed by a space as an object-like macro, not a
   declaration; add `defined`, `_Alignof`, `alignof`, `__attribute__` to the allow-list; the shipped header still gives
   exactly the four entry points and the review's forms still fail.
3. The period index read as seconds (K4d's review): find it in the worst-tick reporting (`worst-tick.txt`, the
   `RenodeWorstTick` printing or its reader in `emulated_support.py`), fix the unit, a test.
4. A failed write of the worst-tick measurement file ends the run, and a run that ends before any tick has no file
   (K4d's review): the file's write failure is reported without ending the run; a run with no tick writes the file with
   zeros or its reader handles its absence by name; tests.
5. `worst_tick()` on the refusing build (`renode_unavailable.cpp`): a test that it refuses by name (or returns zeros,
   as its contract says).
6. R2b's wall-clock bounds (10 s, 5 s, 5 s) that can flake under load, and the close test accepting any tick jump (R3's
   review): bound each wall-clock wait by its purpose with a stated margin, or replace with a virtual-time or event
   condition; the close test accepts only a standstill or the two named outcomes.

The other lows of the carry list (a test of the root's boundaries, the statistical lock test, the sweep deleting its
own session, session-only evidence) stay carried to after milestone 5; do not take them.

## Run

While iterating: `uv run --no-sync pytest tests/unit/test_ctl_stubs.py tests/unit/test_emulated_support.py -n 2 -q`;
`cmake --build build/debug --target mechsim_controller_renode_tests` and `ctest --test-dir build/debug -L renode -R
"<case name>"` with `MECHSIM_RENODE_PATH` set; the arm's emulated case through `run_mode` at most four times. At the end,
once each: `MECHSIM_RENODE_PATH=... MECHSIM_REQUIRE_RENODE=1 uv run --no-sync pytest -m renode -n 2` and
`uv run --no-sync pytest -n 2 -m "not long_run"`. Traceability `--write`; ruff, `ruff format`; clang-tidy on C++ you
touch.

## Report

The cause of the arm's emulated failure with its evidence; item 1's outcome (FW-070's measured worst tick, ACC-048 in
both modes, the job's new time) or the fix it would take; items 2 to 6 done or not; test counts; commits.
