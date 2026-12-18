# M4-K4d: the gantry firmware's tick within the H7's budget (emulated G3 ends on TICK_OVER_BOUND)

Round 7. Landing 9 (`wip/07-land9` d6b2f73: the round head with landings 6 and 7, landing 8's K4 to K4c and E12c) is green
on every job but `renode`: CTL-015's emulated G3 ends at 15.1 s, "board flags set: TICK_OVER_BOUND (tick 15101, tick
cycles 6846, burst end 7275)". The H7 board layer flags a tick whose application code takes more than T/10 after the
SysTick expiry (`firmware/board/stm32h7/board_core.c`, `mechsim_h7_tick_flags`; ADR 0019 decision 2's window arithmetic:
the tick starts by T/2 + q, runs at most e = T/10, and the step burst ends before T - q). At the board layer's 64 MHz
(SysTick reload 64000 per 1 ms period) the bound is 6400 cycles. Before K4 the gantry firmware passed G1 to G4 emulated in
CI; K4 to K4c added the anti-sway policy's per-tick work on both axes (the IMU frame, three low-pass stages and the notch,
the quiet measure, the offset learning), all in int64 fixed point (`isqrt64`, 64-bit division as `__aeabi_ldivmod`), so
the tick that also plans a move (G3's target) now runs 7 % over. G1, G2 and G4 passed; CTL-022 is identical for G1 and G2.

Round 7 ruling 32 (planned default): a tick over T/10 is a firmware defect against ADR 0019 decision 2; the H7 stays at its
reset clock (64 MHz) in milestone 4; the fix makes the tick cheaper without changing what it computes. Raising the core
clock (PLL, the platform's frequency and performance) is chip data and an ADR 0019 edit: the fallback, for the owner.

Agent: firmware-builder (Opus), fresh, in a new worktree `/home/user/MechatronicsSimulator-07-k4d` on `wip/07-k4d` cut from
`origin/wip/07-land9` (d6b2f73). Read first: this brief; ADR 0019 decision 2 and the "Step-pulse contract" row;
`firmware/CLAUDE.md`; `firmware/board/stm32h7/board_core.c`, `board_blocks.h`; `firmware/app/gantry/gantry.c` (the sway
policy, the profile planner, `isqrt64`), `gantry_config.h`; `core/controller/CLAUDE.md` (Emulated runtime: the debug
block, 36 words, read each period); `core/controller/renode/src/renode_controller_runtime.cpp` around 1460-1500.
Call cap 100; at the cap stop with a handoff note. Commits, no trailer, no push; author the configured identity (check
`git config user.name` gives Tex Bonham). `MECHSIM_JOBS=2`, `-n 2`; kill every Renode child you start. The pinned Renode:
`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`.

## Items

1. Measure first. Give the runtime a test-facing accessor for the largest `tick_cycles` (and `burst_end_cycles`) it has
   read from the debug block since load, beside `firmware_ticks()` (standard types; CTL-017), with its period; print, for
   G1 to G4 and G12 emulated (`tests/acceptance/emulated_support.py`; G12's run is long, once), the worst tick, its time
   and its share of the bound. Record the table in the brief's report before changing the firmware. If the runtime cannot
   reach the run's controller from the Python side without a contract change, measure through the C++ Renode tests with
   the gantry image instead and say so.
2. Find where the worst tick's cycles go (the planner's tick against the policy's per-tick stages; the 64-bit divisions
   and square roots on it) by host-side instruction counts or by building variants of the image, and reduce the cost with
   exact rewrites: precomputed reciprocals or shifts where a divisor is a configuration constant, work moved to init or
   to the command's arrival when its inputs do not change per tick, a 32-bit path where the range is proven. The firmware's
   outputs must stay bit for bit what they are: the host tests unchanged and passing, and the native baseline unchanged
   (one canonical `mechsim suite test_cases/gantry --write-baseline <tmp>` run compared entry by entry with
   `test_cases/gantry/baseline.yaml`: every status, measured value, limit and worst time equal).
3. Target: the worst tick over G1 to G4 and G12 emulated at most 80 % of the bound (5120 cycles at 64 MHz). If exact
   rewrites cannot reach it, stop at the best you reach and report the remaining cost and the options (the clock, a
   policy change); do not change the policy's behaviour or the board layer's bound.
4. A guard: CTL-015's emulated table prints each case's worst tick and its share of the bound (the accessor from item 1),
   so the margin is visible at every run of the `renode` job; the board layer's flag stays the failure. `docs/spec/fw.md`
   (or `ctl.md`) states the budget and the measured worst tick with its date.

## Run

Iterate on the host build (`tools/locked_build.sh firmware host -R sway` and the gantry tests) and the stm32h7 preset; the
emulated runs at most twice each; at the end, once each: host ctest whole, the stm32h7 build (0 warnings), the baseline
comparison, `MECHSIM_REQUIRE_RENODE=1 uv run pytest -m renode -n 2`, ruff, mypy, traceability.

## Report

The measured table before and after (worst tick per case, its time, share of the bound); where the cycles went; each
rewrite and the evidence that it is exact; the baseline comparison; test counts; commits.
