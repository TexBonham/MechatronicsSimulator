# Review brief: M5-K5c (the arm emulated on the H7; the emulated tests' carried lows)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/08-k5c` at a5af80c, cut from
landing 4 (1a73d23), with `wip/08-a2` at b9e66c3 merged in (d475861: the arm's cases and tests, reviewed separately in
M5-A2; do not re-review them). Review the K5c commits only: `git -C /home/user/MechatronicsSimulator-08-k5c diff
1a73d23 a5af80c -- . ':!test_cases/arm' ':!tests/reference/test_arm_references.py'` minus what d475861 brought (compare
with `git diff b9e66c3 a5af80c` for the arm test file). Commits: ca8b5c4 (pins), c5ecaa5 (items 2 and 3), a5af80c
(item 1's conversion, items 4 to 6). Brief of record: `docs/briefs/round-08/m5-k5c.md`; the A2 review's F4 (the
cause): `/home/user/scratch-08-a2-review/review.md`. The writer's report is condensed in your prompt.

Use the worktree `/home/user/MechatronicsSimulator-08-k5c` read-only (finished; builds in place): no edits, no
commits, no `uv sync`. The pinned Renode:
`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`; kill every Renode child you start;
at most the arm's emulated case once. Probes in `/home/user/scratch-08-k5c-review/`. `MECHSIM_JOBS=2`, `-n 2`. Call cap
45.

## Check, in this order

1. **The cause and the fix.** The board layer ties digital channel n to PFn (inputs) and PJn (outputs)
   (`firmware/board/stm32h7/board.c:237-243, 281-288`; `chips/stm32h7/README.md:21,23`); the builder numbers channels
   in binding order per mode; the runtime watches pins by name (`core_wiring.py:1138-1160`). The rebinding (elbow switch
   PF1, E-stop PF2, heartbeat PJ4, brakes PJ5 and PJ6): every arm binding now has channel equal to its pin's line?
   Channel numbers unchanged, so native runs cannot move (the baseline unchanged: confirm)? `channels.h` regenerated
   (FW-071), the README's pin table. Data and firmware only: nothing under `core/`, `mechsim/` or `schemas/` for item 1.
2. **FW-070 and ACC-048 emulated.** A3's criteria in both modes; the worst tick 2586 cycles (40.4 %) at period 19633
   (the arrival tick) against 5120: is the arrival tick the worst the case reaches, given A1b's count put a refusing
   solve stage plus a new target near 4874 instructions (the case sends one target: is the solve tick in the run)?
   FW-070's row as converted: does it say what was measured and what A1b's count bounds? The emulated job's new case,
   INV-020's row and exact strings.
3. **The general defect** (the generator and the board layer agree only for contiguous pins, unchecked): the writer
   proposes a refusal in `emulated_refusals` or chip data (ruling 33). Is a wrong binding still possible today for a
   third design without any error (a silent wrong pin)? Severity for the gate.
4. **Items 2 to 6.** The header check (backslash-newlines joined, directive keywords and object-like macro names
   skipped, the allow-list; the shipped header gives the four entry points; the review forms fail); the period index
   printed as a count, FW-035's figures restated as periods; `worst-tick.txt` written with zeros at load, a failed write
   reported once and the file removed, the run going on, the reader naming an absent file; the refusing build's
   `worst_tick()` unreachable (no instance can exist) and the refusing build now compiling and running on Linux (what
   build change made that, and does it affect the cpp workflow's jobs?); each wall-clock wait bounded by its purpose
   with a stated margin; the close test accepting a tick-counter standstill only.
5. **Spec and tests (R-18).** FW-070, FW-035, INV-020 and any other row edited; traceability; contract `CLAUDE.md`
   files for what changed (the runtime's worst-tick file, the refusing build, `tests/CLAUDE.md`). clang-format flags
   `renode_controller_runtime.cpp` (the writer says mostly older lines): does CI run clang-format? Check the new lines.
6. Anything the gate will trip on (the full fast tier was not run by the writer).

Run, in the worktree, once each: `uv run --no-sync pytest tests/unit/test_ctl_stubs.py tests/unit/test_emulated_support.py
tests/invariant -n 2 -q`; the C++ cases the writer touched (`ctest --test-dir build/debug -R "<names>"`); optionally the
arm's emulated case once.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-08-k5c-review/review.md` and return it as your final message.
