# M5-A1b: the A1 review's fixes (homing from an active switch, the command tick, ACC-050's window, the shoulder brake)

Round 8, milestone 5. A1 (`m5-a1.md`; `wip/08-a1` at eca656c) built the arm: it validates, homes, moves within 1 mm and
holds within its oracles, with nothing changed under `core/`, `mechsim/` or `schemas/`. The stage review (Fable,
`/home/user/scratch-08-a1-review/review.md`; read it whole, with `oracle.py` and the probes `R6_power_loss.yaml`,
`R7_home_below_switch.yaml` beside it) accepts with fixes; every oracle reproduced. The audit (Sonnet) found only the
stale traceability matrix. Round 8 ruling 12 (coordinator, for the owner): the shoulder brake's `brake_torque` is
overridden to 0.6 N m (LIB-016; margin 1.73 against the 1.5 minimum, ruling 3's level; the part is a placeholder).
The same rule as A1 holds: nothing under `core/`, `mechsim/` or `schemas/`; stop and report if one seems needed.

Agent: firmware-builder (Opus), fresh, in the existing worktree `/home/user/MechatronicsSimulator-08-a1` on
`wip/08-a1` (eca656c; A1's writer has finished; environment synced, firmware built; `uv run --no-sync`).
`MECHSIM_JOBS=2`, `-n 2` (other agents build beside you). Call cap 80; past 60 calls write a handoff note and stop at
a clean commit. Commits on `wip/08-a1`, no trailer, no push; check `git config user.name` gives Tex Bonham. A1's
scratch cases are in `/home/user/scratch-08-a1/`; yours go in `/home/user/scratch-08-a1b/`.

## Fixes, in order (spec first)

1. **F1 (high): homing from an active switch.** `firmware/app/arm/arm.c:1031` (`run_homing`): a joint whose switch is
   already active when homing starts takes its origin on the first tick (the review's probe R7: the shoulder started
   at -1.7 rad, READY, then `joints 0 0` 57.4 mm low, no fault). Such a joint backs off in the positive direction until
   its switch clears (with a bound: no clear within the joint's travel to its upper limit is a fault), then approaches
   as from above. FW-062's text (`docs/spec/fw.md:78`) first; a host test with the plant started below the switch for
   each joint; R7 rerun native and passing (the true shoulder at its commanded angle within the homing tolerance).
2. **F2: the traceability matrix.** `python3 tools/traceability.py --write` after your spec edits.
3. **F3 (medium): the command tick within FW-070's 5120 cycles.** The review estimates about 7000 cycles on the tick
   that runs the IK (three 64-bit CORDIC atan2 of 31 rotations, normalising, `isqrt64`, five 64-bit divisions, the
   parse) from the built H7 image. Bring the worst tick under the budget by design: spread the IK over ticks (one
   atan2 per tick; the pending start already defers the move), or a 32-bit CORDIC (24 rotations give 1.2e-7 rad against
   a 9.8e-5 rad step), or both. State the per-tick worst case in FW-070's row with its count from the disassembly of
   the built `mechsim_fw_arm.elf` (instructions per call times calls, as the review did), not a guess. The emulated
   measurement is A2's stretch.
4. **F4 (medium): ACC-050's window derived, not fitted.** `docs/spec/acc.md:83`: the creep's time constant is the
   engine's stated one (ruling 47): tau = (n F (1/eta - 1) / omega_s + D_d) / K = 6.12 s for the shoulder, 3.1 s for
   the elbow; the worst excess is 1/eta - 1 = 11.1 %, so the 2 % band holds from 6.12 ln(11.1 / 2) = 10.5 s after
   arrival. Write the window that way (start 10.5 s after arrival, hold 5 s), with the derivation in the row.
5. **Ruling 12 and F5: the shoulder brake.** `designs/arm/design.yaml:308`: `overrides: {brake_torque: 0.6 N*m}` on
   `shoulder_brake`, named a placeholder in the README. Recompute the brake margin (1.73) and the brake-slip payload in
   the spec rows. Rerun the review's power-loss probe R6 and report the drop (peak and settled, from the pre-loss
   pose; the review measured 9.79 mm peak against ACC-051's 1 cm with the 0.5 N m brake). If the drop is still within
   1 mm of the tolerance, say so; do not change the tolerance.
6. **F6 (low): the IK host test.** Extend `firmware/tests/test_arm.cpp:335` beyond 11 points: a grid over the
   reachable annulus and the outer boundary against a double-precision closed form in the test, worst error at most
   one step (state the bound); targets within the elbow range's refusal region near r = 0.05 m refused.
7. **F7 (low): S2's log of record.** Rerun S2 (the move to (0.40, 0.10) m at the design load) and S3 (the hold, now
   judged on the derived window) with the corrected cases, logs in your scratch folder.
8. **Contracts.** `firmware/CLAUDE.md`: rows for `app/arm/arm.c`, `arm_config.h`, `channels.h` (and its FW-071
   test), `tests/test_arm.cpp` with its plant; the arm's operator lines and codes; section markers in `arm.c` (it is
   over 500 lines: `// ===== Name ====...` above State, Fixed point, Kinematics, Queues, Status lines, State machine,
   Command parsing, Motion, Supervision, Outputs, Entry points) and the line index in `firmware/CLAUDE.md`.

## Run

While iterating: `tools/locked_build.sh firmware host` then `ctest --test-dir firmware/build/host -R arm`; the native
probes and cases with `uv run --no-sync mechsim run <case> --out /home/user/scratch-08-a1b/runs/<name>`. The
`stm32h7` image once after F3 (for the disassembly count). At the end, once: `uv run --no-sync pytest -n 2 -m "not
long_run"` (the review found A1's one full run had a failure fixed and not rerun). Traceability `--write`; clang-tidy
on `arm.c`.

## Report

Each fix done or not with its evidence: R7 passing, the command tick's counted worst case, ACC-050's derived window and
S3 judged on it, R6's drop with the 0.6 N m brake, the IK grid's worst error, S2 and S3 logs, full-suite counts,
commits; anything for A2 and the owner.
