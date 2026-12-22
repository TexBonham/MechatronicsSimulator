# Review brief: M6-F1 (the arm firmware's two lows, its worst tick measured, CTL-015's pin comparison)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/09-f1` at d1d6967, two commits on
landing 2 (a70fa7f): `git -C /home/user/MechatronicsSimulator-09-f1 diff a70fa7f d1d6967`. Brief of record:
`docs/briefs/round-09/m6-f1.md` (coordinator's worktree). The writer's report is condensed in your prompt.

Use the worktree `/home/user/MechatronicsSimulator-09-f1` read-only (finished; the host and stm32h7 builds are in place):
no edits, no commits, no `uv sync`. The pinned Renode:
`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`; stop every Renode child you start and
no other (the writer may be running a probe beside you). Probes in `/home/user/scratch-09-f1-review/`. `MECHSIM_JOBS=2`,
`-n 2`. Call cap 45.

## Check, in this order

1. **Overflow (FW-063, `arm.c` `receive_bytes`).** After an rx_overflow the cut line's tail is discarded to its newline and
   refused; if the last lost byte is a newline, no line was cut and the next line is obeyed. Is "the last lost byte" the
   right test, given what was queued and what was arriving? Walk these: the overflow in the middle of a line whose start
   was already in the line buffer; two overflows in a row; an overflow in FAULT; a tail with no newline that then
   overflows again; `home` arriving as the line right after the cut one (the writer changed a test to end its cut line
   first). Can any path still obey a fragment, or lose a whole later line without a report?
2. **Back-off bound (FW-062).** 0.17 rad and 0.12 rad: the span to the lower limit plus 0.02 rad. Derive the margin
   yourself (the ramp's length at 0.2 rad/s and 1 rad/s^2, the switch's resolution, the encoder, one tick). Could a
   healthy joint on its lower limit exceed it (belt or gear compliance, the limit stop's penetration)? Overflow or
   sign risk in the new integer constants; the compile-time guards.
3. **The three existing tests changed** although the brief said homing tests stay unchanged: the stuck-switch test
   replaced, the never-trips test resetting the joints to their lower limits before it re-homes, the queue test ending
   its cut line before `home`. For each: does the change follow from the new requirement, or does it hide a behaviour
   that got worse? The never-trips one is the one to press.
4. **FW-070's worst path.** `tests/acceptance/cases/ARM_FW070.yaml`: is tick 1062 really the counted worst path (the last
   solve stage refusing a range, a whole new target line leaving the queue in the same tick, the status line), and is
   the phase the worst one? 3872 cycles against the row's earlier 4460 estimate from 4874 instructions: consistent with
   the stated 0.64 cycles per instruction? The row says this is an instruction count, not silicon timing: is that said
   plainly enough, and does it change what FW-035 and the board layer's T/10 check mean? State it for the owner.
5. **CTL-015.** The comparison (`emulated_support.py` or where it lives): whole series, one shift per pin, nothing else.
   Is the finding right: on G2, G3 and G4 the pins are neither equal nor one tick late as whole series? Check one table
   row from the writer's data or by running G2 once in both modes. Is the stated cause right (homing one tick late, the
   15 s command on the same tick in both modes)? The stub is still strict xfail and its reason states the finding; the
   tolerance cell is untouched.
6. **CTL-022's and CTL-015's log lines**: ID first, value and bound; readable by a grep on the job log.
7. **Spec and tests (R-18).** FW-062, FW-063, FW-070, CTL-015, INV-020; traceability; `firmware/CLAUDE.md`; the arm's
   README if it names the homing bounds. `baseline.yaml` unmoved. C11 rules.
8. Anything the landing will trip on: it merges onto landing 3 (`wip/09-land3`).

Run, in the worktree, once each: `ctest --test-dir firmware/build/host -R arm`; `uv run --no-sync pytest
tests/unit/test_emulated_support.py tests/invariant -n 2 -q` with `OPENBLAS_CORETYPE=Haswell` (this branch predates D1);
optionally the FW-070 case once on Renode.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-09-f1-review/review.md` and return it as your final message.
