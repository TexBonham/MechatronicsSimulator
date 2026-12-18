# Review brief: M5-K5 (CTL-010, FW-051's timeout on Renode, G12 emulated in CI, CTL-015's pin differences)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/08-k5` at 87568e7, one commit
on ce7c4bc. Diff: `git -C /home/user/MechatronicsSimulator-08-k5 diff ce7c4bc 87568e7`. Brief of record:
`docs/briefs/round-08/m5-k5.md`; ADR 0011 (C3) and ADR 0019 (decision 2, the round 7 amendment). The writer's report
is condensed in your prompt.

Use the writer's worktree `/home/user/MechatronicsSimulator-08-k5` read-only (finished; its builds and the
`stm32h7` images are in place): no edits, no commits, no `uv sync`. The pinned Renode:
`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`; kill every Renode child you
start. Probes in `/home/user/scratch-08-k5-review/`. `MECHSIM_JOBS=2`, `-n 2` (another agent builds beside you). Call
cap 50.

## Check, in this order

1. CTL-010. Native half: the static checks over the board header, `firmware/app/` and the native shim: can each fail
   on the forms it names, and do they hold the requirement as ADR 0011's C3 states it? Emulated half: the SysTick
   handler count (tick count plus skipped expiries) equal to the periods run after load and after a reset; the new
   accessor `firmware_skipped_ticks()` (where it lives; does it change the board interface or only the H7 board layer
   and the runtime; invariant 8).
2. FW-051. The overlay target's hold flag (`chips/stm32h7/models/MechsimI2CTarget.cs`, bit 2) and the runtime's
   `pins::BusImage::hold`: is the new field a contract change (which header, which party sets it, can a native run or
   a design set it)? The claim from Renode 1.17.1's `STM32F7_I2C.cs` (RXDR filled only from the target's bytes, lines
   364-368; TC or STOP only once drained, 386-404, 444-466): check it against the pinned release's source. ERROR in the
   third tick after the request as FW-051's bound derives it, no board flag, the next read clean. What a held write
   cannot do (434-441) and whether FW-051's row says so. ADR 0019 and CTL-009's refusal text now stale ("cannot hold a
   stuck bus"): list the edits owed.
3. G12 emulated in CI. `mode_case` without a baseline line (still the mode line exactly once); G12's tick budget
   asserted at 80 % (4400 of 5120 measured); the run-mode evidence (`check_archive_mode` and the session check) on
   G12; G12's swing criteria printed, not asserted. FW-035's row says the budget holds over G1 to G4 and G12, but only
   G12's is asserted: should G1 to G4's be (they were printed by CTL-015 in round 7)? The workflow's new total against
   its 60-minute limit; INV-020's exact strings read the workflow the job runs.
4. CTL-015's pin differences: printed, not asserted; the pin half still a strict stub; is every difference the
   one-tick startup hold (CTL-029) as the writer says (show it for one pin from the archives)?
5. Spec and tests (R-18): `ctl.md` CTL-010, `fw.md` FW-051 and the tick-budget row, `inv.md` INV-020, traceability;
   the Python FW-051 stub file removed (traceability still finds a test for FW-051?). Contract `CLAUDE.md` files not
   updated (`core/controller`, `tests`): list what each needs. The pre-existing mypy error at
   `tests/unit/test_ctl_stubs.py:96`: does CI run mypy on tests?
6. Anything the milestone 5 gate will trip on.

Run, in the worktree, once each: `ctest --test-dir <the writer's debug build> -L renode -R "CTL-010|FW-051"` (find the
build directory the writer used) with `MECHSIM_RENODE_PATH` set; `uv run --no-sync pytest tests/unit/test_ctl_stubs.py
tests/invariant -n 2 -q`.

## Verdict

Accept, accept with fixes (each fix with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-08-k5-review/review.md` and return it as your final message.
