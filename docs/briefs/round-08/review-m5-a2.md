# Review brief: M5-A2 (the arm's cases, references, baseline; acceptance criterion 5 converted)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/08-a2` at b9e66c3, two commits
(d5b5d2d, b9e66c3) on 69b0ad5 (landing 4's first head: G1, C1, K5 and the arm at A1b's 0085797; A1b's last round
cde9787, one line a tick, is on landing 4 but not on this branch). Diff: `git -C /home/user/MechatronicsSimulator-08-a2
diff 69b0ad5 b9e66c3`. Brief of record: `docs/briefs/round-08/m5-a2.md`; the rows: `docs/spec/acc.md` ACC-044 to
ACC-054, `docs/spec/fw.md` FW-062 to FW-071. The writer's report is condensed in your prompt.

Use the writer's worktree `/home/user/MechatronicsSimulator-08-a2` read-only (finished; environment synced): no
edits, no commits, no `uv sync`. Probes and runs in `/home/user/scratch-08-a2-review/`. `-n 2`. Call cap 50. No Renode
runs needed.

## Check, in this order

1. **Criterion 5 (ACC-044).** The test: the arm suite natively, every criterion passing, nothing new against the
   baseline; the design and cases validating; the firmware including only its own files and `mechsim_board.h`; no file
   under `core/`, `mechsim/` or `schemas/` naming the arm (its search terms: can it pass while an arm-specific module
   exists, and can it fail on a legitimate generic word?). Nothing under `core/`, `mechsim/` or `schemas/` in the diff.
2. **The cases against their rows.** Each case's criteria state the row's tolerance with units. The writer states hold
   bands and drops as SCO-027 amplitude (half the peak-to-peak) and drops as peak-to-peak: is each criterion at least
   as strict as the row (ACC-051's "drop 1 cm from the pre-loss pose" against a peak-to-peak bound; ACC-046's 1 mm band
   against an amplitude of 0.5 mm per axis)? ACC-050's torque criterion is a torque margin in the case (cases have no
   load-torque reference) and the 2 % shaft-torque check is in the reference test: is the row met between the two?
   A1 carries the design load (the static start fails without it, finding a) and A9 starts with 2.5 kg attached and
   the elbow at -2.3 rad (finding b): do these change what the rows test?
3. **The reference tests** (`tests/reference/test_arm_references.py`): closed forms from the design geometry and the
   catalog, independent of the runs; the shaft torques within 2 % in ACC-050's derived window; the gear twist against
   tau / k; FK of the recorded angles against the recorded end point; the stall bounds. Can each fail?
4. **Finding c, ACC-054's oracle against the model.** The writer: the model stalls at theta_1 = -0.538 rad, the row's
   closed form gives -0.686 rad with eta in the demand and -0.535 without; the recorded shaft load at -0.689 rad is
   0.662 N m, about tau / n, not tau / (n eta) = 0.743; the model's stall bound about 2.05 kg against the row's 1.774.
   Which is right by the engine's stated efficiency convention (ENG-056, ruling 47, `core/engine/CLAUDE.md` on the
   transmission's power flow and `efficiency`; G1's note: a brake holds T_b N at standstill, slips above T_b N / eta)?
   Is the gear's efficiency loss applied to the published shaft load torque while the motor lifts the load (power
   flowing from shaft to output)? Say whether the row or the engine is wrong, with the evidence, and what the smallest
   fix is.
5. **The baseline** (56 entries, all pass, every case naming it) and ACC-045's run-twice test (the archive digest,
   series, events, report equal; another seed differs).
6. **`emulated_support.py`'s generalisation** (`mode_case` and `run_mode` taking the folder, the gantry's calls
   unchanged) and the stopped stretch: from the writer's notes (the heartbeat output 0 from the first tick on Renode,
   the first command latching estop though PF6 reads 1, the gantry on the same pins working) and the arm's pin bindings
   and `channels.h` against the gantry's, name the most likely cause without running Renode, and say whether its fix
   would be data, firmware or simulator code.
7. **Findings a and b** (the static start failing on an exact equilibrium, ENG-054's residual relative to a zero scale;
   a payload attached at t = 0 refusing a mass change): confirm each from the code (file:line) and say what each would
   take.
8. **Spec and tests (R-18)**; the fast tier was not rerun after b9e66c3's two fixes (the invariant tier was): is
   anything else likely to fail? `tests/CLAUDE.md`'s edits.

Run, in the worktree, once each: `uv run --no-sync pytest tests/acceptance/test_arm_stubs.py tests/reference/test_arm_references.py
-n 2 -q` and the same with `-m long_run`; `uv run --no-sync pytest tests/invariant -n 2 -q`.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-08-a2-review/review.md` and return it as your final message.
