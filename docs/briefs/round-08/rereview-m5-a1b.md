# Re-review brief: M5-A1b (the A1 review's fixes, 0085797)

Fresh narrow re-review (W-02), Fable, read-only. Subject: `wip/08-a1` at 0085797, one commit on eca656c (the reviewed
A1). Diff: `git -C /home/user/MechatronicsSimulator-08-a1 diff eca656c 0085797`. The stage review:
`/home/user/scratch-08-a1-review/review.md` (F1 to F7, owner items; `oracle.py`, `R6_power_loss.yaml`,
`R7_home_below_switch.yaml` beside it). The fix brief: `docs/briefs/round-08/m5-a1b.md` (ruling 12: the shoulder brake
at 0.6 N m). The writer's report is condensed in your prompt; its logs are in `/home/user/scratch-08-a1b/runs/`. Use
the worktree read-only (no edits, no commits, no `uv sync`); probes in `/home/user/scratch-08-a1b-rereview/`.
`MECHSIM_JOBS=2`, `-n 2`. Call cap 25. Review only the fix round and whether each finding is closed. Nothing under
`core/`, `mechsim/` or `schemas/` may be in the diff.

## Check

1. F1: the back-off when a joint's switch is active at the start (bounded: no clear within the travel is a fault);
   FW-062's text; the host tests started below the switch, after a fall, with a stuck switch; rerun R7 native.
2. F3: the IK spread over ticks (or the 32-bit CORDIC): the counted worst tick (4057 instructions: a target, a short
   line and the status line in one tick; a solve tick at most 1635 plus 1300 for the status line) against FW-070's
   5120 cycles: is the count's method sound (instructions traced, one line per tick assumed), and does FW-070's row
   state it as a count, not a measurement? A target now reaches motion three ticks later: does any ACC row or host
   test assume the old timing?
3. F4: ACC-050's window derived (10.5 s after arrival, the creep's tau from ruling 47); S3 judged on it.
4. Ruling 12 and F5: the shoulder brake override 0.6 N m (data only), the brake margin and slip payload recomputed in
   the rows; R6's drop (8.36 mm peak, 6.47 mm settled, from the pre-loss pose) and ACC-051's row now measuring from the
   pre-loss pose: is that the right reading of "the end point shall not drop" (a drop is from where it was), and is it
   stated plainly?
5. F6: the IK grid test (4478 accepted, 5386 refused, worst 0.505 microstep against one): closed form in the test,
   independent of the firmware?
6. F2, F7 and the contract: traceability clean; S2 and S3 logs passing; `firmware/CLAUDE.md` rows and `arm.c`'s
   section markers and index matching the file.
7. clang-tidy: the writer reports 28 init-variables and 15 macro-to-enum findings with the root config (gantry.c has
   the same kinds). Does the firmware CI run clang-tidy on `firmware/app/`? If not, note only.

Run once: `ctest --test-dir <the writer's firmware host build> -R arm`; R7 native; `uv run --no-sync pytest tests/unit -k
arm tests/invariant/test_traceability.py -n 2 -q`.

## Verdict

Accept, accept with fixes (each with file:line), or reject; each finding closed or not. Write it to
`/home/user/scratch-08-a1b-rereview/rereview.md` and return it as your final message.
