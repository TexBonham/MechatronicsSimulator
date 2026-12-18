# Re-review brief: M5-A2b (the A2 review's fixes, f5af905)

Fresh narrow re-review (W-02), Fable, read-only. Subject: `wip/08-a2` at f5af905; A2b's work is f5af905 on top of
dd7677c (the merge of `wip/08-land4`, A1b's last round; not to be reviewed). Diff: `git -C
/home/user/MechatronicsSimulator-08-a2 diff dd7677c f5af905`. The stage review: `/home/user/scratch-08-a2-review/review.md`
(F1 to F7; `probe2.py`, `probe3.py` beside it). The fix brief: `docs/briefs/round-08/m5-a2b.md` (ruling 14: the stall
judged as built, no separate viscous subtraction). The writer's report is condensed in your prompt; its handoff note:
`/home/user/scratch-08-a2b/handoff.txt`. Use the worktree read-only (synced; no edits, no commits, no `uv sync`);
probes in `/home/user/scratch-08-a2b-rereview/`. `-n 2`. Call cap 25. Review only the fix round and whether each
finding is closed.

## Check

1. F1: the payload offset d = 0.0773205 m in ACC-048 and ACC-054 (and the arm parameters row): derived from BLD-036's
   box; ACC-048's tau_1 4.4913 and tau_2 1.1792 N m at the target; the budget still an upper bound; zero at the
   extended pose (ACC-050 unaffected, said); A9's header (start -3.502 N m, stall -0.5475 rad against -0.5383 measured,
   hold 0.226 N m).
2. The stall bound: the steady closed form 1.974 kg; the writer's reconciliation (a fifth microstep every 13.45 ticks
   raises the drive torque by 0.03647 N m on that tick at 8.880 rad/s against the curve's 0.80347 N m, giving
   tau* = 0.76700 N m and 1.835 kg). Is the extra-microstep mechanism what the stepper model does (the microstep
   pattern at that speed, `core/signals/src/stepper.cpp`), is the 0.03647 N m derived rather than read from the run,
   and does ACC-054's row state the bound and its margin to the case's 2.5 kg plainly? The brake slip above 1.503 kg.
3. F2: the stall reference test brackets within about 5 % (1.74 kg no fault; 1.93 kg first stall at -0.1455 rad in
   its band; 2.5 kg at -0.5383 rad in its band): closed-form bands, independent of the runs?
4. F3: A8's lower bound (no fault before 16.700 s, derived; measured 16.736 s); ACC-051's row stating the drop as the
   evidence of engagement.
5. F6: the search (file names; two-joint, two-link, shoulder, elbow in code files; the allowed comment by path; the
   arm's own macros instead of `\bARM_[A-Z]`): can it still pass with an arm module, or fail on a generic word?
6. F7 and the baseline: the nits; 57 entries, A8's new criterion, no status or value changed.
7. Not done by the writer: `designs/arm/README.md` line 32's pull-out margins still count the viscous torque (ruling
   14 says the curve is net): give the corrected figures for the coordinator.

Run once: `uv run --no-sync pytest tests/acceptance/test_arm_stubs.py tests/reference/test_arm_references.py -n 2 -q`
and the same with `-m long_run`.

## Verdict

Accept, accept with fixes (each with file:line), or reject; each finding closed or not. Write it to
`/home/user/scratch-08-a2b-rereview/rereview.md` and return it as your final message.
