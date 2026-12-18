# Re-review brief: M5-K5b (the K5 review's fixes, 416e32e)

Fresh narrow re-review (W-02), Fable, read-only. Subject: `wip/08-k5` at 416e32e, one commit on 87568e7 (the reviewed
K5). Diff: `git -C /home/user/MechatronicsSimulator-08-k5 diff 87568e7 416e32e`. The stage review:
`/home/user/scratch-08-k5-review/review.md` (findings 1 to 11). The fix brief: `docs/briefs/round-08/m5-k5b.md`. The
writer's report is condensed in your prompt. Use the worktree read-only (builds in `build/debug`; no edits, no
commits, no `uv sync`); probes in `/home/user/scratch-08-k5-rereview/`. Do not rerun the 12-minute Renode pytest; one
C++ Renode case at most (`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`; kill
every Renode child). `-n 2`. Call cap 20. Review only the fix round and whether each finding is closed.

## Check

1. Finding 1: FW-051's clause on `pins::BusImage::hold` (test hook, no producer, unbound, not canonical).
2. Finding 2: the `bus_stuck` refusal's new reason and its test; `bus_corrupt` keeps its own; the two ADR 0019
   sentences (decision 3's list; the amendment's deviations) say the same as the code and FW-051.
3. Findings 3 and 4: the header check (every identifier followed by `(` or `)(`, less the stated allow-list, equal to
   the four entry points): can a legitimate header change break it, and do the four review forms fail it? The shim
   pattern's additions, each caught.
4. Finding 5: G1 to G4's and G12's worst ticks asserted against 5120 (`over_budget`), the row updated.
5. Finding 6: `reached_end` (end reason and end time within one tick of the case's duration).
6. Finding 7: INV-020's markers read from source with `ast`; the acceptance import gone; the helper's test.
7. Finding 10: the first reset after load is a cold start (no machine reset, no `run_for`), so the first pass counts
   from load; virtual time and periods 0 across it; the row reworded. Is the cold-start claim what the runtime does
   (`renode_controller_runtime.cpp`, `reset`)?
8. Finding 11 and the contract files (`core/controller`, `core/kernel`, `core/bindings`, `tests`): contracts only, no
   history, matching the code.

Run once: `uv run --no-sync pytest tests/unit/test_ctl_stubs.py tests/unit/test_emulated_support.py tests/invariant
-n 2 -q`.

## Verdict

Accept, accept with fixes (each with file:line), or reject; each finding closed or not. Write it to
`/home/user/scratch-08-k5-rereview/rereview.md` and return it as your final message.
