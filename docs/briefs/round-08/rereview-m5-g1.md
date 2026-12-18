# Re-review brief: M5-G1 fix round (80c92c1)

Fresh narrow re-review (W-02), Fable, read-only. Subject: `wip/08-g1` at 80c92c1, one commit on 3689d2f (the reviewed
G1 and G1b). Diff: `git -C /home/user/MechatronicsSimulator-08-g1 diff 3689d2f 80c92c1`. The stage review:
`/home/user/scratch-08-g1-review/review.md` (F1 to F6; its probes and `mutate.py` beside it). The writer's report is
condensed in your prompt. Use the worktree read-only (synced; no edits, no commits, no `uv sync`); probes in
`/home/user/scratch-08-g1-rereview/`. `-n 2`. Call cap 25. Review only the fix round and whether each finding is
closed.

## Check

1. F1: `revolute_offset`'s docstring and BLD-035 state the reader's branch (q + phi up to the 2 pi the first sample
   fixes; right only while q0 + phi lies in (-pi, pi]); the four first-sample cases (two pass, two strict xfail) match
   the review's probe 1 section C.
2. F2: the encoder at a half-turn placement refused; the identity-placement encoder unaffected.
3. F3: the citations (BLD-035, SIG-030).
4. F4: the twisted switch oracle (0.5 rad twist, start -2.2 rad, switch -2.0 rad) and the hold band T_b / K_b against
   T_b (J + I / N^2) h^2 / 100: closed forms independent of the implementation? Rerun `mutate.py`'s two mutations
   (twist dropped, A0's ratio taken as 1) and confirm each fails a reference test.
5. F5: the five contract `CLAUDE.md` files hold contracts, no history, and match the code.
6. F6 and the ID move: the gear's mode line (omega, zeta, the time constant) against PHY-037's edited text; BLD-045
   everywhere G1 used BLD-044, none left.

Run once: `uv run --no-sync pytest tests/unit/test_gear_pair.py tests/reference/test_gear_pair.py tests/invariant -n 2
-q`.

## Verdict

Accept, accept with fixes (each with file:line), or reject; each finding closed or not. Write it to
`/home/user/scratch-08-g1-rereview/rereview.md` and return it as your final message.
