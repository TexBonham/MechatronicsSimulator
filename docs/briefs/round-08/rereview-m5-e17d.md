# Re-review brief: M5-E17d (the E17 review's fixes, 09ed769)

Fresh narrow re-review (W-02), Fable, read-only. Subject: `wip/08-e17` at 09ed769, one commit on ec41f18 (E17c's
clang-tidy fix, on 3cf0546, the reviewed head). Diff: `git -C /home/user/MechatronicsSimulator-08-e17 diff 3cf0546
09ed769`. The stage review: `/home/user/scratch-08-e17-review/review.md` (F1 to F9; its probe beside it). The fix brief:
`docs/briefs/round-08/m5-e17d.md` (ruling 15: m_eff holds the transmissions rigid). The writer's report is condensed in
your prompt. Use the worktree read-only (no edits, no commits, no `uv sync`; do not touch `build/debug-sanitize`, where
a background ctest may still run); probes in `/home/user/scratch-08-e17d-rereview/`. `-n 2`. Call cap 20. Review only
the fix round and whether each finding is closed; landing 7 (`wip/08-land7`, 035c6a4) carries this head into CI.

## Check

1. The Windows digests recorded with their source; the Linux digests still matching (the default tier unchanged).
2. F1: the cap test (cap 3 on the snatch fixture, `InvalidConfigError` naming "rope 0" and "within 3 iterations", time
   and q, v, t unchanged; the default cap converging in 10).
3. F2: the end-to-end contact line (a pendulum copy with a contact model through `CoreDriver` at 2 ms; m_eff 4/3 kg
   closed form, share 0.3; exactly one line naming 'link'; none at 1 ms or on the tier; failing with
   `core_driver.py:740-742` deleted): is the closed form right for the link's shape origin, and is the threshold rule
   the line's?
4. F7: the message's `%.3e` formatting.
5. F8: a non-finite J W J^T now `InvalidModelError`; lambda_max at or below 1e-10 of lambda_max(J H^-1 J^T) reads
   infinite, the floor in PHY-039; the 16 two-belt cases (old finite masses 1e12 to 3e15 kg; worst residue 3.6e-13 of
   the scale): is 1e-10 justified against that residue, and can a legitimately very heavy point fall under it?
6. F5, F6, F9 and ruling 15: the wording in the U37 row, ENG-055, PHY-039 and the line text ("transmissions held
   rigid"); the test printing the first step's loss and the largest single-step rise.
7. The sanitizer chain's logs in `/home/user/scratch-08-e17c/` (`driver.log`, `san-ctest.log`, `san-ref.log`): read
   them if finished (they cover the code before 09ed769; landing 7's CI covers 09ed769).

Run once: `ctest --test-dir build/debug -R "generalized|U37|effective mass"`; `uv run --no-sync pytest
tests/invariant/test_default_tier_digest.py tests/unit/test_native_tier.py -n 2 -q` with
`MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST=1`.

## Verdict

Accept, accept with fixes (each with file:line), or reject; each finding closed or not. Write it to
`/home/user/scratch-08-e17d-rereview/rereview.md` and return it as your final message.
