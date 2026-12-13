# Re-review brief: M4-E12c fix (the E12c review's findings, landing 6 merged in)

Narrow re-review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/07-e12c` c2703a8: 693bb49
(merge of the round head with landing 6 into the branch), af17096 (the fix writer: the review's items and the audit's two
minors), c2703a8 (coordinator: the carried-joint refusal and a test name lose "Part D" and "until E12b2"). The E12c
review is `review-m4-e12c.md` and its findings are listed in `m4-e12c-fix.md` (items 1 to 8; coordinator's checkout
`/home/user/MechatronicsSimulator/docs/briefs/round-07/`). Do not re-review E12c itself: check that each item is closed
and that the merge lost nothing. Use your own detached worktree (`git -C /home/user/MechatronicsSimulator worktree add
--detach /home/user/MechatronicsSimulator-07-e12c-rereview c2703a8`, removed when you finish); scratch
`/home/user/scratch-07-e12c-review` (the first review's probes are there). Call cap 35. `MECHSIM_JOBS=2`, `-n 2`; the C++
build lock is shared and can queue for a long time: prefer the writer's built trees (`/home/user/MechatronicsSimulator-07-e12c/
build/debug-sanitize`, its venv) for runs at c2703a8 when the source matches.

## Check

1. The merge (693bb49): `mechsim/testing/driver.py` and `runner.py` keep both sides' fields (`controller.renode` and the
   emulated archive fields from landing 6; `physics.integrator`, `physics.rho_inf` from E12c) with nothing dropped or
   duplicated (`git show 693bb49 -- <file>` against both parents); `schemas/test_case.json` regenerated from the model.
2. Items 1 to 8 of `m4-e12c-fix.md`, each with its evidence: the sanitizer build clean (the writer: 272 objects, 109 of
   109); PHY-039's citation; the four new tests (the gravity-mode refusal, the spring extras on the tier, the carried-joint
   refusal through the adapter, the bias line's rate part): can each fail on the defect it guards (the writer
   mutation-tested the Python side only); the weak tests strengthened; the stale texts; ruling 30's clause in PHY-039;
   the bias bound's two copies pinned; TST-051's run-id sentence (ruling 31).
3. Anything the writer changed beyond the items (it reports lint fixes in two test files of E12c's own), and anything the
   landing (merge onto the round head with landings 7 and 8) or the gate will trip on.

## Verdict

Accept, accept with fixes, or reject, with findings by severity at file:line with evidence.
