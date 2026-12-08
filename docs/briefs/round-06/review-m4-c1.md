# Review: M4-C1 (close-out, Python)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
The commit under review is the single commit on `wip/06-c1` in `/home/user/MechatronicsSimulator-06-c1`
(`git show HEAD` there). The brief: `docs/briefs/round-06/m4-c1.md`. Spec rows: SCO-031, SCO-032 (`docs/spec/sco.md`),
TST-027 (`tst.md`), PHY-011, PHY-026 (`phy.md`); round 5 rulings 93, 95, 96, 97 in `docs/queue.md`. Call cap 20.
Change nothing.

Check, with file:line and severity (blocker, major, minor):
1. SCO-031: `_span_start` as coded against the rule in the brief and the row as edited; each edge case in the
   brief has a test that would fail on the old code; nothing changes when a rest sample at or before the start
   exists (the suite's baselines must not move: say whether any shipped case has its evaluation start before its
   first rest sample). The writer changed `_missed` to return an empty series for an empty record where it raised
   `IndexError`: is an empty record now a silent pass anywhere, or an unevaluable error as invariant 7 requires?
2. TST-027: the writer moved the baseline write into a `write_baseline` function and edited
   `mechsim/facade/service.py`, which the brief did not list. Is the edit minimal and right (the `--write-baseline`
   path lives there), does a `BaselineError` surface as a report and not a traceback, and are the four cases
   tested (absent file, no note, note kept byte for byte including multi-line, invalid existing file refused
   with nothing overwritten)?
3. PHY-011 and PHY-026: the regex's positive cases; the writer reports the regex is a prefix match (fires on
   `<mujocolike.h>`) and misses bare headers such as `"mjdata.h"`. Say what the rows require and whether the test
   and the row agree; propose the row wording if the row is silent.
4. The two docstrings: wording only, accurate.
5. R-18 (each behaviour change carries its row edit), tolerances untouched, no test weakened or deleted,
   invariants 2, 3, 7, 9.

Report: verdict (accept, accept with fixes, reject), findings in the order above, under 350 words.
