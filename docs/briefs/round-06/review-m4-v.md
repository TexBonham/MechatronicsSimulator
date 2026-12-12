# Review: M4-V (verification infrastructure)

Reviewer: Fable (general-purpose), read-only. Review from the brief and the diff only, never the writer's summary.
The commit under review is 7fe573e on `wip/06-v` in `/home/user/MechatronicsSimulator-06-v`
(`git show 7fe573e`; the branch tip is a merge of the round head on top of it). The brief:
`docs/briefs/round-06/m4-v.md`. Also read W-08 and W-09 in `docs/rulings/2026-11-02-planning-rulings.md`, the
TST-045 and TST-046 rows the writer added (`docs/spec/tst.md`), INV-020 (`docs/spec/inv.md`). Call cap 20. Change
nothing.

Check, with file:line and severity (blocker, major, minor):
1. Workflows (`.github/workflows/*.yml`): the `concurrency` group and `cancel-in-progress` (does a push to one
   branch cancel only that branch's older run of the same workflow; does a pull request run survive a push run of
   the same commit); `paths-ignore` on push only, and what happens to a push that mixes an ignored path with a
   code change (it must run) and to a push to `main` after a merge; the `wip/**` short path: the exact `if:`
   expression, that only the windows-debug test step is skipped there and that it still runs on `round/**`,
   `main`, `claude/**` and pull requests (including a pull request whose head is a `wip/` branch); `-j 4` on every
   ctest step and whether any test is unsafe side by side; a timeout on every job, long enough for the measured
   times (Windows debug 2 h 18 min today on the full path); the pinned grep that test_phy_stubs.py compares the
   workflow against still matches.
2. The writer set `-n 4` through a job-level `PYTEST_ADDOPTS` because INV-020 pins the pytest command lines:
   is that an honest way to meet INV-020 or does it defeat the row's purpose; say what the row should say.
3. The host build cache lock (`mechsim/testing/core_wiring.py`): correctness under two processes (lock taken
   before the existence check, released on every path, no deadlock when the build fails, stale lock file after a
   killed process), the Windows `msvcrt` branch by reading (it was not run), and the two-process test.
4. `tests/conftest.py`: the content hash (what it covers and what it misses: catalog files, `integrity.yaml`,
   materials overrides, the firmware tree, the extension's own build), the on-disk store, and the writer's own
   xdist `loadgroup` scheduler (it replaces the plugin's because xdist 3.8 under pytest 9.2 ignores
   `xdist_group`): is a private scheduler in conftest a maintenance risk the round should accept, and is test
   distribution deterministic. The writer reports no current consumer reads the store because each needs the live
   driver, and ACC-036 cannot reuse it: is the store then dead code that should not land, or a seam with a test?
5. Determinism (invariant 4) and that no test was weakened, skipped or re-marked to pass under xdist.
6. R-18: TST-045 and TST-046 say what the code does.

Report: verdict (accept, accept with fixes, reject), findings in the order above, under 400 words.
