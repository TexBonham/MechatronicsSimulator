# Review brief: M4-R3 (emulated mode in CI, the client's callback table, the R2 reviews' R3 items)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/07-r3` 78b0a5c, cut from landing 6's
head 8062f3c. Diff: `git diff 8062f3c 78b0a5c` (18 files, about 970 insertions). Landing 6's CI fix (the clang job's C
compiler set to clang; MSVC C4702 in `renode_unavailable.cpp`) is merged beside it on the landing branch, not part of
this review. Brief of record: `m4-r3.md` (coordinator's checkout `/home/user/MechatronicsSimulator/docs/briefs/round-07/`);
ADR 0019 decisions 1, 6 and 7; rulings 19, 26 and 27 (`docs/queue.md`, round 7). The writer's report is condensed in your
prompt. Use your own detached worktree (`git -C /home/user/MechatronicsSimulator worktree add --detach
/home/user/MechatronicsSimulator-07-r3-review 78b0a5c`, removed when you finish); the pinned Renode is in
`/home/user/scratch-07-r1`; scratch `/home/user/scratch-07-r3-review`. Call cap 60. `MECHSIM_JOBS=2`, `-n 2`; kill every
Renode child you start.

## Check, in this order

1. Ruling 26, patch 0002 (`patches/0002-callback-table-per-connection.patch`, `lib/renode_api.c`, `include/renode_api.h`,
   `src/callback_table.hpp`): are a connection's callbacks released on its disconnect on every path (clean close, failed
   connect, fatal), and are the table and its counter guarded wherever they are read or written, the receive thread's
   dispatch included? Can a callback fire after its slot is released or reused (use after free, a stale slot reaching
   a new runtime)? Does applying 0001 then 0002 to the upstream source the README names give the vendored files byte for
   byte, and do the README's checksums match? Can the 300-load and two-thread tests fail on the unpatched table?
2. The workflow (`.github/workflows/emulated.yml`): the release from `tools/renode.lock`'s URL with its SHA-256 checked
   before use, the cache keyed by version and checksum (a poisoned or stale cache must not pass the check), the target
   toolchain, the `stm32h7` images, `ctest -L renode` and `pytest -m renode` with `MECHSIM_RENODE_PATH` and
   `MECHSIM_REQUIRE_RENODE=1`. Does any skipped Renode test, C++ side included, fail the job? Triggers per ruling 27
   (`round/**`, main, pull requests, `wip/**-land*`; the short path for other `wip/**`). A timeout within decision 6's
   60 minutes.
3. CTL-022's standing evidence: G2 twice emulated, byte-identical archives. Does the comparison cover the whole archive,
   and can it fail?
4. `tests/acceptance/emulated_support.py`: the assertion that an emulated run's archive records `controller_mode` as
   `emulated`. Is it on the path every emulated test takes, and does its unit test show it failing on a native archive?
5. The invariant tier (INV-020, TST-049, `test_ci_long_label.py`, `test_inv_stubs.py`, `test_ctl_stubs.py`): do the new
   checks read the workflow the job really runs, and can they fail? Is CTL-015's long test kept off the other jobs'
   pytest lines?
6. Spec and tests (R-18): `ctl.md` and `inv.md` edits, traceability regenerated, the contract `CLAUDE.md` files.
7. Anything the milestone 4 gate will trip on.

Run (in your worktree): `MECHSIM_JOBS=2 tools/locked_build.sh core debug -L renode` with `MECHSIM_RENODE_PATH` set, and
the callback-table tests once against the unpatched `renode_api.c` (revert 0002 in your scratch copy only) to show they
fail.

## Verdict

Accept, accept with fixes, or reject, with findings by severity at file:line with evidence, separating what must be fixed
before landing from what belongs to the gate or the owner.
