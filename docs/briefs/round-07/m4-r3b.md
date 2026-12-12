# M4-R3b: the R3 review's fixes (the mode check that proves the runtime, the lock test, the owner handle, the cache)

Round 7. R3 (78b0a5c on `wip/07-r3`) added workflow `emulated` (job `renode`, green on its first run: 13 min, 32 of 32
C++ cases, 4 of 4 `pytest -m renode`), patch 0002 (CTL-037) and `check_archive_mode`. The stage review
(`review-m4-r3.md`, Fable) accepts with one fix before landing and four low items. This brief closes them.

Agent: module-writer (Opus), fresh, in the existing worktree `/home/user/MechatronicsSimulator-07-r3` on `wip/07-r3`
(78b0a5c; R3's writer is finished). Read first: this brief; `tests/acceptance/emulated_support.py`,
`tests/unit/test_emulated_support.py`, `tests/acceptance/test_ctl_stubs.py` (CTL-015, CTL-022);
`mechsim/testing/core_driver.py` 1045-1060 and `mechsim/testing/core_wiring.py` (`controller_party`, `work_directory`);
`core/controller/CLAUDE.md` (Emulated runtime: the session directory `<work_dir>/renode-controller/<pid>-<n>/`, its
`renode.log`); `core/controller/renode/third_party/external_control_client/` (README, `patches/0002-*`, `lib/renode_api.c`
150-260); `core/controller/renode/tests/test_renode_runtime.cpp` 1100-1210; `.github/workflows/emulated.yml`;
`tests/invariant/test_inv_stubs.py` (INV-020's exact-string checks). Call cap 60; at the cap stop with a handoff note.
Commits, no trailer, no push; author the configured identity (check `git config user.name` gives Tex Bonham).
`MECHSIM_JOBS=2`, `-n 2`; kill every Renode child you start. The pinned Renode is in `/home/user/scratch-07-r1`
(`MECHSIM_RENODE_PATH` as R3 used it).

## M1 (must fix): the mode check proves which runtime ran

`check_archive_mode` reads the archive's `controller_mode`, which the runner copies from the case file
(`runner.py:816`, written at `core_driver.py:1211`): the reviewer patched `core_driver.controller_party` to drop the Renode
settings, G1 "emulated" ran natively, passed in 2.9 s, and the check passed. Make the evidence something only the emulated
runtime produces, without a contract change: in `emulated_support.py`, an emulated run must create exactly one new Renode
session directory under the run's controller work directory (`work_directory() / "renode-controller"`, the entries
present before the run against after it), whose `renode.log` exists and is non-empty; a native run must create none. Keep
the archive check beside it. If you find this cannot be made exact (another run in the same process adding sessions,
xdist workers sharing the directory: workers are separate processes with their own `<pid>` prefix, so filter by this
process's pid), stop and report rather than loosening it. Also: a run with no archive fails in `timed_run` (no silent
skip), and CTL-015 no longer `continue`s past a case without an archive (`test_ctl_stubs.py:97`). Unit test: the helper
fails on a run that created no session (the reviewer's probe, `/home/user/scratch-07-r3-review/probe/mode_probe.py`,
shows the shape). Spec: CTL-015's and CTL-022's rows in `docs/spec/ctl.md` name the evidence in one clause each.

## Low items

1. L1, the two-thread test exercises the lock (`test_renode_runtime.cpp:1170-1206`): start both threads' loads from one
   `std::latch` so their registrations overlap, and assert the table's use while both runtimes are live (32 entries)
   as well as after (0). Then run the CTL-037 cases once locally under ThreadSanitizer (a scratch configure with
   `-fsanitize=thread` in `CMAKE_CXX_FLAGS`, `CMAKE_C_FLAGS` and the linker flags; the Renode-needing cases may skip if
   Renode cannot start under TSan) and report the result; no TSan job in CI.
2. L3, release by owner handle (`lib/renode_api.c:195-199`): `renode_disconnect` releases the entries whose owner is the
   `renode_t` handle, not the freed connection pointer. Regenerate `patches/0002-*.patch` (0001 then 0002 on the
   pinned upstream source must still give the vendored files byte for byte) and the README's checksum rows.
3. L4, the cache heals itself (`emulated.yml:50-67`): when a cached archive fails the checksum, delete it, download once
   from the lock's URL and check again; fail only if the fresh download fails too. Update INV-020's exact-string test.
4. The CTL-037 test's load count: the README states 80; nothing else to change unless a text says 300.

## Run

Iterate with filtered runs: `uv run pytest -n 2 tests/unit/test_emulated_support.py tests/invariant -q`;
`MECHSIM_JOBS=2 tools/locked_build.sh core debug -L renode` with `MECHSIM_RENODE_PATH` set (about 280 s; run it at most
twice); the emulated pytest once at the end: `MECHSIM_RENODE_PATH=... MECHSIM_REQUIRE_RENODE=1 uv run pytest -m renode -n 2`
(about 6 minutes). `python3 tools/traceability.py --write` after the spec edit; ruff, `ruff format`, mypy.

## Report

Each item done or not with its evidence (M1: the reviewer's probe now failing the check); the TSan result; test counts;
commits.
