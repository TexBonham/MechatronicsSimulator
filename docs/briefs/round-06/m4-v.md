# M4-V: verification infrastructure (W-08 d, W-09)

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-v` on branch `wip/06-v` from
`round/06-milestone-4`. Read first: root `CLAUDE.md` (tables), `tests/CLAUDE.md`, `mechsim/testing/CLAUDE.md`,
W-08 and W-09 in `docs/rulings/2026-11-02-planning-rulings.md`, the three files under `.github/workflows/`,
`CMakePresets.json` (test presets), `tests/conftest.py` (39 lines), `mechsim/testing/core_wiring.py` lines 575 to 615
(`host_build_dir`, `work_directory`), the `long_run` marker text in `pyproject.toml`, the tests that take the
`case_runs` fixture (`git grep -n case_runs tests`). Call cap 100. Commit once ("M4-V: CI short path, xdist long
tier, shared case runs"), no trailer, no push.

You own: `.github/workflows/cpp.yml`, `python.yml`, `firmware.yml`; `pyproject.toml` (the dev group and pytest
options only) and `uv.lock`; `tests/conftest.py`; the host build cache functions in `mechsim/testing/core_wiring.py`
(lines 575 to 615 only); new unit tests for what you add; `tests/CLAUDE.md`; `docs/spec/tst.md` for any new or
edited row (R-18). Nothing else.

Why: implementation now runs in a 4-core cloud container and the workflows are the verifier (W-09). A landing waits
on CI, and round 5's last `cpp` run took 2 h 37 min (the Windows debug test step 2 h 18 min); the long Python tier
takes about 65 min. GitHub's runners for this public repository have 4 cores; the ctest presets run 2 jobs.

## Items

1. Workflow hygiene, all three files: `concurrency` per workflow and ref with `cancel-in-progress: true`; on `push`
   only, `paths-ignore` for the coordinator's bookkeeping (`docs/briefs/**`, `docs/queue.md`, `docs/cost-log.md`,
   `docs/cost-log-archive.md`), so a queue or cost-row commit starts no run (pull requests still run everything; a
   push that touches anything else runs everything); a `timeout-minutes` on every job that has none.
2. Short path for writers' branches: on a push to `refs/heads/wip/**` the `cpp-windows` job still configures and
   builds `windows-debug` and runs all of `windows-release`, but skips the `windows-debug` test step; on `round/**`,
   `main`, `claude/**` and pull requests nothing is skipped. State the rule in a comment above the step.
3. ctest in CI at the runner's width: pass `-j 4` (or `--parallel 4`) on every ctest step in `cpp.yml` and
   `firmware.yml`; leave the presets' `jobs: 2` as they are. If any test binary is not safe side by side (shared
   files, the native host-build fixture), say which and serialise it with a ctest `RESOURCE_LOCK`, not by lowering
   the width.
4. pytest-xdist: add it to the dev group, update `uv.lock` (`uv lock`), and run `python-long` with `-n 4`
   (`uv run pytest -m long_run -n 4`). Make the firmware host build cache safe for concurrent workers: two workers
   that need the same host build (same tree, tick rate and target; `host_build_dir`) must not build into one
   directory at once; take an exclusive file lock around the build (stdlib only: `fcntl` on POSIX, `msvcrt` on
   Windows, in one small helper), the second worker then finds the finished build. Unit-test the lock with two
   processes. Apply `-n 4` to the `python` and `python-windows` jobs as well only if the fast tier passes unchanged
   under it here; otherwise leave them and report what failed.
5. One run per case per session across workers, and the run cache's content hash (round 5 ruling 97): `CaseRuns`
   keys a run by the case file's path and bindings only. Key it by content: the bytes of the case file, of the
   design file it names and of every file those reference (catalog parts, `integrity.yaml`, firmware tree identity
   as the host build cache already computes it), plus the bindings. Under xdist each worker has its own session, so
   the per-case acceptance tests and the batch (ACC-036) repeat whole-case runs: find out what the consumers of
   `case_runs` read (`RunResult` only, or the live `CoreDriver` as well), and share what can be shared through a
   store on disk under pytest's shared base temp directory, written once under the same file lock, keyed by the
   content hash; a consumer that needs the live driver keeps its own run. Report the count of whole-case runs per
   session before and after, from `--durations` or a counter.

## Bounds and oracles

- The lock test: two processes asked for the same build at once make exactly one build (count the builder calls
  through a file both append to); a second request after the first finished makes none.
- The content hash: editing one byte of the case file, of the design file or of a referenced catalog file changes
  the key; reordering the bindings mapping does not; two different paths with identical content share a key only if
  every referenced file is identical too.
- Determinism (invariant 4): a result read from the store equals a fresh run's scoring summary exactly; assert it
  on the pendulum case.

## Commands

Filtered while iterating: `uv run pytest tests/unit/<your new test files> -q`. Once at the end, the one wider run
this brief needs to show xdist safety: `uv run pytest tests/acceptance tests/invariant -m "not long_run" -n 4 -q`
and the same without `-n 4`, both results reported with their wall times. Lint, format and types on what you
touched (`uv run ruff check .`, `uv run ruff format --check .`, `uv run mypy`). Validate the workflow files'
syntax (`python3 -c "import yaml,sys; [yaml.safe_load(open(f)) for f in sys.argv[1:]]" .github/workflows/*.yml`
with PyYAML through `uv run --with pyyaml`). Do not run the long tier here; CI runs it after the coordinator pushes.

## Report

Under 200 words in the agent file's template, plus one line each: whole-case runs per session before and after;
the fast tier's wall time with and without `-n 4`; any test serialised and why.
