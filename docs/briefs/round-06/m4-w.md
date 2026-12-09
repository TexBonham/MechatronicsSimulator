# M4-W: the browser client driven by a browser (round 4 ruling 21; VIE-001 to VIE-009, VIE-012)

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-w` on branch `wip/06-w` from
`round/06-milestone-4`. Read first: root `CLAUDE.md` (tables), `web/README.md` (files, the manual checklist),
`mechsim/facade/CLAUDE.md` (serve, the token, the protocol kinds), `docs/spec/vie.md` (rows VIE-001 to VIE-012
and the notes "Browser client serving", "Replay drawing", "Replay cursor", "Probe values"),
`tests/unit/test_web_client.py` (what is already checked without a browser), `.github/workflows/python.yml`,
`docs/spec/tst.md` rows TST-045 to TST-047 and `tests/invariant/` INV-020 (the workflow's pinned pytest lines).
Call cap 100; at the cap stop and report. Commit once ("M4-W: browser client test"), no trailer, no push.

You own: new `tests/acceptance/test_web_client_browser.py` and its fixtures, the marker's registration in
`pyproject.toml`, the `playwright` Python package in the `dev` dependency group with `uv.lock`, one new job in
`.github/workflows/python.yml` (with INV-020's pinned lines kept true: read the invariant test before you touch
the workflow), `web/README.md` (Tests section and the checklist's status line), `docs/spec/vie.md` (the serving
note and one new row if a requirement is added), `tests/CLAUDE.md` or the tier table's file if a marker is added.
Fix a defect in `web/*.js` or `mechsim/facade/` only when the browser test proves one; state each in the report
with the failing assertion. No new product behaviour.

## What is being verified

The manual checklist of `web/README.md`, item for item, by a real Chromium against a real `mechsim serve`
process, on the pendulum (design `designs/pendulum/design.yaml`, case P1 from `test_cases/pendulum/`): the page
is deterministic in what it shows because every value comes from a facade message (FAC-016), so the test asserts
values, not pixels.

| # | Checklist item | Assertion |
|---|---|---|
| 1 | URL printed, page connects, design list | The process's one printed line parses as `http://127.0.0.1:<port>/?token=<token>`; the page reaches its connected state; the design list holds `designs/pendulum/design.yaml` (and what `list_designs` returns, compared with a facade call made by the test over its own socket or through the service object) |
| 2 | Run P1 from the page; bodies draw | The run finishes (wait on the page's own state, never a sleep; timeout 120 s); the replay opens; the three.js scene holds one drawn object per body with geometry (read through a test hook: see below), posed at the first sample's `pose:` values within 1e-12 |
| 3 | Run list | The finished run appears in the list and is marked open |
| 4 | Scrub; step; pause | Setting the slider to t moves the cursor readout to the latest sample at or before t (VIE-007: assert the exact sample time from the archive) and the drawn pose equals that sample's pose within 1e-12; step forward and back move one sample and hold at either end (VIE-009) |
| 5 | Play at a rate | With the page's clock under the test's control (Playwright's clock API, `page.clock`), advancing wall time by T at rate r moves the cursor by r T to within one sample period; playback stops at the last sample; pausing shows the pose of the sample the readout names (VIE-008) |
| 6 | Timeline marks | The marks equal the facade's `timeline` entries in count and time; clicking one moves the cursor to its time (VIE-002) |
| 7 | Probe a joint | The probe panel shows position, velocity and force columns with their units, equal to `value_at` for the cursor's sample read from the archive by the test (VIE-004); one body probe (VIE-003) and one signal probe (VIE-006) the same way |
| 8 | Wrong token | The page ends in its error state and never in connected; the socket is refused |

Also: the page makes no request to any origin but its own (record every request URL through the browser's
request events and assert the set), no console error and no page error during the whole session (collect both
and assert empty), and nothing is written under the files root except the run's own archive under `--runs`
(compare directory listings before and after).

A test hook, if the scene cannot be read otherwise: the client may expose a read-only object on `window` (for
example `window.__mechsimDebug` with the drawn body names and their current world positions and quaternions) when
the page URL carries `debug=1`. It reads state only; it is not a second code path for drawing; say in
`web/README.md` that it exists and that the unit screen for domain logic still passes.

## How it runs

- Python Playwright (`playwright.sync_api`), headless Chromium, software GL: launch with the flags that give
  WebGL without a GPU (`--use-angle=swiftshader` or `--use-gl=swiftshader`, `--enable-unsafe-swiftshader` if the
  version needs it: find the set that gives a WebGL context here and say which). If no WebGL context can be had
  in the container, the scene assertions go through the debug hook's data (which does not need a rendered frame)
  and the test asserts that a context exists only where the job provides one: state what you found.
- The browser: the environment variable `MECHSIM_CHROMIUM` names an executable (in this container
  `/opt/pw-browsers/chromium`: do not run `playwright install` here; the Python package's version need not match
  when an executable path is given, but verify it launches); without it, Playwright's own installed Chromium.
- Marker `browser` (registered). Without a browser the tests skip with one stated reason; with
  `MECHSIM_REQUIRE_BROWSER=1` a missing browser is a failure, never a skip (the CI job sets it). The marker is not
  `long_run`: budget under 3 minutes for the file, one served process and one P1 run shared by the module
  (a module-scoped fixture; state the measured time).
- The server: `uv run mechsim serve --files-root <repo> --runs <tmp> --port 0` if port 0 is supported, else a
  free port found by the fixture; started as a subprocess, its URL read from its stdout, terminated in the
  fixture's teardown on every path (Windows included: no orphan process, no shell). The archive directory is a
  temporary folder.
- CI: one new job in `python.yml` (Linux, after the same setup as the fast tier): `uv run playwright install
  --with-deps chromium`, then `MECHSIM_REQUIRE_BROWSER=1 uv run pytest tests/acceptance/test_web_client_browser.py
  -q`. It runs on `round/**`, main and pull requests, and on `wip/**` too (it is short). The other jobs deselect
  nothing new: the test skips there because no browser is installed (say so in the tier table).
- xdist: the file must be safe under `-n 4` (one served process per worker is acceptable; prefer
  `@pytest.mark.xdist_group` to keep it on one worker).

## Spec (R-18)

Round 4 ruling 21 deferred this test; the serving note of `docs/spec/vie.md` says "Verified without a browser
(ruling 21) plus the manual checklist": edit it to name the browser test, and mark each checklist item in
`web/README.md` with the test that covers it (the checklist stays, as the owner's own once-over, shortened to what
a person must judge: that it looks right). Tests cite the VIE rows they exercise with `@pytest.mark.req`. No
tolerance beyond those in the table above (1e-12 on poses read back through JSON round trips: if a float does not
survive the trip bit for bit, find out why before loosening anything).

## Commands

Filtered: `MECHSIM_CHROMIUM=/opt/pw-browsers/chromium MECHSIM_REQUIRE_BROWSER=1 uv run pytest
tests/acceptance/test_web_client_browser.py tests/unit/test_web_client.py -q`. First build of the worktree:
`MECHSIM_JOBS=4 tools/locked_build.sh sync` (cold, several minutes; foreground with a 10 minute timeout, rerun if
it times out). At the end: the invariant tier file that pins the workflow (`uv run pytest tests/invariant -q -k
"workflow or inv_020 or INV"`), `uv run ruff check .`, `uv run ruff format --check .`, `uv run mypy`,
`python3 tools/check_imports.py`, `python3 tools/traceability.py`. No full suite here (W-09).

## Report

The agent file's template, under 250 words, plus: the launch flags that gave WebGL (or that none did), the file's
wall time, each product defect found with its assertion, and anything on the checklist that a test cannot judge.
