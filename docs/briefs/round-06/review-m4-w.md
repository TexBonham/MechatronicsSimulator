# Review: M4-W (the browser client driven by a browser)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
Commits 4a0c7d3 and 403b47a on `wip/06-w` in `/home/user/MechatronicsSimulator-06-w` (`git diff
round/06-milestone-4...HEAD`). The brief: `docs/briefs/round-06/m4-w.md`. Spec: `docs/spec/vie.md` (VIE-001 to
VIE-012 and the notes the diff edits), `web/README.md` (the checklist), INV-020 in `docs/spec/inv.md`, TST-045 to
TST-047. Call cap 25. Change nothing. The test runs here with `MECHSIM_CHROMIUM=/opt/pw-browsers/chromium
MECHSIM_REQUIRE_BROWSER=1 uv run pytest tests/acceptance/test_web_client_browser.py -q` from the worktree (about
35 s; run it once, and once more with one deliberate break of your own to see a test fail: for example revert
the pause fix in a scratch copy of `web/app.js` served from a temporary folder, never in the worktree's tracked
file, or state why you could not).

Check, with file:line and severity (blocker, major, minor):
1. The brief's assertion table, item for item (eight checklist items plus same-origin requests, no console or
   page error, nothing written outside the run's archive): is each asserted against values the test reads
   independently (the archive, a facade call), or against what the page itself reports (a test that compares the
   page with itself proves nothing)? Waits: on the page's own state, never a sleep; the playback test under the
   controlled clock (`page.clock`): does it prove "rate times wall time within one sample period" and the stop at
   the last sample? The 1e-12 pose tolerance: where does a float cross JSON, and is bit equality available?
2. The debug hook (`window.__mechsimDebug` or what the writer named it, on `debug=1`): read-only, not a second
   drawing path, absent without the flag; does the unit screen for domain logic in the client
   (`tests/unit/test_web_client.py`) still mean what it meant (the hook must not be a place where domain values
   are computed)?
3. The two product fixes (the paused readout in `web/app.js`; `/favicon.ico` answering 204 in
   `mechsim/facade/server.py`): each minimal, each covered by an assertion that failed before; the serving note
   in `vie.md` states the route (R-18); no other route's behaviour changed (the static route's 404 rules).
4. The fixture: the served process is started without a shell, its URL read from stdout, terminated on every
   path (a failing test, a timeout, Windows); no orphan; the temporary runs folder; safe under `-n 4` (one
   process per worker). Skips: without a browser one stated reason; with `MECHSIM_REQUIRE_BROWSER=1` a failure.
5. CI and INV-020: the new job `python-browser` in `.github/workflows/python.yml`; the invariant test and the
   `inv.md` row now pin four jobs: is the pin as strict for the new job as for the others (the writer named the
   install step "Chromium" because the test skips steps named "Install...": is that a dodge of the pin or a fair
   use of it)? The job on `wip/**`: fine for the short path's budget? `uv.lock` and the `dev` group: only
   `playwright` and its dependencies added.
6. Invariants 2 (no design name in `web/` or the test beyond the shipped fixtures under `designs/` and
   `test_cases/`), 9 (no display code outside the viewer and client), VIE-017 (the client writes no files),
   FAC-016 (no domain logic in the client).

Report: verdict (accept, accept with fixes, reject), findings in the order above. Under 350 words.
