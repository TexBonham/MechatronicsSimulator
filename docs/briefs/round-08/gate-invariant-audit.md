# Gate: invariant audit (round 8, milestone 5, Opus per W-01)

Agent: invariant-auditor, model Opus (the gate overrides the frontmatter). Read-only; call cap 20. Worktree
`/home/user/MechatronicsSimulator-08-coord` on `round/08-milestone-5` at the gate head `090019d` (code of 6869547); the diff is the whole
round, `git diff ef217e1 090019d` (ef217e1 is main after PR #9, round 7's merge; round 8 was cut from its parent 30bddfa).
Use `git diff --stat` and read by area; do not read the whole diff.

Audit against the nine invariants and R-18, with emphasis on what round 8 added:
- 2 (nothing design-specific in code) and acceptance criterion 5: the arm only under `designs/arm/`, `test_cases/arm/`,
  `firmware/app/arm/` and tests; the generic `gear_pair` and `rotary_limit_switch` types and their builder and wiring
  code name no design (round 8 ruling 1, Decisions log row 57); ACC-044's test and its search.
- 3 (every YAML validates; SI inside): the angle position of a switch on a revolute joint (the metres-for-radians hole
  closed, DES-043); the STEP entry's data fields (hulls, seed, threshold, units, flag, SHA-256; rulings 9 to 11); the
  arm's design and cases; schemas regenerated; no chip facts added to code (round 7 ruling 33 tolerates the existing
  ones; the arm's emulated fix was data).
- 4 (determinism; Decisions row 55): INV-022's stored digests (Linux-gcc, Windows-msvc), ACC-045 on the arm, CTL-022,
  the seeded hulls; run the invariant tier's run-twice tests once.
- 5 (engines and emulators behind adapters; the CAD kernel behind `mechsim/design/step/`): `tools/check_imports.py` (the
  OCP and coacd rule), the engine's m_eff crossing as numbers, `python3 tools/check_imports.py`.
- 6 (tiers additive): the smooth iteration gated to the tier; the default tier pinned by INV-022.
- 7 (failures are errors): the STEP reader's refusals and the build's (BLD-012, BLD-044, rulings 10, 11), the iteration
  cap, a NaN m_eff an error, the arm firmware's faults (rx_overflow, homing_failed), `worst-tick.txt`'s failed write
  reported (CTL-038). Open, carried: a non-contiguous emulated binding runs silently on the wrong pin (K5c review F2).
- 8 (board interface the only coupling): the arm firmware's includes; `BusImage::hold` a runtime test hook, not a
  board-interface change; 1 (true state) and 9 (headless) as touched.
Run the traceability test, the schema-validity invariant test and the import-boundary test once each
(`uv run pytest tests/invariant -q -n 2`, one call). Report findings by `file:line`, severity, invariant or row; then one
line per invariant: holds, or the finding numbers. Under 600 words.
