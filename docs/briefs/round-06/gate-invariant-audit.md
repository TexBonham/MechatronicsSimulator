# Gate: invariant audit (round 6, Opus per W-01)

Agent: invariant-auditor, model Opus (the gate overrides the frontmatter). Read-only; call cap 20. Checkout
`/home/user/MechatronicsSimulator` on `round/06-milestone-4` at the gate head `<HEAD>`; the diff is the whole
round, `git diff bea459b <HEAD>` (bea459b is the round's cut: main at d619725 plus two documentation commits). Use
`git diff --stat` and read by area; do not read the whole diff.

Audit against the nine invariants and R-18, with emphasis on what round 6 added:
- 1 (the controller never sees true state): the static start publishes the drives at tick 0 through the signal
  layer (ENG-054, ruling 26); air drag and the face-contact manifold stay in the engine; integrity's carried-moment
  reads (E16b) read the record, never the engine state.
- 2 (nothing design-specific in code): `core/**`, `mechsim/**`, `tests/conftest.py`; the gantry's hang point, air
  density and drag data are in `designs/gantry/`; the reference designs of ruling 62 are data.
- 3 (every YAML validates; SI inside): the new design fields (environment air, drag data, `physics.static_start`,
  the second-order tier's run configuration if on the branch), schemas regenerated, the URDF and FEA files.
- 4 (determinism): the step-cost memo (P2b, P2c: recordings byte-identical), the static start's Newton iteration
  order, the face-contact manifold's clipping order, the line-ending writers (M1); run the invariant tier's
  run-twice test once.
- 5 (engines behind adapters): `python3 tools/check_imports.py`; the URDF import and FEA handoff under
  `mechsim/design/` and `mechsim/integrity/`, no engine import.
- 6 (tiers additive): the second-order tier selected per run, the default tier unchanged bit for bit where the
  rows say so (ruling 33's stated exception: the Free-joint update was a defect, baselines moved).
- 7 (failures are errors): the static start's non-convergence, the carried-load check search, the FEA import's
  malformed files, drag on a body without data.
- 8, 9: firmware includes; core headless (the browser client test W is a client, not core).
Run the traceability test, the schema-validity invariant test and the import-boundary test once each
(`uv run pytest tests/invariant -q -n 4`, one call). Report findings by `file:line`, severity, invariant or row;
then one line per invariant: holds, or the finding numbers. Under 600 words.
