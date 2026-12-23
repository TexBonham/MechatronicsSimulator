# Gate: invariant audit (round 10, milestone 7, Opus per W-01)

Agent: invariant-auditor, model Opus (the gate overrides the frontmatter). Read-only; call cap 22. Worktree
`/home/user/MechatronicsSimulator-10-coord` on `round/10-milestone-7`; the gate head and the diff's base (main at b5f3993)
are in the prompt. Use `git diff --stat` and read by area; do not read the whole diff. The stage audits of record covered
each brief; look for what falls between them.

Audit against the nine invariants and R-18, with emphasis on what round 10 added:
- 1: S1's brake follows a payload's mass change (`core_wiring.py`): does the controller or a signal see a true state?
- 2: `designs/four_bar/`, the benchmark's case list (`tools/realtime_factor.py`), the reference helpers: nothing
  design-specific in `mechsim/` or `core/`.
- 3: the design file's `closures` and the joint `backlash` in schema, examples and spec; the unit kinds (`[angle]`, ratio,
  rpm and Hz); schemas regenerated; a spread in degC refused.
- 4 and Decisions row 55: REC-029's recorded CPU level, INV-022's re-recorded G1 digest and its stated reason, run-twice
  with loops and backlash.
- 5: closures and backlash cross as neutral elements; run `python3 tools/check_imports.py`.
- 6: a design without loops, backlash or a selected higher tier is the model it was; part tiers (INV-006, LIB-006).
- 7: every refusal new in the round ends the run or the build by name; no `except` that swallows; the suite command.
- 8: FW-006's include check. 9: `tools/realtime_factor.py` and the CLI import no display code.
- T4 and R-18: tolerance changes in tests without a spec row; behaviour changes without their spec edit; contract changes
  not marked "proposed ...; owner reviews". Tests weakened, skipped or marked expected failure in the round: list every one
  with its reason (`git diff <base> <head> -- tests | grep '^+.*\(xfail\|skip\)'`).
Run the invariant tier once (`uv run --no-sync pytest tests/invariant -q -n 2`). Report findings by `file:line`,
severity, invariant or row; then one line per invariant: holds, or the finding numbers. Under 600 words.
