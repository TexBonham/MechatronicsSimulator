# Gate: invariant audit (round 11, milestone 8, Opus per W-01)

Agent: invariant-auditor, model Opus (the gate overrides the frontmatter). Read-only; call cap 25. Worktree
`/home/user/MechatronicsSimulator-10-coord` on `round/11-milestone-8`; the gate head and the diff's base (main at 16cb607) are in the
prompt. Use `git diff --stat` and read by area; do not read the whole diff. The stage audits covered each brief; look for what falls
between them.

Audit against the nine invariants and R-18, with emphasis on what round 11 added:
- 1: E1's corrected rope force reaches the load cell: only through the signal layer?
- 2: nothing of the gantry, the arm or the guide's lever in `mechsim/`, `core/` or `firmware/`'s build; types known by what they declare, never by
  name (`tests/invariant/test_known_by_built_in.py`).
- 3: the new fields `firmware.application` and `catalog`, the types' `senses`, `acts_on`, `transmission`, `rating` in `integrity.yaml`: schema, spec and example
  agree; schemas regenerated; a user's file never replaces a shipped name.
- 4: INV-022's digests, moved once by S1 and by nothing since; run-twice with a user's parts; the archive's new entries hold no wall clock,
  absolute path or user name.
- 5: E1's change stays in the engine; run `python3 tools/check_imports.py`.
- 6: a design with neither new field and no user's part is the run and the archive it was.
- 7: every refusal new in the round ends the run or the command by name; no `except` that swallows; `validate` and the run say the same.
- 8: FW-006's include check over a design's own folder, headers in subfolders and generated headers included. 9: the CLI's `channels`.
- T4 and R-18: a tolerance changed in a test without its spec row; a behaviour changed without its spec edit; contract changes not marked
  proposed. Tests weakened, skipped or marked expected failure in the round: list every one with its reason
  (`git diff <base> <head> -- tests | grep '^+.*\(xfail\|skip\)'`).
Run the invariant tier once (`uv run --no-sync pytest tests/invariant -q -n 2`). Report findings by `file:line`, severity, invariant or row; then
one line per invariant: holds, or the finding numbers. Under 600 words.
