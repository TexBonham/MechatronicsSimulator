# Gate: invariant audit (round 12, milestone 9, Opus per W-01)

Agent: invariant-auditor, model Opus (the gate overrides the frontmatter). Read-only; call cap 25. Worktree `/home/user/MechatronicsSimulator-10-b1` on `wip/12-land5`; the gate head and the diff's base (main at ba37b9e) are in the prompt. Use `git diff --stat` and read by area; do not read the whole diff. The stage audits covered each brief; look for what falls between them.

Audit against the nine invariants and R-18, with emphasis on what round 12 added:
- 1: the recorded weld, contact and drag forces (E2) reach the load cell and the controller through the signal layer alone; `validate`'s warnings read the design, never a run.
- 2: nothing of the gantry, the arm, the turntable or the jib in `mechsim/`, `core/` or `firmware/`'s build; the warnings know a part by its built-in and its declared ratings, never by a name.
- 3: impact's `rise_time`, the baseline's `design_files_hash` and `design_files`, `DiffEntry.values`, `warnings` in `validate`'s answer: schema, spec and example agree; schemas regenerated; an older file reads as it did.
- 4: INV-022's digests and both baselines: moved by what, and by nothing else; the archive's new entries (`integrity.yaml`, overrides, STEP, hulls, `approximations_plain`, `notes_plain`) hold no wall clock, absolute path or user name; run-twice with them.
- 5: engine words stay in the adapters and the report's plain texts carry none; `python3 tools/check_imports.py`.
- 6: a design that uses none of the new fields is the run and the archive it was, but for what E2 corrected.
- 7: every line, refusal and warning new in the round: does a failure ever pass without a word, or a check that fails count as a pass; `except` that swallows; a run that ends early and still says "nothing to do".
- 8, 9: the fixtures' firmware (`turntable`, `jib`) includes the board interface alone; the facade's new fields serialise.
- T4 and R-18: a number in a new text or rule without its named constant or its row; a tolerance changed in a test without its row; a behaviour changed without its spec edit; contract changes not marked proposed. Rows that describe what later briefs of the same round undid (P1, P3 and P4 on the counts of `substeps`). Tests weakened, skipped, removed or marked expected failure in the round: list every one with its reason.
Run the invariant tier once (`uv run --no-sync pytest tests/invariant -q -n 2`). Report findings by `file:line`, severity, invariant or row; then one line per invariant: holds, or the finding numbers. Under 700 words.
