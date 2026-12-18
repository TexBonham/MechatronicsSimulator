# Re-review brief: M5-C1b (the C1 review's fixes; STEP hulls into the build, round 8 ruling 9)

Fresh narrow re-review (W-02), Fable, read-only. Subject: `wip/08-c1` at c26d2e0 (one commit on top of 0bac1c6, the
reviewed C1). Diff: `git -C /home/user/MechatronicsSimulator-08-c1 diff 0bac1c6 c26d2e0`. The first review:
`/home/user/scratch-08-c1-review/review.md` (findings 1 to 7 and the low items; its probes `probe1.py` to `probe3.py`).
The fix brief: `docs/briefs/round-08/m5-c1b.md` (ruling 9 is stated there and in `docs/queue.md`, "Round 8 rulings").
The writer's report is condensed in your prompt.

Use the worktree `/home/user/MechatronicsSimulator-08-c1` read-only (the writer has finished; its environment is
synced with the extra): no edits, no commits, no `uv sync`. Probes in `/home/user/scratch-08-c1-rereview/`. `-n 2`.
Call cap 35. Review only what changed and whether each finding is closed; do not re-review C1 as a whole.

## Check

1. Finding 1 (major, invariant 7): the reader's model check after `ReadFile` refuses the review's three files (rerun
   the first review's probe on them) and accepts good files; can the check refuse a valid file OCCT merely warns about
   (a warning is not a failure)?
2. Ruling 9: the `step` geometry's new fields (hulls, seed, threshold, file_units, needs_mesh_contact) written by the
   import as data and read by the build; `obj.py` parses the hull files without OCP or coacd and refuses a missing or
   malformed file naming it; a flagged body refused at build (BLD-012), both rows saying so; the run on the hulls
   built without the extra (the subprocess really blocks OCP and coacd?) and its closed-form rest height (is the
   per-vertex spring rest the engine's contact model, so the oracle is independent of the implementation?); two
   imports with seed 7 giving byte-identical neutral JSON.
3. Finding 2's remainder: the builder's re-import body size from `result.body_size`. A STEP entry with neither hull
   files nor an importer still builds with no collision shapes and a note: is that acceptable under ruling 9, or
   should a release design refuse it?
4. Findings 3 to 7 and the low items: each closed, with its test.
5. `build.py`: `base` now defaults to the loaded design's folder. Does that change any existing caller's behaviour
   (the gantry, the pendulum, the facade's builds)?
6. Spec and tests (R-18): DES-017, DES-019, DES-020, BLD-012 and the new BLD row; note that G1 on another branch also
   added a BLD-044, so the coordinator renumbers one at landing (say which is simpler to move); traceability; the
   contract `CLAUDE.md` edits; the regenerated `design.json` (a contract change for the owner).

Run once: `uv run --no-sync pytest -m cad -n 2 -q`; `uv run --no-sync pytest tests/unit/test_step_build.py
tests/unit/test_builder.py tests/unit/test_design_schema.py -n 2 -q`.

## Verdict

Accept, accept with fixes (each with file:line), or reject; each first-review finding closed or not. Write it to
`/home/user/scratch-08-c1-rereview/rereview.md` and return it as your final message.
