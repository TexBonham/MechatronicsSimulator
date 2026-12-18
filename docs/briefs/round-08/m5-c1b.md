# M5-C1b: the C1 review's fixes, and an imported body's hulls reaching the build (round 8 ruling 9)

Round 8, milestone 5. C1 (`m5-c1.md`; `wip/08-c1` at 0bac1c6) added STEP import as `mechsim[cad]`. The stage review
(Fable, `/home/user/scratch-08-c1-review/review.md`; read it whole, with its probes `probe1.py` to `probe3.py` beside
it) accepts with fixes: one invariant 7 hole, and no path from the import to a build. The audit (Sonnet) found no
blocker; its minor point (the seed and the file units only in header comments) is covered by item 2.

Agent: module-writer (Opus), fresh, in the existing worktree `/home/user/MechatronicsSimulator-08-c1` on `wip/08-c1`
(0bac1c6; C1's writer has finished; the environment is synced with the extra, use `uv run --no-sync`). `-n 2` (four
shared cores; G1b and K5 run beside you). Call cap 100; past 75 calls write a handoff note and stop at a clean commit.
Commits on `wip/08-c1`, no trailer, no push; check `git config user.name` gives Tex Bonham. G1 edits
`mechsim/builder/physics.py` at the transmissions and `mechsim/design/schema.py` at `senses` on another branch: keep
your edits to `_step_body` and the STEP geometry model, and regenerate the schemas last.

## Round 8 ruling 9 (coordinator, for the owner's confirmation at the gate)

The build takes an imported body's collision geometry from the hull files the import wrote, listed as data in the
body's `step` geometry together with the seed, the threshold and the file's length unit (not as comments). A core
install without the extra builds and runs an imported body, and the run's hulls are the files byte for byte; the build
never decomposes again. The mass cross-check is the import's (DES-022: reported, not an error). The builder's
re-import path (`build(..., step_importer=, base=)`, Python API only) stays, with the same body size as the import (the
bounding box's largest edge, `result.body_size`) in place of volume^(1/3). A body the import flags (DES-020) imports
with the flag recorded in its entry, and the build refuses it (BLD-012); both rows say so.

## Fixes, in order

1. **Partly unreadable file accepted (major, invariant 7, DES-017).** `occt.py:114-119`: after `ReadFile`, refuse the
   file naming it when the reader's load check reports any failure (the work session's model check, or failing that
   the `ERR` / `Fails Count` lines of the captured log). Add the review's three cases to the subprocess refusals
   (`tests/unit/test_step_import.py:91`): two cubes with the second `MANIFOLD_SOLID_BREP` line garbled, the same line
   deleted, one `CARTESIAN_POINT` deleted. One sentence in DES-017's row.
2. **Hulls into the build (ruling 9).** The `step` geometry model in `mechsim/design/schema.py` gains the hull files
   (paths relative to the design file), `seed`, `threshold`, `file_units` and the DES-020 flag; the import writes them
   as data; the builder reads the hull files (OBJ, as the import writes them, parsed without OCP or coacd) into
   neutral `convex_hull` shapes; a missing or malformed hull file is a build failure naming it. Spec rows: DES-019,
   DES-020, and a BLD row for reading the hulls (new ID, spec first). A contract change for the owner (the design
   schema).
3. **Body size at the builder's re-import** (`physics.py:400`): `result.body_size`, a sentence in the BLD row.
4. **Absolute path in the entry** (minor, `document.py:210-212`): the reader's first message names the file by its
   name only; the entry byte-identical across folders (a test importing from two folders).
5. **The frame stated** (minor, `document.py:201-205`, `316-327`): one header line in the entry and one `--help`
   sentence: the body frame is the STEP file's own; with `--declared` the declared design's frame must match it.
6. **`try/finally` around the read** (minor, `occt.py:78-85`): the printer removed on every exit; any non-`StepError`
   failure inside a read wrapped as `StepError` naming the file.
7. **Tests the review found missing** (minor): a build assertion for DES-023 and LIB-028 (the built body takes the
   part's type and parameters, not only the loaded design); a face or shell beside a solid refused.
8. **Low items, cheap ones only**: stale `<body>_hull_<n>.obj` files from an earlier import into the same folder
   removed (only files of that body's pattern); the `ImportError` without a module name reported as itself.

## Oracles (closed forms in the tests)

- **A run on the hulls:** the L-section imported (40 x 40 x 10 mm less a 30 x 30 mm corner, aluminium), its entry put
  in a test design as a free body above the floor, built **without the extra** (a subprocess with OCP and coacd made
  unimportable, as C1's boundary test does), run 1 s: it comes to rest on the floor with its lowest hull vertex at
  the floor within the contact tolerance the engine states, its centre of mass at the closed-form height for the face
  it rests on (state which face from the drop pose), and the built model's hull vertices equal to the files'.
- **The same seed, the same run:** the entry imported twice with seed 7 builds byte-identical neutral JSON.
- The three refusals of fix 1, each in its own subprocess.

## Run

While iterating: `uv run --no-sync pytest -m cad -n 2 -q` and `uv run --no-sync pytest tests/unit/test_step_import.py
tests/unit/test_builder.py tests/unit/test_design_schema.py -n 2 -q`. At the end, once each: the full suite without the
extra (`uv sync --locked` first, then `uv run --no-sync pytest -n 2 -m "not long_run"`), then `uv sync --locked --extra
cad` and `uv run --no-sync pytest -m cad -n 2`. Schemas regenerated; `python3 tools/traceability.py --write`; ruff,
`ruff format`, mypy.

## Report

Each fix done or not with its evidence (the three refused files; the run on the hulls with its numbers; the schema
diff for the owner); test counts with and without the extra; commits.
