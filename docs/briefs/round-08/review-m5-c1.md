# Review brief: M5-C1 (STEP import as the optional extra `mechsim[cad]`)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/08-c1` at 0bac1c6, cut from
`round/08-milestone-5` at ce7c4bc. Diff: `git -C /home/user/MechatronicsSimulator-08-c1 diff ce7c4bc 0bac1c6` (30
files, about 1930 insertions). Brief of record: `docs/briefs/round-08/m5-c1.md`; the spike it rests on:
`docs/briefs/round-06/report-t.md` (the pins, the measured accuracy, risks 1 to 8, the failure table). The writer's
report is condensed in your prompt.

Use the writer's worktree `/home/user/MechatronicsSimulator-08-c1` read-only (the writer has finished; its environment
is synced with the extra): no edits, no commits, no `uv sync` there. Probes go in `/home/user/scratch-08-c1-review/`,
run with that environment (`uv run --no-sync --project /home/user/MechatronicsSimulator-08-c1 python <probe>`). `-n 2`
(four shared cores). Call cap 50.

## Check, in this order

1. Invariant 7 and report T's risks 1, 2 and 4: is `ReadFile`'s status checked before every transfer call on every
   path; does a face-only file, a one-face-removed file, overlapping solids, a non-positive volume each raise naming
   the file; are OCCT's printers removed on every read path (a second import in the same process included); do the
   subprocess tests fail if the status check is removed (show it with a probe against a scratch copy of the module,
   not the worktree)?
2. DES-018: are the oracles closed forms independent of the importer (box, cylinder, the turned cylinder, the turned
   box's off-diagonal signs against the design's convention `ixy = -integral xy dm`)? Units: MM, M and INCH read as
   metres; the file's unit recorded. The body frame is the STEP file's own frame: is that stated where a designer will
   read it, and does the written design entry place the centre of mass and the tensor in that frame consistently?
3. DES-019 and DES-020: vertices welded before CoACD (risk 5); the seed taken from the caller and recorded (risk 8);
   the same seed giving byte-identical hull files; the flag rule (hull volume over the solid's above 5 %, or more than
   32 hulls) as the row states it, and the torus oracle's closed-form bound.
4. DES-022 and the builder: the import compares at 5 % with the body size from the bounding box and reports; the
   builder's existing STEP cross-check (BLD-011 path, `step_importer=` in `build`) sizes the body as volume^(1/3) and
   fails the build on a mismatch or a flagged body (writer's open item). Is this a contradiction a designer will hit
   (a file that imports with a report and then fails to build)? Say which behaviour the spec rows support and what the
   smallest fix is.
5. The boundary: every `OCP` import in `mechsim/design/step/occt.py`, every `coacd` import in `hulls.py`; the new
   `RULES` entry and its test (can the test fail?); `mechsim`, `mechsim.design`, `mechsim.facade` importing without the
   extra; the error naming the extra on the STEP entry points only.
6. The seam (FAC-023): `Facade.import_step`, `mechsim import-step`, `python -m mechsim.design.step`; the STEP file
   copied into `--out` as `<body>.step`; LF endings through `mechsim/textfiles.py`; `--help`. DES-023 and LIB-028 via
   the existing `Body.catalog_part`: does a body imported with `--part` really take its component type and parameters
   from the part when the design is built, shown by a test?
7. CI and the invariant tier: the `python-cad` job (`uv sync --locked --extra cad`, the `cad` marker,
   `MECHSIM_REQUIRE_CAD=1`); the other jobs unchanged; a STEP test skipping without the extra names `mechsim[cad]`;
   INV-020's exact strings read the workflow the job really runs; `uv.lock` resolves the pins exactly.
8. Spec and tests (R-18): `des.md`, `lib.md`, `fac.md` edits, the two proposed tolerances written as proposed for the
   owner (T4), traceability regenerated, the stubs converted (none left passing unconverted), the contract `CLAUDE.md`
   files; `tests/invariant/test_line_ending_writers.py`'s pinned line moved 930 to 995 (still the right line?).
9. Anything the milestone 5 gate will trip on.

Run, in the writer's worktree, once each: `uv run --no-sync pytest -m cad -n 2 -q`; `uv run --no-sync pytest
tests/unit/test_check_imports.py tests/invariant -n 2 -q`.

## Verdict

Accept, accept with fixes (list each fix with file:line and why), or reject. Findings by severity (blocker, major,
minor, low), each with its evidence. Write the review to `/home/user/scratch-08-c1-review/review.md` and return it as
your final message.
