# M4-P2a: the recording path (payload digest, row conversion); Windows debug test step

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-p2a` on branch `wip/06-p2a` from
`round/06-milestone-4`. Read first: root `CLAUDE.md` (tables), `docs/briefs/round-06/report-p1.md` (the profile
this brief acts on), `mechsim/testing/CLAUDE.md`, `mechsim/record/CLAUDE.md`, `core/bindings/CLAUDE.md`,
`core/kernel/CLAUDE.md` (the recorder sink and what a coupling payload is), `mechsim/testing/core_driver.py`
around `payload_digest` and `tick_record` (line 163 on; by section marker, not a full read), the REC rows that
state what a tick's record holds and the row that states the coupling digest (`docs/spec/rec.md`, `ker.md`: find
it, cite it). Call cap 150. Commit once ("M4-P2a: recording path cost; Windows debug long label"), no trailer, no
push. Builds: `MECHSIM_JOBS=4 tools/locked_build.sh ...`.

You own: `payload_digest`, `tick_record` and the drain loop in `mechsim/testing/core_driver.py` (those functions
only); the recorder's row intake in `mechsim/record/` (`tick.py`, the `Recorder.write_row` path); the binding
code in `core/bindings/` that exposes payloads and recorded rows to Python; unit tests for what you change; the
ctest `LABELS` of the long-horizon engine tests in `core/engine/CMakeLists.txt` (labels only) and the
`windows-debug` test step's label filter in `.github/workflows/cpp.yml` (that one line; brief V has landed its
other edits before you start, read the file as it stands); the spec rows and contract files of what you touch.
Do not change the engine's step (brief P2b does, after the second-order tier).

## The contract: byte-identical recordings

Invariant 4 and every baseline rest on the archives. Before changing anything, record reference archives with the
round head's code: G3 (`uv run mechsim run test_cases/gantry/G3.yaml --design designs/gantry/design.yaml --out
/home/user/scratch-06-p2a/ref`), the pendulum P1 and one case with a fault and a payload change (G5). After your
change the same commands must write archives whose every dataset and attribute is byte-identical (compare with
h5py dataset by dataset, attributes included, excluding nothing but a wall-clock timestamp if the archive carries
one: say which). Add that comparison as a test on the pendulum (fast) that fails on any digest or row difference
against a digest list captured from the old code path, which you keep as the oracle implementation in the test
module (the old pure-Python canonical form, verbatim) and compare against the new path on at least: every
payload type a gantry run produces, floats including negative zero, infinities, NaN, subnormals, integers above
2^53, empty and nested containers, and strings with non-ASCII characters.

## Items

1. Payload digest (63 percent of G3: 31 s of 49 s; 200,000 calls walking pybind objects with `dir()` and
   `getattr`). Make it cheap without changing a single digest. Candidates, in the order to try: (a) resolve each
   payload type's public field list once per type; (b) skip the work when a coupling's payload object has not
   changed since the previous tick, only if "unchanged" can be established exactly and cheaply (four of eight
   couplings never change in G3); (c) build the canonical text in C++ beside the binding with the same field
   order and the same float formatting as Python's `repr` (shortest round-trip; use `std::to_chars` and prove
   equality on the cases above) and hash it there. Stop when the target is met; report the time after each step.
2. Row conversion and recording (13 percent of G3, 58 percent of the pendulum): `to_dict` to frozen records and
   `Recorder.write_row` per tick. Move to a bulk path (columns per drain from the C++ sink, the recorder taking
   them in blocks) only if the streaming seam (REC-019: a consumer receives recorded ticks during a run) keeps
   its behaviour and its tests; say what a subscriber sees before and after.
3. Windows debug test step (2 h 18 min; 95 percent of it `mechsim_engine_tests` under MSVC `/Od`; the same tests
   run in 95 s on windows-release and under sanitizers on Linux): give the long-horizon engine tests a ctest
   label `long` (the carried_validity, carried_stability, carried_mass, carried_loads and energy cases the report
   lists, and any other single test over 60 s there) and filter the `windows-debug` test step with
   `-LE "reference|long"`, as round 5 ruling 36 did for the reference label. Every test still runs on
   windows-release and on both Linux sanitizer jobs; state that in the step's comment and in the W-08 row's
   wording you propose for the coordinator (do not edit the rulings file).

## Targets (from the profile; report the measured numbers)

G3 wall time on this container from 51 s to 20 s or less after items 1 and 2 (the engine's 7 s is not yours);
the pendulum from 4.3 s to 2.5 s or less; the Windows debug test step's summed test time, estimated from the
report's per-test table with the `long` tests removed, under 20 minutes at `-j 4`.

## Commands

Filtered: `tools/locked_build.sh run uv run pytest tests/unit -k "record or core_driver or digest or stream" -q`
and your new test. Once at the end: the three archive comparisons above with their wall times before and after,
`uv run pytest tests/invariant/test_run_twice_determinism.py -q`, `MECHSIM_JOBS=4 tools/locked_build.sh core
debug -L long -N` (lists the labelled tests without running them), lint, format, types,
`python3 tools/check_imports.py`, `python3 tools/traceability.py`. No full suite here: CI runs it after the
coordinator pushes (W-09).

## Report

The agent file's template, under 250 words, plus a table: G3 and pendulum wall time before, after item 1, after
item 2; the archive comparison result; the labelled test count.
