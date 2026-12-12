# M4-Yb: Python slow path fix round (review of 4cd5b16: accept with fixes, five majors, no algorithm defect)

Agent: module-writer (Opus), fresh, in the Y worktree `/home/user/MechatronicsSimulator-06-y` on `wip/06-y` (tip
4cd5b16; environment built). Read first: the brief `/home/user/MechatronicsSimulator/docs/briefs/round-06/m4-y.md`,
the commit (`git show --stat HEAD`), the rows LIB-009, LIB-016, KER-019, SIG-030, SIG-031 and the notes the commit
added (`docs/spec/lib.md`, `ker.md`, `sig.md`), `mechsim/library/plugin.py`, `mechsim/library/slow_path/`,
`mechsim/testing/core_wiring.py` (`signal_layer`), `runner.py` (`prepare`), the three new test files. The
reviewer's scratch scripts (mutants, the G1 comparison) are in `/home/user/scratch-06-y-review/`. Call cap 80. One
new commit on top ("M4-Yb: slow path fix round"), no trailer, no push. Files: those of the Y commit, plus
`mechsim/design/` or wherever `apply_instance_overrides` lives (item 5).

## Findings to fix (reproduce each first)

1. Major: slow-path errors are run errors at wiring, not validation errors. `mechsim run --dry --set
   signals.slow_path=hydraulic_ram` exits 0; the real run ends `run_error`, exit 2 (`core_wiring.py`
   `signal_layer`, about line 822). Check the names in `prepare` (`runner.py:356`), as TST-040 does for
   `physics.adapter`: an unknown type, a type without `plugin.python`, and (item 2) a name no instance uses are
   validation errors naming the field and the type, in `--dry` and `validate` on a case too. The import itself
   (user code) still happens at wiring only: say so in the LIB-009 row (the import executes the module; it is
   confined to the run), and keep import and class errors as errors before the first step naming type, module
   path and cause.
2. Major: a name that selects nothing is accepted (`plugin.py:83`): P1 with `slow_path=load_cell` passes with no
   note and the archive records it; a non-signal type with a `plugin.python` (a bearing, a payload) would pass
   too. A name must be the type of at least one signal-layer instance of the design, else a validation error.
   Duplicates are refused; the recorded value (run identity, archive attribute) is the sorted list, so two
   orders of the same set are one identity. Tests for each.
3. Major: "halves away from zero" is untested: a mutant of the load cell using Python `round` (halves to even)
   passes all 34 reference tests and the G1 identity. Add exact-half cases, both signs, on both paths (the
   parametrised fixture), and re-run the reviewer's four mutants: each must fail at least one test (say which).
   Fix the note title that `mechsim/library/slow_path/sensors.py:2` cites (it does not exist). G1's parts have
   noise 0 and delay 0, so no full run exercises the seeded stream or the delay line on the Python path: add one
   run-level differential on a shipped case with a sensor's noise and delay set non-zero on both paths (through
   `--set` on the part's parameters if the case allows it, else a design copy in the test's temporary folder):
   every data set bit-identical.
4. Major: the SIG-031 test compares parameter dicts, not results (`tests/invariant/test_signal_tiers.py:96-104`):
   the lower-tier identity filters both sides with the function under test, and "adds only its own" is key-set
   equality. Step the components: for every catalog type with more than one tier (enumerated from the catalog,
   no hard-coded list; a design-free harness, not the gantry's instances), drive the lower-tier component with a
   fixed input sequence (seeded, a few hundred ticks covering its thresholds) built (a) from a part that lists
   only the lower tier's values and (b) from the same part with the higher tier's values present: outputs
   bit-identical; and for a tier the built-in evaluates, the higher tier's outputs differ from the lower's only
   in the way its row says (assert the specific effect: for example the debounce delays the edge by the stated
   time).
5. Major: `tier_parameters` silently discards an instance override of an out-of-tier parameter (LIB-016):
   `instance:x_min_switch.debounce_time=5 ms` on an ideal-tier switch is accepted and recorded, but the
   component is built without it. Rule: a part may carry the values of every tier (that is what a part is);
   an override, in the design file or through `--set`, of a parameter that belongs only to a tier above the
   instance's selected tier is a validation error naming instance, parameter and both tiers
   (`apply_instance_overrides`); edit the LIB-016 row. Check the shipped designs and cases still validate.
6. Major (pre-existing, now codified): three higher tiers are accepted in data and evaluated as the lower one
   (power_supply resistive, step_dir_driver timing, stepper electrical). Rule: no silent approximation: every
   instance whose selected tier the component does not evaluate gets one approximation line in the run's report
   ("<instance>: tier <name> of <type> is not evaluated; results are tier <lower>'s"), from one table in the
   signal layer's Python wiring that the SIG-031 test also reads (so adding an evaluated tier removes its line in
   one place). No refusal (shipped designs may select these tiers: say which do). State it in the `sig.md` note
   and the SIG-035 row if that row claims the tier.
7. Minors: the measured per-tick cost goes in the LIB-009 row (reviewer: C++ 1.7 microseconds, Python 6.3 to 7.6
   through the test harness; the writer's 17 to 27 in a G1 run: state both with what each includes);
   `slow_path_line` says 7 calls where the counterparts make 6 and multiplies by base ticks, not the layer's
   steps: count what is called; the KER-019 fault test compares two Python-raised exceptions: compare with a
   fault raised by a C++ party if the binding exposes one that can fault, else say in the row that the
   comparison is of the fault record's fields.

Not in this round (recorded for a later brief): the transmission parts at tier `rigid` that list `stiffness` or
`backlash` (builder side, not the signal layer); `-ffp-contract=off` as an explicit compile option (bit identity
between the two paths relies on no fused multiply-add; x86-64 builds have none today).

## Commands

Filtered: `uv run pytest tests/unit/test_slow_path.py tests/reference/test_slow_path_reference.py
tests/invariant/test_signal_tiers.py tests/unit -k "stubs or library or core_driver or run_config or override or
runner" -q -n 4`. At the end: schema staleness tests, `uv run mechsim validate designs/gantry/design.yaml
test_cases/gantry/G3.yaml`, `uv run ruff check .`, `uv run ruff format --check .`, `uv run mypy`, `python3
tools/check_imports.py`, `python3 tools/traceability.py --write` then `python3 tools/traceability.py`. No full
suite (W-09).

## Report

Under 250 words: each finding with what changed; the four mutants and the test that kills each; which shipped
instances get an approximation line under item 6; the commit hash and call count.
