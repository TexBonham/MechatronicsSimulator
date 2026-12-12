# M4-Y: the Python slow path (LIB-009, KER-019, SIG-030) and tier additivity in the signal layer (SIG-031)

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-y` on branch `wip/06-y` from the round's
integration head. Read first: root `CLAUDE.md` (tables; invariants 1, 4, 5, 6), `core/CLAUDE.md` (Plugin tiers),
`core/bindings/CLAUDE.md` (the trampolines: `Party`, `SignalComponent` = `PythonSlowPathComponent`, the GIL rules,
"every pure method must be defined"), `core/signals/CLAUDE.md` (`SignalComponent`, `SignalTable`, the factories by
name, how seeds reach a component), `core/kernel/CLAUDE.md` (`Party`, roles, registration, the per-tick order
KER-009), `mechsim/library/CLAUDE.md` (`ComponentType.plugin`: `python` as `pkg.mod:Class`, `cpp`, or both; how
the registry finds types), `mechsim/testing/CLAUDE.md` (`CoreDriver`: where signal components are instantiated),
ADR 0005 (plugin tiers), ruling R-09, spec rows LIB-009, KER-019, SIG-030, SIG-031 and their module notes
(`docs/spec/lib.md`, `ker.md`, `sig.md`). Call cap 150; at the cap stop and report. Commit once ("M4-Y: Python
slow path, signal tier additivity"), no trailer, no push.

You own: the slow-path wiring in `mechsim/testing/core_driver.py` (only the component instantiation path), user
type loading in `mechsim/library/` (the plugin resolver), anything missing in `core/bindings/bind_signals.cpp` or
`bind_kernel.cpp` for a Python component or party to do what a C++ one does (with its binding test and contract
line), new `mechsim/library/slow_path/` (the Python counterparts used as the reference and as the worked example a
user copies), tests (`tests/unit/test_slow_path.py`, `tests/reference/test_slow_path_reference.py`,
`tests/invariant/test_signal_tiers.py`), the four stubs, `docs/spec/lib.md`, `ker.md`, `sig.md`, the contract
files of the packages you touch. No change to any C++ built-in component's behaviour; no shipped design or case
edited.

## What exists and what is owed

The binding already has trampolines for `Party` and `SignalComponent`, so a Python subclass can be stepped by the
kernel. Owed: (a) the product path: a component type whose catalog entry has `plugin.python` and no `plugin.cpp`
is instantiated from its Python class by the driver and runs in a normal `mechsim run`, with no compilation
(LIB-009); (b) the proof that the Python path is the same interface, not a look-alike (KER-019, SIG-030); (c) the
invariant that a component's lower fidelity tier is untouched by the presence of a higher one (SIG-031,
invariant 6). Find and state in the report what of (a) already works end to end today.

## The rules

1. Resolution (LIB-009). A component instance's type resolves to its C++ factory when `plugin.cpp` names one, to
   its Python class when only `plugin.python` is given, and, when both are given, to C++ unless the run
   configuration asks for the slow path (`signals.slow_path: [<type name>, ...]`, default empty, recorded in the
   run identity and the archive like the other run-configuration fields: read how `physics.adapter` does it,
   TST-040). An unknown name, an import error, a class that is not a `SignalComponent` subclass or lacks a
   required method is a validation error naming the type, the module path and the cause, before any step
   (invariant 7). The module is imported by name: a user type lives in any importable package (state how a
   design folder's own package is put on the path, if the registry supports user catalog folders today; if it
   does not, the supported route is an installed package and the row says so).
2. Same interface (KER-019, SIG-030). The Python class implements exactly the methods the C++ interface has
   (list them in the `sig.md` note with their units); it reads only what a C++ component reads (pins, rails,
   published signals through the signal table; never physics state directly: invariant 1) and its outputs cross
   the same pin-binding table. Seeds: a component with noise draws from the same seeded stream a C++ component
   gets; if the binding does not expose that stream to Python, expose it (the stream object or its draws, not a
   second generator) and test that the draws are bit-identical to the C++ side's.
3. Determinism (invariant 4) holds on the slow path: no wall clock, no Python `random`, no hash-order
   dependence; the run-twice determinism test covers a slow-path run.
4. Cost is stated, not hidden: the report line of a run with slow-path components names them and their count of
   per-tick calls; measure one built-in against its Python counterpart (microseconds per tick) for the row.

## Oracles

1. LIB-009: a test-only component type defined in the test's own temporary package (a catalog YAML entry with
   `plugin.python` only, and a class of about twenty lines: a threshold switch on a published signal with
   hysteresis h: output 1 when the input rises above T + h / 2, 0 when it falls below T - h / 2, else held) runs in
   a design through `CoreDriver` with no build step; its recorded output equals the closed-form switching times
   of a known input (a ramp or the pendulum's angle from an existing fixture) sample for sample. The error cases
   of rule 1, each by name.
2. KER-019: a Python `Party` subclass and a C++ party of the same role (use an existing C++ test party or the
   null party plus a counting one, whichever the binding exposes) registered on one kernel: the order and times
   of their `step` calls over 1000 ticks at two unequal rates are identical to the C++ party's (the kernel's
   sync-point rule), exceptions raised in Python surface as the kernel's party fault with time and cause, and a
   Python party registered after `start()` is refused as a C++ one is.
3. SIG-030: Python counterparts of three shipped built-ins, written in `mechsim/library/slow_path/` from the
   spec rows (not transliterated from the C++ without reading the row): one stateless (the limit switch), one
   with state and quantisation (the quadrature encoder or the ADC), one with seeded noise (whichever sensor has
   the simplest noise model). For each, the shipped reference tests of that component are run on both paths
   through one parametrised fixture, and a full run of a shipped case that uses the component (P1 or G1: pick
   the shortest) with `signals.slow_path` naming it gives an archive whose data sets are bit-identical to the
   default run's (compare every data set; the identity attributes differ and are listed). "Identical" means
   bits: if a floating-point operation order makes the last bit differ, fix the Python to follow the row's
   formula order and say where the row had to be made explicit about order (R-18).
4. SIG-031: for every shipped signal-layer component type that declares more than one fidelity tier (list them
   in the report; if none does, say so and prove the invariant on the test type of oracle 1 extended with a
   second tier), a run at the lower tier is bit-identical whether or not the higher tier's parameters are
   present in the catalog entry, and selecting the higher tier changes only what its row says it adds. The test
   enumerates the catalog, so a type added later is covered without an edit; a type with tiers but no way to
   select one is a finding.
5. Determinism: the run of oracle 3 twice, archives identical.

## Commands

First build: `MECHSIM_JOBS=4 tools/locked_build.sh sync` (cold; foreground, 10 minute timeout, rerun if it times
out). Filtered: `uv run pytest tests/unit/test_slow_path.py tests/reference/test_slow_path_reference.py
tests/invariant/test_signal_tiers.py tests/unit -k "stubs or library or core_driver or run_config" -q -n 4`; if you
touch C++: `MECHSIM_JOBS=4 tools/locked_build.sh core debug -R 'binding|signals'`, then `tools/locked_build.sh
sync`. At the end: schema staleness tests if a schema changed, `uv run ruff check .`, `uv run ruff format
--check .`, `uv run mypy`, `python3 tools/check_imports.py` (the new subpackage must sit inside the import rules:
read `tools/CLAUDE.md`), `python3 tools/traceability.py`. No full suite (W-09).

## Report

The agent file's template, under 250 words, plus: what of the slow path worked before your change, the three
counterparts and where a row had to state operation order, the per-tick cost of each path, the list of tiered
types for SIG-031.
