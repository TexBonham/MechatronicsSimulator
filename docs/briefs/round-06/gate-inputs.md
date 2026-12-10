# Round 6 gate inputs (coordinator, 2026-12-10, gate head b6b98c7 and later docs-only commits)

The round branch's code is ffd5514's (wip/06-x1, landing 9): the head differs from it only under `docs/`. CI on
ffd5514: all nine jobs green (`cpp` 48436457491, `python` 48436457503, `firmware` 48436457534).

## Reference tier, from CI (reference-validator, Sonnet)

No miss. C++: 732 of 732 on g++ and clang, debug-sanitize (1011 s and 624 s real) and release; the same 73
reference-labelled tests on both compilers (g++ sanitizer 1591.9 s proc, the slowest the carried-mass frequency case
141.5 s, rope in horizontal wind 62.6 s, carriage coasting 58.1 s). Python fast tier 5248 passed, 20 skipped, 79
xfailed, 168 s; long tier 40 passed, 2 xfailed, 988 s; the run-twice invariant inside the fast tier, passed. CI
prints no values (ctest without `--output-on-failure`/`-V`): printed values from a local labelled run follow below.
Validator's minors: the second-order tier's reference test (`test_reference_second_order.cpp`) asserts without
printing its target and measured values; the face-manifold closed-form test (`test_contact_manifold.cpp:106`) and
E10's efficiency-loss test carry no `reference` tag (ENG-016's and ENG-056's rows put them in the unit tier); two
carried tests named `reference:` are tagged `[ENG-052]` only (`test_reference_carried.cpp:137`, `:380`).

## Reference tier, printed values (coordinator, local `ctest -L reference -V` on the debug preset, same code)

PENDING

## Invariant audit of the round (invariant-auditor, Opus; `git diff bea459b b6b98c7`, 373 files)

No blocker; every invariant holds on what was checked (8 not applicable: no firmware in the diff). Invariant tier
216 passed, 27 xfailed; `check_imports` clean. Evidence of note: the static start's tick-0 drives arrive through the
physics party inputs (invariant 1); no gantry term in `core/` or `mechsim/` (2); no unordered containers, clocks or
threads in the engine, adapter, integrity or bindings, factorisations reused only on a bitwise-equal matrix (4);
URDF and FEA imports use no engine (5); the default scheme stays backward Euler and the default tier's arithmetic is
unchanged with an empty transport, ruling 33 the stated exception (6); the static start's non-convergence, malformed
FEA files, drag without data and an unstable carried-load search all end as errors (7). Minors: `tests/conftest.py:163`
groups tests by the fixture name `native_gantry` (test plumbing; an `xdist_group` mark would be cleaner); the
staleness checks of `schemas/fea_result.json` and `schemas/integrity.json` and the validation of
`designs/*/integrity.yaml` live in the unit tier, not the invariant tier. Open items: INV-004 and INV-014 (run-twice
for every shipped design) are still strict expected failures, and nothing runs twice with `static_start` on or on the
pendulum, rope or beam designs; the static start header promises agreement across platforms within tolerance, not
bit identity (is invariant 4 per platform?); the second-order tier cannot be selected per run yet (E12c parked), so
its additivity is not checkable on the branch; `mechsim/builder/drag.py:41` raises `TypeError` for an open value
the pending scan should have caught.

## Landing verification (coordinator)

Landings 1 to 9 each verified locally (full debug build, `ctest -LE 'reference|long'`, Python fast tiers, lint,
format, types, imports, traceability) and green on every CI job of the time before merging (landing 2 after two
CI fix cycles, landings 4 and 6 after stale expectations fixed on the integration head): L1 5a7b665, L2 39cd9c2, L3
d56b65e, L4 5f3f5e6, L5 f8756df, L6 589f5cd, L7 b5eb62a, L8 f2f9ecd, L9 bc1ab0f. Landing 9 last: ctest 639 of 639
(landing 8's code), Python unit and invariant 5044 passed (after three stale unit expectations were fixed,
ffd5514), acceptance and reference 224 passed, 11 xfailed.

## Usage

Round 6 rows of `docs/cost-log.md` (2026-12-08 onward, 153 rows at the gate's start): about 22.1M against the plan's
9M to 21M (central 14M). Largest single runs: X1a 448K, E16 413K, E11f 413K, E16b 403K, E12b 399K.
