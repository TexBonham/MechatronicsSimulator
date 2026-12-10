# Round 6 gate inputs (coordinator, 2026-12-10, gate head b6b98c7 and later docs-only commits)

The round branch's code is ffd5514's (wip/06-x1, landing 9): the head differs from it only under `docs/`. CI on
ffd5514: all nine jobs green (`cpp` 48436457491, `python` 48436457503, `firmware` 48436457534).

## Reference tier, from CI (reference-validator, Sonnet)

No miss. C++: 732 of 732 on g++ and clang, debug-sanitize (1011 s and 624 s real) and release; the same 73
reference-labelled tests on both compilers (g++ sanitizer 1591.9 s proc, the slowest the carried-mass frequency case
141.5 s, rope in horizontal wind 62.6 s, carriage coasting 58.1 s). Python fast tier 5248 passed, 20 skipped, 79
xfailed, 168 s; long tier 40 passed, 2 xfailed, 988 s; the run-twice invariant inside the fast tier, passed. CI
prints no values (ctest without `--output-on-failure`/`-V`): printed values from a local labelled run follow below.
Validator's minors: the face-manifold closed-form test (`test_contact_manifold.cpp:106`) and
E10's efficiency-loss test carry no `reference` tag (ENG-016's and ENG-056's rows put them in the unit tier); two
carried tests named `reference:` are tagged `[ENG-052]` only (`test_reference_carried.cpp:137`, `:380`).

## Reference tier, printed values (coordinator, local `ctest -L reference -V` on the debug preset, same code)

73 of 73 reference-labelled tests passed (523.9 s real, 1306.7 s proc); Python `tests/reference` 168 passed, 3
xfailed, 92 s. The second-order tier's reference test does print (Catch2 warnings, which the validator's printf
count missed). Round 6's rows, closed form against measured:
- ENG-054 static start: spring q -0.0981 against -0.0981 m (5 solves; fastest speed over 1000 steps 0, bound 3.13e-10);
  cantilever tip -5.7643569580e-9 against the chain's -5.7643569580e-9 m (continuum -5.7756e-9; 3 solves); belt
  carriage -3.5316e-4 and shaft -7.848e-3 exact (4 solves); rope segment tensions 9.85905 to 10.15335 N and the belt
  29.8224 N to 1e-12, peak over 0.1 s 10.15335 N against the static (12 solves; unstarted 18.30 N).
- ENG-053 air drag: terminal speed 12.786711852544 m/s exact at 1 and 4 ms; drag alone speed error 1.0e-15, distance
  12.991566 against 12.993401 m; pendulum kappa 0.320129 against 0.320000 per cycle (scheme loss 8.3e-8 a cycle);
  rope in wind bottom angle exact at N = 1, 2, 4 (0.320300096, 0.174499413, 0.089999974 rad).
- ENG-052 carried loads and the couple (E16): pinned-pinned deflections equal the chain to 1e-15 and the continuum
  within -1.56 to -3.07 % at N = 8 (-0.39, -0.52 and +0.91 % at 16), shears exact; couple convergence at s = L/3 second order
  (error N^2 -2.17e-5, -1.82e-5, -1.99e-5, -1.91e-5 at N = 8 to 64, each within its stated value plus remainder bound);
  G15's configuration at N = 8 5.1488167e-5 against the continuum's mid-span 5.2286539e-5 m (-1.527 %, the stated
  error to 8e-11 m); continuity across a hinge or station 5.2e-10 m (bound 7.4e-10).
- ENG-055 second-order tier: the oscillator's amplitude and frequency per period equal the amplification matrix's at
  x = 0.01 to 1.3; spectral radius 0.501683 and 0.500078 at x = 1e4 and 1e6 (rho_inf 0.5); rigid and distance-row
  pendulum periods within 1.24e-6 of target over 20 periods (ADR 1.23e-6, 1.24e-6), energy rise 0; Free body position
  error ratios 3.999 per halving (second order); double pendulum rise 2.0e-7 and 2.8e-6 of the swing energy (bound
  3.3e-5); cost 1.69 and 1.71 times the default tier's per step.
- ENG-016 contacts: the manifold depths 0.1 and 0.05 m exact, normals within 4.1e-16 rad; sphere drop 9.81e-5 m exact;
  incline at mu 0.1 0.735134 against 0.737392 m/s^2; rolling sphere 2.395320 against 2.396584 m/s^2.
- Round 5's values unchanged: BLD-015 9.960937e-5 against 1e-4 m; BLD-017 142.828 against 143.810 rad/s; BLD-019
  clamped-free 46.0761 against 46.1087, pinned-roller 128.714 against 129.429 rad/s; ENG-047 rope pendulum 2.006116
  against 2.006077 s; ENG-042 buckling 1623.903 N lumped (Euler 1644.934 N).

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
for every shipped design) are still strict expected failures, and nothing runs twice on the pendulum, rope or beam
designs (ACC-045 runs G1 twice on the static start: the audit's "nothing with `static_start`" is stale, gate review); the static start header promises agreement across platforms within tolerance, not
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
