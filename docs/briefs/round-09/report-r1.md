# M6-R1 report: g++ and clang reference prints compared; m_eff closed forms printed by name

## Runs compared

Cpp workflow run 50291813143 (round 8 gate head, code of 6869547), artifacts not expired: `ctest-logs-gcc` (17228742162) and
`ctest-logs-clang` (17226614010), each holding `debug-sanitize/` and `release/` `Testing/Temporary/LastTest.log`. Unpacked
into `/home/user/scratch-09-r1/dl/{gcc,clang}/` (own empty directories). Script: `/home/user/scratch-09-r1/script/cmp.py`
(`python3 -I script/cmp.py dl`); it matches tests by ctest name, drops the seed, timing and `====` lines, and diffs the
Output block line by line, printing each differing number with its relative difference. Raw output
`/home/user/scratch-09-r1/out.txt`; with file:line normalised, `/home/user/scratch-09-r1/diff-after-line-normalising.txt`.

All 870 tests match by name in every preset, each with 4074 output lines, and the line counts per test agree. Every test's
pass/fail status and every iteration count, event tick and `passes` print are identical. Only values the tests print can be
compared: most print 3 to 15 significant digits, so a difference below the printed precision is invisible here.

## Counts per class

| Preset | Differing lines | (a) round-off | (b) not a physical value | (c) |
|---|---|---|---|---|
| debug-sanitize | 112 | 0 | 112 (102 source line numbers, 10 wall-clock timings) | 0 |
| release | 113 | 1 | 112 (102 source line numbers, 10 wall-clock timings) | 0 |

## (b) detail

- Source line numbers (102 lines in 35 tests per preset, identical in both): Catch2 `WARN`/`INFO`/`CAPTURE` and
  `FAILED`-context lines print `file.cpp:LINE`. For a macro call spanning several lines, g++ reports the first line and
  clang a later one (clang higher in every pair, by 1 to 6 lines). Compiler `__LINE__` behaviour, not a value.
- Timings: `unilateral: cost per step with one, four and sixteen resting contact points`
  (`core/engine/tests/test_generalized_alpha_unilateral.cpp:1552`, 6 lines per preset) and `second_order: cost per step of
  the tier against the default tier` (`core/engine/tests/test_reference_second_order.cpp:688`, 4 wrapped lines per preset):
  wall-clock seconds per step and their ratio (differences 4 % to 64 %, machine load and the compiler's code). Not
  asserted; the only assertion in the first, `passes == 1`, prints the same count (`most coupled passes`) on both.

## (a) detail

- release, `static_start: a closed four-bar with a crank spring settles on its constraint manifold`
  (`core/engine/tests/test_static_start.cpp:502`): fastest speed 9.9e-13 rad/s (g++) against 9.86e-13 (clang), asserted
  `< 1e-9` (line 503). Difference 4.0e-15 (the true difference is within the printed 3 digits' resolution, so at most about
  5e-15); ratio difference / bound = 4.0e-6. Both values are about 1e-3 of the bound; the pass margin is untouched. The
  debug-sanitize pair prints the same text. Round-off of a settling residue; I did not trace it to a single contraction, and
  it needs no explanation as (a).

## (c)

None. No value used more than 1 % of its bound, no pass margin changed visibly, no iteration count or event tick differed, and
no unexplained difference exists, so there is no finding.

## m_eff by name

`core/engine/tests/test_reference_contact.cpp`, cases "effective mass: closed forms ..." (`[PHY-039][reference]`) and
"... a held point's round-off reads infinite" (`[PHY-039][reference]`). Before, the lines carried no ID and no bound and
the carriage-with-no-transmission closed form printed nothing. Print lines only: the printf formats changed, one printf
added, no `CHECK`, tolerance or engine code touched. Debug build, both cases pass; values (kg):

| Closed form | Measured | Closed form value | Bound |
|---|---|---|---|
| free body at its com, m | 2.5 | 2.5 | 2.500e-12 |
| free body 0.1 m off the com, 1 / (1 / m + r^2 / I_c) | 0.714285714285714 | 0.714285714285714 | 7.143e-13 |
| pendulum bob, I_pivot / L^2 | 1.515625 | 1.515625 | 1.516e-12 |
| belt-driven carriage, m + J / r^2 | 1.38600037200074 | 1.38600037200074 | 1.386e-12 |
| point on the shaft's axis | inf | infinite | exact |
| carriage, transmission removed (added line), m | 1.2 | 1.2 | 1.200e-12 |
| carriage held by two belts, 16 ratio, inertia and mass sets | inf, all 16 | infinite | exact |

Each line starts `PHY-039 m_eff ...: measured ..., closed form ..., bound ...`. Not printed because the test does not
check it: the pendulum rod's direction being infinite (spec's "the rod's direction infinite"), and the NaN-coordinate
`InvalidModelError` (a throw, no value). `docs/spec/traceability.md` regenerated with `--write` (one line moved).

## Run

`MECHSIM_JOBS=2`; `cmake --preset debug`, `cmake --build --preset debug --target mechsim_engine_reference` (the tests live
in that target, not `mechsim_engine_tests`), `ctest --preset debug -R "effective mass"`: 2 of 2 passed.
