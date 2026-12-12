# M4-P1: engine step profile, report (2026-12-08)

Read-only profile (brief `m4-p1.md`) at 6f0c6d3 on the 4-core cloud container (release extension, cold build
77 s); the writer's report as returned, filed by the coordinator. Raw output stayed in the session's scratch
folder. Gains below are estimates, not measured.

## Summary

G3 takes 51.0 s on this container. The largest costs:

1. Hashing the coupling payloads in Python, `payload_digest` (`mechsim/testing/core_driver.py:163`): 31.1 s, 63
   percent. It runs 200,000 times (8 couplings x 25,000 ticks), each call walking the payload recursively with
   `dir()` and `getattr` on every pybind object (29.1M `_canonical` calls, 2.28M `dir()` calls, 67M `startswith`
   calls, 15.6M `getattr` calls). Four of the eight digests are the same on every tick (`external_inputs`,
   `operator_commands`, `operator_status`, `rails`).
2. The C++ tick loop: 7.1 s, 14.5 percent, 93 percent of it `MultibodyProvider::step`.
3. Python row conversion and recording: 6.4 s, 13 percent.

The Windows debug test step took 2 h 18 min on both 3e1cd90 and d619725 (8,284 s of ctest at `-j 2`); 95 percent of
the summed test time is `mechsim_engine_tests`, and four carried-validity tests are 55 percent of it. MSVC `/Od`
runs these tests 10 to 20 times slower than Linux under ASan.

Proposed target for brief P2: G3 at 15 s or less on this container with archives byte-identical to today's;
the Windows debug test step at 30 min or less.

## 1. G3 end to end (49.1 s under the timers)

| Part | Time (s) | Share |
|---|---:|---:|
| `payload_digest` | 31.09 | 63.3 % |
| `kernel.run`, the C++ tick loop | 7.12 | 14.5 % |
| `tick_record` less the digest (`to_dict` to frozen records) | 3.85 | 7.8 % |
| `Recorder.write_row` | 2.54 | 5.2 % |
| Rest of `CoreDriver.run` | about 1.2 | 2.4 % |
| Integrity evaluation and other post-run work | about 1.5 | 3 % |
| Imports | 0.86 | 1.8 % |
| `prepare` (YAML load and validation) | 0.68 | 1.4 % |
| Model build | about 0.3 | 0.6 % |
| Archive write | 0.10 | 0.2 % |
| Firmware host build, cache warm | 0.07 | 0.1 % |
| Scoring | 0.06 | 0.1 % |

Not measured: the digest's split across the eight couplings; the cause of the 80 to 110 s seen on the owner's
machine.

## 2. Inside the tick loop (callgrind, release, G3 shortened to 2,000 steps)

`MultibodyProvider::step` is 2.94 M instructions per step. Inclusive shares of it (rows overlap):

| Function | Share |
|---|---:|
| `SemiImplicitEuler::step` | 57.1 % |
| `evaluate` | 19.6 % |
| `project_positions` | 18.3 % |
| `solve_constraints` | 11.6 % |
| `record_members_and_ropes` | 25.2 % |
| `record_scheme_decay` (an LLT every step, `multibody_provider.cpp:2212`) | 15.7 % |
| `record_outputs` (recomputes `kinematics` and `all_rows`) | 14.9 % |
| `kinematics`, all callers | 24.5 % |
| `mass_matrix`, all callers | 21.2 % |

Per step: the rope taut-set loop takes one pass; the same system matrix is factorised twice with PartialPivLU
(in the integrator and again at `multibody_provider.cpp:976`); an LLT of the mass matrix is built only as a
positive-definiteness check (`semi_implicit_euler.cpp:71`); `solve_constraints` makes one LU solve per constraint
block and per scalar row and one `CompleteOrthogonalDecomposition` per block; nothing is reused when the matrix
is unchanged. Not measured: the velocity size, the constraint block count, iterations per step.

## 3. Pendulum P1 (4.29 s for 24,400 steps)

`kernel.run` 0.078 s (1.9 percent); `tick_record` 1.87 s (digest 1.40 of it); `write_row` 0.56 s; imports 0.91 s;
`prepare` 0.47 s. Fixed cost about 1.8 s per run; per-tick Python cost about 77 microseconds on P1 against 1.5 ms
on G3; per-tick engine cost about 3 microseconds against 0.28 ms.

## 4. CI (cpp runs on 3e1cd90 and d619725, ctest at `-j 2`)

| Job | ctest real | Summed test time | Share by binary |
|---|---:|---:|---|
| Windows debug, 3e1cd90 (525 tests) | 8,284 s | 16,557 s | engine_tests 95.2 %, physics_native 3.3 %, integrity 1.5 % |
| Windows debug, d619725 | 8,303 s | 16,602 s | same |
| g++ ASan, 3e1cd90 (574 tests, reference included) | 1,591 s | 2,841 s | engine_tests 59.7 %, engine_reference 36.4 % |
| clang ASan, 3e1cd90 | 727 s | 1,295 s | about the same split |
| g++ ASan, d619725 | 1,218 s | 2,162 s | same |
| clang ASan, d619725 | 1,057 s | 1,890 s | same |

Slowest Windows debug tests on 3e1cd90 (seconds, share of the summed time), all in `mechsim_engine_tests` unless
named: carried_validity gate, settled loaded member 2,870 (17.3 %); force resonance flagged 2,173 (13.1 %); ring
at mid-span not flagged 2,147 (13.0 %); evaluation start rounded up 2,003 (12.1 %); energy, carried joints add no
energy 1,285 (7.8 %); carried_stability lag below one half 885 (5.3 %); free parent near the boundary 822 (5.0 %);
carried_validity member driven through another carried member 714 (4.3 %); impulse-like load forgotten 377;
frequency drops when loaded 301; `physics_native_tests` drive vanishing at ten substeps 284; carried_validity
first-frequency force flagged 249; rope snap evaluation start 249; carried_validity deterministic 236;
carried_loads reaction is the sum of the weights 189; carried_mass standing carriage bit-identical 187; rope_taut
lifted load reloads 176; carried_validity half-frequency force not flagged 159; two `integrity_tests` native runs
98 and 97. The top test alone (2,870 s; 300 s under g++ ASan, 140 s under clang ASan) is a floor on the step at
`-j 2`. On Linux the same tests lead, plus the rope pendulum with rope mass reference (about 19.5 percent, 555 s
under g++) and the carried-mass first-frequency reference (about 6 percent). Windows release runs all 574 tests
in 95 s.

## 5. The five largest costs, with changes

| # | Cost | Change | Estimated gain | Risk to determinism |
|---|---|---|---|---|
| 1 | Payload digest (63 % of G3, 33 % of P1) | (a) cache the public field names per type; (b) build the canonical text in C++ with the same field order and Python `repr` float formatting and hash it there, reusing the digest of an unchanged payload | (a) 10 to 15 s; (b) about 28 s | none if the canonical text stays byte-identical: prove with an old-against-new digest test on G3 and P1 |
| 2 | Engine step (14.5 % of G3, most of the long C++ tests) | pass the integrator's LU into `solve_constraints`; cache `record_scheme_decay`'s LLT until the model changes; reuse the start-state kinematics in `record_outputs` | 25 to 35 % of the step, 2 to 2.5 s on G3, a similar cut to CI | none for reuse; a different factorisation type would change bits |
| 3 | Windows debug step (95 % engine tests) | raise ctest to `-j 4` and either build the engine targets in `windows-debug` with `/O2 /Ob2` or give the long-horizon tests a `long` label excluded there (`-LE "reference|long"`) | 2 h 18 min to under 30 min | none for recordings |
| 4 | Row conversion and recording (13 % of G3, 58 % of P1) | a columnar numpy drain from the C++ sink, the recorder taking columns in bulk | 4 to 5 s on G3 | low; compare archives byte for byte |
| 5 | Fixed cost, about 3.5 s per run | vectorise the integrity reads over numpy columns; lazy imports in the CLI | about 1.5 s per run | keep the summation order |
