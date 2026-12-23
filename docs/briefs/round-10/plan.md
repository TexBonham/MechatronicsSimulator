# Round 10 plan: milestone 7 (draft for the owner's sign-off, 2026-12-23)

Status: draft. The owner asked for the next gate on 2026-12-23. Only V1 is ruled (Decisions row 55, option B); the rest
waits for the sign-off.

## Goal

Finish version 1. At the milestone 6 close 45 requirements of milestone 1 or phase 1 still have only a strict-xfail stub.
Most are believed to hold and lack a test under their ID; a few are not built: a design file cannot describe a closed
loop (BLD-004; the engine can, ENG-012), and a joint with backlash is refused by the build (ENG-015, LIB-023). The gate:
no version 1 requirement without a real test, a ruling, or a named debtor (the gantry team, a board).

## Briefs

Estimates at round 9's measured rates: writer median 247K, stage review 181K, fix round 54K, re-check 24K, Sonnet audit
43K.

| Brief | Agent, model | Owns | IDs | Cap | Filtered command while iterating | Full suite, once at the end | Estimate all in |
|---|---|---|---|---|---|---|---|
| V1 CPU level (ruled) | coordinator, inline | `mechsim/record/archive.py`, `mechsim/testing/core_driver.py`, `tests/invariant/test_default_tier_digest.py`, `docs/spec/rec.md`, `inv.md` | a new REC row, INV-022 | | `uv run --no-sync pytest tests/unit -k "archive or runner" -n 2`, `tests/invariant/test_default_tier_digest.py` | CI | 0.15M to 0.25M |
| V2 invariants | module-writer, Opus | `tests/invariant/test_inv_stubs.py` and new files beside it, `docs/spec/inv.md` | INV-001 to 004, 006 to 008, 010 to 019 | 100 | `uv run --no-sync pytest tests/invariant -n 2` | the fast tier | 0.3M |
| V3 firmware and kernel | firmware-builder, Opus | `tests/` stub files of FW and KER, `docs/spec/fw.md`, `ker.md` | FW-001, 002, 005 to 008, 012; KER-014, 016, 020, 023, 026 | 100 | `uv run --no-sync pytest tests -k "fw or ker" -n 2`; `ctest --preset debug -R kernel` | the fast tier | 0.35M |
| V4 library and data | module-writer, Opus | `tests/` stub files of LIB, DES, REC, SIG, TST, `docs/spec/lib.md`, `sig.md`, `tst.md` | LIB-006 to 008, 018, 021, 029; DES-025, 026; REC-001; SIG-035; TST-029 | 100 | `uv run --no-sync pytest tests -k "lib or des or rec or sig or tst" -n 2` | the fast tier | 0.35M |
| L1 closed loops | module-writer, Opus | `mechsim/design/schema.py`, `schemas/design.json`, `mechsim/builder/physics.py`, `mechsim/physics/neutral.py`, `mechsim/physics/native/translate.py`, `designs/four_bar/`, `test_cases/four_bar/`, `docs/spec/des.md`, `bld.md` | BLD-004, DES-002, a new DES row; DES-020's 32-hull limit rechecked at build | 120 | `uv run --no-sync pytest tests/unit/test_builder.py tests/unit/test_design_schema.py -n 2` and the four-bar cases | `debug-sanitize -LE reference`, then the fast tier | 0.7M to 1.0M |
| B1 joint backlash | module-writer, Opus | `core/engine/`, then L1's builder and neutral files, `docs/spec/eng.md` | ENG-015, LIB-023 | 120 | `ctest --preset debug -R backlash`; `uv run --no-sync pytest tests/unit/test_builder.py -n 2` | `debug-sanitize -LE reference`, then the fast tier | 0.7M to 1.0M |
| P1 speed and pull-out | module-writer, Opus | `tests/unit/test_eng_stubs.py`, `tests/reference/test_lib_stubs.py`, a benchmark under `tools/`, `docs/spec/eng.md` (after B1), `lib.md` (after V4) | ENG-029, LIB-022 | 60 | the two tests | the fast tier | 0.3M |
| S1 small carry | module-writer, Opus | `mechsim/testing/core_wiring.py`, the suite command's error path, `docs/spec/tst.md` (after V4) | TST-052 (a brake's inertia after a payload's mass change), `--write-baseline` on an invalid suite | 60 | `uv run --no-sync pytest tests/unit/test_runner.py tests/unit/test_fixed_payload_change.py -n 2` | the fast tier | 0.3M |
| Gate | reference-validator Sonnet, invariant-auditor Opus, Fable gate review, Haiku close sweep | gate briefs | all | 20, 25, 45, 40 | from CI logs | CI on the gate head | 0.7M |

## Waves

Each writer in its own worktree (`git worktree add ../MechatronicsSimulator-10-<letter> -b wip/10-<letter>`) with its own
build directory, `MECHSIM_JOBS=2`, `-n 2`. Landings as round 9: `wip/10-land<n>`, the four workflows green, a merge
commit into `round/10-milestone-7`, which is cut from round 9's head.

| Wave | Briefs | Concurrency |
|---|---|---|
| 1 | V1, V2, V3, L1 | V2 and V3 write tests only; L1 owns the design and builder files |
| 2 | B1 (after L1: the same builder files), V4 | One C++ builder at a time |
| 3 | P1 (after B1 and V4), S1 (after V4) | Disjoint files |
| Gate | reference tier, audit, gate review, close | Read-only |

## Review steps per stage

Oracle tests in each brief. V1: a run under glibc's non-FMA variants records its level and warns, and its digest is not
compared. V2 to V4: each converted test must fail when the thing it guards is broken (one deliberate break per row). L1: a
four-bar's coupler and rocker angles against the closed form over a full crank turn, and its energy. B1: a joint
crossing its gap in the free-flight time, and a loaded joint resting on one side. P1: measured times stated with the
machine. Then a Fable review from the spec and the diff, one review for V2 to V4 together, the invariant auditor beside it
(Sonnet; Opus at the gate), then the commit candidate. Back to the owner: the gate and close commits, the design
schema's loop element (a contract, and an ADR), the joint backlash model (an ADR 0002 or 0003 amendment), one stage
commit in five.

## Cost

Central about 4.2M (low 3.2M, high 6M). Rounds 8 and 9 ran 1.5 and 1.1 times their central. Usage reserve (W-04): the
owner reported no usage limit on 2026-12-12; the 90 percent stop applies if a limit returns.

## Decisions for the owner (planned defaults apply once the plan is signed off)

1. Theme: (A) finish version 1, the scope above (default); (B) fidelity: a carried load coupled both ways, true stick
   friction, two-axis bending, plate theory, about 1M to 1.5M each; (C) a roadmap item: runs over part tolerances (Monte
   Carlo), a second chip, motor heating.
2. Closed loops: (A) built, with a four-bar linkage as a small example design (default); (B) withdrawn from version 1,
   which saves about 0.85M.
3. Joint backlash: (A) built in the engine (default); (B) withdrawn, since belts, screws and gears already have
   backlash and no shipped design asks for it on a joint, which saves about 0.85M.
4. ENG-029, faster than real time: measured first, then a floor of 1 on the CI machine if it is met; if not, back to the
   owner with the numbers (default).
5. LIB-022, the stepper's pull-out torque against its published curve: 10 % at each speed point, as proposed (default).
6. Ten tolerance cells still marked "proposed", missed in the milestone 6 list: INT-006, ENG-020, ACC-037, ACC-039 to
   ACC-043, PHY-021, PHY-024. Default: accepted as written, changeable as the others.

## Assumptions

1. "Start on the next gate" asks for the plan and for V1, which is ruled; no agent is dispatched before the sign-off.
2. The 45 stubs were counted from the test files; that most already hold is a belief until V2 to V4 test them. One that
   does not hold is reported and becomes its own fix, not hidden in the brief.
3. Four more stubs are roadmap items (CTL-023, VIE-013, VIE-018, VIE-019) and stay.
4. ENG-012's loop constraint needs no engine change for L1; if it does, L1 stops and reports.
5. The four-bar has no motor or firmware beyond what an existing part gives; it is an example, not a third product.
6. No new chip, and the gantry team's placeholders stay theirs (G12's limits, ACC-026, ACC-038 and the others).
7. FW-035 and FW-070 in real time wait for a board.
8. Existing recordings do not move: V1 adds a stored field (archive digests move with every commit already), L1 and B1
   leave designs without loops or joint backlash bit-identical (invariant 6).
9. Round 9 reaches main through PR #11 on the owner's go; round 10 does not wait for it.
