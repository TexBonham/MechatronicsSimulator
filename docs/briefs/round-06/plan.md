# Round 6 and round 7 plan: milestone 4

Signed off by the owner 2026-12-08 ("start wave 0 and continue until the end of the milestone"), with push
permission for `round/**` and `wip/**` from the cloud session and no usage limit for now (W-04). The owner's answers
to the ten open questions are in Rulings below. Branch `round/06-milestone-4` was cut on 2026-12-08 at bea459b
(main at d619725 plus the hands-on test branch's documentation commit and the plan commit). Milestone 4 runs over
two rounds (ruling 1): round 6 carries the physics, CAD, FEA and integrity scope; round 7 carries the serial buses,
the IMU with an anti-sway policy, and emulated mode. Planned defaults apply until the owner rules on an open item;
ADRs, contracts and the gates come back to the owner. Sources: `docs/queue.md` (gate report carry list, Next items 2 and 3, rulings M4-1 to M4-9), `docs/milestones.md`,
the 30 spec rows tagged M4, round 5's measured costs in `docs/cost-log-archive.md`.

## Goal

Milestone 4 as ruled: URDF import and the FEA load handoff as the evidence for acceptance criteria 3 and 4 (M4-1, no
direct Simscape or Fusion comparison); the engine carry items (E9 proper, the static start, the second-order
integrator tier, step performance, M4-6); realistic air drag for G12 (M4-7); the milestone 4 integrity set (bearing
life, build-time rules, buckling collapse, fastener break) on sourced stand-in values (M4-5); I2C and SPI peripheral
modes with the IMU on a serial bus (M4-4); emulated mode on Renode after a read-only smoke test and the transport ADR
(M4-3); an anti-sway firmware policy on the IMU so G12's settle time can pass (ruling 4); the close-out list first
(M4-9).

Not in milestone 4 (M4-6, M4-2): full two-way coupling (rulings 69, 70), true stick (38), INT-005 plate theory,
two-axis bending with the torsion lock unless a case needs it, STEP import (a decision after spike T).

## Scope by requirement ID

| Area | IDs |
|---|---|
| CAD import | DES-021, 022 (declared values), 024, 027, 037, ACC-035; DES-017 to 020, 023 and LIB-028 wait on the STEP decision |
| FEA handoff | INT-032 to 035, DES-035 |
| Integrity | INT-013 to 018, 038 (bearing life, build-time rules); INT-029, 030 (tier 2 rest) |
| Emulated mode | CTL-008, 009, 010, 015, 016, 017, 019, 022 |
| Carried stubs | LIB-009, KER-019, SIG-030, SIG-031 (Python slow path, tier additivity); ACC-026, ACC-038 |
| Close-out | SIG-033, SCO-031, SCO-032, TST-027, PHY-011, PHY-026, ENG-052, rulings 68, 84, 97 |
| New rows (brief A1 writes them first, R-18) | air drag, static start, second-order tier, E9 at the end rate, I2C and SPI buses, serial IMU, URDF mesh references, FEA file formats |

## Briefs

Rules as round 5, with W-09 for where things run: worktrees `../MechatronicsSimulator-06-<letter>` on
`wip/06-<letter>`, each with its own build directory; C++ builds through `tools/locked_build.sh`; writers run filtered
tests only; the one full verification per landing is the GitHub workflows on the pushed head (Execution and
verification below); no attribution trailers; every brief carries derivations and physics-derived bounds. Costs are
single-run sizes from the dispatch table; the round estimate below applies round 5's follow-up rates. Briefs K1 to K4
and R1 to R3 are round 7 (worktrees and branches `07-<letter>`); every other brief is round 6.

| Brief | Agent | Owns | Spec IDs | Cap | Cost |
|---|---|---|---|---|---|
| S Renode peripheral smoke test, read-only | firmware-builder, Sonnet | nothing; report to the coordinator | CTL-009, 016, 022 (evidence only) | 60 | 120K-220K |
| T STEP dependency spike, read-only | general-purpose, Opus | nothing; report to the coordinator | DES-017 to 019 (evidence only) | 40 | 80K-130K |
| P1 engine step profile, read-only | general-purpose, Opus | nothing; report to the coordinator | none | 40 | 80K-130K |
| A1 spec rows, stubs, milestone reassignments | docs writer, Opus | `docs/spec/*.md` new rows, `tests/**/test_*_stubs.py` new stubs, `docs/milestones.md`, traceability | new rows above | 60 | 100K-140K |
| A2 ADR 0017 second-order tier, ADR 0018 serial buses | docs writer, Opus | `docs/adr/0017-*.md`, `docs/adr/0018-*.md`, ADR 0013 status, ADR README, Decisions log rows | ENG-003, new SIG rows | 50 | 100K-140K |
| A3 ADR 0019 Renode transport (after S) | docs writer, Opus | `docs/adr/0019-*.md`, ADR README, Decisions log row, `chips/README.md` | CTL-016, C6 | 40 | 100K |
| C1 close-out, Python | module-writer, Opus | `mechsim/scoring/`, `mechsim/testing/` baseline writer and run cache, two integrity docstrings, `tests/invariant/test_phy_stubs.py`, `docs/spec/sco.md`, `tst.md`, `bld.md` | SCO-031, SCO-032, TST-027, PHY-011, PHY-026, ruling 97 | 80 | 150K-250K |
| C2 close-out, signal layer and engine | module-writer, Opus | `core/signals/src/stepper.cpp`, `core/engine/` carried-load check, payload identity field in `mechsim/design/schema.py` and the native adapter | SIG-033, ENG-052 (ruling 68), ruling 84 | 120 | 230K-320K |
| U URDF import | module-writer, Opus | `mechsim/design/cad.py`, new `mechsim/design/urdf.py`, the CLI import command, fixtures | DES-021, 022, 024, 027, 037, ACC-035 | 120 | 230K-320K |
| F FEA handoff | module-writer, Opus | `mechsim/integrity/export.py`, new `mechsim/integrity/fea_import.py`, design write-back | INT-032 to 035, DES-035 | 120 | 230K-320K |
| B1 bearing life and stand-in data | module-writer, Opus | `mechsim/integrity/checks/bearing.py`, registry and configuration entries, catalog YAML | INT-013, M4-5 | 100 | 200K-280K |
| B2 build-time rules (after B1) | module-writer, Opus | new `mechsim/integrity/rules/`, the pre-run hook | INT-014, 015, 017, 018, 038 | 150 | 250K-320K |
| B3 clearance rule (after B2) | module-writer, Opus | `mechsim/integrity/rules/clearance.py`, a distance query if the bindings lack one | INT-016 | 120 | 230K-320K |
| V verification infrastructure | module-writer, Opus | `tests/conftest.py`, `tests/acceptance/conftest.py`, `.github/workflows/python.yml`, `pyproject.toml`, `uv.lock` | W-08 (d) | 100 | 200K-300K |
| W browser client test | module-writer, Opus | new `tests/acceptance/test_web_client.py`, CI job | round 4 ruling 21, VIE rows | 80 | 150K-220K |
| Y Python slow path | module-writer, Opus | `core/bindings/` slow-path party, `mechsim/library/` user type loading | LIB-009, KER-019, SIG-030, SIG-031 | 150 | 250K-320K |
| E10 E9 proper | module-writer, Opus | `core/engine/` transmission and provider | ENG-044, ENG-048, PHY-031, ruling 94 | 150 | 250K-360K |
| E11 static start (after E10) | module-writer, Opus | `core/engine/` start solve, `core/physics/native/` start | new ENG and PHY rows, ruling 87 | 150 | 250K-360K |
| E12 second-order tier (after ADR 0017, E11) | module-writer, Opus | `core/engine/` integrator, step configuration, reference tests | ENG-003, new ENG rows, ruling 21 | 150, handoff E12b | 2 x 250K-360K |
| E13 air drag (after A1) | module-writer, Opus | `core/engine/` drag element, `mechsim/builder/` drag data, environment field in `mechsim/design/schema.py` | new ENG, BLD, DES rows, M4-7 | 150 | 250K-360K |
| I6 tier 2 rest | module-writer, Opus | `core/integrity/`, `mechsim/integrity/` tier 2, adapter mid-run calls | INT-029, INT-030 | 150 | 250K-320K |
| P2 engine performance (after P1, E12) | module-writer, Opus | `core/engine/` hot paths named by P1 | none; recordings byte-identical | 150 | 250K-360K |
| K1 serial bus vocabulary | schema-author, Opus | `mechsim/design/chip.py`, pin-binding bus fields, serial sensor facets, HX711 digital output field, IMU part, `schemas/` | new DES, LIB rows | 60 | 145K-210K |
| K2 buses in the signal layer (after ADR 0018, K1) | module-writer, Opus | `core/signals/` bus models, `board_interface/` header, `core/controller/` shim plumbing | new SIG rows, CTL-009 | 150 | 250K-360K |
| K3 firmware on the buses (after K2) | firmware-builder, Sonnet | `firmware/` IMU and HX711 drivers, `designs/gantry/` bindings | FW rows, M4-4 | 100 | 120K-220K |
| K4 anti-sway policy (after K3) | firmware-builder, Opus | `firmware/app/` motion policy, `test_cases/gantry/G12.yaml`, `docs/spec/fw.md` | new FW rows, ACC-026 | 120 | 220K-300K |
| R1 chip and target build (after S, ADR 0019) | firmware-builder, Opus | `chips/<part>/`, `firmware/board/<chip>/`, the arm-none-eabi preset | FW target rows, chip smoke test | 120 | 220K-300K |
| R2 Renode runtime (after R1, K2) | module-writer, Opus | new `core/controller/renode/` | CTL-008, 009, 010, 016, 017, 019, 022 | 150, handoff R2b | 2 x 250K-360K |
| R3 emulated G1 to G4 (after R2) | module-writer, Opus | `test_cases/`, acceptance tests, CI job with Renode | CTL-015 | 150 | 300K-350K |
| X1 gantry on the milestone 4 physics | module-writer, Opus | `designs/gantry/`, `test_cases/gantry/`, one baseline regeneration | ACC-026, ACC-038, ruling 62 | 150, handoff expected | 2 x 300K-350K |
| H hands-on test fixes | sized when the findings arrive | | | | |

Close-out items placed elsewhere: the HX711 digital output field in K1 (same schema file); the builder's
`rigid_members` option kept as a build option tests use, restated in BLD-033 by C1 with no code change.

Commands (in the cloud container). Python filtered, per brief: `uv run pytest <the brief's test files> -q` (for example C1:
`uv run pytest tests/unit/test_scoring.py tests/unit/test_scoring_steppers.py tests/unit/test_runner.py tests/invariant/test_phy_stubs.py -q`).
C++ filtered: `tools/locked_build.sh core debug -R '<pattern>'` (for example C2: `-R 'stepper|carried'`), then one
`tools/locked_build.sh core debug-sanitize -LE reference -R '<pattern>'` over the tests touched, with
`MECHSIM_JOBS=4`. Before a push, the cheap checks: lint, format, types, `python3 tools/check_imports.py`,
`python3 tools/traceability.py`. Full verification, once per landing: the `cpp`, `firmware` and `python` workflows
green on the pushed integration head (they run the sanitizer builds on g++ and clang++, the reference tier, the
firmware host build, the fast and long Python tiers and all three Windows jobs).

## Execution and verification (W-09, owner 2026-12-08)

Implementation runs in cloud sessions: the owner's machine moves and its connection is not stable. Live testing (the
hands-on walkthrough and anything that needs a person or a screen) stays on the owner's machine and is ordered by the
owner. Testing runs through the GitHub workflows as far as possible, not on the cloud machine.

| Step | Where | What |
|---|---|---|
| Iterate | cloud container (4 cores, 15 GB, cold build per container) | `debug` build and the filtered tests of the files a brief touches, nothing wider |
| Verify a landing | GitHub workflows | The writer's branch merges the round head and is pushed; all three workflows green on that head, read by the coordinator through `gh api` check runs; then it merges into the round branch, whose own push run confirms |
| Gate | GitHub workflows | The round branch's head green on every job; the reference validator reads CI's reference-tier output instead of re-running it |
| Live testing | owner's machine | `docs/human-test.md`, the browser client checklist, anything interactive |

Consequences the plan carries: (a) a landing waits on CI, and round 5's last `cpp` run took 2 h 37 min (the Windows
debug test step 2 h 18 min), so brief V also gives pushes to `wip/**` a short path (Linux jobs and Windows release;
the Windows debug test step runs on `round/**`, main and pull requests) and P1 profiles that step first; (b) at 4
cores the build lock admits one C++ build at a time and every worktree compiles the extension once, so a wave runs two
or three writers at a time, not eight; (c) the Renode smoke test S runs in a workflow job if the container's network
policy does not allow the download; (d) pushes to `round/**` and `wip/**` need the owner's permission in a cloud
session, which is scoped to its own `claude/` branch by default.

## Waves

| Round | Wave | Briefs | Runs side by side |
|---|---|---|---|
| 6 | 0 | S, T, P1 (read-only); A1, A2 (docs) | all five; A3 after S |
| 6 | 1 | V first (CI short path), then C1, C2, U, F, B1, W, E10 | two or three at a time, each in its own worktree; C2 and E10 share the build lock and touch `core/engine/` in different files (C2 the carried-load check, E10 the transmission) |
| 6 | 2 | B2 (after B1), E11 (after E10), E13, I6, Y | E11 and E13 are sequenced if E13's drag element lands in the provider files E11 edits |
| 6 | 3 | E12, then P2 | |
| 6 | 4 | X1, then the round 6 gate and its PR | |
| 7 | 1 | K1, R1 | side by side |
| 7 | 2 | K2, then K3, then K4; R2 beside them | the signal line and the Renode line |
| 7 | 3 | R3, the G12 baseline entries after K4, then the milestone 4 gate and its PR | |

Reviews per stage: oracle tests, a Fable review from the spec and the diff, the invariant auditor (Sonnet) alongside.
Paired reviews: C1 with C2; U with F; B1 with B2; E10 with E11; K1 to K3 grouped; E12, E13, I6, R2 alone; the X wave
grouped. Each round ends in a gate: reference-validator, Opus invariant audit, Fable gate review; round 6's gate
carries the criteria 3 and 4 evidence table (M4-1), round 7's the emulated-mode and G12 results.

Back to the owner: ADRs 0017, 0018, 0019; the `board_interface/` header change (K2); any kernel, facade or archive
contract change; the chip part (after S); the STEP decision (after T); one sampled stage commit in five; the gate
commit.

## Cost (M4-8: no cap, estimated at round 5's measured rates)

Round 5 measured: 150 runs, 19.9M; 11 planned briefs became 55 writer briefs; about 360K per writer brief all in.
Per planned brief with its follow-ups and reviews: ADR 0.13M; a package brief 0.4M to 1.0M; an engine or adapter
follow-up-sized item 0.4M to 1.1M; a full engine or adapter brief 1.7M to 2.6M; an integration brief 1.0M to 2.5M.

| Round | Class | Briefs | Estimate |
|---|---|---|---|
| 6 | Read-only spikes and docs | S, T, P1, A1, A2, A3 | 0.6M-1.2M |
| 6 | Package briefs | C1, U, F, B1, B2, V, W, Y | 2.9M-6.0M |
| 6 | Engine and adapter items | C2, E10, E11, E13, I6, P2 | 2.4M-6.6M |
| 6 | Large brief with a planned handoff | E12 | 1.7M-2.6M |
| 6 | Integration | X1 | 1.0M-2.5M |
| 6 | Gate, coordinator, hands-on test fixes (H) | | 0.8M-1.8M |
| 6 | Total | 22 briefs plus H | 9M-21M, central about 14M |
| 7 | Package and firmware briefs | K1, K3, K4, R1 | 1.4M-3.0M |
| 7 | Signal layer | K2 | 0.4M-1.1M |
| 7 | Large brief with a planned handoff | R2 | 1.7M-2.6M |
| 7 | Integration | R3 | 1.0M-2.5M |
| 7 | Gate and coordinator | | 0.3M-0.6M |
| 7 | Total | 7 briefs | 5M-10M, central about 7M |

Cloud sessions add one cost round 5 did not have: every container starts with a cold build, and CI waits replace local
full runs. Neither is in the token figures; both are wall clock.

Usage reserve (W-04): the weekly allowance is not known to the coordinator; the owner supplies it or says pause.

## Derived expectations the briefs carry

- G12 with air drag (E13): for a pendulum of length L and mass m with quadratic drag, 1 / amplitude grows by
  (4 / 3) rho C_d A L / m per cycle. With the gantry's 4.536 kg payload on 0.37 m and a payload of the order of
  0.01 m^2 at C_d about 1, that is about 1.4e-3 per radian per cycle, so the swing from 0.045 rad into the 0.01 rad
  band takes of the order of 5e4 cycles. Air drag alone cannot meet a settle limit of seconds; ACC-026 stays a strict
  expected failure through round 6 and is converted by K4 in round 7 if the policy meets the limit (ruling 4).
- K4: the anti-sway policy reads only the IMU through the signal layer (invariant 1); its brief derives the settle
  time the policy can reach from the gyro's noise, delay and sample rate and the axis acceleration limit before the
  run, so a pass is checked against a prediction, not tuned to the 5 s placeholder. Oracles: terminal velocity sqrt(2 m g / (rho C_d A))
  and the 1 / amplitude law.
- The drag result needs E12: ruling 64 found the scheme's numerical loss (0.16 percent per period at 100
  microseconds) larger than any physical loss, and drag is smaller still.
- E10: after one step a released rotor carries the loss its efficiency states, not ruling 94's frozen-rate multiple;
  G7 and G9 held positions move and the brief predicts them from the three-mass model before the run.
- E11: at t = 0 belts, rails and ropes sit at their static loads; the residual force at the start state is inside the
  solver tolerance; the suite's evaluation start goes to the first sample and the before-span lines disappear.
- P2: recordings byte-identical before and after on G3, P1 and the reference tier (invariant 4).

## Rulings (owner, 2026-12-08)

| # | Question | Ruling |
|---|---|---|
| 1 | One round or two for milestone 4 | Two: round 6 physics, CAD, FEA, integrity; round 7 serial buses, IMU, anti-sway and emulated mode |
| 2 | The hands-on test and the round branch | The owner orders the hands-on test when the owner judges it necessary; it does not gate the round. Its findings become brief H when they arrive |
| 3 | Chip: M4-3's STM32 H7 Nucleo against the gantry team's NUCLEO-G474RE | S tests both; the owner rules on the part after S |
| 4 | G12's settle time cannot pass on air drag | Add the anti-sway firmware policy on the IMU (brief K4, round 7) |
| 5 | Default integrator once the second-order tier exists | Backward Euler stays the default; the second-order tier is selected per run and used by the rope, belt and drag cases; ADR 0017 recommends generalized-alpha, the owner reviews the ADR |
| 6 | SIG-033: when a stall is raised | Whenever the predicted lead passes the pull-out lead, stepping or not; the G10 and G16 entries that move are regenerated and listed |
| 7 | Close-out as one brief or two | Two (C1, C2); HX711 into K1; `rigid_members` kept |
| 8 | Where two-way coupling, true stick and plate theory go (M4-6) | A fidelity row after M5 in `docs/milestones.md`, written by A1 |
| 9 | Tolerances owed: ACC-038, CTL-015, INT-013 | Not ruled; planned default: each brief proposes one with its derivation, the owner confirms at the gate |
| 10 | Where the round runs | Implementation in cloud sessions; live testing on the owner's machine; testing through the GitHub workflows as far as possible (W-09) |

Given on 2026-12-08 with the go-ahead: push permission for `round/**` and `wip/**`; no usage limit for now.

Decisions waiting for the owner (the planned default applies meanwhile): the STM32 part after the smoke test
(`report-s.md`: the H7 reference platform works; the NUCLEO-G474RE has no Renode platform; planned default the H7,
with the difference from the team's part recorded); STEP import after the spike (`report-t.md`: recommended as an
optional extra `mechsim[cad]`; planned default: stays out of both rounds until ruled); ADRs 0017 and 0018
(Proposed).

## Assumptions

1. Rulings M4-1 to M4-9 stand as recorded on 2026-11-17 and are in force.
2. Where the queue's Next item 2 (two-way coupling in round 6) and M4-6 (deferred) disagree, M4-6 wins.
3. STEP import is out of both rounds until the owner decides on spike T; DES-017 to 020, 023 and LIB-028 stay stubs.
4. Criteria 3 and 4 are met by the seams and analytical checks (M4-1): URDF import, FEA load-case export and import,
   the existing MAT export (REC-017), ACC-038; no Simscape or Fusion run.
5. No Fusion or URDF model of the gantry exists (Decisions row 21), so ACC-035's import path is shown on a
   hand-written pendulum URDF whose build equals the shipped design's, not on the gantry.
6. The FEA load-case file is CSV with a YAML header (design version, case, units); the FEA result file is YAML. No
   Fusion-specific format is assumed.
7. Bearing, fastener and clearance values are sourced, datasheet-backed stand-ins flagged replaceable (M4-5), chosen
   by the coordinator and listed in `docs/gantry-team-inputs.md`.
8. Fastener break (I6) can disable an existing engine constraint; if the fastenings need ruling 23's six-row fixed
   constraint first, that becomes an engine brief and is reported before it is dispatched.
9. Two-axis bending with the torsion lock is not needed by any milestone 4 case.
10. Renode can be installed on a GitHub Linux runner (and in the cloud container if its network policy allows);
    emulated mode is Linux-only in CI unless S shows Windows works.
11. The Python slow path (LIB-009, KER-019, SIG-030, SIG-031) and the browser client test are in milestone 4 because
    the gate's carry list and round 4's ruling 21 name them.
12. Models and reviewers as round 5; docs writer Opus; gate audit Opus.
13. Windows CI stays; the Windows debug test time is addressed by P1 and P2, not by dropping tests.
14. The 46 strict stubs tagged M1 (mostly review-enforced INV and FW rows) and the roadmap stubs are out of scope.
15. Each round's branch is cut fresh from main; PRs merge with merge commits; round 7 is cut after round 6's PR
    lands.
16. Ruling 2 is read as: the hands-on test is the owner's to schedule and does not hold up dispatch or the branch
    cut. If it was meant as "wait for my order before starting the round", nothing starts until that order.
17. "Testing through workflows" is read as W-09 above: writers still build and run the filtered tests of what they
    touch in the container, because a CI round trip per edit is 20 minutes to hours; everything wider is CI's.
18. K4 belongs to round 7 because it needs the IMU on its serial bus (M4-4 removes the analog stand-in); the policy is
    gantry firmware under `firmware/`, so invariant 2 holds.
19. The repository is public, so workflow minutes are not metered; a wider CI matrix costs wall clock only.
