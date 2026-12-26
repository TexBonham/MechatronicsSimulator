# MechatronicsSimulator

General mechatronic simulator (R-01). The gantry is the first test case, never the design target.

## Read first

| What | Where |
|---|---|
| Current state and next brief | `docs/queue.md` |
| Planning rulings (R-, L-, P-, C-, D-, T-, W- IDs) | `docs/rulings/` |
| Decisions of record | `docs/adr/README.md` |

Cost log: `docs/cost-log.md`, archive `docs/cost-log-archive.md`; never in a `CLAUDE.md` (W-07).

## Invariants

| # | Invariant | Enforced by |
|---|---|---|
| 1 | Controller never sees true state; physics-controller traffic crosses the signal layer via the pin-binding table | CI invariant tier; review |
| 2 | Nothing design-specific in code; gantry only under `designs/`, `test_cases/`, `firmware/` | CI invariant tier; review |
| 3 | Data files are the source of truth; every YAML validates; SI inside, units explicit in files | Schema hook; CI invariant tier |
| 4 | Determinism: same design, test case, seed, mode give an identical recording on one platform, build and x86-64 feature level (shown with FMA and AVX2); across them within tolerance (Decisions row 55) | CI invariant tier: run-twice determinism, INV-022, INV-023, REC-029 |
| 5 | Engines and emulators stay behind `mechsim/physics/`, `core/physics/` and `core/controller/`; only the neutral model crosses | Import-boundary hook; CI invariant tier |
| 6 | Fidelity tiers are additive | Review |
| 7 | Failures are errors: drift, solver failure, emulator fault end the run with a report | CI invariant tier; review |
| 8 | Board interface is the only coupling to firmware | Firmware host build rejects other includes (C2) |
| 9 | Core is headless: no Qt/display outside viewer code; one serializable facade; CLI first client | Import-boundary hook; CI invariant tier |

## Key constants

| Constant | Value | Scope | Source |
|---|---|---|---|
| Physics step | 1 ms default, run configuration | Native adapter; own engine per ADR 0013 | P2, ENG-002 |
| Control tick | 1 kHz, equal to physics step | Gantry default, data not code; unequal rates supported | C4 |
| Design-load rule | Rated load + 15% (hoist, trolley) | Gantry example; rule is per design | Requirements, Physics |
| Rated load | 10 lb = 4.536 kg; overload limit 5.216 kg | Gantry (gantry team 2026-11-11) | `docs/gantry-team-inputs.md` |
| Position accuracy | 1 cm | Gantry (G2, G3) | Requirements |
| Deflection target | 1 cm; static, dynamic reported (planning default) | Gantry (G15) | Decisions row 17 |
| Min safety factor | 1.5, in the design | Gantry (gantry team 2026-11-11) | ADR 0009 |
| G12 limits | 0.1 rad swing, 5 s settle into 0.01 rad; placeholders | Gantry; owed by gantry team | `docs/gantry-team-inputs.md` |
| Python | 3.12 floor | All | L1 |
| C++ | C++20 | `core/` | R-04 |
| Firmware C | C11 | `firmware/` | C1 |

## Layout

```
core/            C++ core runtime, one library, own CMake tree
  engine/ kernel/ signals/ controller/ integrity/ structure/ physics/ (adapter: native/; MuJoCo retired, ADR 0004) bindings/ viewer_debug/
mechsim/         Python package, one subpackage per module
  library/ materials/ design/ builder/ physics/ testing/ record/ integrity/ scoring/ facade/ viewer/
board_interface/ C header firmware writes against
chips/           chip definitions (platform description, SVD, pin map)
schemas/         JSON Schema, generated from pydantic models
designs/         gantry/ (reference), arm/ (second), four_bar/ (closed loop), pendulum/, reference beams and ropes; designs/README.md
test_cases/      test suites; gantry/ holds G1-G16, arm/ holds A1-A9
firmware/        controller sources; vendor HAL only under board/<chip>/
web/             browser client
tests/           the simulator's own tests
docs/            adr/ spec/ rulings/ queue.md cost-log.md
```

## Where to find X

| Task | Touch, in order | Done when |
|---|---|---|
| Component type | `mechsim/library/` plugin class, schema entry, catalog YAML, reference test | Reference test within stated tolerance of analytical result or datasheet |
| Chip | `chips/<name>/` platform description, SVD, pin map | Peripheral smoke test passes emulated |
| Physics engine | `mechsim/physics/<name>/` adapter + neutral-model translation | Analytical reference suite passes with it |
| Design | `designs/<name>/`, `test_cases/<name>/`; no code; a user's own, outside the repository: `designs/GUIDE.md` | Builds, runs, scores with the shipped library and the design's own `catalog` |
| Controller mode | `core/controller/<name>/` implementing runtime interface | G1-G4 pass with same firmware |
| Integrity check | `mechsim/integrity/` plugin class, schema entry, reference test | Reference within stated tolerance |
| Spec requirement | `docs/spec/<module>.md`, then a stub | Traceability passes |
| Test stub | `tests/<tier>/` test with requirement marker, strict xfail | Reported xfail; traceability passes |
| ADR | copy `docs/adr/0000-template.md`, `docs/adr/README.md` row, Decisions log row | Owner reviewed |
| Agent | `.claude/agents/<name>.md`, Agents table below | First run logged, reference size recorded |
| Tolerance | `docs/spec/<module>.md`, then its named constant (`docs/spec/README.md`, "Changing a tolerance") | Reviewed spec edit (T4); never edit the test alone |
| Run the suite | `uv run pytest` | All tiers green, stubs xfail |
| Run the C++ build | Iterate: `cmake --preset debug`, `cmake --build --preset debug`, `ctest --preset debug`; before a landing: `debug-sanitize` with `-LE reference` (the reference label runs at the gate and in CI, W-08); shared builds through `tools/locked_build.sh` (`-L reference` = reference tier; `run` takes the lock for the extension sync only); in a cloud session build and run filtered tests only, the full verification is the three workflows green on the pushed head (W-09) | Clean, green |

## Test conventions

| Tier (T1) | Directory | Content |
|---|---|---|
| Unit | `tests/unit/` | Per-module |
| Analytical reference | `tests/reference/` | Closed-form results within spec tolerance |
| Acceptance | `tests/acceptance/` | G1-G16 plus pendulum |
| Invariant | `tests/invariant/` | Import boundaries, schema validity, run-twice determinism |

- Python: `@pytest.mark.req("ENG-001")`; C++ Catch2: tag `[ENG-001]`.
- Stubs are strict expected failures before code (T3); a stub that passes unconverted fails the run.
- ID pattern `^[A-Z]{2,5}-\d{3}$`. Prefixes: ENG engine, KER kernel, SIG signals, CTL controller, LIB library, MAT materials, DES design, BLD builder, PHY physics adapters, TST testing, REC record, INT integrity, SCO scoring, FAC facade, VIE viewer, FW firmware, INV invariants, ACC acceptance.
- Behavior changes cite requirement IDs and carry their spec edit in the same commit (R-18).

## C++ rules (`core/`)

C++20, Eigen, pybind11, CMake presets `debug` (iteration), `debug-sanitize` and `release`. ASan, UBSan, clang-tidy, warnings as errors. No raw owning pointers across any API. Curly braces on all control flow; no ternary operators; no comments unless the why is non-obvious.

## Firmware rules (`firmware/`)

C11, fixed-width types. Application code includes nothing outside `board_interface/`. Vendor HAL only under `firmware/board/<chip>/`. Native tick is polled (ADR 0011).

## Agents and dispatch

Measured on the spike and phase 1 (2026-11-03) and round 4 (2026-11-11, marked per row). Supersedes the global dispatch defaults (override rule).
Round 5 (150 runs, 19.9M; rows in `docs/cost-log-archive.md`): module-writer brief median 231K (84K-364K, 55 runs), fix round
on resume median 50K, Fable stage review median 128K (65K-183K), re-review median 50K, invariant audit median 30K; about
360K per writer brief all in.
Round 6 (159 runs, 22.7M; rows in the archive): module-writer brief median 255K (140K-448K, 39 runs), fix round on
resume median 40K, Fable stage review median 186K (134K-266K; engine reviews rebuilding oracles 200K-270K),
re-review median 44K, Sonnet invariant audit median 36K, Opus gate audit 105K (whole-round diff).
Round 7 (111 rows, 15.1M; rows in the archive): writer brief (module-writer, firmware-builder) median 317K (197K-489K,
27 runs); Fable stage review median 220K (137K-249K); a fresh narrow re-review 107K-138K, a resumed re-review of a
probe-heavy transcript 200K-237K (prefer fresh); Sonnet invariant audit median 43K; Opus gate audit 57K; Fable gate
review 140K; Haiku close sweep 143K.
Round 8 (82 rows, 8.6M; rows in the archive): writer brief (module-writer, firmware-builder, fresh) median 259K
(173K-374K, 15 runs); fix round on resume median 27K; Fable stage review median 192K (169K-226K); a fresh narrow
re-review median 135K (118K-157K), a resumed narrow re-check 14K-26K; Sonnet invariant audit median 37K; gate: Sonnet
reference 60K, Opus audit 87K, Fable gate review 145K; Haiku close sweep 180K. Writers past about 80 calls stop and
hand off; each fresh hand-off cost about 200K-260K, the round's main overrun.
Round 9 (31 rows, 3.8M; rows in the archive): writer brief median 247K (177K-307K, 5 runs, none handed off); fix round on
resume median 54K; Fable stage review median 181K (176K-192K); a resumed narrow re-check 23K-24K; Sonnet invariant audit
median 43K; gate: Sonnet reference 86K, Opus audit 199K (it found the round's one unplanned brief), Fable gate review
185K; Haiku close sweep 142K.
Round 10 (rows in the archive; a resumed run's row there is its whole transcript, not the increment): writer brief median
217K (180K-354K, 9 runs), fix round on resume about 100K (35K-163K); Fable stage review median 252K (201K-285K), a resumed
re-check 24K; Sonnet invariant audit median 96K (81K-144K, twice round 9's: landings bundled two or three briefs); gate:
Opus audit 187K, Fable gate review 193K with a hand trial; Haiku close sweep 211K. The one brief whose rule was wrong
(joint backlash, the damper's sign) cost a fix round and a second review, about 300K.
Round 11 (51 rows; the archive): writer brief median 258K (131K-367K, 8 runs); Fable stage review median 217K (124K-246K); a resumed fix round's
or re-check's row is the whole transcript (194K-493K, 236K-288K), so a narrow re-check is better fresh with the first review's text; Sonnet invariant audit
median 93K; gate: Sonnet reference 92K, Opus audit 332K (it found what fell between briefs), Fable gate review 212K; Haiku close sweep 192K.
A fix round runs the `long_run` tests of what it touches: one that did not reached the gate red.
Round 12 (rows in the archive): writer brief median 476K (320K-555K, 11 runs, 40-124 calls: twice round 11's; briefs of texts and of the engine alike); Fable
stage review median 225K (185K-311K, 10 runs), a fresh narrow re-check median 222K (171K-262K, 10 runs); Sonnet invariant audit median 86K; a reader of the guide (Opus)
median 248K; gate: Opus audit 228K, Fable gate review 235K; Haiku close sweep 122K. A machine nobody had built yet found what reviews of the diff did not: the
reader trial and the gate reviewer's own machines caught five faults older than the round.

| Agent | Model | Purpose | Reference run (tokens / calls) |
|---|---|---|---|
| module-writer | Opus | Engine or module package against spec IDs | 110K-220K / 21-50; fix round on resume ~15K-70K / 7-50; integration brief spanning packages 300K-350K / 110-166, cut at 150 calls and hand off; round 4: 100K-320K per brief / 24-150, integration briefs at the 150 cap |
| schema-author | Opus | Models, schemas, examples, tests | 123K-210K / 26-42; fix round ~3K-30K; round 4: 144K / 51 |
| invariant-auditor | Sonnet; Opus at gates | Audits invariants beside stage review | 25K-36K / 5-7; round 4: Sonnet 25K-37K, Opus gate audits 55K-62K |
| reference-validator | Sonnet | Reference tier, reports numbers | 30K / 8; round 4: 41K / 14 |
| firmware-builder | Sonnet; Opus for first shim | Firmware, native shim | 118K / 27 (Opus); fix round ~29K; round 4: 218K / 50 |
| docs-indexer | Haiku | Docs and `CLAUDE.md` upkeep | 57K / 15 |
| Fable stage review (general-purpose) | Fable | Review from spec and diff | 108K-182K / 12-24 per brief; paired briefs 160K-240K; a grouped wave 330K / 35; re-review on resume ~11K-35K; round 4: stage reviews 45K-225K / 8-23, re-reviews 11K-30K |
| docs writer (general-purpose) | Opus | ADRs, specs, scaffolding | 93K-143K / 17-29 |

Per engine package all in: ~290K small, ~430K large, one fix round each; per schema brief ~350K with review. One
blocker so far (p1, a wrong formula in the brief), no algorithm defects since. Briefs carry derivations and
physics-derived bounds; tests derived from the implementation do not catch the implementation.

Model-gated stage commits per W-02; owner reviews gates, ADRs, contracts and one stage commit in five.

## Phases and milestones

Detail: `docs/milestones.md`.

| Phase | Content |
|---|---|
| M1-M3 | Done: rounds 3 to 5 merged to main (PR #3, #6, #7); milestone 3 gate passed 2026-11-15, MuJoCo retired |
| M4 | Gate passed 2026-12-13, confirmed by the owner 2026-12-22; merged to main (PR #9): round 6 physics, CAD, FEA, integrity (merged, PR #8); round 7 (`round/07-milestone-4`) serial buses, anti-sway, emulated mode on the STM32 H7; plan `docs/briefs/round-06/plan.md` |
| M5 | Gate passed 2026-12-18, confirmed by the owner 2026-12-22; merged to main (PR #10): round 8, the two-joint arm built from the library and data (the generic `gear_pair` and `rotary_limit_switch` added, ruling 1), nine cases native, one emulated on the H7; STEP import as `mechsim[cad]` (ADR 0020); milestone 4's carry; plan `docs/briefs/round-08/plan.md` |
| M6 | Gate passed 2026-12-22, confirmed by the owner 2026-12-23; merged to main (PR #11): round 9, hardening: recordings off numpy's CPU-dependent kernels (INV-023), the H7's facts in `chip.yaml`, hulls hashed, native and emulated pins equal on G1 to G4 (CTL-015); plan `docs/briefs/round-09/plan.md` |
| M7 | Gate passed 2026-12-23, confirmed by the owner the same day (`docs/briefs/round-10/gate-decisions.md`); merged to main (PR #12): round 10, version 1 finished: closed loops (ADR 0021), joint backlash (ADR 0003 amendment), the last stubs, unit kinds and part tiers, engine speed measured; plan `docs/briefs/round-10/plan.md` |
| M8 | Gate passed 2026-12-24, confirmed by the owner the same day (`docs/briefs/round-11/gate-decisions.md`); merged to main (PR #13): round 11 (`round/11-milestone-8`), bring your own machine: `validate` names what a run refuses (DES-058, TST-030), the guide `designs/GUIDE.md`, a user's parts and firmware beside the design (DES-059, DES-060), the proof kept as ACC-055; the rope force in recorded reactions (ENG-047); plan `docs/briefs/round-11/plan.md` |
| M9 | Gate passed 2026-12-25, confirmed by the owner 2026-12-26 (`docs/briefs/round-12/gate-decisions.md`); round 12 (`round/12-milestone-9`), what is recorded is what acted (welds ENG-035, contacts ENG-020, drag ENG-053, the rope snap ENG-047), and what is said can be acted on (one set of rules for `validate` and the run, warnings DES-061, plain report lines SCO-013); four readers of the guide, the jib and the screw carriage kept as ACC-056 and ACC-057; plan `docs/briefs/round-12/plan.md` |

## Decisions

Decisions log rows in the architecture doc (1-61 at the round 12 close); ADRs in `docs/adr/`. A new decision gets both.

## Section index

| Section | File | Line |
|---|---|---|
| designs and runs | web/app.js | 61 |
| replay | web/app.js | 136 |
| probes | web/app.js | 369 |
| wiring | web/app.js | 400 |
