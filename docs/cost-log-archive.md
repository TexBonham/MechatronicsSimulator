# Session Cost Log archive

Rounds closed, rows moved here at round close. Format as `docs/cost-log.md`.

## Round 1: phases 0a, 0c, 0b and the calibration spike (2026-11-02 to 2026-11-03)

Totals: phase 0a ~220K; phase 0c ~700K; phase 0b round 1 ~855K; spike ~1.16M (p1 ~290K, p2a ~450K, p2b ~420K).

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-11-02 | Planning session: workflow, architecture rulings, `docs/rulings/2026-11-02-planning-rulings.md` | inline | ~120K | Coordinator session; two doc reads, 14 web lookups |
| 2026-11-02 | ADR set 0001-0012 + arch doc edits, `docs/adr/` | general-purpose (opus) | 102K | 17 calls, 4.5 min; first reference size for a docs-writer run |
| 2026-11-02 | 0c brief A: scaffolding, pyproject, CMake presets, checker, CI | general-purpose (opus), worktree | 106K | 27 calls, 7.5 min; builds included |
| 2026-11-02 | 0c brief B: six agents, hooks, five commands, `.claude/` | general-purpose (opus), worktree | 93K | 18 calls, 4 min |
| 2026-11-02 | 0c brief C: root and per-dir `CLAUDE.md`, `docs/milestones.md` | general-purpose (opus), worktree | 107K | 20 calls, 3 min |
| 2026-11-02 | 0c merge-back, verification, ruff fix | inline | ~15K | cherry-pick x3, full suite, C++ debug preset |
| 2026-11-02 | 0c stage review from plan and diff | general-purpose (fable) | 136K | 19 calls, 5.5 min; 0 blockers, 5 should-fix, 8 nits |
| 2026-11-02 | 0c invariant-auditor smoke run and definition feedback | general-purpose (sonnet) | 69K | 6 calls, 0.5 min |
| 2026-11-03 | 0b S0: traceability tool, spec template, stub conventions | module-writer (opus), worktree | 107K | 14 calls, 5 min; first module-writer reference size |
| 2026-11-03 | 0b S1: ENG KER SIG CTL FW specs, 152 stubs, ADR 0013 draft | general-purpose (opus), worktree | 143K | 29 calls, 7 min |
| 2026-11-03 | 0b S2: LIB MAT DES BLD PHY specs, 158 stubs | general-purpose (opus), worktree | 120K | 24 calls, 6 min |
| 2026-11-03 | 0b S3: TST REC INT SCO FAC VIE INV ACC specs, 224 stubs | general-purpose (opus), worktree | 141K | 29 calls, 8 min |
| 2026-11-03 | 0b merge-back, matrix regeneration, ENG-011 fix, verification | inline | ~12K | cherry-pick x4, full suite |
| 2026-11-03 | 0b cross-spec stage review | general-purpose (fable) | 182K | 22 calls, 6.5 min; 0 blockers, 12 should-fix |
| 2026-11-03 | 0b invariant audit | invariant-auditor (sonnet) | 25K | 5 calls, 0.4 min; caught stale matrix |
| 2026-11-03 | 0b fix pass: 15 review items, 12 new IDs | general-purpose (opus) | 137K | 27 calls, 5 min |
| 2026-11-03 | Spike p1: math core and integrator, 7 ENG IDs, 17 Catch2 tests | module-writer (opus), worktree | 110K | 21 calls, 11 min; first measured engine package |
| 2026-11-03 | Spike p1 stage review | general-purpose (fable) | 108K | 12 calls, 5 min; 1 blocker (RHS term missing, brief's formula), 2 should-fix, 3 nits |
| 2026-11-03 | Spike p1 invariant audit | invariant-auditor (sonnet) | 36K | 7 calls, 0.6 min; 4 minor |
| 2026-11-03 | Spike p1 fix round: RHS term, physics-derived tests, ENG-049/050, auditor items | module-writer (opus), resumed | ~15K | 7 calls, 2.5 min; delta of the cumulative 124K reported on resume |
| 2026-11-03 | Spike p1 re-review (ENG-003 focus) | general-purpose (fable), resumed | ~11K | 5 calls, 1.3 min; ready, 1 item to 2a |
| 2026-11-03 | Spike p2a: rigid multibody, 6 joints, loop constraints, 11 ENG IDs, 44 tests total | module-writer (opus), worktree | 220K | 50 calls, 40 min; largest engine package |
| 2026-11-03 | Spike p2a stage review | general-purpose (fable) | 165K | 24 calls, 10.5 min; 0 algorithm defects, 3 should-fix (spec rows, tags, CI time), 2 nits |
| 2026-11-03 | Spike p2a invariant audit | invariant-auditor (sonnet) | 35K | 7 calls, 0.5 min; 1 major spec gap, 3 minor |
| 2026-11-03 | Spike p2a fix round: spec rows, ENG-050 widened, tags, 2 000-step four-bar, -O1 sanitize preset | module-writer (opus), resumed | ~15K | 14 calls, 25 min; delta of cumulative 235K |
| 2026-11-03 | Spike p2b: joint springs, lumped beam, six analytical references, 7 ENG IDs, 61 tests total | module-writer (opus), worktree | 188K | 45 calls, 26 min |
| 2026-11-03 | Spike p2b invariant audit | invariant-auditor (sonnet) | 35K | 7 calls, 0.4 min; 1 major spec row, 1 minor |
| 2026-11-03 | Spike p2b reference-validator first run | reference-validator (sonnet) | 30K | 8 calls, 1.8 min; 6/6 pass, ENG-040 N=4 caveat, 5 definition items |
| 2026-11-03 | Spike p2b stage review | general-purpose (fable) | 140K | 19 calls, 7.4 min; 0 algorithm defects, 2 medium (raw assertion, spec row), 3 low, style |
| 2026-11-03 | Spike p2b fix round: raw assertions, spec rows, roller field, style | module-writer (opus), resumed | ~15K | 7 calls, 5 min; delta of cumulative 203K |
| 2026-11-03 | Spike merge-backs, verification x3, cost model in root CLAUDE.md | inline | ~40K | three cherry-pick merges, full builds |

## Round 2: phase 1, contracts and schemas (2026-11-03 to 2026-11-04)

Totals: phase 1 ~2.6M (seven briefs 118K-210K each with one fix round each, five Fable reviews 130K-184K, four audits, inline ~90K) against a 1.4M estimate; overrun from one review per batch instead of three in total, fix rounds, and schema briefs at 170K-210K.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-11-03 | Round close: markers and indexes for two long tooling files, tools/ and tests/ CLAUDE.md | docs-indexer (haiku) | 57K | 15 calls, 1.7 min; first docs-indexer reference size |
| 2026-11-03 | Round close inline: cost-log archive, root CLAUDE.md trim, two agent definitions | inline | ~10K | |
| 2026-11-03 | Phase 1 C7: ADR 0015 facade protocol, message models, conformance stubs | schema-author (opus), worktree | 123K | 26 calls, 6 min; first schema-author reference size |
| 2026-11-03 | Phase 1 C6: board interface header, firmware presets, include check, reference stub, 26 host tests | firmware-builder (opus), worktree | 118K | 27 calls, 8 min; first firmware-builder reference size |
| 2026-11-03 | Phase 1 inline: units module, ADR 0014, traceability firmware scan | inline | ~25K | |
| 2026-11-03 | Phase 1 C1: neutral physics model, schema, pendulum example, 8 BLD stubs converted | schema-author (opus), worktree | 169K | 39 calls, 13 min |
| 2026-11-03 | Phase 1 C2: component types, 8 catalog parts, 6 materials, two schemas, 28 stubs converted | schema-author (opus), worktree | 175K | 35 calls, 14 min |
| 2026-11-03 | Phase 1 batch A stage review (C1, C2, C7) | general-purpose (fable) | 184K | 37 calls, 7 min; 0 blockers beyond matrix regen, 9 should-fix, nits |
| 2026-11-03 | Phase 1 C2 fix round: CatalogPart.resolve contract, single dimension error, $id | schema-author (opus), resumed | ~17K | 9 calls, 2.3 min |
| 2026-11-03 | Phase 1 C7 fix round: ADR open items, NonEmptyText | schema-author (opus), resumed | ~3K | 3 calls, 0.5 min |
| 2026-11-03 | Phase 1 C1 fix round: joint tiers, unit tolerances, node damping, ContactModel, names | schema-author (opus), resumed | ~29K | 18 calls, 4 min |
| 2026-11-03 | Phase 1 C5: core runtime interfaces, null implementations, 101 tests, three contract files | module-writer (opus), worktree | 178K | 51 calls, 27 min |
| 2026-11-03 | Phase 1 batch A invariant audit (landed commits) | invariant-auditor (sonnet) | 30K | 9 calls, 0.7 min; clean, 2 minor notes |
| 2026-11-03 | Phase 1 batch B stage review (C5, C6) | general-purpose (fable) | 167K | 22 calls, 5.3 min; 0 blockers, 7 should-fix, 2 design recommendations |
| 2026-11-03 | Phase 1 C6 fix round: header v2 layout, event log, include check hardening, spec rows | firmware-builder (opus), resumed | ~29K | 13 calls, 5 min |
| 2026-11-03 | Phase 1 C3: design file contract, CAD import interface, catalog registry, gantry and pendulum designs, 27 DES stubs converted | schema-author (opus), worktree | 205K | 37 calls, 16 min |
| 2026-11-03 | Phase 1 C5 fix round: rational tick time base, PreparedModel load, adapter surface, pin contract, 109 tests | module-writer (opus), resumed | ~47K | 24 calls, 19 min |
| 2026-11-03 | Phase 1 inline: batch merges, FW stub removal, verification | inline | ~20K | |
| 2026-11-03 | Phase 1 C3 stage review | general-purpose (fable) | 151K | 32 calls, 6 min; 1 mechanical blocker (matrix), 2 medium, 5 low, 4 owner items |
| 2026-11-03 | Phase 1 batch B invariant audit (landed commit) | invariant-auditor (sonnet) | 51K | 10 calls, 0.8 min; clean, 2 minor |
| 2026-11-03 | Phase 1 C3 fix round: heartbeat routing, DES-041, supports, style | schema-author (opus), resumed | ~30K | ~14 calls |
| 2026-11-03 | Phase 1 C4: test case and baseline file kinds, G3, P1, baseline example, 13 stubs converted | schema-author (opus), worktree | 210K | 42 calls, 16 min |
| 2026-11-03 | Phase 1 C4 stage review | general-purpose (fable) | 130K | 30 calls, 5.6 min; 1 mechanical blocker (matrix), 1 high (hook), 3 medium, owner items |
| 2026-11-03 | Phase 1 C4 fix round: inclusive criteria, P1 damped period, SCO-020, spec rows | schema-author (opus), resumed | ~25K | ~12 calls |
| 2026-11-03 | Phase 1 waves 2 and 3 invariant audit | invariant-auditor (sonnet) | 42K | 9 calls, 0.7 min; clean |

## Round 3: milestone 1 (2026-11-04 to 2026-11-05)

Wave 0 (contracts), wave 1 (ten briefs in worktrees), wave 2 (integration X1 to X7); gate passed 2026-11-05.
Runs far above their peers: integration writers M1-X1 (312K + 32K fix, 166 calls), M1-X3 (345K, 150), M1-X5 (321K, 126)
against the module-writer reference 110K-220K; cause: each integration brief spans five packages and discovered
a design defect (sensor placement, stepper hold, explicit-spring stability) mid-run. Reviews of grouped briefs ran
240K-327K against the 108K-182K reference, in proportion to diff size. Recorded in the root dispatch table.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-11-04 | Round 2 close: public schema_base module, six imports, 11 tests | module-writer (opus), worktree | 85K | 16 calls, 3.4 min |
| 2026-11-04 | Round 2 close docs pass: indexes corrected, library index added, mechsim contract table | docs-indexer (haiku) | 71K | 23 calls, 1.5 min |
| 2026-11-04 | M1-S: wiring, contact environment, watchdog type, chip definitions, DES-029/041/042 | schema-author (opus), worktree | 170K | 48 calls, 10 min |
| 2026-11-04 | M1-S stage review | general-purpose (fable) | 117K | 19 calls, 3.5 min; pass, 2 medium carried to wave 1, vocabulary ruling |
| 2026-11-04 | M1-S invariant audit | invariant-auditor (sonnet) | 29K | 6 calls, 0.5 min; clean |
| 2026-11-04 | M1-V: peripheral-mode vocabulary unified, gantry pin table, rail-consumer rule | schema-author (opus), resumed | ~14K | 9 calls, 3 min |
| 2026-11-04 | Inline: heartbeat field removal across header, runtime, reference firmware; wave 1 worktrees | inline | ~25K | |
| 2026-11-04 | M1-F: recorder archives, exports, run-twice compare, 24 REC rows | module-writer (opus), worktree | 156K | 29 calls, 15 min |
| 2026-11-04 | Lost wave 1 first dispatch (container restart, ten writers in their first minutes) | module-writer x10 | ~150K est. | no output survived |
| 2026-11-04 | M1-H: gantry firmware G1 to G4, channel map, 62 host tests | firmware-builder (opus), worktree | 175K | 48 calls, 19 min |
| 2026-11-04 | M1-A: builder, neutral model, wiring table, channels header, 93 tests | module-writer (opus), worktree | 240K | 54 calls, 19 min |
| 2026-11-04 | M1-I: runner, driver protocol, scoring statistics, CLI, 23 TST and 18 SCO rows | module-writer (opus), worktree | 243K | 52 calls, 19 min |
| 2026-11-04 | M1 review: builder and runner (A, I) | general-purpose (fable) | 208K | 47 calls, 8 min; 0 algorithm defects, 1 cross-brief medium, 3 low |
| 2026-11-04 | M1 review: recorder and firmware (F, H) | general-purpose (fable) | 177K | 27 calls, 10 min; accept both; dir/enable source ruling |
| 2026-11-04 | M1-I fix round: baseline round trip, CLI kinds, tst rows | module-writer (opus), resumed | ~20K | ~10 calls |
| 2026-11-04 | M1-H fix round: single dir/enable source, fw rows, markers | firmware-builder (opus), resumed | ~10K | 9 calls, 5 min |
| 2026-11-04 | M1-A fix round: run step decoupled, module order, rigid_members (BLD-033), gantry placeholder geometry | module-writer (opus), resumed | ~36K | 24 calls, 13 min |
| 2026-11-04 | M1-B: kernel implementation, coupling table, in-memory sink, 58 cases | module-writer (opus), worktree | 194K | 56 calls, 58 min; builds contended with concurrent worktrees |
| 2026-11-04 | M1-E: native controller runtime, host build, shim, channel map, 30 tests | module-writer (opus), worktree | 170K | 49 calls, 62 min; builds contended |
| 2026-11-04 | M1-D: signal built-ins, SignalLayer party, ASCII operator link, 26 SIG rows, 141 core tests | module-writer (opus), worktree | 269K | 87 calls, 62 min; over the 150 cap region, builds contended |
| 2026-11-04 | M1-C: MuJoCo bridge, MJCF translation and C++ stepping adapter, 3.9.0 pinned, 123 core tests | module-writer (opus), worktree | 279K | 78 calls, 64 min; builds contended |
| 2026-11-04 | M1-J: engine package 7 transmissions, 14 cases, derived bounds | module-writer (opus), worktree | 183K | 41 calls, 66 min; builds contended |
| 2026-11-04 | M1 review: kernel and native runtime (B, E) | general-purpose (fable) | 159K | 21 calls, 5 min; 2 high (E), 2 medium each, 4 rulings |
| 2026-11-04 | M1-G: pybind11 bindings, scikit-build wiring, `mechsim/_core.py`, 26 binding tests | module-writer (opus), worktree | 208K | 60 calls, 72 min; uv sync 4m24s cold, 51s warm |
| 2026-11-04 | M1-B fix round: role-defaulted rates, physics-boundary end checks, sink_errors, line index | module-writer (opus), resumed | ~19K | 14 calls, 6 min |
| 2026-11-04 | M1 review: MuJoCo bridge and signals (C, D) | general-purpose (fable) | 240K | 36 calls, 11 min; C blocked on transmission mapping, D accepted with 3 items to integration |
| 2026-11-04 | M1-E fix round: six rulings, header 2.2, dir/enable from digital_out, held levels, reload on reset | module-writer (opus), resumed | ~39K | 24 calls, 9 min |
| 2026-11-04 | Lost to container restart: G/J review and C fix round, both just dispatched | general-purpose (fable), module-writer | ~5K | re-dispatched with the same briefs |
| 2026-11-04 | M1 review: bindings and transmissions (G, J) | general-purpose (fable) | 198K | 21 calls, 7 min; both accept with fixes, 1 high (G engine names flat in `_core`) |
| 2026-11-04 | M1-C fix round: reflection mapping, efficiency by power direction, load torque (PHY-033), pair filter, kWorldBody | module-writer (opus), resumed | ~58K | 21 calls, 7 min |
| 2026-11-04 | M1-E re-review after fix round | general-purpose (fable), resumed | ~32K | 8 calls, 2 min; accept |
| 2026-11-04 | M1-C re-review after fix round | general-purpose (fable), resumed | ~35K | 8 calls, 2 min; accept, 2 medium to integration and gate |
| 2026-11-04 | M1-J fix round: transmission documentation items | module-writer (opus), resumed | ~10K | 9 calls, 6 min |
| 2026-11-04 | M1-G fix round: engine submodule and boundary rule, lumped beam bound, 11 edge cases, cache-keys | module-writer (opus), resumed | ~24K | 12 calls, 7 min |
| 2026-11-04 | Invariant audit: wave 1 stage commits (9fc0980..d4c7459) | invariant-auditor (sonnet) | 30K | 10 calls, 1 min; all nine pass, 2 low notes to integration |
| 2026-11-04 | M1-X1: core wiring, coupling crossings, pins target, load-torque convention, catalog alignment, kernel and signal bindings, KER-023 | module-writer (opus), worktree | 312K | 135 calls, 45 min; MuJoCo adapter binding left open, fix round sent |
| 2026-11-04 | M1-X1 fix round: MuJoCo adapter bound with libmujoco in the wheel, inverse heartbeat test, negative-ratio cases, ker.md rows | module-writer (opus), resumed | ~32K | 31 calls, 14 min |
| 2026-11-04 | M1 review: core wiring (X1) | general-purpose (fable) | 198K | 22 calls, 5 min; accept with 5 minor fixes, applied inline by the coordinator |
| 2026-11-04 | M1-X2: CoreDriver, PreparedModel assembly, rotor inertia (BLD-034), coupling mirror (REC-028), CLI entry, P1 green and run-twice identical | module-writer (opus), worktree | 286K | 109 calls, 28 min; gantry blocked on sensor placement in the design schema |
| 2026-11-04 | M1-X3: sensor placement (DES-043), open-parameter defaults (DES-044), gantry cases G1, G2, G4, generated channel header, gantry end to end; G2 and G3 green | module-writer (opus), worktree | 345K | 150 calls, 35 min; G1 and G4 blocked on the stepper hold model |
| 2026-11-04 | M1-X4: stepper hold law, state-code names (DES-045), status message fields, G1 to G4 re-run | module-writer (opus), resumed | ~70K | 50 calls, 23 min; explicit hold spring unstable at 1 ms on the lift (omega dt 2.3) |
| 2026-11-04 | M1-X5: joint drives in PhysicsInputs (KER-027, PHY-034), implicit hold in the MuJoCo adapter, stepper publishes its drive; G2, G3 green, G1, G4 on ringing | module-writer (opus), worktree | 321K | 126 calls, 52 min; UART loss root cause found |
| 2026-11-04 | M1-X6: no-motion criterion (SCO-026), UART and counter accumulation at unequal rates (SIG-038), baselines; G1 to G4 and P1 green, run twice identical | module-writer (opus), resumed | ~45K | ~40 calls, 20 min |
| 2026-11-04 | Invariant audit: wave 2 (ae4f7c7..1826496) | invariant-auditor (sonnet) | 26K | 8 calls, 2 min; all pass, stale matrix only |
| 2026-11-04 | Reference validation: milestone 1 (C++ 8, Python 9, MuJoCo 26, P1) | reference-validator (sonnet) | 42K | 12 calls, 3 min; 0 failed; two T4 rows to set (BLD-010, SIG-011) |
| 2026-11-04 | M1 review: wave 2 (X2 to X6) | general-purpose (fable) | 327K | 35 calls, 12 min; accept with fixes: 3 major (matrix, typed errors, approximation lines), 4 minor, 4 owner questions |
| 2026-11-04 | M1-X7: review fixes (typed driver errors, approximation lines in scores, stepper loss of synchronism, SIG-037 wiring) | module-writer (opus), worktree | 173K | 75 calls, 23 min |
| 2026-11-04 | Wave 2 merge-back: one stage commit (4afdf8f) after a three-stage attempt failed on a never-green intermediate state; host build dir keyed by firmware tree (inline fix) | inline | ~40K | coordinator |
| 2026-11-05 | Round 3 close docs pass: 16 contract files swept, 59 index lines corrected, two HISTORY.md files | docs-indexer (haiku) | 97K | 11 calls, 3 min |
| 2026-11-05 | Round 3 close: rulings applied to spec rows, cost-log archive, queue, root dispatch table, PR | inline | ~30K | coordinator |

## Round 4 (milestone 2), 2026-11-10 to 2026-11-11: 60 rows, about 6.33M tokens

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-11-10 | Resume: README python3-dev row, round/04-milestone-2 cut, milestone 2 plan assembled for sign-off | inline | ~90K | coordinator; 8 calls, spec and stub inventory by grep |
| 2026-11-10 | M2-W: Windows CI, presets, MuJoCo zip pin, MSVC warnings; firmware green, cpp and python blocked on the POSIX-only native runtime | general-purpose (opus) | 117K | 52 calls, 23 min; continued as M2-W2 |
| 2026-11-10 | M2-E: gantry firmware G5 to G14, lift axis, 56 host tests, 9 FW stubs converted (wip/04-e 5bf3179) | firmware-builder (opus), worktree | 218K | 50 calls, 28 min; builds queued on the lock |
| 2026-11-10 | M2-C: bridge slip, payload attach and release, backlash; PHY-006 converted (wip/04-c f29a552) | module-writer (opus), worktree | 216K | 71 calls, 30 min; 2 foreign fixtures expect refused backlash, fixed at merge-back |
| 2026-11-10 | M2-G: chip fields, four catalog types, front_end category, schemas regenerated (wip/04-g ab1f65e) | schema-author (opus), worktree | 144K | 51 calls, 37 min; one foreign chip fixture to fix at merge-back |
| 2026-11-10 | M2-A1: sensor fidelity, fault modes, debounce, tangent detent, 57 signal cases (wip/04-a1 86eecaf) | module-writer (opus), worktree | 213K | 69 calls, 32 min; one foreign controller test, binding gap for fidelity |
| 2026-11-10 | Invariant audit: wave 1a (G, C, A1) | invariant-auditor (sonnet) | 37K | 6 calls, 0.5 min; clean, one accepted minor |
| 2026-11-10 | M2-D: suite file, regression diff and report, interval and no_overlap criteria, overrides and part substitution (wip/04-d 525fff3) | module-writer (opus), worktree | 232K | 81 calls, 31 min; 3 foreign invariant-test failures on suite.yaml, fixed at merge-back |
| 2026-11-10 | Invariant audit: wave 1b (D, E) | invariant-auditor (sonnet) | ~35K | clean, one accepted minor |
| 2026-11-10 | M2 review: G and C | general-purpose (fable) | ~120K | 16 calls; G accept, C accept with fixes (1 medium, 5 low, 2 rulings) |
| 2026-11-10 | M2 review: A1 | general-purpose (fable) | 127K | 16 calls; accept with fixes (1 high: predicted-lead detent, 1 medium, 3 low) |
| 2026-11-10 | M2 review: D and E | general-purpose (fable) | 201K | 28 calls; both accept, 2 owner rulings, event recording owed to X1 |
| 2026-11-10 | M2-G stage landed: merge wip/04-g, chip fixture fix, matrix regenerated, full suite 3330 passed | inline | ~15K | coordinator |
| 2026-11-10 | M2-C fix round: six review items, rulings 9 and 10 (wip/04-c e2ead4a) | module-writer (opus), resumed | ~15K | 11 calls |
| 2026-11-10 | M2-A1 fix round: predicted-lead detent, closed-form lag, rulings 11 to 13 (wip/04-a1 5b166b9) | module-writer (opus), resumed | ~16K | 14 calls |
| 2026-11-10 | M2-C re-review | general-purpose (fable), resumed | ~11K | 1 call; accept |
| 2026-11-10 | M2-A1 re-review | general-purpose (fable), resumed | ~14K | 3 calls; accept |
| 2026-11-10 | M2-D stage landed: merge wip/04-d, suite file in the invariant tier and YAML hook, full suite 3391 passed; E backed out to land with X1 (unbound E-stop status channel faults the firmware) | inline | ~25K | coordinator |
| 2026-11-10 | M2-W2: native runtime on Windows (CreateProcess, LoadLibrary), INV-020, cpp and python green on windows-2022 twice (wip/04-w 12a171c) | general-purpose (opus), resumed | ~53K | 37 calls total for W and W2, 58 min |
| 2026-11-10 | Invariant audit: W and W2 | invariant-auditor (sonnet) | 31K | 4 calls; clean, two style minors |
| 2026-11-10 | M2 review: W and W2 | general-purpose (fable) | ~45K | 9 calls; accept with minor fixes (x64 guard inline, helper dedup to B) |
| 2026-11-10 | M2-C and M2-A1 stage landed: merges, driver fixtures to self-locking, 6 clang-tidy fixes in tests, debug-sanitize 278 passed, full suite 3406 passed | inline | ~40K | coordinator |
| 2026-11-10 | M2-W stage landed: merge wip/04-w, x64 guard on the MSVC intrinsic, debug-sanitize 278 passed, invariant tier 159 passed; Windows CI green on the wip branch twice | inline | ~15K | coordinator |
| 2026-11-10 | M2-F1: facade service, WebSocket server, viewer module, conformance suite, CLI through the facade (wip/04-f1 112de83) | module-writer (opus), worktree | 258K | 81 calls, 35 min; 7 import-rule test failures, ruling 15 |
| 2026-11-10 | M2 review: F1 | general-purpose (fable) | ~110K | 19 calls; accept after one fix round (1 major: reader seam, 8 minor) |
| 2026-11-10 | M2-A2: load cell, amplifier, IMU, brake, power-loss fault, fidelity binding, front_end stage; 308 ctest, full suite green (wip/04-a2 1e03870) | module-writer (opus), worktree | ~250K | 100 calls, 65 min; corrected the brief reference arithmetic (635 counts, not 318) |
| 2026-11-10 | M2-B: freeze and slow-down scheduling, latency, brownout from chip data, physics fault scheduling, joint and payload series, Windows helper dedup; 294 ctest, full suite green (wip/04-b 37ba56f) | module-writer (opus), worktree | ~235K | 91 calls, 70 min; found the ctest-argument quoting bug in locked_build.sh (fixed inline) |
| 2026-11-10 | M2-F1 fix round: reader under mechsim/record, one answer per request, strict version, end reasons, conformance cases (wip/04-f1 8e960e3) | module-writer (opus), resumed | ~35K | 26 calls |
| 2026-11-10 | M2-F1 re-review | general-purpose (fable), resumed | ~30K | 8 calls; accept; ADR 0015 events row to align at merge-back |
| 2026-11-10 | Invariant audit: wave 2 (A2, B, F1) | invariant-auditor (sonnet) | ~35K | clean, three minors (tier default, archive format version, swallowed parse error) |
| 2026-11-10 | M2 review: A2 and B | general-purpose (fable) | 138K | 18 calls; A2 accept, B accept with rulings 18 to 20 |
| 2026-11-10 | M2-F1 stage landed: merge wip/04-f1, ruling 15 in the import test and tool contract, TST-034 stub dropped, ADR 0015 events row aligned; full suite 3463 passed | inline | ~20K | coordinator |
| 2026-11-10 | M2-B fix round: column names and units attrs, archive format 2, window checks at start (wip/04-b e499c86) | module-writer (opus), resumed | ~34K | 21 calls |
| 2026-11-10 | M2-B re-review | general-purpose (fable), resumed | ~20K | 3 calls; accept |
| 2026-11-10 | M2-F2: browser client, serve command with static route, vendored three.js r170, browser-free checks; VIE-001, 012 converted (wip/04-f2 bb25d8f) | module-writer (opus), worktree | ~140K | 52 calls, 30 min; one foreign import-set test to fix at merge-back; no list_runs request yet |
| 2026-11-10 | Invariant audit: F2 | invariant-auditor (sonnet) | ~25K | clean |
| 2026-11-10 | M2 review: F2 | general-purpose (fable) | ~65K | 14 calls; accept, 2 medium to X2 (advance kind, cursor sample), coordinator import-set fix |
| 2026-11-10 | M2-A2 and M2-B stage landed: merges, bindings contract merged, 8 clang-tidy fixes, optional guard in the load cell, debug-sanitize 327 passed, full suite 3511 passed | inline | ~45K | coordinator |
| 2026-11-10 | M2-F2 stage landed: merge wip/04-f2, CLI import set includes the server module; full suite 3551 passed | inline | ~10K | coordinator |
| 2026-11-10 | M2-X1: design, schema, builder payload, wiring, channel header, G5 to G8 case files; G2 to G4 pass, G1 and G5 to G8 blocked (brake drive refused, welded payload unstable) (wip/04-x1 d774e4f) | module-writer (opus), worktree | 317K | 142 calls, 33 min; cap reached, handed off to X2 |
| 2026-11-11 | M2-X2: drive combination (ruling 23), per-axis step scale, estop auto-close, G8 case; G1 to G4 and G8 pass, G5 to G7 diverge (wip/04-x1 9030952) | module-writer (opus), fresh in the X1 worktree | ~255K | 123 calls, 46 min; cap reached, stepper runaway and payload build left |
| 2026-11-11 | M2-A3: stepper loss-of-synchronism rule (SIG-039), drive torque apportioning, load cell joint_reaction; G7 no longer diverges (wip/04-a3 fa102dc) | module-writer (opus), worktree from X2 WIP | ~198K | 70 calls, 20 min |
| 2026-11-11 | M2-X3: payload as fixed child, joint_reaction senses, rail ref, G5 to G11 cases, suite and baseline to G11, 20 ACC/FW/TST stubs converted; G1 to G9 and G11 pass, G10 one criterion (wip/04-x1 db7e1de) | module-writer (opus), fresh in the X1 worktree | ~293K | 145 calls, 43 min; cap reached |
| 2026-11-11 | Gate audit: integration wave (X1, X2, A3, X3) | invariant-auditor (opus) | ~60K | 2 major (stand-in payload body, event argument kinds), 2 minor; to X4 |
| 2026-11-11 | M2 review: integration wave (X1, X2, A3, X3) | general-purpose (fable) | ~120K | 18 calls; accept with fixes (1 high: hold criteria by construction; 5 medium; rulings 28 to 31) |
| 2026-11-11 | M2-C2: bridge drive mapping exact backward Euler (runaway fixed), brake soft slip drive; G3 and G7 pass, G10 needs frame-side encoders (wip/04-c2 6032236) | module-writer (opus), worktree from X3 WIP | ~200K | est.; report pending usage |
| 2026-11-11 | M2 review: C2 (physics derivation of the drive mapping) | general-purpose (fable) | 116K | 11 calls; accept with one medium (envelope throw at Z > 400), 4 low |
| 2026-11-11 | M2-C2 fix round: envelope throw at Z > 400, spec rows, derivation (wip/04-c2 0814bb6) | module-writer (opus), resumed | ~14K | 7 calls |
| 2026-11-11 | M2-C2 re-review | general-purpose (fable), resumed | ~25K | 4 calls; accept, low finding withdrawn |
| 2026-11-11 | M2-X4: event argument kinds, brake error, fault ref, export labels, G13 and G14, review fixes; G11, G13, G14 pass, G7 and G9 wait on C2 (wip/04-x1 317e419) | module-writer (opus), fresh in the X1 worktree | ~248K | 147 calls, 39 min |
| 2026-11-11 | M2-A4: linear encoder, load cell without target; 347 ctest (wip/04-a4 597e038) | module-writer (opus), worktree | ~100K | 24 calls, 6 min |
| 2026-11-11 | M2-X5: frame-side linear encoders, stand-in payload removed, G7, G9, G10 green, suite 13 of 13, LIB-031 types, list_runs and advance (wip/04-x1 88aa526) | module-writer (opus), fresh in the X1 worktree | ~200K | 96+ calls; report pending usage |
| 2026-11-11 | Gate audit: integration wave part 2 (X4, A4, X5) | invariant-auditor (opus) | ~55K | first-part majors closed; 1 R-18 blocker (BLD-035 text), 2 minor; to the X5 fix round |
| 2026-11-11 | M2 review: integration wave part 2 (X4, A4, X5) | general-purpose (fable) | 142K | 19 calls; accept, 3 low; first-part high closed |
| 2026-11-11 | M2-X5 fix round: BLD-035 row, catalog-driven core type, linear_encoder comment, load-cell target errors, tidy, ruff, mypy (wip/04-x1 a0e2fd3) | module-writer (opus), resumed | ~45K | est. |
| 2026-11-11 | Integration-wave stage landed: wip/04-x1 merged twice (E, X1 to X5, A3, A4, C2), debug-sanitize 347 passed, firmware 92, full suite 3707 passed with G1 to G11, G13, G14 in the acceptance tier | inline | ~60K | coordinator |
| 2026-11-11 | Reference validation: milestone 2 gate (C++ 15 + 12 MuJoCo, Python 9; baselines) | reference-validator (sonnet) | 41K | 14 calls, 9 min; 0 misses; MuJoCo reference cases now labelled for ctest (inline) |
| 2026-11-11 | Fable gate review: milestone 2 | general-purpose (fable) | ~110K | 13 calls; pass with owner confirmations; CI on the merged branch blocking until the owner pushes |
| 2026-11-11 | M2-F3: client on list_runs and advance, cursor-sample narrowing (wip/04-f3 dd53bd5); review accept with one client fix, applied inline (span local to the request) | module-writer (opus) + general-purpose (fable) | ~90K + ~64K | 23 + 6 calls |
| 2026-11-11 | Docs close pass: markers in 13 files, 15 index tables, 3 HISTORY.md files, root dispatch table (wip/04-docs 4e0fc9c) | docs-indexer (haiku) | 163K | 24 calls, 5 min; contract files grew with index tables, accepted (queue item 3) |

## Round 5 (milestone 3), 2026-11-11 to 2026-11-16: 150 rows, about 19.90M tokens

Runs far above their peers (dispatch table in the root `CLAUDE.md`): X2 at 245K/195 calls and X2b at 248K/160 over the 150 cap; I5b 333K/137; I4 324K/145; GV 226K/98 plus GV2 130K/96 on resume; RM 265K/131; X2d 222K/121; X2e 211K/106; E7d 298K/116; I5 305K/118; X1d 280K/158. The integration briefs sat at or over the 150-call cap as in round 4; the data brief GV ran as an integration brief because every slot touched the baseline.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-11-11 | Round 4 close: cost rows archived (60 rows, ~6.33M), queue and plan status, worktrees removed; gate commit candidate prepared for the owner | inline | ~20K | coordinator |
| 2026-11-11 | M2-X6: gantry team answers applied (workspace, rated load, PETG, belts, speeds, homing travel, NUCLEO part); 11 of 13 cases pass, G5 and G6 blocked by the placeholder motor (wip/04-x6 3b5e913) | module-writer (opus), worktree | ~217K | 87 calls, 41 min |
| 2026-11-11 | M2-X7: NEMA 23-class placeholder motor, coupled tests to the new gantry values, G10 timing derived; 12 of 13 pass, G6 on load-cell overshoot (wip/04-x6 1af4dcc) | module-writer (opus), fresh in the X6 worktree | ~238K | 121 calls, 50 min |
| 2026-11-11 | M2-X8: G6 with the 2 Hz amplifier and the derived 21.1 cm bound; suite 13 of 13 (wip/04-x6 cc2aae5) | module-writer (opus), resumed | ~18K | 16 calls |
| 2026-11-11 | M2 review: gantry answers (X6 to X8) | general-purpose (fable) | ~75K | 9 calls; pass, 3 medium (header timing wording, inputs row), 6 low |
| 2026-11-11 | Invariant audit: gantry answers | invariant-auditor (sonnet) | 39K | 5 calls; clean, 2 minor (generic part carried a gantry value; derivation in a part note) |
| 2026-11-11 | Round 5 plan: milestone 3 scope from 93 M3 rows and the carry list, briefs, waves, assumptions; branch cut from main | inline | ~60K | coordinator; 6 calls of spec and contract reads |
| 2026-11-11 | M3-A: ADR 0016 rope model, ADR 0010 open items closed, Decisions log rows 48 to 50 (wip/05-a 81194c9) | general-purpose (opus) | 99K | 21 calls, 6 min |
| 2026-11-11 | M3-M: material lookups, process-aware strengths, S-N, overrides file, integrity view; 11 MAT stubs converted (wip/05-m) | module-writer (opus), worktree | ~148K | 43 calls, 19 min |
| 2026-11-11 | M3-E1: engine collision (GJK and EPA, primitives, hulls) and implicit soft contact with friction, payload attach and release; 383 ctest (wip/05-e1 2e92c0d) | module-writer (opus), worktree | est. 280K | pending usage |
| 2026-11-11 | M3-D: structural design rows, flexible beam, hook and rope types, member list, lumped beams with calibration, fasteners, rope element (wip/05-d d3f520e) | module-writer (opus), worktree | ~251K | 104 calls, 30 min |
| 2026-11-11 | Invariant audit: M and D | invariant-auditor (sonnet) | ~35K | clean |
| 2026-11-11 | M3 review: M and D | general-purpose (fable) | ~95K | 20 calls; M accept, D accept with fixes (2 medium: segment defaults; 5 low; rulings 19, 20) |
| 2026-11-11 | M3-E2: member end-loads, mid-run changes, Euler buckling, rope chain on translation joints, belt compliance; 389 ctest (wip/05-e2 a3638a4) | module-writer (opus), worktree | est. 300K | pending usage; backward-Euler swing damping finding (ruling 21) |
| 2026-11-11 | Invariant audit: E1 and E2 | invariant-auditor (sonnet) | ~40K | clean; minors: GJK/EPA cap path, ENG-019 wording, Attachment name clash at merge |
| 2026-11-11 | M3 review: E1 and E2 (physics; integrator derivation) | general-purpose (fable) | ~95K | 17 calls; both accept with follow-ups, ruling 21 settled against the midpoint proposal |
| 2026-11-11 | M3-D fix round: segment defaults 8, optional breaking tension, calibration bounds and notes, materials wiring, overrides file kind, DES-046; M merged in (wip/05-d fbcd19a) | module-writer (opus), resumed | ~75K | 59 calls |
| 2026-11-11 | M3-E2 fix round: friction floor, snatch wording, T4 rows, scheme_decay outputs, one release_load path (wip/05-e2 ca0cd72) | module-writer (opus), resumed | ~45K | est. |
| 2026-11-11 | M3-E1 fix round: GJK and EPA cap errors with CollisionLimits, ENG-019 oracle wording, witness-point note, weld note, WeldAttachment and model-change events (wip/05-e1 5f8878d) | module-writer (opus), resumed | ~30K | est. |
| 2026-11-11 | M3-R: structural series, integrity result and event shapes, structural criteria, settle time, sweeps and variations, overlays, cursor fraction (wip/05-r f6a7926) | module-writer (opus), worktree | ~283K | 119 calls |
| 2026-11-11 | Invariant audit: R | invariant-auditor (sonnet) | ~30K | clean |
| 2026-11-11 | M3 review: R | general-purpose (fable) | ~65K | 18 calls; accept with 1 major (end-load frame, two-axis sections), 5 minor; rulings 24 to 26 |
| 2026-11-11 | M3-R fix round: member frame, two-axis sections, tier filter, rope names, rope integrity table; round branch merged in (wip/05-r 6c8001b) | module-writer (opus), resumed | ~45K | 28 calls |
| 2026-11-11 | M3-R re-review after the fix round: accept, two carry notes (N brief, queue) | Fable review (general-purpose), resumed | 151K | 6 calls |
| 2026-11-11 | M3-I1 integrity plugins and checks, FAC-013 (wip/05-i1 2b4957a) | module-writer (opus) | 260K | 95 calls; fix round follows (merge R, rope table, wiring) |
| 2026-11-11 | M3-I1 fix round: merge R, two-axis stress, rope table, core_services wiring, integrity file kind (wip/05-i1 d26c5f8) | module-writer (opus), resumed | ~39K | 31 calls; full suite 4234 passed, 144 xfail |
| 2026-11-11 | M3-I1 invariant audit (wip/05-i1 d26c5f8): clean, two minors | invariant-auditor (sonnet) | ~25K | 4 calls |
| 2026-11-11 | M3 review: I1 (wip/05-i1 d26c5f8): accept with fixes, 2 medium, 5 low; rulings 28 to 30 | Fable review (general-purpose) | ~110K | 28 calls |
| 2026-11-11 | M3-I1 fix round 2: deflection row, protocol None, impact flag, member axis (wip/05-i1 e59b5f2); FAC-013 conformance stub stays (flexible bridge member diverges) | module-writer (opus), resumed | ~18K | 14 calls; full suite 4236 passed, 144 xfail |
| 2026-11-11 | M3-I1 re-review after fix round 2: accept; I1 merged to the round branch | Fable review (general-purpose), resumed | ~12K | 3 calls |
| 2026-11-11 | M3-E3 engine merge of E1 and E2, bindings, clamped far end (wip/05-e3 ea37b2d) | module-writer (opus) | 228K | 111 calls; stalled 45 min on lost background tasks, resumed |
| 2026-11-11 | M3 review: E3 (wip/05-e3 ea37b2d): accept with fixes, 3 medium, 6 low; rulings 31 to 33 | Fable review (general-purpose) | ~120K | 23 calls |
| 2026-11-11 | M3-E3 invariant audit: clean | invariant-auditor (sonnet) | ~20K | 4 calls |
| 2026-11-11 | M3-E3 fix round: clamped floor, rope end mass, carrier check, binding test edges (wip/05-e3 1fc9750) | module-writer (opus), resumed | ~25K | 17 calls; ctest debug-sanitize 426 |
| 2026-11-11 | M3-E3 re-review after the fix round: accept, three lows carried to brief N | Fable review (general-purpose), resumed | ~45K | 6 calls |
| 2026-11-12 | M3-N native adapter: G3 and P1 on the own engine, reference tier on native (wip/05-n 530e55b); stopped at the cap, N2 follows | module-writer (opus) | 346K | 150 calls |
| 2026-11-12 | M3 review: N (wip/05-n 530e55b): fix round before the stage commit, 2 high, 5 medium, 3 low; rulings 37 to 41 | Fable review (general-purpose) | 177K | 24 calls |
| 2026-11-12 | M3-N invariant audit: one minor (adapter not in archive metadata) | invariant-auditor (sonnet) | 23K | 4 calls |
| 2026-11-12 | M3-N2 native adapter fix round: adapter field verified, items 2 to 6 coded and unverified at the cap (wip/05-n 30c9536) | module-writer (opus) | 364K | 198 calls; cap overrun, queued behind the E4 build |
| 2026-11-12 | M3-E4 engine joint limits, friction, per-step drive (wip/05-e4 c072dee) | module-writer (opus) | 218K | 74 calls; ctest debug-sanitize 469 |
| 2026-11-12 | M3 review: E4 (wip/05-e4 c072dee): changes requested, 2 major, 5 minor; rulings 42 to 44 | Fable review (general-purpose) | ~85K | 15 calls |
| 2026-11-12 | M3-E4 invariant audit: clean | invariant-auditor (sonnet) | 28K | 7 calls |
| 2026-11-12 | M3-N2b verify and finish the adapter fix round (wip/05-n 0984229): beams within 2 percent, G3 and P1 on native with flexible rails | module-writer (opus) | 119K | 73 calls; ctest debug-sanitize 454 |
| 2026-11-12 | M3-N re-review after N2 and N2b: accept as a stage commit; rulings 45 and 46; findings carried to N3 | Fable review (general-purpose), resumed | ~76K | 12 calls |
| 2026-11-12 | M3-N2 and N2b invariant audit: clean, kernel spec row owed | invariant-auditor (sonnet) | 23K | 4 calls |
| 2026-11-12 | M3-E4 fix round: additive drive, anticipatory limit row, driven-only decay with the two-DOF root (wip/05-e4 0f38738) | module-writer (opus), resumed | ~60K | 26 calls; ctest debug-sanitize 478 |
| 2026-11-12 | M3-E4 re-review: accept; zero-stretch coupling defect in the E2 transmission code found, fixed in a short E4 follow-up | Fable review (general-purpose), resumed | ~35K | 6 calls |
| 2026-11-12 | M3-E4 follow-up: zero-stretch coupling, start on a bound (wip/05-e4 f6b9729); confirmed by the reviewer; E4 merged | module-writer (opus) and Fable review, both resumed | ~25K | 9 + 3 calls; ctest debug-sanitize 482 |
| 2026-11-12 | M3-N3 adapter on the engine's limits, friction and drive (wip/05-n3 8e4d3f4); pose series naming and facade `sets` left for a follow-up | module-writer (opus) | 317K | 157 calls, over the 130 cap; ctest debug-sanitize 499 |
| 2026-11-12 | M3 review: N3 (wip/05-n3 8e4d3f4): pass with a fix round, 3 major, 3 minor; rulings 47 to 49; engine follow-up E5 (review-m3-n3.md) | Fable review (general-purpose) | 128K | 19 calls |
| 2026-11-12 | M3-N3 invariant audit: clean | invariant-auditor (sonnet) | 30K | 6 calls |
| 2026-11-12 | M3-I2 tier 1 integrity party, tier 2 yield and rope snap (wip/05-i2 81b2943) | module-writer (opus), resumed once after the restart | 342K | 149 calls; ctest debug-sanitize 470 |
| 2026-11-12 | M3 review: I2 (wip/05-i2 81b2943): approve after one fix round, 5 major, 6 minor; rulings 50 to 54 (review-m3-i2.md) | Fable review (general-purpose) | ~130K | 13 calls |
| 2026-11-12 | M3-I2 invariant audit: clean | invariant-auditor (sonnet) | 25K | 5 calls |
| 2026-11-12 | M3-E5 regularised efficiency switch, screw lock row (wip/05-e5 8beefd2) | module-writer (opus) | 220K | 94 calls; ctest debug-sanitize 509 |
| 2026-11-12 | M3 review: E5 (wip/05-e5 8beefd2): accept after one small fix round, 2 major, 2 minor; ruling 55 (review-m3-e5.md) | Fable review (general-purpose) | 102K | 9 calls |
| 2026-11-12 | M3-E5 invariant audit: clean | invariant-auditor (sonnet) | 30K | 5 calls |
| 2026-11-12 | M3-I2b integrity fix round, facade run sets (wip/05-i2 0070358) | module-writer (opus) | 258K | 166 calls, over the 110 cap; ctest debug-sanitize 526 |
| 2026-11-12 | M3-I2 re-review after I2b: accept; 3 minor items carried to X1 | Fable review (general-purpose), resumed | ~20K | 5 calls |
| 2026-11-12 | M3-E5 fix round (wip/05-e5 903a63d) and re-review: accept | module-writer (opus) and Fable review, both resumed | ~45K | 30 + 3 calls |
| 2026-11-12 | M3-N4 adapter follow-up on the E5 engine (wip/05-n4 8f5ae5c) | module-writer (opus) | 249K | 120 calls |
| 2026-11-12 | M3 review: N4 (wip/05-n4 8f5ae5c): accept after a short resume, 2 major, 3 minor | Fable review (general-purpose), resumed | ~40K | 6 calls |
| 2026-11-12 | M3-N4 review fixes (wip/05-n4 854c012) and confirmation: accept | module-writer (opus) and Fable review, both resumed | ~50K | 19 + 4 calls |
| 2026-11-12 | M3-X1b structural acceptance on native, node-pose deflection (wip/05-x1b 6c68248) | module-writer (opus) | 332K | 160 calls, over the 140 cap |
| 2026-11-12 | M3 review: X1b (wip/05-x1b 6c68248): land after a small fix round, 7 medium, 4 low; rulings 57 to 61 (review-m3-x1b.md) | Fable review (general-purpose) | 123K | 16 calls |
| 2026-11-12 | M3-X1b invariant audit: pass, one data note | invariant-auditor (sonnet) | 40K | 7 calls |
| 2026-11-12 | M3-X1c acceptance fix round (wip/05-x1b 1b0c3f8) | module-writer (opus) | 243K | 113 calls |
| 2026-11-12 | M3-X1b re-review after X1c: accept; ruling 62 | Fable review (general-purpose), resumed | ~25K | 6 calls |
| 2026-11-13 | M3-X1a gantry G12 and G15 on native (wip/05-x1a fe7a386): stopped at the cap, not green; findings in rulings 63, 64 and briefs I3, E6 | module-writer (opus) | 316K | 164 calls |
| 2026-11-13 | M3-I3 integrity and scoring fixes from the gantry cases (wip/05-i3 eef3732) | module-writer (opus) | 270K | 159 calls, over the 110 cap |
| 2026-11-13 | M3 review: I3 (wip/05-i3 eef3732): fix round needed, 1 blocker (swing angle reads displacements), 2 major, 4 minor; rail_x zero deflection traced to the chain's single bending plane | Fable review (general-purpose), resumed | ~45K | 9 calls |
| 2026-11-13 | M3-I3 invariant audit: pass, 2 minor | invariant-auditor (sonnet) | 48K | 4 calls |
| 2026-11-13 | M3-E6 lift jump on a stop at a limit: adapter spring-law blend per substep, engine efficiency loss as implicit damping (wip/05-e6 715dab3) | module-writer (opus) | 211K | 97 calls |
| 2026-11-13 | M3 review: E6 (wip/05-e6 715dab3): accept, 4 minor; ruling 66 amends 47 | Fable review (general-purpose), resumed | ~50K | 7 calls |
| 2026-11-13 | M3-I3b swing angle and runner fixes (wip/05-i3 87621f6) | module-writer (opus) | 183K | 119 calls, over the 70 cap |
| 2026-11-13 | M3-I3 confirmation after I3b: accept, 2 low items to X1d | Fable review (general-purpose), resumed | ~15K | 4 calls |
| 2026-11-13 | M3-E7 moving load on a flexible member, load-path coupling (wip/05-e7 5ab0704) | module-writer (opus), resumed once after an API error | 351K | about 150 calls |
| 2026-11-13 | M3 review: E7 (wip/05-e7 5ab0704): accept after a small fix round, 2 major, 3 minor; ruling 67 | Fable review (general-purpose), resumed (cut once by an API error) | ~70K | 9 calls |
| 2026-11-13 | M3-E7 invariant audit: clean | invariant-auditor (sonnet) | 34K | 6 calls |
| 2026-11-13 | M3-E7b carried-load stability: derived boundary, refusal, three rigs (wip/05-e7 98891e2) | module-writer (opus) | 207K | 85 calls, over the 70 cap |
| 2026-11-13 | M3-E7b confirmation: accept; ruling 68 | Fable review (general-purpose), resumed | ~20K | 3 calls |
| 2026-11-13 | M3-X1d gantry G12 and G15 on native with carried rails (wip/05-x1a 3775c76): ACC-025 converted; G15 findings | module-writer (opus) | 280K | 158 calls |
| 2026-11-13 | M3 review: X1a and X1d gantry work (wip/05-x1a d456cfa): land after a fix round, 5 medium, 3 low; integrity findings confirmed; ruling 70 (review-m3-x1ad.md) | Fable review (general-purpose), resumed | ~90K | 13 calls |
| 2026-11-13 | M3-E7c carried-load validity: pair work, dynamic ratio, unresolved flag (wip/05-e7 1f8e8b2) | module-writer (opus) | 204K | 79 calls |
| 2026-11-13 | M3-I4 integrity defects from G15 and the gantry review's fixes (wip/05-x1a 4bd6609) | module-writer (opus) | 324K | 145 calls |
| 2026-11-13 | M3-I4b moment under a carried load, yielded spring (wip/05-x1a da8c5bd); ACC-025 a-priori bound not reached | module-writer (opus) | 259K | 101 calls, over the 80 cap |
| 2026-11-13 | M3 review: I4 and I4b (wip/05-x1a da8c5bd): accept with follow-ups, 4 medium, 4 minor; ruling 72 | Fable review (general-purpose), resumed | ~60K | 9 calls |
| 2026-11-13 | M3-E7d carried mass on the member's inertia (wip/05-e7 63cd21b): G15's rail pumping gone (16.8 to 1.32 mm) | module-writer (opus) | 298K | 116 calls |
| 2026-11-13 | M3 review: E7c with E7d (wip/05-e7 63cd21b): accept both, 2 major, 4 minor; ruling 73 | Fable review (general-purpose), resumed | ~60K | 7 calls |
| 2026-11-13 | M3-E7e validity base window, momentum form for the moving carried mass (wip/05-e7 b7221c9); gantry rails now flag during the move, undiagnosed | module-writer (opus) | 265K | 94 calls |
| 2026-11-13 | M3 review: E7e (wip/05-e7 b7221c9): momentum form accepted, flag definition to change, 2 major, 1 minor; ruling 74 | Fable review (general-purpose), resumed | ~40K | 5 calls |
| 2026-11-13 | M3-I5 integrity follow-ups, not-valid results (wip/05-x1a a0d37b9) | module-writer (opus) | 305K | 118 calls |
| 2026-11-13 | M3 review: I5 (wip/05-x1a a0d37b9): one fix round, 4 major, 4 medium; exact rule for a carried couple; ruling 75 (review-m3-i5.md) | Fable review (general-purpose) | 183K | 13 calls |
| 2026-11-13 | M3-E7f validity flag relative to the static shape, physical-time window, evaluation start; G15 diagnosis (wip/05-e7 707ec10, with the ruling 76 follow-up) | module-writer (opus), resumed once | 229K + follow-up | about 140 calls |
| 2026-11-13 | M3 review: E7f (wip/05-e7 707ec10): accepted as implementing rulings 74 and 76, 3 major, 7 minor; ruling 77 (review-m3-e7f.md) | Fable review (general-purpose) | 111K | 13 calls |
| 2026-11-13 | M3-I5b exact carried moment in both tiers, not-valid neither halts nor fails, engine-set flag end to end (wip/05-x1a f4977ea); fatigue and two tests left to I5c | module-writer (opus) | 333K | 137 calls |
| 2026-11-13 | M3-E7g member-wide validity flag (wip/05-e7 92793ba); follow-up: evaluation start gates rope snap | module-writer (opus), resumed once | 213K + follow-up | 85 calls + follow-up |
| 2026-11-13 | M3 review: E7g (wip/05-e7 92793ba): accept, 3 minor open; remedy for the gantry's undamped rails; ruling 78 | Fable review (general-purpose), resumed | ~55K | 7 calls |
| 2026-11-13 | M3-I5c fatigue by damage, test repairs (wip/05-x1a 701f56c) | module-writer (opus) | 156K | 63 calls |
| 2026-11-13 | M3-I5 re-review after I5b and I5c: accept on condition (stale INT row), 8 open items; ruling 79 | Fable review (general-purpose), resumed | ~70K | 15 cap |
| 2026-11-13 | M3-D2 structural damping as design data: members, rope-snap wiring (wip/05-x1a f356526); transmission damping in a follow-up (578fcca) | module-writer (opus), resumed once | 226K + follow-up | 113 calls + follow-up |
| 2026-11-13 | M3 review: D2 (wip/05-x1a 578fcca): one small fix round, 3 medium, 4 low; ruling 80 (review-m3-d2.md) | Fable review (general-purpose) | 130K | 12 calls |
| 2026-11-13 | M3-I5d integrity rows rewritten to the code, neutral validity source for the party (wip/05-x1a 86e59fd) | module-writer (opus) | 246K | 104 calls |
| 2026-11-13 | M3-D2b damping fix round, stopped at its cap part done (wip/05-x1a aba358c) | module-writer (opus) | 146K | 65 calls |
| 2026-11-13 | M3-D2c damping fix round finished except the tier 1 note wiring (wip/05-x1a c15e219) | module-writer (opus) | 164K | 102 calls |
| 2026-11-13 | M3-D2d step count rule in the driver, tier 1 notes into the run notes (wip/05-x1a e65c083) | module-writer (opus) | 104K | 53 calls |
| 2026-11-13 | M3-X1f G12 and G15 at three step sizes, baseline on the new design hash (wip/05-x1a 6f17849); ruling 81 | module-writer (opus) | 242K | 112 calls |
| 2026-11-13 | M3 review: X1f (wip/05-x1a 6f17849): accept after a text-only fix round, 2 high, 4 medium, 2 low; ruling 82 (review-m3-x1f.md) | Fable review (general-purpose) | 139K | 17 calls |
| 2026-11-14 | M3-X1g gantry results fix round (wip/05-x1a f8f4836): rail_x frequency settled against the model (23.285 against 23.289 Hz), G6's one tick traced to the rail height | module-writer (opus) | 206K | 95 calls |
| 2026-11-14 | Integration branch invariant audit before landing: minor only | invariant-auditor (sonnet) | 26K | 6 calls |
| 2026-11-14 | M3-X1h driven mass with member chains, G12 and G15 baseline entries (wip/05-x1a 1e941bc); helper moved to a neutral module inline | module-writer (opus) | 190K | 106 calls |
| 2026-11-14 | M3-X2 suite on native by default, bridge baselines, retirement tests (wip/05-x2 2e40042): stopped at its cap, items 1 and 2 not green; ruling 83 | module-writer (opus) | 245K | 195 calls, over the 150 cap |
| 2026-11-14 | M3-N5 mass change on a rope-hung payload (wip/05-n5 1e62d64) | module-writer (opus) | 112K | 51 calls |
| 2026-11-14 | M3 review: N5 (wip/05-n5 1e62d64): accept, 2 medium latent, 3 low; ruling 84 | Fable review (general-purpose) | 81K | 9 calls |
| 2026-11-14 | M3-X2b suite on native finished through G16, the batch, the retirement table and the removal plan (wip/05-x2 62d5ca0); ruling 85 | module-writer (opus) | 248K | 160 calls, over the 150 cap |
| 2026-11-14 | M3-X2c X2 closed: G5 and G6 on native, ACC-032 converted, baseline with G16 (wip/05-x2 550bf40) | module-writer (opus) | 202K | 126 calls |
| 2026-11-14 | M3 review: X2, X2b, X2c (wip/05-x2): accept after a fix round, 3 major, 5 medium, 4 low; ruling 86 (review-m3-x2.md) | Fable review (general-purpose) | 175K | 20 calls |
| 2026-11-14 | M3-B3 rope payload start at static stretch; cause traced to the engine's slack rule (wip/05-b3 a28619a); ruling 87 | module-writer (opus) | 178K | 89 calls |
| 2026-11-14 | M3-E8 rope segments taut within the step: rule, active set, seven oracles, rows committed (wip/05-e8 471e2dd); run killed by an API outage at its final build, no report; finished by a handoff run | module-writer (opus) | 231K | 102 calls |
| 2026-11-14 | Resume after the machine restarted: E8 handoff dispatched, X2 fix round split into briefs X2d and X2e, ruling 88, queue | inline | ~60K | 20 calls |
| 2026-11-14 | M3-E8 handoff: sanitize and debug rope and energy tests green (44, 23, 28), lints clean, G16 rope peak 78.9 N against the 333.6 N drop bound, no snap; G5 and G7 unchanged (wip/05-e8 7951896); lost-step count left to X2e | module-writer (opus) | 84K | 32 calls |
| 2026-11-14 | M3 review: B3 with E8 (wip/05-e8 7951896): accept both after a wording-only fix round, 4 minor; convergence argument and brackets checked; ruling 89 (review-m3-b3-e8.md) | Fable review (general-purpose) | 135K | 19 calls |
| 2026-11-14 | M3-B3 and E8 wording fix round applied inline (wip/05-e8) | inline | ~15K | 6 calls |
| 2026-11-14 | M3-X2d X2 fix round part one (wip/05-x2 3c06a8e): per-axis tolerances, six misses of record, G7 and G9 explained (rotor damping, not belt compliance), G10 events a finding, ACC-036 and the shipped list from suite.yaml, fast tier 37.6 to 21.6 min by a session run cache and the long-run marker | module-writer (opus) | 222K | 121 calls |
| 2026-11-14 | M3-X2e margins and missed steps as scoring quantities, G16 criteria, PHY-023 behind the long-run marker, fast tier 1328 s (wip/05-x2 49e6bc7); overloaded run blocked, ruling 91 | module-writer (opus) | 211K | 106 calls |
| 2026-11-14 | M3 review: X2d with X2e (wip/05-x2 49e6bc7): X2d accept with a fix round (1 major: G7 and G9 mechanism not applied by the code), X2e accept; ruling 92 (review-m3-x2de.md) | Fable review (general-purpose) | 177K | 24 calls |
| 2026-11-14 | M3-X2f first pass: sizing quantities from the evaluation start, before-evaluation line, count relative to the first sample (wip/05-x2 df86375); stopped at handoff on two blockers, ruling 93; resumed | module-writer (opus) | 188K | 87 calls |
| 2026-11-14 | M3-X2g G7 and G9 mechanism found (frozen-rate efficiency damping, pre-E8 rope rule), native baseline stale after E8, driven mass of record (wip/05-x2g c8a1587); G10 remainder at the cap; ruling 94 | module-writer (opus) | 212K | 100 calls |
| 2026-11-14 | M3-X2f second pass (ruling 93): span rule between rest samples, builder re-check on the run's registry, G16 of record, ACC rows (wip/05-x2 1244b9b); in-motion demonstration blocked by the 9 s start, ruling 95 | module-writer (opus), resumed | 67K | 44 calls |
| 2026-11-14 | M3-X2h X2g merged, native baseline after E8 (15 values moved, 4 G10 misses left), in-motion demonstration, ACC-032 confirmed (wip/05-x2 1e614d5); ruling 96 | module-writer (opus) | 146K | 70 calls |
| 2026-11-14 | M3 re-review: X2f, X2g, X2h (wip/05-x2 1e614d5): accept all, 3 minor to close-out, stall-event finding; ruling 97 | Fable review (general-purpose), resumed | 71K | 12 calls |
| 2026-11-14 | X2 branch invariant audit before landing (c0cc5f0..1e614d5): clean, one optional minor on the run-cache key | invariant-auditor (sonnet) | 33K | 7 calls |
| 2026-11-14 | X2 branch full verification before landing (ctest debug-sanitize 622, fast tier 4722 passed in 874 s, long tier 36 passed in 3558 s, lints) and the landing merge (66d8b26) | inline | ~10K | 6 calls |
| 2026-11-14 | Gate: Opus invariant audit of round 5 (cf5c74f..66d8b26): no violations, 2 optional minors; invariant 3 and traceability confirmed by the verification run instead (its test waited on the lock) | invariant-auditor (opus) | 48K | 16 calls |
| 2026-11-14 | Gate: reference tier on both adapters at 66d8b26: C++ 61 of 61, Python 105 passed and 4 xfail, pendulum identical on both adapters, no miss (gate-inputs.md); first run backgrounded by the harness, resumed twice | reference-validator (sonnet) | 49K | 19 calls |
| 2026-11-14 | Gate review: milestone 3 at 66d8b26: pass with owner confirmations; retirement criterion 2 not met (four G10 misses), removal plan additions, M4 carry list, cost 17.1M against 8.0M (review-m3-gate.md) | Fable review (general-purpose) | 171K | 28 calls |
| 2026-11-15 | Gate decisions recorded (1b, 2a, batch), briefs X2i and GV written and dispatched, ruling 98 | inline | ~25K | 8 calls |
| 2026-11-15 | M3-GV real components in the gantry slots: rails, steppers, belt, cable, cell sourced; start 1 s; G15 safety factors pass; NEMA 17 lift undersized; 18 tests pin old values (wip/05-gv 8f4cb9f); ruling 99 | module-writer (opus) | 226K | 98 calls |
| 2026-11-15 | M3-X2i G10 remainder explained from both archives (homing settle term), E9 bounded and published (wip/05-x2i 5a0aef9); ruling 100 | module-writer (opus) | 226K | 110 calls |
| 2026-11-15 | M3 review: X2i (wip/05-x2i 5a0aef9): accept after a wording-only fix round, 2 minor, 1 low; bridge can be retired; ruling 101 | Fable review (general-purpose) | 116K | 19 calls |
| 2026-11-15 | X2i wording fix round applied inline (b6df0c7), mypy re-check | inline | ~15K | 5 calls |
| 2026-11-15 | X2i full verification (ctest debug-sanitize 625, fast tier 4723 passed, long tier 37 passed, lints) and landing (04df6df); traceability regenerated after the wording round | inline | ~12K | 7 calls |
| 2026-11-15 | M3-GV2 fix round on resume: tests read the data, G15 targets derived, comparison of record frozen, sizing results re-recorded (wip/05-gv 6ce7221); ruling 102 | module-writer (opus), resumed | 130K | 96 calls |
| 2026-11-15 | M3 review: GV with GV2 (wip/05-gv 6ce7221): accept after a wording-only fix round, 2 medium for the record, 3 low; 5 sources spot-checked; ruling 103 | Fable review (general-purpose) | 158K | 29 calls |
| 2026-11-15 | GV wording fix round applied inline | inline | ~12K | 4 calls |
| 2026-11-15 | GV branch full verification (ctest debug-sanitize 622, fast tier 4721 passed and 2 round-trip failures fixed inline, long tier 38 passed, lints) and landing (08cc419) | inline | ~15K | 8 calls |
| 2026-11-15 | M3-RM MuJoCo removal commit: 25 files deleted, 61 restated, refusal of the retired adapter, enforcement kept, verified on the branch (wip/05-rm eeb681d); ruling 104 | module-writer (opus) | 265K | 131 calls |
| 2026-11-16 | M3-RM merge of the round head (GV, X2i) on resume: conflicts resolved both ways, filtered suites green (wip/05-rm de38e39) | module-writer (opus), resumed | 22K | 15 calls |
| 2026-11-16 | M3 review: RM at the merged head (wip/05-rm de38e39): accept, 2 wording minors, 3 low; nothing live names the bridge; ruling 105 | Fable review (general-purpose) | ~150K | 25 calls |
| 2026-11-16 | Final verification of the merged RM head (ctest debug-sanitize 525, firmware host 92, fast tier 4630 passed, long tier 38 passed, lints) and the landing (29a41d0); RM's two wording minors applied | inline | ~15K | 6 calls |

## Round 6 (milestone 4, first round), 2026-12-08 to 2026-12-10: 159 rows, about 22.7M tokens

Against the plan's 9M to 21M (central 14M): above the ceiling, mainly four unplanned engine briefs (E14, E15, E16, C4, about 3.5M together) and the E11 series (1.83M over 13 rows against at most 1.1M); E12 used 1.91M with its unilateral half (E12b) parked on rulings 38 and 39. Runs far above their peers (dispatch table in the root `CLAUDE.md`; module-writer median 231K, 84K to 364K): X1a 448K/153 at the call cap; E11f 413K/148; E16 413K/145; E16b 403K/110 (a fix round sized as a brief); E12b 399K/101; E12a 372K/129; E13 368K/138; I6b 368K over three fix rounds. Fable stage reviews above their 65K to 183K range: E12a 266K, E14 261K (found the explicit Coulomb branch), B3 259K (a reject), E13 245K, E15 233K, G 228K and I6 212K with re-reviews, P2a 227K with its audit, E11 213K, Y 211K, U with F 210K, B2 208K, C4 205K, E10 202K: engine reviews rebuilding oracles independently ran 200K to 270K. The gate's Opus invariant audit 105K/19 against round 4's 55K to 62K (the whole-round diff, 373 files).

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-08 | State check; root `CLAUDE.md` and queue corrected; round 6 plan draft (`docs/briefs/round-06/plan.md`) | inline | ~170K | coordinator; queue, milestones, rulings, M4 spec rows, round 5 cost archive |
| 2026-12-08 | M4-A1: milestone 4 spec rows (19), stubs, milestones (wip/06-a1) | general-purpose (opus), worktree | 139K | 22 calls |
| 2026-12-08 | M4-T: STEP dependency spike, read-only (`docs/briefs/round-06/report-t.md`) | general-purpose (opus) | 121K | 31 calls |
| 2026-12-08 | M4 review: A1 (spec rows) | Fable review (general-purpose) | 143K | 15 calls; accept with fixes, 2 major (ENG-053 oracle wording, BLD-042 box area) |
| 2026-12-08 | M4-S: Renode peripheral smoke test, read-only (`docs/briefs/round-06/report-s.md`) | firmware-builder (sonnet) | 140K | 45 calls |
| 2026-12-08 | M4-A2: ADR 0017 second-order tier, ADR 0018 serial buses (wip/06-a2 a396d09) | general-purpose (opus), worktree | 210K | 43 calls |
| 2026-12-08 | M4-A1 fix round (review findings), landed on the round branch | general-purpose (opus), resumed | ~7K | 5 calls |
| 2026-12-08 | M4-P1: engine step profile, read-only (`docs/briefs/round-06/report-p1.md`) | general-purpose (opus) | 178K | 48 calls (cap 40 overrun) |
| 2026-12-08 | M4-C1: close-out, Python (wip/06-c1 4117999) | module-writer (opus), worktree | 162K | 45 calls |
| 2026-12-08 | Invariant audit: C1 | invariant-auditor (sonnet) | 39K | 6 calls; clean |
| 2026-12-08 | M4 review: A2 (ADR 0017, ADR 0018) | Fable review (general-purpose) | 198K | 15 calls; both accept with fixes; 0017: 1 blocker (limit rebound), 5 major; 0018: 3 major |
| 2026-12-08 | M4 review: C1 | Fable review (general-purpose) | 140K | 12 calls; accept with fixes; 1 major (TST-027 row wording), minors |
| 2026-12-08 | M4-C1 fix round (wip/06-c1 cb103b8) | module-writer (opus), resumed | ~14K | 10 calls |
| 2026-12-08 | M4-U: URDF import, ACC-035 converted (wip/06-u 09e2d56) | module-writer (opus), worktree | 223K | 63 calls |
| 2026-12-08 | M4 re-review: C1 fix round, accept; C1 landed | Fable review (general-purpose), resumed | ~16K | 4 calls |
| 2026-12-08 | M4-A2 fix round 1 (wip/06-a2 f35ae33) | general-purpose (opus), resumed | ~85K | 24 calls |
| 2026-12-08 | M4 re-review: A2 fix round 1; 0018 accept, 0017 one more round (loop rows gain energy) | Fable review (general-purpose), resumed | ~75K | 7 calls |
| 2026-12-08 | M4-V: CI short path, xdist, host build lock, content-hashed run cache (wip/06-v 7fe573e) | module-writer (opus), worktree | 204K | 76 calls |
| 2026-12-08 | Invariant audit: V | invariant-auditor (sonnet) | 32K | 3 calls; clean, 3 minor |
| 2026-12-08 | M4 review: V | Fable review (general-purpose) | 148K | 16 calls; accept with fixes; 2 major (PYTEST_ADDOPTS, dead store) |
| 2026-12-08 | M4-B1: bearing life check, bearing and fastener grade data, gantry bearings (wip/06-b1 6d99f8e) | module-writer (opus), worktree | 343K | 162 calls (cap 150 overrun) |
| 2026-12-08 | M4-V fix round (wip/06-v 9995983) | module-writer (opus), resumed | ~31K | 18 calls |
| 2026-12-08 | M4 re-review: V fix round, accept | Fable review (general-purpose), resumed | ~27K | 3 calls |
| 2026-12-08 | Invariant audit: B1 | invariant-auditor (sonnet) | 45K | 9 calls; 1 minor (silent NaN static row) |
| 2026-12-08 | M4-F: FEA load-case export and result import (wip/06-f f2678d3) | module-writer (opus), worktree | 225K | 78 calls |
| 2026-12-08 | Invariant audit: U and F | invariant-auditor (sonnet) | 44K | 6 calls; U clean; F blocker (CLI imports integrity, FAC-001) |
| 2026-12-08 | M4 review: U with F | Fable review (general-purpose) | 210K | 20 calls; both accept with fixes; F 2 blockers (CLI import, design_joints on the fake archive) |
| 2026-12-08 | M4-A2 fix round 2 (wip/06-a2 8bcd290) | general-purpose (opus), resumed | ~84K | 27 calls |
| 2026-12-08 | M4 review: B1 | Fable review (general-purpose) | not recorded (the notification's usage was not captured) | accept with fixes; 3 major (sharing rule, T4 mismatch, axial load not counted) |
| 2026-12-08 | M4-C2: stall event, payload named by the document (wip/06-c2 5bf576e, 504d740) | module-writer (opus), worktree; one follow-up on resume | 259K + ~25K | 116 calls + follow-up |
| 2026-12-08 | Invariant audit: C2 | invariant-auditor (sonnet) | 43K | 5 calls; clean |
| 2026-12-08 | M4 re-review: U and F fix rounds, accept both | Fable review (general-purpose), resumed | ~24K | 7 calls |
| 2026-12-08 | M4-U fix round (wip/06-u 231a516); M4-F fix round (wip/06-f 6f7a89e) | module-writer (opus), resumed | ~15K + ~18K | 9 + 14 calls |
| 2026-12-08 | M4 re-reviews: A2 fix round 2 (0018 accept, 0017 accept after text fixes); B1 fix round (accept) | Fable review (general-purpose), resumed | ~52K + ~68K | 5 + 9 calls |
| 2026-12-08 | M4-A2 fix round 3, text (wip/06-a2 329c66c) | general-purpose (opus), resumed | ~12K | 5 calls |
| 2026-12-08 | M4-B1b: bearing life fix round (wip/06-b1 471dc8f) | module-writer (opus), fresh in the B1 worktree | 228K | 63 calls |
| 2026-12-08 | M4-B1: static equivalent load (wip/06-b1 1821af7) | module-writer (opus), resumed | ~28K | 17 calls |
| 2026-12-08 | M4-V: Windows test fix (wip/06-v b6d47bf) | module-writer (opus), resumed | ~5K | 4 calls |
| 2026-12-08 | M4 review: C2 | Fable review (general-purpose) | 168K | 14 calls; accept with fixes; 2 major (ACC-032 bound not derived, acc.md row) |
| 2026-12-08 | M4-G: imports through the facade, load case complete (wip/06-g 96122dd) | module-writer (opus), worktree | 278K | 104 calls |
| 2026-12-08 | Invariant audit: G | invariant-auditor (sonnet) | 44K | 4 calls; clean, 1 minor |
| 2026-12-08 | M4-B2: build-time design rules (wip/06-b2 e9e0ad8) | module-writer (opus), worktree | 294K | 89 calls; tip-over flags on the gantry, shipped at warn |
| 2026-12-08 | M4-E10: efficiency loss at the end rate, baseline regenerated (wip/06-e10 2776e69) | module-writer (opus), worktree | 304K | 104 calls; 31 baseline entries moved, no status changed |
| 2026-12-08 | M4 review: G; re-reviews after its fix round and after D1 (accept) | Fable review (general-purpose), resumed twice | 164K + ~64K | 15 + 5 + 8 calls |
| 2026-12-08 | M4-G fix round (wip/06-g 7ae5039) | module-writer (opus), resumed | ~41K | 22 calls |
| 2026-12-08 | M4-D1: a run reads its own folders (wip/06-g 6e54c43) | module-writer (opus), fresh in the G worktree | 203K | 74 calls |
| 2026-12-08 | M4 review: B2; re-review (accept, 5 minors to B3) | Fable review (general-purpose), resumed once | 166K + ~42K | 15 + 5 calls |
| 2026-12-08 | Invariant audit: B2 | invariant-auditor (sonnet) | 31K | 3 calls; clean, 2 minor |
| 2026-12-08 | M4-B2 fix round (wip/06-b2 4d1715e) | module-writer (opus), resumed | ~57K | 29 calls; B2 first run 294K / 89 calls |
| 2026-12-08 | M4-C2 fix round (wip/06-c2 4c8ccf6) | module-writer (opus), resumed | ~23K | 15 calls |
| 2026-12-08 | M4-F and M4-U line-ending fixes after Windows CI | module-writer (opus), resumed | ~10K + ~3K | 9 + 3 calls |
| 2026-12-08 | M4 review: E10 | Fable review (general-purpose) | 202K | 21 calls; accept with fixes, no blocker; rule re-derived independently |
| 2026-12-08 | Invariant audit: E10 | invariant-auditor (sonnet) | 36K | 6 calls; clean |
| 2026-12-08 | M4-P2a: payload digest in C++, block recording, Windows debug `long` label (wip/06-p2a d011c7f) | module-writer (opus), worktree; resumed once after the container restart | 305K | 116 calls; G3 about 51 s to 14 to 18 s, archives byte-identical |
| 2026-12-09 | M4-I6: tier 2 buckling collapse and fastener break, with its follow-up (wip/06-i6 f37a63f, 9379360) | module-writer (opus), worktree; resumed once | 356K | 126 + 40 calls |
| 2026-12-09 | M4 review: P2a (accept); invariant audit clean | Fable review; invariant-auditor (sonnet) | 199K; 28K | 17 calls; 3 calls |
| 2026-12-09 | M4-E10 fix round (wip/06-e10 e8e56d0); re-review (one major: the force-change line) | module-writer (opus), resumed; Fable review, resumed | ~41K; ~53K | 21 calls; 8 calls |
| 2026-12-09 | M4-L1: integration fixes on the merged head (wip/06-land1 6518ef0); review (accept) | module-writer (opus), fresh; Fable review, resumed | 166K; ~36K | 50 calls; 9 calls |
| 2026-12-09 | M4-E10 fix round 2 (4efbb00); final re-review (one blocker: a long-tier test) | module-writer (opus), resumed; Fable review, resumed | ~33K; ~29K | 15 calls; 8 calls |
| 2026-12-09 | M4 review: I6; re-review after I6b (one major left) | Fable review (general-purpose), resumed once | 164K + ~48K | 26 + 8 calls |
| 2026-12-09 | Invariant audit: I6 | invariant-auditor (sonnet) | 33K | 6 calls; clean |
| 2026-12-09 | M4-I6b: tier 2 fix rounds (wip/06-i6 17a78e6, 32a27d9, e5cf2e8) | module-writer (opus), fresh in the I6 worktree; resumed twice | 368K | 136 + 18 calls |
| 2026-12-09 | Landing 1 on the round branch (5a7b665): V, U, F, A2, B1, C2, G, D1, B2, L1; queue checkpoint | inline | ~40K | coordinator; three hand merges |
| 2026-12-09 | M4-E10c: last fix round, fresh (wip/06-e10 aa5e5cc); two re-reviews (accept) | module-writer (opus), fresh; Fable review, resumed twice | 176K; ~29K + ~17K | 46 calls; 6 + 4 calls |
| 2026-12-09 | M4 review: I6 final re-review (accept) | Fable review, resumed | ~29K | 6 calls |
| 2026-12-09 | M4-B3: clearance rule, B2's minors (wip/06-b3 f5a8c51) | module-writer (opus), worktree | 255K | 60 calls |
| 2026-12-09 | Landing 2 assembly on wip/06-land2 (7087346): P2a, I6, E10; local verification; queue | inline | ~35K | coordinator; four hand merges |
| 2026-12-09 | M4 review: B3 (reject: one blocker, the cylinder support); invariant audit clean | Fable review (general-purpose); invariant-auditor (sonnet) | 229K; 30K | 18 calls; 8 calls |
| 2026-12-09 | M4-B4: sourced stand-ins for the rule limits, read-only (report-b4.md) | general-purpose (opus) | 123K | 33 calls |
| 2026-12-09 | M4-B3b, B3c: clearance fix rounds (wip/06-b3 ce48655, d97db6b); two re-reviews (accept) | module-writer (opus), fresh then resumed; Fable review, resumed twice | 181K + ~18K; ~50K | 43 + 10 calls; 7 + about 6 calls |
| 2026-12-09 | M4-W: browser client test (wip/06-w 4a0c7d3); CI job follow-up in flight | module-writer (opus), worktree | 196K | 59 calls |
| 2026-12-09 | Landing 2 integration fix (wip/06-land2 2862510: the tier 2 test documents' rope_payloads key); briefs W, E12a, C4, Y, M1, B3b | inline | ~45K | coordinator; CI found it on Windows |
| 2026-12-09 | M4-W follow-ups: CI job (403b47a), review minors (c654ae8) | module-writer (opus), resumed twice | ~8K + ~16K | 8 + 11 calls |
| 2026-12-09 | M4 review: W (accept with fixes), re-review (accept); invariant audit (one minor) | Fable review (general-purpose), resumed once; invariant-auditor (sonnet) | 147K + ~10K; 29K | 12 + 3 calls; 4 calls |
| 2026-12-09 | Landing 3 assembly on wip/06-land3 (4caca24): B3, W; traceability fix on landing 2; local verification; queue | inline | ~40K | coordinator; two hand merges |
| 2026-12-09 | M4-E11: static start (wip/06-e11 db34665) | module-writer (opus), worktree | 345K | 112 calls; the solve precedes the drives: fix round E11b |
| 2026-12-09 | M4-Y: Python slow path, signal tier additivity (wip/06-y 4cd5b16) | module-writer (opus), worktree | 356K | 132 calls |
| 2026-12-09 | M4 review: Y (accept with fixes, five majors); invariant audit clean | Fable review (general-purpose); invariant-auditor (sonnet) | 182K; 29K | 18 calls; 6 calls |
| 2026-12-09 | M4-E11b: static start after the first control tick (wip/06-e11 a122a41) | module-writer (opus), resumed | ~60K | about 22 calls (134 in all) |
| 2026-12-09 | Landings 2 and 3 on the round branch (39cd9c2, d56b65e); briefs Yb, review briefs Y, E11; queue | inline | ~40K | coordinator |
| 2026-12-09 | M4-Yb: slow path fix round (wip/06-y c07dfe9); re-review (accept with fixes, two wording minors) | module-writer (opus), fresh; Fable review, resumed | 216K; ~42K | 82 calls; 9 calls |
| 2026-12-09 | Invariant audit: E11 with E11b (two minors) | invariant-auditor (sonnet) | 37K | 6 calls |
| 2026-12-09 | M4-Yc: spec notes (wip/06-y a9dab8e); Y accepted | module-writer (opus), resumed | ~3K | 4 calls |
| 2026-12-09 | M4 review: E11 with E11b (accept with fixes, one major: the stopping rule) | Fable review (general-purpose) | 213K | 26 calls |
| 2026-12-09 | Diagnosis: G16 at a light payload, read-only (report-g16-light.md); follow-up measurement in flight | general-purpose (opus) | 148K | 31 calls; box-box contact defect, payload rubbing the upright |
| 2026-12-09 | M4-E12a: generalized-alpha tier, smooth part (wip/06-e12 9ac9e0d) | module-writer (opus), worktree; resumed after the container restart | 372K | 129 calls |
| 2026-12-09 | G16 diagnosis follow-up: the rub's effect on five cases; G12 pair run inline | general-purpose (opus), resumed; inline | ~10K; ~10K | 7 calls |
| 2026-12-09 | M4-E11c: static start fix round (wip/06-e11 d8dd805) | module-writer (opus), fresh | 198K | 62 calls |
| 2026-12-09 | M4 review: E12a (accept with fixes, one blocker: Free joints on the tier); invariant audit clean | Fable review (general-purpose); invariant-auditor (sonnet) | 231K; 35K | 20 calls; 5 calls |
| 2026-12-09 | M4-C4: carried-load check over the travel and the moment channel (wip/06-c4 96dd405) | module-writer (opus), worktree | 294K | 85 calls |
| 2026-12-09 | M4 re-review: E11c (accept with fixes, one major: the solve fails above the overload limit) | Fable review, resumed | ~39K | 9 calls |
| 2026-12-09 | M4 review: C4 (accept with fixes, four majors); invariant audit (one major, the same) | Fable review (general-purpose); invariant-auditor (sonnet) | 172K; 33K | 18 calls; 9 calls |
| 2026-12-09 | M4-E14: face-contact manifold for boxes and hulls (wip/06-e14 2a97d34) | module-writer (opus), worktree | 333K | 100 calls; the light-payload failure remains (contact points switching on and off) |
| 2026-12-09 | M4 review: E14 (accept with fixes; found the cause: the explicit Coulomb branch); invariant audit (two minors) | Fable review (general-purpose); invariant-auditor (sonnet) | 228K; 33K | 25 calls; 11 calls |
| 2026-12-09 | M4-E12a2: second-order tier fix round (wip/06-e12 11e8af4); re-review (accept) | module-writer (opus), fresh; Fable review, resumed | 238K; ~41K | 96 calls; 5 calls |
| 2026-12-09 | M4-C4b: carried-load check fix round (wip/06-c4 abe2760); re-review (accept, four minors) | module-writer (opus), resumed; Fable review, resumed | ~73K; ~33K | 32 calls; 7 calls |
| 2026-12-09 | M4-E14b: frozen-rate contact friction, manifold review fixes (wip/06-e14 df9c2ba) | module-writer (opus), fresh | 254K | 78 calls; G16 at 0.05 to 1 kg now passes |
| 2026-12-09 | M4-E11d: static start with the full tangent (wip/06-e11 2ecc44b); final re-review (accept with fixes, one major: the undriven axes slide) | module-writer (opus), resumed; Fable review, resumed | ~96K; ~43K | 41 calls; 9 calls |
| 2026-12-09 | M4-C4c: carried-load check minors (wip/06-c4 fbd1275); C4 accepted | module-writer (opus), resumed | ~15K | 12 calls |
| 2026-12-09 | M4 re-review: E14b (accept with fixes; the default tier's Free update confirmed a defect) | Fable review, resumed | ~50K | 8 calls |
| 2026-12-09 | M4-E14c: friction row and test minors, hull vertex cap (wip/06-e14 9e088e7); E14 accepted | module-writer (opus), resumed | ~16K | 14 calls |
| 2026-12-09 | Landing 4 assembly on wip/06-land4 (Y, E12a, C4, E14 merged; E11 to follow); briefs E12b, E15, E14b, E11c, E12a2; rulings 28 to 33; disk cleanups | inline | ~120K | coordinator; four hand merges |
| 2026-12-09 | M4-E11e: neutral coordinates, tangent minors (wip/06-e11 e948f3b; at its call cap, the y axis still moves 0.24 micrometres on G16) | module-writer (opus), resumed | ~62K | 26 calls (about 143 in all) |
| 2026-12-09 | M4 re-review: E11e (land with stated limits; the follow-up's specification) | Fable review, resumed | ~33K | 8 calls |
| 2026-12-09 | M4-E12b: unilateral elements on the generalized-alpha tier (wip/06-e12b ceb2915; three oracles committed failing: the Free joint's frame in the coupled solve) | module-writer (opus), worktree | 399K | 101 calls |
| 2026-12-09 | Landing 4 on CI: merged E11, corrected ENG-054, fixed a compiler-dependent EPA test (wip/06-land4 79f1e3e); briefs E11f, review E12b | inline | ~60K | coordinator |
| 2026-12-09 | M4 review: E12b (accept with fixes, two blockers; the fix specified with a working script) | Fable review, resumed (the E12a reviewer) | ~145K | 15 calls |
| 2026-12-09 | Landing 4 on the round branch (5f3f5e6): Y, E12a, C4, E14, E11; queue | inline | ~15K | coordinator |
| 2026-12-09 | M4-E15: consistent Free-joint update on the default tier (wip/06-e15 717bc2f) | module-writer (opus), worktree | 305K | 112 calls; shipped statuses unchanged; one test of E14b's found phase-dependent |
| 2026-12-09 | M4 review: E15 (accept with fixes); invariant audit (one minor) | Fable review (general-purpose); invariant-auditor (sonnet) | 197K; 36K | 23 calls; 3 calls |
| 2026-12-09 | M4-E11f: static start: neutrality in the constrained tangent (wip/06-e11f 87cb724) | module-writer (opus), fresh, worktree | 413K | 148 calls; G16 from 1 to 20 kg in 9 to 14 solves, axes unmoved |
| 2026-12-09 | M4 review: E11f (accept with minor fixes; fit for X1) | Fable review, resumed (the E11 reviewer) | ~54K | 10 calls |
| 2026-12-09 | M4-E12b-fix: the step frame for Free joints; positions over every active row (wip/06-e12b ee9f14e; oracle 10 open for the owner) | module-writer (opus), fresh | 277K | 77 calls and a short resume |
| 2026-12-09 | M4-E11g: static start minors (wip/06-e11f 16094e9); E11f accepted | module-writer (opus), fresh | 176K | 54 calls (cap 35 exceeded) |
| 2026-12-09 | M4 re-review: E12b-fix (accept with fixes apart from oracle 10; one major: the bias at the predictor rate; a statement on oracle 10 for the owner) | Fable review, resumed | ~52K | 9 calls |
| 2026-12-09 | M4-E15b: Free-joint update fix round (wip/06-e15 e1cbecd; at its call cap with the gantry comparison still running) | module-writer (opus), fresh | 259K | 93 calls |
| 2026-12-09 | M4 re-review: E15b (accept) | Fable review, resumed | ~75K | 12 calls |
| 2026-12-09 | Landing 5 assembly on wip/06-land5 (0f345fa): E15, E11f; local verification; briefs E15b, E11g, E12b-fix, reviews E12b, E15; rulings 34 to 38 | inline | ~90K | coordinator |
| 2026-12-09 | M4-E12b-fix2: the bias at the coupled end state (wip/06-e12b 83c44cb); re-review (accept with fixes; a second bound for the owner) | module-writer (opus), resumed; Fable review, resumed | ~52K; ~25K | 22 calls; 4 calls |
| 2026-12-09 | M4-M1: line endings in file writers; minors (wip/06-m1 369a97f) | module-writer (opus), worktree | 181K | 66 calls |
| 2026-12-09 | M4 review: M1 (accept with minor fixes) | Fable review (general-purpose) | 150K | 15 calls |
| 2026-12-09 | M4-M1b: review minors (wip/06-m1 aa5df4c); M1 accepted | module-writer (opus), resumed | ~20K | 22 calls |
| 2026-12-09 | M4-E12b-fix3: the set after the correction; the coupled factors reused (wip/06-e12b 980607f; parked for rulings 38, 39) | module-writer (opus), resumed | ~40K | about 20 calls (140 in all) |
| 2026-12-09 | Landing 5 on the round branch (f8756df): E15, E11f; queue | inline | ~10K | coordinator |
| 2026-12-09 | M4-A3: ADR 0019, the Renode transport (wip/06-a3 345103b) | docs writer (general-purpose, opus), worktree | 151K | 30 calls |
| 2026-12-09 | M4 review: A3, ADR 0019 (accept with fixes, six majors) | Fable review (general-purpose) | 152K | 20 calls |
| 2026-12-09 | M4-A3b, A3c: ADR 0019 fix rounds (wip/06-a3 986f889); re-review (ready for the owner) | docs writer, resumed twice; Fable review, resumed | ~30K; ~23K | 9 + about 5 calls; 3 calls |
| 2026-12-09 | M4-E13: air drag (wip/06-e13 4e5553a) | module-writer (opus), worktree | 368K | 138 calls |
| 2026-12-09 | M4 review: E13 (accept with fixes, three majors); invariant audit (two labelling minors) | Fable review (general-purpose); invariant-auditor (sonnet) | 208K; 37K | 22 calls; 8 calls |
| 2026-12-09 | M4-E13b: air drag fix round (wip/06-e13 89b2f58) | module-writer (opus), fresh | 215K | 84 calls |
| 2026-12-09 | M4-E13c: air drag minors (wip/06-e13 2f46ca8; TST-050 renumbered by the coordinator, 67a300f); re-review (accept) | module-writer (opus), resumed; Fable review, resumed | ~19K; ~53K | 16 calls; 13 calls |
| 2026-12-09 | Landing 6 assembly on wip/06-land6: E13, M1, A3 | inline | ~20K | coordinator |
| 2026-12-09 | M4-P2b: default tier step cost (wip/06-p2b dc3e995; G3's step 29 percent fewer instructions, recordings byte-identical) | module-writer (opus), worktree | 328K | 146 calls |
| 2026-12-09 | M4 review: P2b (accept; reproduced the byte identity and probed three uncovered cases) | Fable review (general-purpose) | 137K | 22 calls |
| 2026-12-09 | Landing 6 integration fix (561432e: the adapter's element count); briefs P2c, X1a; review brief P2b | inline | ~25K | coordinator |
| 2026-12-09 | M4-P2c: step cost follow-up (wip/06-p2b 1520de8; the adapter's forwarding, -5.7 percent more; an uninitialised read on provider copy found and fixed) | module-writer (opus), fresh | 180K | 51 calls |
| 2026-12-09 | M4 re-review: P2c (accept) | Fable review, resumed | ~28K | about 6 calls |
| 2026-12-09 | M4-X1a: the gantry on the milestone 4 physics (wip/06-x1 9ca752c; at its call cap; G15 pass to fail through the hang point's move) | module-writer (opus), worktree | 448K | 153 calls |
| 2026-12-09 | Landing 7 assembly on wip/06-land7 (4f1130b): P2b, P2c; local verification | inline | ~10K | coordinator |
| 2026-12-09 | M4 review: X1a (accept with fixes, three majors) | Fable review (general-purpose) | 191K | 23 calls |
| 2026-12-09 | Landing 6 on the round branch (589f5cd): E13, M1, A3; queue | inline | ~10K | coordinator |
| 2026-12-09 | M4-X1a2: gantry fix round (wip/06-x1 d684cf5; one evaluation start for every case; G15 no engine jump, target from the chain's own solution) | module-writer (opus), fresh | 348K | 132 calls |
| 2026-12-09 | M4 re-review: X1a2 (accept with fixes; the carried couple's bias found) | Fable review, resumed | ~32K | 6 calls |
| 2026-12-09 | Landing 7 on the round branch: P2b, P2c; queue | inline | ~8K | coordinator |
| 2026-12-09 | M4-E16: the carried couple's share on a lumped member (wip/06-e16 1d2a970) | module-writer (opus), worktree | 413K | 145 calls |
| 2026-12-09 | M4 review: E16 (accept with fixes; integrity clean samples, adapter line) | Fable review (general-purpose) | 134K | 18 calls |
| 2026-12-09 | M4-E16b: the couple's share in integrity and the adapter line (wip/06-e16 ce2d8d9) | module-writer (opus), fresh | 403K | 110 calls |
| 2026-12-09 | M4 re-review: E16b (accept; two records for X1b) | Fable review, resumed | ~30K | 7 calls |
| 2026-12-09 | M4-X1b: the gantry's baseline regeneration (wip/06-x1 245caa7; G15 on the continuum, mirror case, ACC-045 converted, 30 entries moved, no status change) | module-writer (opus), fresh | 359K | 144 calls |
| 2026-12-09 | Landing 8 assembly on wip/06-land8 (df7687b): E16, E16b; local verification; X1 merge (2d3fc81) | inline | ~10K | coordinator |
| 2026-12-09 | M4 invariant audit: X1 series (X1a, X1a2, X1b; no blocker or major; one R-18 minor, checked by the coordinator: only the perturbed-run text of ruling 62 changed, no tolerance moved) | invariant-auditor (sonnet) | 44K | 6 calls |
| 2026-12-09 | M4 review: X1b (accept with fixes: the first-order node term unstated, ACC-045's seed leg; coordinator fixed both in the spec, 3b34e62) | Fable review, resumed | ~28K | 6 calls |
| 2026-12-10 | Landing 9 verification on wip/06-x1: three stale unit expectations fixed (ffd5514), X1b review fixes (3b34e62), evidence table draft | inline | ~15K | coordinator |
| 2026-12-10 | Round 6 gate: reference tier read from CI on ffd5514 (no miss; CI prints no values, a local labelled run follows) | reference-validator (sonnet) | 41K | 10 calls |
| 2026-12-10 | Round 6 gate: invariant audit of the round (bea459b..b6b98c7; no blocker, two minors) | invariant-auditor (opus) | 105K | 19 calls |
| 2026-12-10 | Round 6 gate: local labelled reference run for printed values (73 of 73, Python 168); gate inputs | inline | ~15K | coordinator |
| 2026-12-10 | Round 6 gate review (pass with owner confirmations; three doc fixes before the PR, applied by the coordinator) | Fable review (general-purpose) | 174K | 28 calls |
| 2026-12-10 | Round 6 close: CLAUDE.md sweep (17 files, 192.0K to 191.4K characters; 12 HISTORY.md files created or extended) | docs-indexer (haiku) | 164K | 26 calls |
| 2026-12-10 | Round 6 close: cost rows archived, section indexes refreshed (158 of 399 rows stale, every one fixed), queue gate report and Next, CI check | inline | ~30K | coordinator |

## Round 7 (milestone 4, second round), 2026-12-12 to 2026-12-13: 111 rows, about 15.1M tokens

Against the plan's 5M to 10M (central 7M): above the ceiling, mainly the E12 line carried from round 6 (about 4.0M over 28 rows: fix rounds 4 and 5, E12b2, E12b2b, E12c and its fix round), the K4 line (about 2.3M against a 220K to 300K brief: K4b, K4c and K4d found by review) and the R1 line (about 1.95M against 220K to 300K: R1b, R1c). Runs far above their peers (dispatch table in the root `CLAUDE.md`; round 7 writer median 317K, 197K to 489K): K2b 489K / 139 calls (an integration brief at the cap), E12b2 fix 448K / 141, E12c 428K / 182 (past the 150-call cap); resumed re-reviews of probe-heavy transcripts 200K to 237K against 107K to 138K for fresh narrow ones.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-12 | Owner answers recorded, round 7 cut, wave 1 briefs `round-07/m4-e12b-fix4.md`, `m4-k1.md`, `m4-r1.md` | inline | ~90K | ADRs, queue, milestones |
| 2026-12-12 | K1 serial bus vocabulary (`m4-k1.md`, b572fb8) | schema-author | 309K | 74 calls |
| 2026-12-12 | K2 brief (`round-07/m4-k2.md`) | inline | ~25K | bus oracles checked by script |
| 2026-12-12 | R1 STM32 H7 chip and target build (`m4-r1.md`, eab5631, ddd3001) | firmware-builder (Opus) | 317K | 88 calls |
| 2026-12-12 | R1 review brief (`round-07/review-m4-r1.md`) | inline | ~10K | |
| 2026-12-12 | R1 stage review (`review-m4-r1.md`): accept with fixes | Fable review | 180K | 25 calls |
| 2026-12-12 | R1 invariant audit: no finding | invariant-auditor (Sonnet) | 38K | 5 calls |
| 2026-12-12 | R1 fix round on resume (7f1c8c9) | firmware-builder (Opus) | 358K | 13 calls; resumed on an 88-call transcript |
| 2026-12-12 | R1 re-review on resume: accept | Fable review | 203K | 4 calls; resumed |
| 2026-12-12 | E12b fix round 4 (`m4-e12b-fix4.md`; 238a815 merge, d37299c) | module-writer | 287K | 85 calls |
| 2026-12-12 | E12b fix 3 and 4 review brief (`round-07/review-m4-e12b-fix34.md`) | inline | ~8K | fresh reviewer per the resume lesson |
| 2026-12-12 | E12b fix 3 and 4 review: accept with fixes (two majors in fix 3) | Fable review | 238K | 30 calls |
| 2026-12-12 | E12b series invariant audit: three minors | invariant-auditor (Sonnet) | 72K | 16 calls |
| 2026-12-12 | E12b fix 5 brief (`round-07/m4-e12b-fix5.md`) | inline | ~10K | fresh writer per the resume lesson |
| 2026-12-12 | K2 buses, board interface 3.0, native shim (`m4-k2.md`; 05a7c2c, c19ae4f) | module-writer | 381K | 120 calls; cap reached, handoff to K2b |
| 2026-12-12 | K2b brief (`round-07/m4-k2b.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | E12b fix round 5 (`m4-e12b-fix5.md`, b5613bd) | module-writer (fresh) | 217K | 56 calls |
| 2026-12-12 | Landing 1 (round 7): R1's stub file lint fix on the integration head | inline | ~5K | |
| 2026-12-12 | E12b fix 5 re-review, fresh and narrow: accept | Fable review | 107K | 15 calls (a resumed re-review cost 203K for 4) |
| 2026-12-12 | Landing 2 (round 7) built on landing 1: E12b merged, local lint set clean | inline | ~5K | |
| 2026-12-12 | E12b2 brief (`round-07/m4-e12b2.md`) | inline | ~20K | ADR 0017 rows read |
| 2026-12-12 | R1b brief (`round-07/m4-r1b.md`) | inline | ~10K | |
| 2026-12-12 | R1b H7 board layer on header 3.0 (`m4-r1b.md`, c49f19a) | firmware-builder (Opus) | 308K | 73 calls |
| 2026-12-12 | K2b buses wired, serial IMU, faults (`m4-k2b.md`; 63e687e, 9054473) | module-writer (fresh) | 489K | 139 calls |
| 2026-12-12 | K1/K2/K2b group review brief, K3 brief (`review-m4-k1-k2.md`, `m4-k3.md`), K3 worktree merge | inline | ~20K | |
| 2026-12-12 | K1/K2/K2b group review: accept with fixes (two majors) | Fable review | 245K | 47 calls |
| 2026-12-12 | K1/K2/K2b invariant audit: no finding | invariant-auditor (Sonnet) | 47K | 8 calls |
| 2026-12-12 | K2c brief (`round-07/m4-k2c.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | K2c review fixes (`m4-k2c.md`, f921bb6) | module-writer (fresh) | 302K | 97 calls |
| 2026-12-12 | K2c re-review, fresh and narrow: accept | Fable review | 138K | 20 calls; the build lock held by E12b2's sanitizer build |
| 2026-12-12 | Landing 3 built (K group), H7 build fails without R1b; R1b review brief (`review-m4-r1b.md`) | inline | ~15K | |
| 2026-12-12 | R1b review: accept with fixes, one blocker (the preset image over its tick bound) | Fable review | 179K | 26 calls |
| 2026-12-12 | R1c brief (`round-07/m4-r1c.md`), worktree from landing 3 + R1b | inline | ~15K | |
| 2026-12-12 | R1c review fixes (`m4-r1c.md`, d758bf9) | firmware-builder (fresh, Opus) | 197K | 36 calls |
| 2026-12-12 | R1c re-review, fresh and narrow: accept | Fable review | 111K | 10 calls |
| 2026-12-12 | K3 gantry on the buses, items 1 to 4 and 6 (`m4-k3.md`, c6cd0b1) | firmware-builder (Opus) | 387K | 134 calls |
| 2026-12-12 | E12b2 Parts A and B, drag and ropes on the tier (`m4-e12b2.md`, 1df7841) | module-writer | 437K | 124 calls; cap, handoff |
| 2026-12-12 | K3 merge of landing 3; briefs K3b, E12b2b | inline | ~15K | |
| 2026-12-12 | R2 brief (`round-07/m4-r2.md`), ADR 0019 decisions read | inline | ~30K | |
| 2026-12-12 | E12b2b Parts C and D, loss and carried joints on the tier (`m4-e12b2b.md`; 4736355, c7f3789) | module-writer (fresh) | 439K | 123 calls; D3 handed off |
| 2026-12-12 | E12b2 review brief (`round-07/review-m4-e12b2.md`) | inline | ~8K | |
| 2026-12-12 | E12b2 review: accept with fixes; blocker, the oblique rope transition | Fable review | 249K | 33 calls |
| 2026-12-12 | E12b2 invariant audit: two minors | invariant-auditor (Sonnet) | 64K | 12 calls |
| 2026-12-12 | E12b2 fix brief (`round-07/m4-e12b2-fix.md`) | inline | ~12K | fresh writer |
| 2026-12-12 | R2 Renode runtime Parts A and B (`m4-r2.md`; b6832a4, 851c285) | module-writer | 384K | 130 calls; cap, handoff; ~50 min waiting on the build lock |
| 2026-12-12 | R2b brief (`round-07/m4-r2b.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | K3b gantry baseline on the buses, run-twice with corruption (`m4-k3b.md`, 0e53e04) | module-writer (fresh) | 227K | 100 calls; acceptance at -n 2 after -n 4 was killed for memory |
| 2026-12-12 | K3 review brief (`round-07/review-m4-k3.md`) | inline | ~8K | |
| 2026-12-12 | K3 and K3b review: accept with fixes (two majors predating K3) | Fable review | 203K | 49 calls |
| 2026-12-12 | K3 and K3b invariant audit: one style minor | invariant-auditor (Sonnet) | 43K | 7 calls |
| 2026-12-12 | K3c brief (`round-07/m4-k3c.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | E12b2 fix round (`m4-e12b2-fix.md`; 219d66f to 6b7a5fc, f334a61 traceability by the coordinator) | module-writer (fresh) | 448K | 141 calls |
| 2026-12-12 | K3c review fixes (`m4-k3c.md`; a9d6820, 2e5859e, 8a308d3) | module-writer (fresh) | 208K | 100 calls |
| 2026-12-12 | K3c re-review, fresh and narrow: accept | Fable review | 109K | 8 calls |
| 2026-12-12 | Landing 4 built (K3 group), local lint set and firmware clean | inline | ~5K | |
| 2026-12-12 | K4 brief (`round-07/m4-k4.md`): the settle-time prediction derived | inline | ~12K | |
| 2026-12-12 | E12b2 fix re-review, fresh and narrow: accept with two spec corrections | Fable review | 207K | 33 calls |
| 2026-12-12 | E12b2 re-review wording (ea67f0e: U37, U36), landing 5 built on landing 4 | inline | ~10K | |
| 2026-12-12 | R2b client patch and pin map (`m4-r2b.md`; 4a82d5e, 9fa4c82, e0bc414) | module-writer (fresh) | 383K | 148 calls; cap |
| 2026-12-12 | R2c brief, R2 review brief, R2 branch merge of landing 4 | inline | ~15K | |
| 2026-12-12 | Landing 5: Windows C4459 fix (bc0c6d8) | inline | ~5K | MSVC flags a parameter hiding a global; g++ and clang do not |
| 2026-12-12 | R2 Parts A to C review: accept with fixes (three majors folded into R2c) | Fable review | 247K | 46 calls |
| 2026-12-12 | K4 anti-sway policy (`m4-k4.md`; 747d318, 8f58383, 55cd45a) | firmware-builder (Opus) | 417K | 124 calls |
| 2026-12-12 | K4 review brief (`round-07/review-m4-k4.md`) | inline | ~8K | |
| 2026-12-12 | K4 invariant audit: one minor | invariant-auditor (Sonnet) | 59K | 10 calls |
| 2026-12-12 | R2c encoder wrap, Part D, review fixes, Part E in part (`m4-r2c.md`; 67293b6, f6f2fea, 86fcb2e) | module-writer (fresh) | 373K | 149 calls; cap |
| 2026-12-12 | R2d brief (`round-07/m4-r2d.md`) | inline | ~8K | fresh writer |
| 2026-12-12 | K4 review: accept with fixes, four majors | Fable review | 238K | 41 calls |
| 2026-12-12 | K4b brief (`round-07/m4-k4b.md`) | inline | ~10K | fresh writer |
| 2026-12-12 | E12c brief (`round-07/m4-e12c.md`) | inline | ~10K | |
| 2026-12-12 | R2d the gantry emulated, CTL-022, CTL-015 (`m4-r2d.md`; 98cedb3, 6dd3fde) | module-writer (fresh) | 390K | 212 calls; past the 150 cap |
| 2026-12-12 | R2c and R2d review brief (`round-07/review-m4-r2cd.md`) | inline | ~8K | |
| 2026-12-12 | R2c and R2d review: accept with fixes (three texts) | Fable review | 220K | 49 calls |
| 2026-12-12 | R2 series invariant audit: no finding | invariant-auditor (Sonnet) | 36K | 5 calls |
| 2026-12-12 | Landing 6 built (R2 to R2d) with the review's three fixes (8062f3c) | inline | ~15K | |
| 2026-12-12 | R3 brief (`round-07/m4-r3.md`) | inline | ~8K | |
| 2026-12-12 | K4b review fixes (`m4-k4b.md`; 9359f2c, d74d380) | firmware-builder (fresh, Opus) | 332K | 122 calls |
| 2026-12-12 | K4b re-review: accept with fixes, one new major (the policy never rests) | Fable review | 174K | 24 calls |
| 2026-12-12 | K4c brief (`round-07/m4-k4c.md`) | inline | ~8K | fresh writer |
| 2026-12-12 | R3: emulated mode in CI, client patch 0002, the R2 reviews' R3 items (78b0a5c) | module-writer (Opus) | 286K | 112 calls |
| 2026-12-12 | R3 review brief (`round-07/review-m4-r3.md`) | inline | ~6K | |
| 2026-12-12 | Landing 6 CI fix (clang job's C compiler; MSVC C4702) and landing 7 built (2dc6874) | inline | ~25K | |
| 2026-12-12 | R3 review: accept with one fix (the mode check), four low | Fable review | 168K | 39 calls |
| 2026-12-12 | E12c: the tier selectable per run, approximation lines, cases on the tier (aef95b8, cb8e4eb) | module-writer (Opus) | 428K | 182 calls |
| 2026-12-12 | E12c review brief (`round-07/review-m4-e12c.md`) | inline | ~6K | |
| 2026-12-12 | E12c invariant audit: two minor | invariant-auditor (Sonnet) | 41K | 9 calls |
| 2026-12-12 | R3b brief (`round-07/m4-r3b.md`) | inline | ~8K | fresh writer |
| 2026-12-12 | K4c: the policy at rest (the payload pitch notch), the minors, the baseline (76c4cba..ab1149f) | firmware-builder (fresh, Opus) | 293K | 85 calls |
| 2026-12-12 | K4c re-review (resumed): accept, two rulings | Fable review | 237K | 18 calls; resume of a probe-heavy transcript |
| 2026-12-12 | Landing 8 built (K4 series on landing 6; README and baseline conflicts) | inline | ~20K | |
| 2026-12-12 | K4b and K4c invariant audit: no finding | invariant-auditor (Sonnet) | 39K | 8 calls |
| 2026-12-12 | E12c review: accept with fixes (sanitizer build, four untested behaviours) | Fable review | 232K | 70 calls |
| 2026-12-12 | E12c fix brief (`round-07/m4-e12c-fix.md`) | inline | ~8K | fresh writer |
| 2026-12-12 | R3b: the R3 review's fixes (8cbac2e) | module-writer (fresh, Opus) | 224K | 56 calls |
| 2026-12-12 | R3b close-test fix (48a56c5), landing 7 rebuilt (c41e8cf) | inline | ~10K | |
| 2026-12-13 | R3b re-review (resumed): accept | Fable review | 200K | 14 calls |
| 2026-12-13 | E12c fix round (693bb49, af17096) | module-writer (fresh, Opus) | 263K | 93 calls |
| 2026-12-13 | E12c stale texts (c2703a8), landing 8 MSVC include fix (9585e52), re-review brief | inline | ~15K | |
| 2026-12-13 | E12c fix re-review: accept | Fable review | 126K | 22 calls |
| 2026-12-13 | Landing 9 built (landing 8 and E12c on the round head; two text fixes) | inline | ~10K | |
| 2026-12-13 | Landing 9 renode failure diagnosed (G3 TICK_OVER_BOUND), K4d brief (`round-07/m4-k4d.md`), disk cleanup | inline | ~25K | |
| 2026-12-13 | Milestone 5 draft plan (plan-brief, in chat) | inline | ~30K | |
| 2026-12-13 | K4d: the gantry tick within 80 % of the H7's T/10 (0488ce2) | firmware-builder (fresh, Opus) | 299K | 107 calls |
| 2026-12-13 | K4d review brief, landing 9 fast-forwarded | inline | ~6K | |
| 2026-12-13 | K4d review: accept, six low | Fable review | 137K | 20 calls |
| 2026-12-13 | Landing 9 merged (ab1a629), gate briefs filled | inline | ~5K | |
| 2026-12-13 | Gate: reference tier from CI (no miss) | reference-validator (Sonnet) | 51K | 13 calls |
| 2026-12-13 | Gate: invariant audit (one docs blocker, F1, recorded as ruling 33) | invariant-auditor (Opus) | 57K | 19 calls |
| 2026-12-13 | Milestone 4 gate review: pass with owner confirmations | Fable review | 140K | 32 calls |
| 2026-12-13 | Round 7 close: CLAUDE.md sweep (12 files, 172.4K to 172.0K characters; 117 of 333 index rows fixed; brief labels removed; no history moved) | docs-indexer (haiku) | 143K | 19 calls |
| 2026-12-13 | Round 7 close: gate report, ADR 0017 and 0019 amendments, milestones row, root CLAUDE.md, sweep fixes, cost archive | inline | ~60K | coordinator |

## Round 8 (milestone 5), 2026-12-18: 82 rows, about 8.6M tokens

Against the plan's 4M to 9M (central 5.6M): about 1.5 times the central, inside the high bound. Largest lines: E17 with
E17b about 1.7M (verification split into E17c and E17d, the arm-found static start and reader fixes, the digest
chase), K5 about 1.3M (K5c took the arm's emulated failure), G1 about 1.0M (unplanned library gap). Runs far above
their peers: none past round 7's writer range (197K-489K); the overrun is in the number of fresh hand-offs.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-18 | Round 7 close merged (30bddfa), PR #9, round 8 cut, briefs `m5-a0.md`, `m5-c1.md`, `m5-k5.md` | inline | ~70K | ~40 calls |
| 2026-12-18 | M5-A0 arm study, `report-a0.md` | general-purpose (Opus) | 223K | 56 calls |
| 2026-12-18 | M5-C1 STEP import, `wip/08-c1` 1ec7555, 0bac1c6 | module-writer (Opus) | 312K | 110 calls |
| 2026-12-18 | G1 brief `m5-g1.md`, PR #9 merge wait, C1 review brief `review-m5-c1.md` | inline | ~35K | ~20 calls |
| 2026-12-18 | M5-G1 gear and angle switch (stopped at checkpoint), `wip/08-g1` e9ae0c4 | module-writer (Opus) | 336K | 117 calls |
| 2026-12-18 | Review of M5-C1, `review-m5-c1.md` | general-purpose (Fable) | 183K | 18 calls |
| 2026-12-18 | Audit of M5-C1 | invariant-auditor (Sonnet) | 36K | 6 calls |
| 2026-12-18 | Briefs `m5-g1b.md`, `m5-c1b.md`, ruling 9 | inline | ~25K | ~10 calls |
| 2026-12-18 | M5-G1b gear and switch oracles, `wip/08-g1` 3689d2f | module-writer (Opus) | 256K | 77 calls |
| 2026-12-18 | G1 review brief `review-m5-g1.md` | inline | ~10K | ~5 calls |
| 2026-12-18 | Audit of M5-G1 and G1b | invariant-auditor (Sonnet) | 36K | 4 calls |
| 2026-12-18 | M5-C1b review fixes and ruling 9, `wip/08-c1` c26d2e0 | module-writer (Opus) | 260K | 76 calls |
| 2026-12-18 | PR #9 merge, main into round 8, re-review brief `rereview-m5-c1b.md` | inline | ~15K | ~8 calls |
| 2026-12-18 | Review of M5-G1 and G1b, `review-m5-g1.md` | general-purpose (Fable) | 181K | 33 calls |
| 2026-12-18 | Re-review of M5-C1b, `rereview-m5-c1b.md` | general-purpose (Fable) | 133K | 22 calls |
| 2026-12-18 | Brief `m5-e17.md`, rulings 10 and 11, fix rounds sent | inline | ~30K | ~12 calls |
| 2026-12-18 | M5-G1 fix round on resume, `wip/08-g1` 80c92c1 | module-writer (Opus) | 51K | 34 calls |
| 2026-12-18 | Re-review of M5-G1 fix round, `rereview-m5-g1.md` | general-purpose (Fable) | 137K | 11 calls |
| 2026-12-18 | M5-C1b fix round on resume (rulings 10, 11), `wip/08-c1` a5403c2 | module-writer (Opus) | 38K | 17 calls |
| 2026-12-18 | Landing 1 (G1) local checks and push, brief `m5-a1.md` | inline | ~30K | ~15 calls |
| 2026-12-18 | Re-review follow-ups of M5-C1b (resumed twice) | general-purpose (Fable) | 24K | 5 calls |
| 2026-12-18 | M5-C1b last tests on resume, `wip/08-c1` 1c7bd73 | module-writer (Opus) | 6K | 4 calls |
| 2026-12-18 | Landing 2 (C1) merge, conflict, checks | inline | ~20K | ~10 calls |
| 2026-12-18 | M5-K5 firmware and emulated carry, `wip/08-k5` 87568e7 | firmware-builder (Opus) | 259K | 99 calls |
| 2026-12-18 | Review of M5-K5, `review-m5-k5.md` | general-purpose (Fable) | 178K | 32 calls |
| 2026-12-18 | Audit of M5-K5 | invariant-auditor (Sonnet) | 40K | 6 calls |
| 2026-12-18 | Brief `m5-k5b.md`, E17 dispatch | inline | ~15K | ~6 calls |
| 2026-12-18 | M5-A1 the arm's design and firmware, `wip/08-a1` eca656c | firmware-builder (Opus) | 374K | 99 calls |
| 2026-12-18 | Review of M5-A1, `review-m5-a1.md` | general-purpose (Fable) | 226K | 35 calls |
| 2026-12-18 | Audit of M5-A1 | invariant-auditor (Sonnet) | 32K | 5 calls |
| 2026-12-18 | Landing 2 Windows fixture fix, brief `m5-a1b.md`, ruling 12 | inline | ~25K | ~12 calls |
| 2026-12-18 | M5-K5b review fixes, `wip/08-k5` 416e32e | firmware-builder (Opus) | 173K | 52 calls |
| 2026-12-18 | Re-review of M5-K5b, `rereview-m5-k5b.md` | general-purpose (Fable) | 119K | 13 calls |
| 2026-12-18 | Landing 3 (K5) merge, three conflicts | inline | ~20K | ~8 calls |
| 2026-12-18 | M5-A1b arm review fixes, `wip/08-a1` 0085797 | firmware-builder (Opus) | 250K | 47 calls |
| 2026-12-18 | Re-review of M5-A1b, `rereview-m5-a1b.md` | general-purpose (Fable) | 157K | 20 calls |
| 2026-12-18 | Landing 4 staged, briefs `m5-a2.md`, rulings 13, A2 dispatch | inline | ~30K | ~12 calls |
| 2026-12-18 | M5-A1b last round on resume (ruling 13, FW-070), `wip/08-a1` cde9787 | firmware-builder (Opus) | 46K | 16 calls |
| 2026-12-18 | Re-check of A1b's last round (resumed) | general-purpose (Fable) | 26K | 7 calls |
| 2026-12-18 | Landings 1 and 2 merged, landing 4 built and pushed | inline | ~20K | ~10 calls |
| 2026-12-18 | M5-A2 the arm's cases, references, baseline, ACC-044, `wip/08-a2` d5b5d2d, b9e66c3 | module-writer (Opus) | 334K | 113 calls |
| 2026-12-18 | Brief `m5-d1.md`, A2 review brief | inline | ~15K | ~6 calls |
| 2026-12-18 | M5-D1 ADR 0020, Decisions log rows 56 and 57, `wip/08-d1` 86a1dc3 | general-purpose (Opus) | 175K | 36 calls |
| 2026-12-18 | Audit of M5-A2 | invariant-auditor (Sonnet) | 37K | 4 calls |
| 2026-12-18 | Brief `m5-k5c.md` | inline | ~12K | ~5 calls |
| 2026-12-18 | Review of M5-A2, `review-m5-a2.md` | general-purpose (Fable) | 200K | 38 calls |
| 2026-12-18 | Brief `m5-a2b.md`, ruling 14, F4 to K5c | inline | ~15K | ~5 calls |
| 2026-12-18 | M5-E17 engine carry (U37, INV-022, m_eff), `wip/08-e17` 50275d6 | module-writer (Opus) | 319K | 113 calls |
| 2026-12-18 | M5-K5c the arm emulated, the lows, `wip/08-k5c` a5af80c | firmware-builder (Opus) | 254K | 83 calls |
| 2026-12-18 | Brief `m5-e17c.md`, landing 3 merge, K5c review brief | inline | ~20K | ~8 calls |
| 2026-12-18 | M5-A2b arm suite fixes (ruling 14), `wip/08-a2` f5af905 | module-writer (Opus) | 220K | 65 calls |
| 2026-12-18 | Audit of M5-K5c | invariant-auditor (Sonnet) | 41K | 7 calls |
| 2026-12-18 | Re-review of M5-A2b, `rereview-m5-a2b.md` | general-purpose (Fable) | 154K | 17 calls |
| 2026-12-18 | Review of M5-K5c, `review-m5-k5c.md` | general-purpose (Fable) | 169K | 26 calls |
| 2026-12-18 | Brief `m5-e17b.md`, landing 4 merge, landing 5 build and text fixes | inline | ~35K | ~15 calls |
| 2026-12-18 | M5-E17c E17's verification, `wip/08-e17` 3cf0546 (sanitizer pending in its driver) | module-writer (Opus) | 178K | 67 calls |
| 2026-12-18 | Audit of M5-E17 and E17c | invariant-auditor (Sonnet) | 38K | 6 calls |
| 2026-12-18 | M5-K5c fix round on resume, `wip/08-k5c` 071923a | firmware-builder (Opus) | 27K | 17 calls |
| 2026-12-18 | Re-check of K5c's fix round (resumed) | general-purpose (Fable) | 14K | 3 calls |
| 2026-12-18 | M5-E17c follow-up (clang-tidy fixes, ec41f18) | module-writer (Opus) | 8K | 8 calls |
| 2026-12-18 | Landing 6 (K5c) merge and conflict, E17 review brief, E17 push for the Windows digest | inline | ~25K | ~12 calls |
| 2026-12-18 | Review of M5-E17 and E17c, `review-m5-e17.md` | general-purpose (Fable) | 201K | 35 calls |
| 2026-12-18 | Brief `m5-e17d.md`, ruling 15, the Windows digests read | inline | ~15K | ~5 calls |
| 2026-12-18 | M5-E17d E17 review fixes, `wip/08-e17` 09ed769 | module-writer (Opus) | 218K | 68 calls |
| 2026-12-18 | Landing 7 (E17) build and push, re-review brief | inline | ~15K | ~6 calls |
| 2026-12-18 | Re-review of M5-E17d, `rereview-m5-e17d.md` | general-purpose (Fable) | 118K | 15 calls |
| 2026-12-18 | M5-E17b static start, reader, reference gaps, `wip/08-e17b` f8f3935, 4afcab0 | module-writer (Opus) | 348K | 103 calls |
| 2026-12-18 | Gate briefs, landing 5 merge, E17b review brief | inline | ~25K | ~8 calls |
| 2026-12-18 | Audit of M5-E17b | invariant-auditor (Sonnet) | 37K | 8 calls |
| 2026-12-18 | M5-E17c's sanitizer chain read (780 of 780, reference 17 of 17) | module-writer (Opus) | 2K | 2 calls |
| 2026-12-18 | Review of M5-E17b, `review-m5-e17b.md` | general-purpose (Fable) | 211K | 45 calls |
| 2026-12-18 | Landing 7 Windows digest diagnosis, three bisect branches | inline | ~20K | ~10 calls |
| 2026-12-18 | M5-E17b fix round on resume (text, CI prints), `wip/08-e17b` 816d072 | module-writer (Opus) | 13K | 7 calls |
| 2026-12-18 | M5-E17d ruling 16 change on resume, `wip/08-e17` 2c049ba | module-writer (Opus) | 16K | 11 calls |
| 2026-12-18 | Windows digest re-run and diagnosis, landing 8 build and push | inline | ~25K | ~12 calls |
| 2026-12-18 | Landing 8 failures diagnosed (OpenBLAS kernels), ruling 17, the unit test converted | inline | ~35K | ~15 calls |
| 2026-12-18 | Gate reference tier, `gate-reference-validator.md` | reference-validator (Sonnet) | 60K | 17 calls |
| 2026-12-18 | Gate invariant audit, `gate-invariant-audit.md` | invariant-auditor (Opus) | 87K | 22 calls |
| 2026-12-18 | Landing 8 merge, gate briefs filled, worktrees removed | inline | ~15K | ~8 calls |
| 2026-12-18 | Gate review (Fable), `review-round8-gate.md` | general-purpose (Fable) | 145K | 24 calls |
| 2026-12-18 | Round close: ADR 0017 amendment, milestones, root CLAUDE.md, ACC-044 stub, README and acc.md fixes | inline | ~45K | ~25 calls |
| 2026-12-18 | Round close sweep, 16 contract files (history to HISTORY.md, indexes) | docs-indexer (Haiku) | 180K | 27 calls |

## Round 9 (milestone 6), 2026-12-19 to 2026-12-22: 31 rows, about 3.8M tokens

Against the plan's 2.8M to 6M (central 3.6M): about 1.1 times the central; one fix round's tokens not known. Unplanned: M6-D2
and its review (411K), from the gate audit. Runs above their peers: the Opus gate audit 199K against 57K to 105K; S1's
writer 110 calls on a cap of 80.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-19 | PR #10 merged, round 9 plan draft `docs/briefs/round-09/plan.md`, rulings list | inline | ~25K | ~10 calls |
| 2026-12-22 | Round 9 start: owner's answer recorded, round cut, wave 1 briefs (`m6-d1.md`, `m6-h1.md`, `m6-s1.md`) | inline | ~70K | ~30 calls |
| 2026-12-22 | M6-S1 writer (9fdb791 on `wip/09-s1`) | module-writer | 247K | 110 calls (cap 80) |
| 2026-12-22 | M6-S1 invariant audit (no finding) | invariant-auditor (Sonnet) | 46K | 9 calls |
| 2026-12-22 | M6-S1 stage review `review-m6-s1.md` | general-purpose (Fable) | 181K | 26 calls |
| 2026-12-22 | M6-H1 writer (b962a13 on `wip/09-h1`) | firmware-builder (Opus) | 203K | 66 calls |
| 2026-12-22 | M6-S1 fix round (79b17e6), on resume | module-writer | 22K | 14 calls |
| 2026-12-22 | M6-H1 invariant audit (one minor: a stale contract row) | invariant-auditor (Sonnet) | 40K | 6 calls |
| 2026-12-22 | M6-H1 stage review `review-m6-h1.md` | general-purpose (Fable) | 192K | 29 calls |
| 2026-12-22 | M6-H1 fix round (86a1035), on resume | firmware-builder (Opus) | 53K | 7 calls |
| 2026-12-22 | M6-H1 narrow re-check (accept), on resume | general-purpose (Fable) | 24K | 6 calls |
| 2026-12-22 | Reviews, landings 1 and 2, ADR 0020 amendment, wave 2 briefs (`m6-f1.md`, `m6-r1.md`) | inline | ~90K | ~25 calls |
| 2026-12-22 | M6-D1 writer (8e03404, 6963873 on `wip/09-d1`) | module-writer | 285K | 88 calls |
| 2026-12-22 | M6-D1 invariant audit (one minor: the root suite row) | invariant-auditor (Sonnet) | 47K | 8 calls |
| 2026-12-22 | M6-D1 stage review `review-m6-d1.md` | general-purpose (Fable) | 186K | 36 calls |
| 2026-12-22 | M6-R1 (eb42400 on `wip/09-r1`, `report-r1.md`) | general-purpose (Sonnet) | 114K | 27 calls |
| 2026-12-22 | M6-D1 fix round (c24bf7a), on resume | module-writer | 60K | 34 calls |
| 2026-12-22 | M6-D1 narrow re-check (accept), on resume | general-purpose (Fable) | 23K | 6 calls |
| 2026-12-22 | M6-F1 writer (054b52f, d1d6967 on `wip/09-f1`) | firmware-builder (Opus) | 307K | 59 calls |
| 2026-12-22 | M6-F1 invariant audit (no finding) | invariant-auditor (Sonnet) | 35K | 7 calls |
| 2026-12-22 | M6-F1 stage review `review-m6-f1.md` | general-purpose (Fable) | 176K | 28 calls |
| 2026-12-22 | M6-F1 probe (`home` at 10 ms, G2 to G4), on resume | firmware-builder (Opus) | 22K | 7 calls |
| 2026-12-22 | M6-F1 fix round (dacae12), on resume | firmware-builder (Opus) | not known (the agent's counter reset, 329K to 169K) | 21 calls |
| 2026-12-22 | Gate reference validator, round 9 | reference-validator (Sonnet) | 86K | 16 calls |
| 2026-12-22 | Gate invariant audit, round 9 (whole round) | invariant-auditor (Opus) | 199K | 20 calls |
| 2026-12-22 | M6-D2 writer (3df48e7, 612f808, ae451ec on `wip/09-d2`) | module-writer (Opus) | 177K | 54 calls |
| 2026-12-22 | M6-D2 stage review: accept with fixes | general-purpose (Fable) | 179K | 25 calls |
| 2026-12-22 | M6-D2 fix round on resume (baed720) | module-writer (Opus) | 55K | 10 calls |
| 2026-12-22 | Milestone 6 gate review: pass with owner confirmations (`/home/user/scratch-09-gate/gate-review.md`) | general-purpose (Fable) | 185K | 35 calls |
| 2026-12-22 | Round 9 contract sweep (`wip/09-sweep`, 2469239) | docs-indexer (Haiku) | 142K | 19 calls |
| 2026-12-22 | Landings 3 to 6, the CTL-015 ruling applied, briefs M6-D2 and the gate's, gate report and close | inline | ~350K | estimate, ~120 calls |

## Round 10 (milestone 7), 2026-12-23: 45 rows, about 7.2M tokens

Against the plan's 3.2M to 6M (central 4.2M): 1.7 times the central. The rows sum to about 8.3M, because a resumed agent's row
is its whole transcript: the increments were L1's fix round 99K, V2's 107K, V4's 163K, B1's 35K, landing 1's re-check with V4's
review 126K (V3's two fix rounds not known). Above the plan: reviews (median 252K against 181K), Sonnet audits (96K against
43K), and V5, V6 and B1's second review, unplanned.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-23 | Round 10 plan, wave 1 and 2 briefs, dispatch | inline | ~120K | `docs/briefs/round-10/` |
| 2026-12-23 | M7-V1 CPU level (REC-029), accepted tolerances named | inline | ~130K | f4c6964 |
| 2026-12-23 | M7-L1 closed loops in a design file | module-writer | 180K | 80 calls; 764b470 |
| 2026-12-23 | M7-V3 firmware and kernel rows | firmware-builder | 354K | 55 calls; 3230f5d |
| 2026-12-23 | M7-L1 stage review | general-purpose (Fable) | 201K | 30 calls; accept with fixes |
| 2026-12-23 | M7-L1 invariant audit | invariant-auditor | 81K | 14 calls; 0 blockers, 1 major (load case export silent on the closing pin) |
| 2026-12-23 | M7-V2 invariant rows | module-writer | 207K | 80 calls; ab294f4; INV-003 and INV-006 do not hold (V5) |
| 2026-12-23 | M7-V3 fix round (FW-006, KER-016, KER-023) | firmware-builder | 236K | 81 calls in all; b10d9ec |
| 2026-12-23 | Landing 1 (V1 to V3) assembled, V5 brief, review briefs | inline | ~45K | `wip/10-land1` ee499ba |
| 2026-12-23 | Landing 1 invariant audit | invariant-auditor | 144K | 23 calls; 0 blockers, 0 major, 2 minor; far above its peers (43K): 4,300-line diff of tests |
| 2026-12-23 | M7-L1 fix round (review and audit) | module-writer | 279K | 103 calls in all; dfeb361 |
| 2026-12-23 | M7-V4 library and data rows | module-writer | 197K | 77 calls; 7d892ed; LIB-006, LIB-008, LIB-021 do not hold in full |
| 2026-12-23 | Landing 2 (L1, V4) assembled, V6 and S1 briefs | inline | ~35K | `wip/10-land2` 6dd42d9 |
| 2026-12-23 | M7-L1 re-check of the fix round | general-purpose (Fable) | 24K | 12 calls; resumed (225K in all); accept |
| 2026-12-23 | Landing 1 stage review | general-purpose (Fable) | 250K | 35 calls; accept with fixes: 1 high, 6 medium, 6 low |
| 2026-12-23 | M7-V3 second fix round (FW-006 again, KER-023, KER-026, FW-008) | firmware-builder | 357K | 20 calls on resume; a982374 |
| 2026-12-23 | P1 brief, PR 11 merged to main | inline | ~40K | `m7-p1.md`; main b5f3993 |
| 2026-12-23 | M7-V2 fix round (scans, notes below the CPU level) | module-writer | 314K | 20 calls on resume; 578fec1 |
| 2026-12-23 | M7-V6 reference test per shipped type (LIB-021) | module-writer | 217K | 58 calls; 894ef8d; hook and end effector left, two proof loads wrong |
| 2026-12-23 | Landing 1 fixes re-checked, V4 stage review | general-purpose (Fable) | 376K | 26 calls on resume; fixes accepted; V4 accept with fixes (3 medium, 4 low) |
| 2026-12-23 | M7-V5 units and part tiers | module-writer | 195K | 96 calls; 766443a; 42 neutral models identical, G1's digest re-recorded (design bytes) |
| 2026-12-23 | Landings 2 and 3 assembled, INV-007 drift case, proof loads | inline | ~70K | `wip/10-land3` |
| 2026-12-23 | M7-P1 engine speed and stepper pull-out torque | module-writer | 335K | 49 calls; 6bab9e1; CI numbers pending; both rows back to the owner in part |
| 2026-12-23 | M7-V4 fix round (every type copied, LIB-008 extent) | module-writer | 360K | 31 calls on resume; 10ccae8; 20 of 24 types refused as a user's copy |
| 2026-12-23 | Invariant audit of V5 and V6 | invariant-auditor | 85K | 14 calls; 2 spec-marking findings, applied on landing 4 |
| 2026-12-23 | Landing 4 assembled (V4 fixes, P1), stale constructor call in V6's test bench fixed | inline | ~40K | `wip/10-land4`; replaces landing 3 |
| 2026-12-23 | Stage review of V5, V6 and V4's fixes | general-purpose (Fable) | 285K | 57 calls; 1 blocker (already fixed on landing 4), 4 medium, 6 low |
| 2026-12-23 | M7-S1 test runner carry | module-writer | 353K | 61 calls; 9881d6b |
| 2026-12-23 | Review fixes, two baseline crashes, landing 5 | inline | ~110K | 0a3b5f4, 6c2afde; `lib-008-user-types.md` |
| 2026-12-23 | Invariant audit of S1, P1 and the review fixes | invariant-auditor | 96K | 19 calls; 3 minor, applied |
| 2026-12-23 | Stage review of S1, P1 and the last review's fixes | general-purpose (Fable) | 241K | 42 calls; brake accepted; G9 not to be judged; 3 medium, 7 low |
| 2026-12-23 | Fixes of that review, unwritable files, landing 5 pushed | inline | ~90K | `wip/10-land5` |
| 2026-12-23 | M7-B1 joint backlash in the engine | module-writer | 305K | 109 calls; 2e911df, 2f78b8f; found a transmission's backlash gaining energy on the second-order tier |
| 2026-12-23 | Landing 6 assembled, BLD-047 (component masses) | inline | ~60K | `wip/10-land6`, 29584c1 |
| 2026-12-23 | Joint backlash and coordinator commits: invariant audit | invariant-auditor (Sonnet) | 109K | 15 calls; 7 findings, all marks, tests and wording |
| 2026-12-23 | Review: joint backlash and coordinator commits | general-purpose (Fable) | 254K | 51 calls; damper wrong on both tiers, transmission backlash on the tier confirmed; `m7-b1-fix.md` |
| 2026-12-23 | Audit and review fixes on landing 6 (marks, BLD-047, suite command) | inline | ~70K | 82f4d0e, db7cef6 and the commit after it |
| 2026-12-23 | M7-B1 fix round (one law on both tiers, refusals) | module-writer | 340K | 59 calls on resume; d83d933; corrects the review's reference |
| 2026-12-23 | Second review: joint backlash fix round, suite command | general-purpose (Fable) | 262K | 27 calls; accept with fixes, wording and two edges |
| 2026-12-23 | Its fixes, landing 6 pushed, gate briefs | inline | ~90K | 304790c |
| 2026-12-23 | Round 10 gate review: pass with owner confirmations | general-purpose (Fable) | 193K | 39 calls; hand trial of a new design; `gate-decisions.md` reworked |
| 2026-12-23 | Round 10 contract sweep | docs-indexer (Haiku) | 211K | 21 calls; index lines only, its source markers not taken |
| 2026-12-23 | Round 10 gate invariant audit: no blocker, two marking findings, three minor (applied on `wip/10-close`) | invariant-auditor (Opus) | 191K | 24 calls; its invariant-tier run: 734 passed, 3 skipped, 4 expected failures |
| 2026-12-23 | Gate: reference tier from CI (no failure; recorded misses only) | reference-validator (Sonnet) | 79K | 18 calls |
| 2026-12-23 | Gate reviews applied, landing 6 merged, gate report and close | inline | ~100K | `wip/10-close` |

## Round 11 (milestone 8), 2026-12-23 to 2026-12-24: 51 rows, about 7.8M tokens

Against the plan with its two amendments, central 5.15M (4.7M and E1's 0.45M), high 8.0M: 1.5 times the central. The rows sum to about 11.3M, because a
resumed agent's row is its whole transcript; the increments are estimated, not measured. Above the plan: what the proof's reader found (P2, P3, their audit, review, fix round and
re-check) about 1.4M, not in the plan's table; E1 about 0.65M against 0.45M; the gate's repairs. Reviews were on plan.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-23 | Round 10 close merged, PR #12, landing 7 (the owner's rulings recorded), round 11 plan | inline | ~150K | `docs/briefs/round-11/plan.md` |
| 2026-12-23 | Stage review of landing 7 | Fable (general-purpose) | 124K | 16 calls; accept with wording fixes |
| 2026-12-23 | Round 11 start: PR #12 merged, S1 (INV-022's digest), briefs V1 and U1, review brief | inline | ~140K | `docs/briefs/round-11/` |
| 2026-12-23 | M8-V1: validate's checks, the guide | module-writer | 286K | 82 calls; `wip/11-v1` |
| 2026-12-23 | Invariant audit of M8-V1 | invariant-auditor (Sonnet) | 100K | 18 calls; two findings |
| 2026-12-23 | Stage review of M8-V1 | Fable (general-purpose) | 231K | 29 calls; accept with fixes |
| 2026-12-23 | M8-U1: a user's parts, types by built-in | module-writer | 252K | 86 calls; `wip/11-u1` |
| 2026-12-23 | Invariant audit of M8-U1 | invariant-auditor (Sonnet) | 96K | 12 calls; one stale spec row, two minor |
| 2026-12-23 | Stage review of M8-U1 | Fable (general-purpose) | 218K | 35 calls; accept with fixes |
| 2026-12-23 | M8-U1 fix round (transcript total) | module-writer | 313K | 18 calls; seven items |
| 2026-12-23 | M8-V1 fix round (transcript total) | module-writer | 227K | 40 calls; eight items |
| 2026-12-23 | Re-check of M8-U1 and landing 1 (transcript total) | Fable (general-purpose) | 265K | 12 calls; closed, two test failures found that the landing had fixed |
| 2026-12-23 | Re-check of M8-V1's fixes, twice (transcript total) | Fable (general-purpose) | 296K | 14 calls; two items open, then two in their fix, all fixed at the landing |
| 2026-12-24 | Landing 1 merged, briefs F1, U2, R1 written and started, a ruling on `acts_on` | inline | ~120K | `docs/briefs/round-11/` |
| 2026-12-24 | M8-R1: rated load, stepper range | module-writer | 250K | 79 calls; `wip/11-r1` |
| 2026-12-24 | Invariant audit of M8-R1 | invariant-auditor (Sonnet) | 80K | 14 calls; two silent paths, one constant not tied to the spec |
| 2026-12-24 | M8-F1: firmware beside the design | module-writer | 225K | 84 calls; `wip/11-f1` |
| 2026-12-24 | M8-U2: types that say what they are | schema-author | 205K | 85 calls; `wip/11-u2` |
| 2026-12-24 | Invariant audit of M8-F1 | invariant-auditor (Sonnet) | 77K | 16 calls; stale rows, one bare error |
| 2026-12-24 | Invariant audit of M8-U2 | invariant-auditor (Sonnet) | 90K | 17 calls; a transmission on a signal built-in loads, stale rows |
| 2026-12-24 | Stage review of M8-R1 | Fable (general-purpose) | 213K | 38 calls; accept with fixes; a slack rope pushes for one tick (engine) |
| 2026-12-24 | Stage review of M8-U2 | Fable (general-purpose) | 215K | 39 calls; accept with fixes, no silent wrong result |
| 2026-12-24 | Stage review of M8-F1 | Fable (general-purpose) | 215K | 39 calls; accept with fixes; a stale header in a subfolder passes |
| 2026-12-24 | M8-R1 fix round | module-writer (resumed twice) | 194K | 37 calls (whole transcript); 4d1b8ee nine items, a1d563f the settle time |
| 2026-12-24 | M8-U2 fix round | module-writer (resumed) | 268K | 12 calls (whole transcript); 8d2d836, nine items |
| 2026-12-24 | M8-F1 fix round | module-writer (resumed) | 298K | 15 calls (whole transcript); 16861e5, ten of eleven items |
| 2026-12-24 | Re-check of M8-F1's fixes | Fable (resumed) | 236K | 5 calls (whole transcript); accept with one fix, a byte order mark hid a stale header |
| 2026-12-24 | Re-check of M8-U2's fixes | Fable (resumed) | 248K | 8 calls (whole transcript); accept |
| 2026-12-24 | Re-check of M8-R1's fixes | Fable (resumed) | 246K | 8 calls (whole transcript); accept |
| 2026-12-24 | M8-C1: a design's own parts folder, and its files in the archive | module-writer | 263K | 83 calls; 59d1daa, 1296 added |
| 2026-12-24 | Invariant audit of M8-C1 | invariant-auditor (Sonnet) | 114K | 16 calls; no major finding, four minor |
| 2026-12-24 | Stage review of M8-C1 | Fable (general-purpose) | 246K | 34 calls; accept with fixes, no silent wrong catalog |
| 2026-12-24 | M8-C1 fix round | module-writer (resumed) | 389K | 21 calls (whole transcript); 2a9b1fc, eight items, a run loads its own copy of the firmware |
| 2026-12-24 | Re-check of M8-C1's fixes | Fable (resumed) | 288K | 9 calls (whole transcript); accept, two low faults fixed on landing 3 |
| 2026-12-24 | Invariant audit of M8-E1 | invariant-auditor (Sonnet) | 79K | 10 calls; invariants hold, three texts |
| 2026-12-24 | M8-E1: the rope force in recorded reactions | module-writer | 131K | 88 calls; ebfb417, six oracles, seven gantry cases |
| 2026-12-24 | Stage review of M8-E1 | Fable (general-purpose) | 242K | 43 calls; accept with fixes; own oracle to round-off; a false rope snap found beside it |
| 2026-12-24 | M8-E1 fix round | module-writer (resumed) | 299K | 43 calls (whole transcript); fd3a96e, eight tests, cost under 1 % |
| 2026-12-24 | M8-P1: a machine by someone with only the guide | general-purpose (Opus) | 243K | 27 calls; `/home/user/my-slide/`, the lift passes, ten stops, `m8-p1-report.md` |
| 2026-12-24 | Narrow review of landing 3 | Fable (general-purpose, fresh) | 197K | 28 calls; accept, four low texts and tests |
| 2026-12-24 | M8-P3: the guide completed, ACC-055 | module-writer | 349K | 56 calls; a520c22, 9c65b16, about 30 runs of the lift |
| 2026-12-24 | M8-P2: words a newcomer can act on | module-writer | 367K | 63 calls; five commits to 415a213, six items and `state:` as a quantity |
| 2026-12-24 | Invariant audit of M8-P2 and P3 | invariant-auditor (Sonnet) | 104K | 23 calls; no major finding, two minor |
| 2026-12-24 | Stage review of M8-P2 and P3 | Fable (general-purpose) | 224K | 40 calls; accept with fixes, three medium |
| 2026-12-24 | M8-P2 and P3 fix round | module-writer (resumed) | 493K | 30 calls (whole transcript); 3ddc40c, seven items, a sweep over a case's open parameter repaired |
| 2026-12-24 | Re-check of M8-P2 and P3's fixes | Fable (resumed) | 276K | 12 calls (whole transcript); accept, no new fault |
| 2026-12-24 | Gate audit of round 11 | invariant-auditor (Opus) | 332K | 35 calls; no blocker, F1 to F8, repaired inline on `wip/11-land5` |
| 2026-12-24 | Gate review of round 11 | Fable (general-purpose) | 212K | 33 calls; pass with owner confirmations after two items; a turntable by hand |
| 2026-12-24 | Re-check of the gate repairs | Fable (resumed) | 247K | 13 calls (whole transcript); accept with one guard, added |
| 2026-12-24 | Round 11 close sweep | docs-indexer (Haiku) | 192K | 31 calls; five contracts trimmed, 27 index paths corrected |
| 2026-12-24 | Reference tier of the round 11 gate | reference-validator (Sonnet) | 92K | 14 calls; no miss; g++, clang, renode logs |

## Round 12 (milestone 9), 2026-12-24 to 2026-12-26: 79 rows, about 16.4M tokens

Against the plan's central 7.4M (low 5.5M, high 11M): 2.2 times the central. The rows sum to about 21.1M, because a resumed agent's row is its whole
transcript; the earlier rows of eleven such chains, 4.7M, are taken off. Above the plan: the reader trial (four readers, briefs P1 to P5 with their audits, reviews and re-checks), planned at 0.85M;
the rope's taut set, which took a second part and two fix rounds (E3); writer briefs at a median of 476K, twice round 11's; inline work, planned at 0.4M.

| Date | Task | Mode | Tokens (est.) | Notes |
|------|------|------|:-------------:|-------|
| 2026-12-24 | Round 11 close merged, rulings recorded (landing 6), PR #13 merged, round 12 plan and briefs | inline | ~260K | `docs/briefs/round-12/` |
| 2026-12-24 | M9-R2: a criterion on a rated load, the impact check's rise time | module-writer | 391K | 64 calls; f77f273 |
| 2026-12-24 | Invariant audit of M9-R2 | invariant-auditor (Sonnet) | 76K | no major finding, four texts |
| 2026-12-24 | Stage review of M9-R2 | Fable (general-purpose) | 196K | accept with fixes; G12's new impact flag, which the writer had missed |
| 2026-12-24 | M9-V2: one set of rules for validate and the run | module-writer | 499K | 76 calls; 36b624c, twice a median writer |
| 2026-12-24 | Invariant audit of M9-V2 | invariant-auditor (Sonnet) | 108K | no invariant broken; two texts stronger than the code, one corner where run and validate differ |
| 2026-12-24 | Stage review of M9-V2 | Fable (general-purpose) | 233K | accept with fixes; 440 edited designs, none that ran is refused; the property test had become blind |
| 2026-12-24 | M9-R2 fix round | module-writer (resumed) | 509K | 26 calls (whole transcript); 48f3c61; five items, 19 gantry runs on the final code |
| 2026-12-24 | Narrow re-check of M9-R2 | Fable (general-purpose, fresh) | 171K | 17 calls; accept, own runs of G7, G12, G13, G14; a dip in the recorded force as the lift lands on its stop |
| 2026-12-24 | M9-T2: a second user machine, reference tests on user copies | module-writer | 320K | 40 calls; 2ba7499 |
| 2026-12-24 | Invariant audit of M9-T2 | invariant-auditor (Sonnet) | 76K | no product rule broken; ACC-055 lacks the turntable's own bounds, a mistake test that swaps lines and not pins |
| 2026-12-24 | M9-E2: forces recorded as the step applied them, and a landing on a travel limit | module-writer | 476K | 104 calls; b0bbdfe, 876df18; three tests outside its files left red for a ruling |
| 2026-12-24 | Invariant audit of M9-E2 | invariant-auditor (Sonnet) | 100K | 22 calls; one row now untrue (ENG-030), tolerances without a reason |
| 2026-12-24 | M9-V2 fix round | module-writer (resumed) | 616K | 30 calls (whole transcript); 5dead81, f76999a; eleven items |
| 2026-12-25 | Stage review of M9-T2 | Fable (general-purpose) | 185K | 23 calls; accept with fixes; 17 seeds, the homing step not held |
| 2026-12-25 | Stage review of M9-E2 | Fable (general-purpose) | 228K | 47 calls; accept with fixes; the three red tests derived, a landing's force depends on the step |
| 2026-12-25 | M9-T2 fix round | module-writer (resumed) | 385K | 10 calls (whole transcript); 74ca46c; eleven items |
| 2026-12-25 | Re-check of M9-T2: three seeds of the coordinator's | inline | ~15K | all noticed; tests only, no agent spent |
| 2026-12-25 | Narrow re-check of M9-V2 | Fable (general-purpose, fresh) | 225K | 24 calls; accept with fixes; 394 edits by the oracle, none that runs is refused; a sound design told as refused by its cases' values |
| 2026-12-25 | M9-E2 fix round | module-writer (resumed) | 574K | 28 calls (whole transcript); 4e0c188, 5c159d1; eight items, three red tests on derived values |
| 2026-12-25 | Narrow re-check of M9-E2 | Fable (general-purpose, fresh) | 220K | 22 calls; accept; drag by its own oracle (7e-15 N), the Python tests fail on the old engine |
| 2026-12-25 | M9-V2 second fix round | module-writer (resumed) | 734K | 28 calls (whole transcript); 3f8b468; six items |
| 2026-12-25 | Landings 1 and 2: merges, gantry baseline, own re-check of V2, briefs M9-L2 and the fix briefs | inline | ~300K | cdaa97a; `wip/12-land2` 29de6d3 |
| 2026-12-25 | M9-E3 part 1: a snap on the applied force; the taut set traced | module-writer | 346K | 76 calls; 77a184c; part 2 stopped as the brief says, with a cause and a proposal |
| 2026-12-25 | M9-D1: the archive repeats its run, a digest over a design's files | schema-author | 374K | 262897c; the gantry suite run whole in scratch, nothing moved |
| 2026-12-25 | Invariant audit of M9-D1 | invariant-auditor (Sonnet) | 90K | a run ended by a changed file could replace a good baseline entry (V3's file) |
| 2026-12-25 | M9-V3: validate warns; a baseline keeps its results | module-writer | 490K, 93 calls | 5abb334; twelve kinds of mistake, three warnings on shipped files (the gantry's upper switches) |
| 2026-12-25 | Stage review of M9-D1 | Fable (general-purpose) | 219K | 26 calls; accept with fixes; 104 edits at six moments of a run, no archive that is not what ran |
| 2026-12-25 | Invariant audit of M9-V3 | invariant-auditor (Sonnet) | 82K | no invariant broken; the list of what no run reads can fall behind |
| 2026-12-25 | Stage review of M9-V3 | Fable (general-purpose) | 252K | 31 calls; accept with fixes; two warnings on sound designs |
| 2026-12-25 | M9-D1 fix round | schema-author (resumed) | 474K | 22 calls (whole transcript); 09a6446, f5a044b; the real-time step of CI had failed on a stand-in |
| 2026-12-25 | M9-V3 fix round | module-writer (resumed) | 600K | 30 calls (whole transcript); cae5eeb, 9f6a7f3; seven items |
| 2026-12-25 | Narrow re-check of M9-V3 and M9-D1 together | Fable (general-purpose, fresh) | 205K | 24 calls; both accepted; 60 edits through `suite --write-baseline`, no result lost |
| 2026-12-25 | M9-E3 part 2: a taut set that always settles | module-writer (resumed) | 531K, 58 calls (whole transcript) | cdd5187; 224 of 400 random rigs stopped before, none now |
| 2026-12-25 | Invariant audit of M9-E3 | invariant-auditor (Sonnet) | 106K | no user told of a settled step; a test's bound wider than its row |
| 2026-12-25 | Stage review of M9-E3 | Fable (general-purpose) | 311K | 43 calls; part 1 accepted; part 2: runs that ended in an error now pass with energy from nothing |
| 2026-12-25 | M9-E3 fix round: a rope's energy from nothing weighed, the run ended or the line written | module-writer (resumed) | 747K, 49 calls (whole transcript) | 23b3997; the stop reaches ordinary steps of a run whose set came back |
| 2026-12-25 | M9-L2: the approximation lines in plain words, the detail in the archive | module-writer | 468K, 90 calls | e5f48a8; G1 from 38 lines to 23; table `docs/briefs/round-12/m9-l2-lines.md` |
| 2026-12-25 | Invariant audit before landing 4 (E3's fix round, L2) | invariant-auditor (Sonnet) | 124K, 25 calls | no blocker; what the merge joins by hand |
| 2026-12-25 | Re-check of M9-E3's fix round | Fable (general-purpose) | 259K, 32 calls | accept with fixes; a light rope on a heavy body gains more than its own energy under the limit |
| 2026-12-25 | Stage review of M9-L2 | Fable (general-purpose) | 264K, 36 calls | accept with fixes; "nothing to do" was false on the turntable |
| 2026-12-25 | The turntable at finer steps: cause traced, independent integration | inline | ~60K | a tick's pulses come in one bunch: gate item 14 |
| 2026-12-25 | M9-L2 fix round | module-writer (resumed) | 599K, 32 calls (whole transcript) | 7ad28c1; the coordinator's cause for the turntable's lost steps was wrong, found by it |
| 2026-12-25 | Own check of M9-L2's fix round; every shipped case at the substeps its report advises | inline | ~60K | A6 fails at 7, no gantry verdict moves: gate item 16 |
| 2026-12-25 | M9-E3 second fix round: the share is of the rope's own motion and stretch | module-writer | 400K, 66 calls | 7229132; 143 of 360 random ropes end at 1 ms, one at 0.1 ms |
| 2026-12-25 | E3 and L2 joined, the rope lines' plain texts, the fixes of the check before landing 4 | inline | ~150K | `wip/12-land4` c068863 |
| 2026-12-25 | Check before landing 4: E3's second fix round, L2's, the join | Fable (general-purpose) | 243K, 34 calls | accept, accept with fixes, accept with fixes; no run of before moved by a bit |
| 2026-12-25 | M9-P: the reader trial, a jib arm | general-purpose (Opus) | 298K, 44 calls | both cases pass; the report's advice ends the run: `m9-p-result.md` |
| 2026-12-25 | Trial follow-up: the jib at 1 to 28 substeps, the rails' weight, the gantry with lighter rails; landing 4 merged | inline | ~80K | two briefs, gate items 17 and 18 |
| 2026-12-25 | M9-P2: a flexible body's weight, three warnings, the comparison with values, the guide | module-writer | 526K, 97 calls | 05ca7f9; the gantry from 3 warnings to 10, no status moves |
| 2026-12-25 | Stage review of M9-P2 | Fable (general-purpose) | 213K, 39 calls | accept with fixes; two warnings on sound designs |
| 2026-12-25 | M9-P1: advice the engine takes, errors that say what to do, the jib as a fixture | module-writer | 555K, 121 calls | fa04505; the check is not monotone in the count; a static start on a stiff wire cured |
| 2026-12-25 | M9-P2's fixes after its review, `run --design` refuses another design's case, landing 5 joined | inline | ~140K | f0d4609, `wip/12-land5` |
| 2026-12-25 | Invariant audit of M9-P1 and M9-P2 | invariant-auditor (Sonnet) | 123K, 21 calls | no blocker; the guide's sentence on the largest number, at the join |
| 2026-12-25 | Stage review of M9-P1 | Fable (general-purpose) | 222K, 40 calls | accept with fixes; every number named runs on 12 machines, 200 hangings |
| 2026-12-25 | M9-P1's fixes after its review: the start's error says what is left, names ropes and slack ones | inline | ~90K | `wip/12-land5` |
| 2026-12-25 | Re-check before landing 5: the coordinator's fixes and the join | Fable (general-purpose) | 208K, 40 calls | accept with fixes; a supply at exactly half or double was not told |
| 2026-12-25 | M9-P repeat: a second reader acts on the report | general-purpose (Opus) | 225K, 23 calls | no error on the way, but lines that are not true: `m9-p-result.md`, second table |
| 2026-12-25 | M9-P3: report lines that are true and can be used | module-writer | 510K, 124 calls | d261967; the brief's reading of the shaking factor was wrong, found by it |
| 2026-12-25 | Invariant audit of landing 5's last part | invariant-auditor (Sonnet) | 81K, 13 calls | no blocker |
| 2026-12-25 | Re-check of M9-P3 | Fable (general-purpose) | 262K, 34 calls | accept with fixes; a count called sure is refused: led to the engine's round-off |
| 2026-12-25 | M9-P, the third reader | general-purpose (Opus) | 256K, 21 calls | `m9-p-result.md`, third table |
| 2026-12-25 | M9-P4: the check of a carried load in one unit, the lines the third reader proved false | inline | ~300K | `lag_spectral_radius`; two briefs had worked around it |
| 2026-12-25 | Invariant audit of M9-P4 | invariant-auditor (Sonnet) | 75K, 13 calls | no blocker; two sentences claimed more than was checked |
| 2026-12-25 | Re-check of M9-P4 | Fable (general-purpose) | 189K, 36 calls | accept with fixes; the engine's number right on 394 matrices, 143 wrong before |
| 2026-12-25 | M9-P, the fourth reader | general-purpose (Opus) | 241K, 19 calls | 19 of 22 lines followed came true; `m9-p-result.md` |
| 2026-12-25 | Texts after the fourth reader, landing 5 joined, the gate's briefs | inline | ~100K | `wip/12-land5` 0c59357 |
| 2026-12-25 | Gate: invariant audit of round 12 | invariant-auditor (Opus) | 228K, 25 calls | no blocker, no major, six minor |
| 2026-12-25 | Gate: review of round 12 | Fable (general-purpose) | 235K, 37 calls | FAIL on one item, the reader's proof on a screw carriage; `review-round12-gate.md` |
| 2026-12-25 | M9-P5: a motor's report leads to the right answer; the pulses of a tick even | inline | ~350K | 108 random screw drives; `m9-p5.md`, 0e75c22 |
| 2026-12-25 | Re-check of M9-P5 | Fable (general-purpose) | 228K, 35 calls | blocker closed; one false pass left (an undamped belt, 0.025 N m to spare) |
| 2026-12-25 | M9-P5, after its re-check | inline | ~120K | f1914a3 |
| 2026-12-25 | Second pass of the re-check of M9-P5 | Fable, resumed | 268K whole transcript, 10 calls | blocker and false pass closed; 15 machines followed to the end |
| 2026-12-25 | Invariant audit of M9-P5 | invariant-auditor (Sonnet) | 82K, 14 calls | one major: 0.2 ms is refused beside a tick of 2 kHz or 400 Hz; fixed in d45f9a1 |
| 2026-12-25 | Close sweep of the round's contracts | docs-indexer (Haiku) | 122K, 29 calls | local on `wip/12-close` |
| 2026-12-25 | Gate: reference tier of round 12, read from CI | reference-validator (Sonnet) | 93K, 18 calls | no miss |
| 2026-12-25 | Gate: the verdict confirmed | Fable (general-purpose, fresh) | 158K, 27 calls | pass with owner confirmations; the guide's early stop was wrong; `review-round12-gate-confirm.md` |
| 2026-12-25 | Landings 5 and 6, the decision list corrected, the gate report | inline | ~100K | 3de6c14; `wip/12-land6` |
| 2026-12-26 | Round 12 close: rulings recorded, contracts, milestones, Decisions row 61, the log archived, PR | inline | ~120K | `wip/12-close` |
