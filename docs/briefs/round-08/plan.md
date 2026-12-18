# Round 8 plan: milestone 5 (draft for the owner's sign-off, 2026-12-13)

Status: signed off by the owner 2026-12-18 ("yes, then go on the plan defaults good"), decisions 1 to 6 at their
defaults. Two process changes at dispatch, recorded in `docs/queue.md`: round 8 is cut from round 7's head (30bddfa)
ahead of PR #9's merge, main merged in after it (assumption 1); K5's low items (K4d, R3) split into K5b, wave 3.

## Goal

Milestone 5 (`docs/milestones.md`): a second, different design proves the app is general (acceptance criterion 5,
ACC-044, R-03): the two-joint arm built and tested with the shipped library and data files only, under `designs/arm/`,
`test_cases/arm/` and `firmware/app/arm/`. STEP import as the optional extra `mechsim[cad]` (owner 2026-12-12,
report T). Milestone 4's carry list (gate report in `docs/queue.md`) where it does not wait on the owner or the gantry
team. Gate: the second design builds and tests with library and data files only.

## Scope by requirement ID

| Area | IDs | Note |
|---|---|---|
| Second design | ACC-044; new ACC rows for the arm's cases (A0 drafts them, spec first) | Data and firmware only; any change under `core/` or `mechsim/` the arm needs is a library gap (rule below) |
| STEP import | DES-017 to DES-020, DES-022's STEP half, DES-023, LIB-028 | Report T's pins, tolerances (DES-018 1e-6 relative, DES-022 5 %) and risks; core install unchanged |
| Firmware and emulated carry | CTL-010; FW-051's timeout on Renode; G12 emulated in CI; K4d's and R3's lows; CTL-015's pin-output half once the owner sets the tolerance | CTL-024 (SPI emulated) waits: no shipped design binds SPI |
| Engine carry | Invariant 6's stored bit-identity check; ruling 30's m_eff; PHY-039's line formulas printed; U21 to U37 asserts against their rows; U37 per the owner's choice (ruling 21) | G12 on the tier waits (carried joints on a moving parent, "After milestone 5") |
| Docs | ADR edits that follow the owner's milestone 4 confirmations; acc.md's ACC-037 limit; E12c's nits | |

Library gap rule: if A0 finds the arm needs something the library does not have, the default is to design around
shipped parts; adding a generic component type changes "library as shipped" and is the owner's call, reported by A0
before A1 is dispatched.

## Briefs

Estimates at round 7's measured rates: writer median 317K, Fable review median 220K, fresh narrow re-review about
120K, fix round about 250K fresh.

| Brief | Agent, model | Owns | IDs | Cap | Filtered command while iterating | Full suite, once at the end | Estimate all in |
|---|---|---|---|---|---|---|---|
| A0 arm study | general-purpose, Opus, read-only plus a scratch run | `docs/briefs/round-08/report-a0.md`; draft ACC rows in the report | ACC-044 | 60 | `uv run --no-sync mechsim validate` on scratch YAML | none | 150K to 200K |
| A1 arm design and firmware | firmware-builder, Opus | `designs/arm/`, `firmware/app/arm/`, catalog entries of shipped types only, `docs/spec/acc.md` arm rows (spec first) | ACC-044, arm ACC rows | 130 | `tools/locked_build.sh firmware host` then `ctest --test-dir firmware/build/host -R arm`; `uv run --no-sync pytest tests/unit -k arm -n 2` | `uv run --no-sync pytest -n 2 -m "not long_run"` | 0.8M to 1.2M |
| A2 arm cases, references, baseline | module-writer, Opus | `test_cases/arm/`, `tests/acceptance/test_arm_*.py`, `tests/reference/test_arm_*.py`, `test_cases/arm/baseline.yaml` | arm ACC rows, ACC-044 converted | 120 | `uv run --no-sync pytest tests/acceptance tests/reference -k arm -n 2`; `uv run --no-sync mechsim suite test_cases/arm --out <dir> --write-baseline test_cases/arm/baseline.yaml` | as A1 | 0.7M to 1.1M |
| C1 STEP import | module-writer, Opus | `mechsim/design/step/` (new), `pyproject.toml` extra `cad`, `tests/unit/test_step_*.py`, the DES stubs converted | DES-017 to 020, 022 (STEP), 023, LIB-028 | 130 | `uv run --extra cad pytest tests/unit/test_des_stubs.py tests/reference/test_des_stubs.py tests/unit/test_step_*.py -n 2` | full suite without the extra, then the DES tests with it | 0.9M to 1.4M |
| K5 firmware and emulated carry | firmware-builder, Opus | `firmware/board/stm32h7/`, `core/controller/renode/`, `tests/acceptance/test_ctl_*.py` emulated cases, `.github/workflows/emulated.yml` | CTL-010, FW-051, CTL-015 (pin half if ruled) | 120 | `MECHSIM_RENODE_PATH=... ctest --preset debug -L renode -R <case>`; `uv run --no-sync pytest -m renode -k <case> -n 2` | `debug-sanitize -LE reference`, then the Python suite | 0.7M to 1.0M |
| E17 engine carry | module-writer, Opus | `core/engine/` (tier and contact line), `tests/reference/` print additions, `docs/spec/eng.md`, `phy.md` | ENG-055, PHY-039, invariant 6 (INV row) | 120 | `cmake --build --preset debug && ctest --preset debug -R "generalized\|contact_line\|bit_identity"` | `debug-sanitize -LE reference`, then the Python suite | 0.8M to 1.1M |
| D1 docs | general-purpose, Opus (docs writer) | ADRs, `docs/spec/acc.md`, contract nits | as ruled | 40 | `python3 tools/traceability.py` | none | 150K to 250K |
| Gate | reference-validator Sonnet, invariant-auditor Opus, Fable gate review, Haiku close sweep, coordinator | gate briefs, queue | all | 20, 20, 45, 40 | from CI logs | CI on the gate head | 0.6M to 0.9M |

## Execution and verification (W-09)

Each writer in its own worktree (`git worktree add ../MechatronicsSimulator-08-<letter> -b wip/08-<letter>`) with its
own build directory and `MECHSIM_JOBS=2`, `-n 2` (4 shared cores). Landings as round 7: accepted branches merged on
`wip/08-land<n>`, the local lint set, the push, CI green on all four workflows, then a merge commit into
`round/08-milestone-5`. Round 8 is cut from main after round 7's PR merges.

## Waves

| Wave | Briefs | Concurrency |
|---|---|---|
| 1 | A0 (read-only), C1 (Python only), K5 | Three at once: A0 builds nothing, C1 builds no C++, K5 holds the C++ build |
| 2 | A1 (after A0 and the owner's answer on any gap), E17 | Both build C++ (firmware host, engine): `MECHSIM_JOBS=2` each, or E17 waits for A1's firmware builds |
| 3 | A2 (consumes A1), D1 (after the owner's confirmations) | A2 runs the arm suite; D1 is docs only |
| Gate | reference tier, Opus audit, Fable gate review, close | Read-only, concurrent except the review, which takes the two reports |

## Review steps per stage

Oracle tests in the brief (derived closed forms: the arm's static joint torques m g l cos(theta) per link, the two-link
forward kinematics for the end point, the stepper's torque margin per joint at the design load; report T's closed-form
mass properties for C1). A Fable review from the spec and the diff, an invariant-auditor beside it (Sonnet; Opus at
the gate), then the commit candidate. Back to the owner: the gate and close commit, every ADR edit, every contract
change (C1's extra and its import seam; any arm-driven schema field), one sampled stage commit in five.

## Cost

Central about 5.6M (low about 4M, high about 9M with one more fix round on each writer line and C1 doubled). Round 7
ran 1.5 times its central estimate, mostly on a line carried from round 6; the high bound allows for that. Usage
reserve (W-04): the owner reported no usage limit on 2026-12-12; the 90 percent stop applies if a limit returns.

## Decisions for the owner (planned defaults apply until ruled)

1. The arm's form: two revolute joints in a vertical plane (gravity on both joints, a brake on the shoulder from the
   shipped `brake` type), or a horizontal SCARA (no gravity torque). Default: vertical, the stronger generality test.
2. A library gap found by A0: design around shipped parts (default), or add a generic component type first.
3. Modes: criterion 5 shown in native mode (default); one emulated arm case on the H7 as a stretch in A2, dropped if it
   needs code (ruling 33's chip data move is then due).
4. U37 (round 7 ruling 21) for E17: iterate the smooth class (default: it removes the rise in the writer's probe), a
   stated bound, or every rope on the default tier.
5. G12 on the tier: after milestone 5 (default) or in round 8 (an engine brief for carried joints on a moving parent,
   about 1M more).
6. CTL-010: convert in K5 (default) or carry.

## Assumptions

1. Round 7's PR merges to main before round 8 is cut; round 8 is cut fresh from main (merge commit).
2. The milestone 4 confirmations apply at their planned defaults while the owner rules; anything the owner overturns
   becomes a brief in round 8.
3. The arm is a new design under `designs/arm/` with its own firmware under `firmware/app/arm/`; the gantry stays the
   reference and its baseline does not move in round 8.
4. "Library as shipped, no new code" means no change under `core/`, `mechsim/` or `schemas/` driven by the arm;
   catalog entries of existing component types count as data.
5. The arm runs on the existing board interface 3.0 and the H7 chip file; no board interface change.
6. The arm's pass criteria are coordinator defaults derived from the design (end-point accuracy, joint limits, holding
   under gravity), stated in the spec for the owner, since no team owns the arm.
7. STEP import is an optional extra: a core install without `cad` passes the full suite with the STEP tests skipped by
   name; CI gains one job or step with the extra (Linux).
8. CTL-015's pin-output half converts only if the owner sets the cross-mode tolerance before K5 ends.
9. ACC-026's E-stop half and ACC-038 stay with the gantry team.
10. SPI in emulated mode (CTL-024) and the chip data move (ruling 33) wait for a design that needs them.
11. The 150-call cap and fresh-writer rule (past about 80 calls) of round 7 hold; fresh narrow re-reviews by default.
12. Estimates use round 7's medians; no usage limit applies.
