# Round 9 plan: milestone 6 (draft for the owner's sign-off, 2026-12-19)

Status: signed off by the owner 2026-12-22 ("go with default for all, then continue"), decisions 1 to 5 at their
defaults; the milestone 4 and 5 confirmations confirmed at their defaults the same day.

## Goal

The requirements doc's milestone plan ends at milestone 5 (passed 2026-12-18, PR #10). Milestone 6 is the owner's to
set. The planned default (decision 1) is hardening: close milestone 5's carry list so the simulator's recordings repeat
across machines, the emulated chip is data, and the seams found in round 8 refuse what they cannot handle. The
alternatives (fidelity, or more generality) are in decision 1 with their size.

## Scope by item (default theme: hardening)

| Area | Item | Source | Note |
|---|---|---|---|
| Determinism across machines | The build's numeric results independent of numpy's OpenBLAS kernels (G1's lumped members' calibration, BLD-019, and any other BLAS or LAPACK call on a run's path); then INV-022's Windows digest stored and the CI pin dropped or kept | Round 8 rulings 16, 17; Decisions row 55 | Decision 2 |
| Emulated chip as data | The H7's facts out of `mechsim/testing/core_wiring.py` into `chips/stm32h7/chip.yaml` (overlay names, machine, vector offset, preset, board-block names and settings); an emulated binding refused unless its channel is its pin's line | Round 7 ruling 33; K5c review F2 | Decision 3 for a second chip |
| STEP robustness | Each hull file's SHA-256 and unit word required at build; STEP values printed in the `python-cad` job | Round 8 gate audit finding 2; gate reference report | |
| Runner | A payload attached at t = 0 accepting a mass change | A2 review F5 b | |
| Arm firmware and emulated evidence | `line_overflow` set after an `rx_overflow` clear; a stuck switch bounded by the switch-to-limit span; FW-070's counted worst path measured emulated (a refused target then a new one); CTL-015's pin half converted if the owner rules the tolerance (decision 4) | A1b re-reviews; K5c review F3; plan assumption 8 of round 8 | |
| Reference evidence | The g++ against clang printed differences classified; CTL-022 and CTL-015's table lines made readable by the gate's validator | Round 8 gate reference report | |

Out of the default scope, carried: CTL-024 SPI emulated (no design binds SPI); G12 on the tier and the fidelity items in
`docs/milestones.md` "After milestone 5" (decision 1 B); m_eff bounded by stiffness (decision 5); the gantry team's
placeholders.

## Briefs

Estimates at round 8's measured rates: writer brief median 259K, Fable stage review median 192K, fresh narrow
re-review 135K, fix round on resume 27K, Sonnet audit 37K.

| Brief | Agent, model | Owns | IDs | Cap | Filtered command while iterating | Full suite, once at the end | Estimate all in |
|---|---|---|---|---|---|---|---|
| D1 determinism | module-writer, Opus | the calibration's new home (decision 2: `core/engine/` or a `core/` structure module with its binding, or `mechsim/__init__.py` for the pin), `mechsim/builder/structure.py`, `tests/invariant/test_default_tier_digest.py`, `.github/workflows/python.yml` (the pin), `docs/spec/bld.md`, `inv.md` | BLD-019, INV-022, a new INV row (results equal across OpenBLAS kernels) | 120 | `uv run --no-sync pytest tests/invariant/test_default_tier_digest.py tests/unit/test_builder.py -n 2` under each of `OPENBLAS_CORETYPE` Haswell, SkylakeX, Zen, Sandybridge, Prescott; `ctest --preset debug -R "<calibration>"` | `debug-sanitize -LE reference`, then `uv run --no-sync pytest -n 2 -m "not long_run"` | 0.8M to 1.2M |
| H1 chip data and the binding check | firmware-builder, Opus | `chips/stm32h7/chip.yaml`, `mechsim/design/chip.py`, `schemas/chip.json`, `mechsim/testing/core_wiring.py` (the H7 facts, `emulated_refusals`), `docs/spec/des.md`, `ctl.md`, tests under `tests/unit/` | DES-052, CTL-009 or CTL-032, a new CTL row (the binding check) | 110 | `uv run --no-sync pytest tests/unit -k "chip or emulated or wiring" -n 2`; `MECHSIM_RENODE_PATH=... uv run --no-sync pytest -m renode -k "A3 or ctl_015" -n 2` | `MECHSIM_REQUIRE_RENODE=1 ... pytest -m renode -n 2`, then the Python fast tier | 0.7M to 1.0M |
| S1 STEP and runner carry | module-writer, Opus | `mechsim/design/step/`, `mechsim/builder/physics.py` (`_step_body`), `mechsim/testing/core_driver.py` (`_payload_fixed`), `.github/workflows/python.yml` (the cad job's `-rP`, after D1's edit), `docs/spec/des.md`, `bld.md`, `tst.md` | DES-019, BLD-044, a TST row (payload mass after t = 0) | 80 | `uv run --no-sync pytest tests/unit/test_step_build.py tests/unit/test_runner.py -n 2`; `uv run --extra cad pytest -m cad -n 2` | the fast tier without the extra, then `-m cad` with it | 0.5M to 0.7M |
| F1 arm firmware and evidence | firmware-builder, Opus | `firmware/app/arm/`, `firmware/tests/test_arm.cpp`, `test_cases/arm/` (one emulated evidence case), `tests/acceptance/test_arm_stubs.py`, `tests/acceptance/test_ctl_stubs.py` (CTL-015 if ruled), `docs/spec/fw.md`, `ctl.md`, `.github/workflows/emulated.yml` and INV-020 if the job changes | FW-062, FW-063, FW-070, CTL-015 | 100 | `tools/locked_build.sh firmware host` then `ctest --test-dir firmware/build/host -R arm`; the emulated case through `run_mode` | `pytest -m renode -n 2` with Renode required, then the fast tier | 0.6M to 0.9M |
| R1 reference evidence | reference-validator or general-purpose, Sonnet | `tests/` print lines only, a note in `docs/spec/` where a print is added | the rows the prints cite | 40 | the tests touched | none | 0.15M to 0.25M |
| Gate | reference-validator Sonnet, invariant-auditor Opus, Fable gate review, Haiku close sweep, coordinator | gate briefs, queue | all | 20, 20, 45, 40 | from CI logs | CI on the gate head | 0.6M to 0.8M |

## Execution and verification (W-09)

Round 9 is cut from main (7bf7930) with `round/08-milestone-5`'s bookkeeping after the PR (f615b5f) merged in. Each
writer in its own worktree (`git worktree add ../MechatronicsSimulator-09-<letter> -b wip/09-<letter>`), own build
directory, `MECHSIM_JOBS=2`, `-n 2`. Landings as round 8: accepted branches merged on `wip/09-land<n>`, the local lint
set, the push, CI green on all four workflows, then a merge commit into `round/09-milestone-6`. INV-022 needs
`OPENBLAS_CORETYPE=Haswell` locally until D1 lands (root `CLAUDE.md`).

## Waves

| Wave | Briefs | Concurrency |
|---|---|---|
| 1 | D1, H1, S1 | D1 builds C++ (or none, decision 2 C), H1 runs Renode, S1 is Python: three at once; S1's workflow edit after D1's |
| 2 | F1 (after H1: the arm's emulated case reads the chip data H1 moves), R1 | F1 holds Renode; R1 is read and print-only |
| Gate | reference tier, Opus audit, Fable gate review, close | Read-only, concurrent except the review, which takes the two reports |

## Review steps per stage

Oracle tests in each brief (D1: the digest equal under every OpenBLAS kernel and against the stored value; the
calibration's closed forms of BLD-019 unchanged. H1: a binding off its line refused by name, the shipped gantry and arm
accepted, their recordings unchanged. S1: a hand-edited hull and a millimetre OBJ refused, a mass change after t = 0
measured against m g. F1: R7-type host tests, the worst path's cycles against 5120). A Fable review from the spec and
the diff, an invariant-auditor beside it (Sonnet; Opus at the gate), then the commit candidate. Back to the owner: the
gate and close commit, every ADR edit (D1 likely amends ADR 0017 or adds one if it moves the calibration into C++), every
contract change (the chip schema's new fields, the calibration's binding, any workflow change), one sampled stage
commit in five.

## Cost

Central about 3.6M (low 2.8M, high 6M: one extra fix round on each writer line and a D1 that finds more BLAS paths).
Round 8 ran 1.5 times its central, mostly in fresh hand-offs past 80 calls; the caps here are lower and the briefs
narrower. Usage reserve (W-04): the owner reported no usage limit on 2026-12-12; the 90 percent stop applies if a
limit returns.

## Decisions for the owner (planned defaults apply until ruled)

1. Milestone 6's theme: (A) hardening, the scope above (default); (B) fidelity: G12 on the tier (carried joints on a
   moving parent), full two-way coupling of a carried load, true stick friction, INT-005 plate theory (each an engine
   brief, about 1M to 1.5M each); (C) generality: a second emulated chip (the gantry team's NUCLEO-G474RE) or a third,
   different design (a crane, a linkage once loops land, a mobile base).
2. Determinism across machines (rulings 16, 17): (A) the lumped calibration's linear algebra moved to C++ (Eigen,
   which does not dispatch by CPU), then the CI pin dropped and the Windows digest stored (default); (B) mechsim pins
   `OPENBLAS_CORETYPE` itself before numpy loads (small; x86 kernel names only); (C) keep the CI pin and reword
   Decisions row 55 to "one machine class".
3. A second emulated chip in milestone 6: (A) no: the H7's data moved and the binding check only (default); (B) yes, the
   G474RE (its Renode platform, a board layer, the gantry's G1 to G4 on it), about 1.5M more.
4. CTL-015's cross-mode tolerance: (A) the recorded pin outputs equal under a one-tick shift (the K5 review's proposal;
   converts the pin half without a numeric band) (default); (B) a numeric band; (C) left open.
5. m_eff and compliant transmissions (round 8 ruling 15): (A) held rigid, as built (default); (B) bounded by the
   transmission's stiffness.

## Assumptions

1. PR #10 is merged (7bf7930); round 9 is cut from main with round 8's last bookkeeping commit merged in.
2. The milestone 4 and milestone 5 confirmations stand at their planned defaults while the owner rules; anything
   overturned becomes a round 9 brief (and may displace a default brief).
3. "Hardening" is the default theme because milestone 5's carry list holds two latent defects (a silent wrong pin in
   emulated mode; recordings that differ by CPU) and the requirements doc names no milestone past 5.
4. D1 starts by finding every BLAS or LAPACK call on G1's build and run path and measuring which one moves the digest;
   the plan assumes the lumped calibration is the only one (P1, with no member, never moved).
5. Moving the calibration into C++ is a contract change (a new binding) and likely an ADR amendment; it comes back to
   the owner.
6. H1 moves the H7's facts without changing any recording; the arm's and the gantry's pins already sit on their lines.
7. No new design and no new chip in the default; the arm stays draft with its placeholders.
8. The gantry team's placeholders (G12 limits, ACC-026, ACC-038, the gyroscope offset, the notch geometry, G6, G7, the
   driver current) stay theirs; no brief waits on them.
9. CTL-024 (SPI emulated) waits for a design that binds SPI.
10. Round 8's agent rules hold: caps at or under 120, a fresh writer past about 80 calls, fresh narrow re-reviews,
    resumed narrow re-checks for small fix rounds.
11. Estimates use round 8's medians; no usage limit applies.
