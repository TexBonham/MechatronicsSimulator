# Round 12 plan: milestone 9 (for the owner's sign-off)

Status: signed off by the owner 2026-12-24 ("yes"), decisions 1 to 6 at their defaults. The round starts once PR #13 is merged.

## Goal

What the simulator records is what acted, and what it says can be acted on. The content is the eight rulings of the milestone 8 gate (`docs/queue.md`, "Owner answers, milestone 8
gate"; numbers in brackets below) and one carried test item.

The gate's proof, in two parts:

1. **Recorded forces.** In every step of a run, the force a joint carries equals the sum of m (a - g) of what hangs on it, whatever holds it: a rope, a weld, a contact, moving air. To
   1e-9 of the weight on the default solver.
2. **Words.** A fresh reader with only the guide and the command line brings a second kind of machine, plants mistakes of their own, and can say of every line of the report what it means for their
   machine and what to do about it.

## Briefs

Agents and models by W-01 (module-writer Opus, schema-author Opus, reviews Fable, audits Sonnet, Opus at the gate). Estimates "all in" at round 11's measured rates: writer 258K, stage review 217K,
Sonnet audit 93K, a fix round about 100K, a fresh narrow re-check about 120K.

| Brief | Agent | Owns | IDs | Cap | Filtered command while iterating | All in |
|---|---|---|---|---|---|---|
| **E2** forces as the step applied them (6) | module-writer | `core/engine/src/multibody_provider.cpp`, `contact.cpp`, `drag.cpp`, their headers, `core/engine/tests/`, `docs/spec/eng.md`, `tests/invariant/test_default_tier_digest.py` | ENG-020, ENG-035, ENG-047, ENG-053, SIG-014, INV-022 | 120 | `MECHSIM_JOBS=2 tools/locked_build.sh core debug -LE 'reference\|long' -R 'reaction\|contact\|payload\|drag\|weld'` | 0.85M |
| **E3** the two rope faults (7), after E2 | module-writer | as E2, `rope.cpp`, `rope.hpp`, `docs/adr/0016-*.md` | ENG-034, ENG-047, INT-031 | 120 | the same with `-R 'rope\|taut\|snap'` | 0.85M |
| **R2** checks a case can ask for (1, 8) | module-writer | `mechsim/integrity/checks/impact.py`, `rating.py`, `config.py`, `mechsim/testing/schema.py`, the criteria part of `mechsim/scoring/score.py`, `schemas/integrity.json`, `designs/gantry/integrity.yaml`, `designs/GUIDE.md`, `docs/spec/int.md`, `sco.md` | INT-011, INT-039, SCO-014, SCO-015, TST-005 | 90 | `uv run --no-sync pytest -n 2 tests/reference/test_integrity_checks.py tests/reference/test_rated_load.py tests/unit/test_scoring.py tests/unit/test_test_case_schema.py` | 0.65M |
| **T2** a second user machine; renamed types in the reference tests | module-writer | new `tests/fixtures/turntable/`, `tests/acceptance/test_user_machine.py`, `tests/unit/test_library_user_copies.py`, `docs/spec/acc.md`, `lib.md` | ACC-055, LIB-008 | 60 | those files, once with Renode | 0.20M (reviewed with R2) |
| **V2** one set of rules (3) | module-writer | `mechsim/builder/preflight.py`, a new module both sides read, `mechsim/testing/core_wiring.py`, `runner.py`, `mechsim/library/schema.py`, `registry.py`, `mechsim/facade/files.py`, `docs/spec/des.md`, `tst.md`, `lib.md` | DES-058, TST-030, FW-006, LIB-007 | 120 | `uv run --no-sync pytest -n 2 tests/unit/test_preflight.py tests/unit/test_library_user_parts.py tests/unit/test_runner.py` | 0.80M |
| **V3** `validate` warns (2), after V2 | module-writer | `preflight.py`, `mechsim/facade/files.py`, `service.py`, `protocol.py`, `mechsim/cli.py`, `web/app.js`, `designs/GUIDE.md`, `docs/spec/des.md`, `fac.md` | DES-058, FAC-010 | 100 | `uv run --no-sync pytest -n 2 tests/unit/test_preflight.py tests/unit/test_cli.py tests/unit/test_facade_service.py tests/unit/test_design_guide.py` | 0.55M |
| **D1** what lies beside a design (5, and 3's baseline rule), after V2 and R2 | schema-author | `mechsim/record/archive.py`, `reader.py`, `mechsim/testing/runner.py`, `driver.py`, `baseline.py`, the suite part of `score.py`, `schemas/baseline.json`, `docs/spec/rec.md`, `tst.md`, `sco.md` | REC-030, TST-027, SCO-011 | 110 | `uv run --no-sync pytest -n 2 tests/unit/test_record.py tests/unit/test_baseline_schema.py tests/unit/test_runner.py tests/unit/test_design_catalog.py` | 0.55M (reviewed with V3) |
| **L2** the report in plain words (4), last | module-writer | `mechsim/physics/native/translate.py`, `mechsim/testing/core_driver.py`, `core_wiring.py`, the report part of `score.py`, `mechsim/record/archive.py`, `docs/spec/sco.md`, `phy.md`, `designs/GUIDE.md` | SCO-013, PHY-037, PHY-039, SIG-031 | 130 | `uv run --no-sync pytest -n 2 tests/unit/test_scoring.py tests/unit/test_native_run_lines.py tests/unit/test_core_driver.py` | 0.85M |
| **Reader** and its fix brief | general-purpose (Opus), fresh; then a writer | a folder outside the repository | ACC-055 | 60 | the `mechsim` commands | 0.85M |
| **Gate** | reference-validator Sonnet, invariant-auditor Opus, Fable review, Haiku sweep | gate briefs | all | 20, 40, 45, 40 | from CI's logs | 0.85M |
| Coordinator | inline | landings, baselines, queue, cost log | | | | 0.40M |

One full run per brief at its end: `uv run --no-sync pytest -n 2 -m "not long_run"` (split, in the background), and the `long_run` tests of what it touches: round 11 reached its gate red for want
of them. CI has the rest.

### What each must show

- **E2.** A 2 kg payload on a driven carriage, welded, caught in the air, released; a drop onto a plate; a body at its terminal speed; each with the others: the carriage's joint against the sum of m (a - g), every
  step, to 1e-9 of the weight. Before: 2513 N for 196 N on a weld made at 0.1 m/s. Each oracle fails with its correction left out. A model with none of the three is bit for bit as before. The second-order solver
  keeps its start force, as for ropes. Stored digests and both baselines are recorded once, after the review; a pass criterion that changes status is a stop.
- **E3.** The slack chain of E1's review no longer snaps before its load was ever pulled; an overload snaps in the step whose applied force first exceeds the limit. The four-bar's coupler (8 rigs), the load hung off its
  centre and the driven rod run through with every segment taut exactly when it is at least its rest length, or end in an error that says why no such set exists. The cause is not traced yet: the brief
  starts with it, and stops for the coordinator before any rule that would move a recording of today.
- **R2.** `rated_load:<tool>` reads what the rating line prints; the lift with 1.5 kg on its 1 kg gripper fails a case that asks. Impact: an event is a rise above the threshold within a stated time; ramps of known
  length on either side of it; without the new field the rows are today's; G7 and G9 have their catch judged again.
- **T2.** The gate reviewer's turntable (`/home/user/coord-tools/gate-machine/turntable/`, part types of its own, a turning joint, a gear), native and emulated, beside the lift.
- **V2.** Each rule has one place; the property test of DES-058 adds mistakes to the arm and the four-bar, not removals from the arm alone; `#include <stdio.h>` is refused by `validate` with file and line; a type with three mistakes
  is told three; a wrong rope part is told beside an open value. No design that runs is refused.
- **V3.** Each of the eight silent mistakes of the gate's decision 2 gives a warning with the instance and what to do, exit 0; the shipped designs and cases give none, or each is listed for the owner.
- **D1.** Two parts files, one design file: the suite's report and diff name the file that changed. An archive of a design with `integrity.yaml`, overrides, STEP and hulls repeats its recording from its own files, bit for bit.
  Older archives and baselines read as before. A `pass` or `fail` entry is never replaced by `not_run`.
- **L2.** A table of every approximation line with its plain text, for the owner. Printed lines hold no requirement number, ruling or formula; the archive keeps today's text word for word.

## Waves

| Wave | Briefs, side by side | Why |
|---|---|---|
| 1 | E2, V2, R2 | Disjoint files; one C++ writer at a time |
| 2 | E3, V3, D1, then T2 as a core is free | E3 follows E2 in one file; V3 needs V2's module; D1 needs `runner.py` after V2 and `score.py` after R2 |
| 3 | L2 | It rewrites lines that E3 and D1 touch |
| 4 | Reader, its fix brief, the gate | Needs everything landed |

Each writer in its own worktree (`git worktree add ../MechatronicsSimulator-12-<letter> -b wip/12-<letter>`) with its own build directory, `-n 2`. Landings `wip/12-land<n>`, one per wave, four workflows green, a merge
commit into `round/12-milestone-9`.

## Review steps per stage

Oracle tests, a Fable review from the spec and the diff alone, the Sonnet audit beside it, one fix round, a fresh narrow re-check with the first review's text. Together: R2 with T2, V3 with D1. Back to the owner: the close commit;
the contracts (the impact check's new field, the quantity `rated_load`, the warnings in `validate`'s answer, the baseline's second digest, the archive's entries); ADR 0016's amendment if E3 needs one; L2's table of lines; one stage
commit in five, E2's first.

## Cost

Central about 7.4M (low 5.5M, high 11M). Round 11 came to 7.8M of work, 1.5 times its central, and the reader's findings were not in its table: here they are, 0.6M. Usage reserve (W-04): current usage is
not known to the coordinator; the owner reported no limit on 2026-12-12; the 90 percent stop applies if a limit returns.

## Decisions for the owner (planned defaults apply once the plan is signed off)

1. **Scope.** (A) the eight rulings and T2 (default). (B) A, and a brief that speeds up the load on the gantry's rope, measured first, recordings unchanged or stopped, about 0.6M more. (C) instead, the first roadmap item, a stepper with
   its winding currents (closes ACC-038, and motor heating starts from it), about 1.5M to 2M; the rulings then wait. I would take the stepper as milestone 10.
2. **One round or two.** (A) one, reported at the gate (default). (B) two with a stop between: the recorded forces first (E2, E3, R2, D1, about 3.5M), the words after (V2, V3, L2, T2, the reader).
3. **The impact check's new field**, the time a rise is counted over: (A) optional, absent it is today's one step, so no design of today changes; the gantry gets 20 ms, its window, as a placeholder (default). (B) required.
4. **Warnings.** (A) `validate` prints them and the run's report repeats them; no status changes (default). (B) `validate` alone.
5. **If the taut set cannot be settled without moving a recording of today.** (A) E3 ships the snap alone and the rest comes back to you (default). (B) recordings may move, listed at the gate.
6. **The reader's proof.** (A) a blocking item of the gate, as in milestone 8 (default). (B) reported only.

## Assumptions

1. "The plan to next milestone" asks for this plan, not for a start: no agent runs before the sign-off.
2. The round is cut from main once PR #13 is merged.
3. All eight rulings go into one milestone, as each recommendation said "next milestone".
4. "Corrected once" (ruling 6) allows the stored digests, the gantry's and the arm's baselines to move once, for values and not for statuses.
5. The default solver is the one held to 1e-9; the opt-in second-order solver keeps its reading, as ENG-047 says for ropes.
6. Plain words are for an engineer who can write YAML and C; English only.
7. New fields are optional, and a design, case, baseline or archive of today reads as it does today.
8. The guide stays one page; it may grow past 480 lines by what V3, R2 and L2 need, and is cut elsewhere where it can be.
9. The gantry team's open values (the hook, the impact parameters, G12's limits) stay placeholders.
10. The other carried rows of `docs/milestones.md` stay carried.
11. Four cores and one C++ build at a time bound the waves; the coordinator keeps to at most three writers at once.
