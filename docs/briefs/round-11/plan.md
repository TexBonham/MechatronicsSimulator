# Round 11 plan: milestone 8 (for the owner's sign-off)

Status: signed off by the owner 2026-12-23 with decisions 1 to 5 at their defaults ("Merge PR 12, start round").

## Goal

Someone who has never seen this repository can bring their own machine: describe it from a written guide, with their own
motors, belts and part types in files of their own, and be told by `mechsim validate`, in words they can act on, what
is missing. Most of it is ruled (milestone 7 gate, decisions 2, 3, 4, 6, 7, 8).

The gate's proof: a fresh agent, given only the guide and the command line, builds a motorised machine outside the
repository with a motor part of its own, runs it and scores it, with no shipped file edited.

## Briefs

Estimates at round 10's measured rates: writer 217K, stage review 252K, fix round 100K, Sonnet audit 96K.

| Brief | Agent, model | Owns | IDs | Cap | Filtered command while iterating | Full suite, once at the end | Estimate all in |
|---|---|---|---|---|---|---|---|
| S1 small carry | coordinator, inline | `tests/invariant/test_default_tier_digest.py`, `docs/spec/inv.md` | INV-022: the design and case files' text out of the digest (decision 8) | | `uv run --no-sync pytest tests/invariant/test_default_tier_digest.py` | CI | 0.05M |
| V1 checks and guide | module-writer, Opus | new `mechsim/builder/preflight.py`, `mechsim/facade/service.py`, `mechsim/cli.py`, new `designs/GUIDE.md`, `designs/README.md`, `docs/spec/des.md`, `fac.md`, `tst.md` | new DES-058 (what a run would refuse, `validate` refuses, all of it at once: a motor without firmware, driver, coils, supply or transmission; a firmware target that does not exist); FAC-010 (`validate` takes `--design` for a case outside the repository); TST-027 (`--write-baseline` writes nothing when a design did not load, decision 7) | 110 | `uv run --no-sync pytest tests/unit/test_facade_service.py tests/unit/test_cli.py -n 2` and its own new file | the fast tier | 0.65M |
| U1 the user's parts, and types by model | module-writer, Opus | `mechsim/library/registry.py`, `mechsim/integrity/inputs.py`, `tier1.py`, `checks/fastener.py`, `mechsim/testing/core_driver.py`, `core_wiring.py`, `runner.py`, `mechsim/builder/wiring.py`, `docs/spec/lib.md` | LIB-008, LIB-007: a user's file may add a part of a shipped type; the run's catalog is read everywhere; a type's signal model found by the built-in it declares, not by its name | 120 | `uv run --no-sync pytest tests/unit/test_library_user_copies.py tests/unit/test_library_user_types.py tests/unit/test_runner.py -n 2` | the fast tier | 0.65M |
| U2 types that say what they are | schema-author, Opus | `mechsim/library/schema.py`, `mechsim/design/schema.py`, ten catalog files, `mechsim/builder/physics.py`, `mechsim/physics/neutral.py`, `mechsim/facade/files.py`, `schemas/`, `docs/spec/des.md` (after V1), `lib.md` (after U1) | LIB-008's rest, DES-043: a type's catalog entry says what it senses or acts on, and which of the three transmission forms it is | 120 | `uv run --no-sync pytest tests/unit/test_component_schema.py tests/unit/test_design_schema.py tests/unit/test_library_user_copies.py -n 2` | the fast tier | 0.65M |
| R1 ratings and ranges | module-writer, Opus | new `mechsim/integrity/checks/rating.py`, `designs/gantry/integrity.yaml`, `mechsim/scoring/`, `docs/spec/int.md`, `sco.md` | new INT-039 (a hook's or end effector's load against its rated capacity, decision 6); new SCO-033 (the report names a stepper driven coarser than 16 microsteps, or run to its curve's last speed, decision 2) | 80 | `uv run --no-sync pytest tests/reference/test_integrity_checks.py tests/unit/test_scoring.py tests/unit/test_scoring_steppers.py -n 2` | the fast tier | 0.5M |
| P1 the proof | general-purpose, Opus, fresh; no repository contract in its brief | a folder outside the repository | new ACC-055 | 60 | the `mechsim` commands | none | 0.15M |
| Gate | reference-validator Sonnet, invariant-auditor Opus, Fable gate review, Haiku close sweep | gate briefs | all | 20, 25, 45, 40 | from CI logs | CI on the gate head | 0.75M |

`core/` and `firmware/` are not touched, so no C++ build is needed locally beyond the extension.

## Waves

Each writer in its own worktree (`git worktree add ../MechatronicsSimulator-11-<letter> -b wip/11-<letter>`), `-n 2`.
Landings as round 10: `wip/11-land<n>`, the four workflows green, a merge commit into `round/11-milestone-8`.

| Wave | Briefs | Why they can run together |
|---|---|---|
| 1 | S1, V1, U1 | Disjoint files; V1's checks are a module of their own, U1 changes how types are looked up |
| 2 | U2 (after V1 and U1), R1 (after U1) | U2 owns the schemas and builder, R1 the checks and scoring |
| 3 | P1, a fix brief for what it finds, then the gate | P1 needs everything landed |

## Review steps per stage

Oracle tests in each brief:

- V1: a list of single mistakes made to the arm and the four-bar, each refused by `validate` with the instance, what is
  missing and what to add. For every shipped design and case, `validate` passes. A property test ties the two: a
  mutated design that `validate` passes must also start a run.
- U1 and U2: `test_library_user_copies.py` already tries every shipped type renamed; LIB-008's stub must turn green with
  its `REFUSED` table empty, and a renamed copy's recording must equal the shipped type's bit for bit.
- R1: the load at the hook against m (g + a) by hand; the stepper line on a half-step design, on a motor within 1 % of its
  curve's last speed (where it is already lost), and none on the shipped ones. A run then reads the hook's or end
  effector's rating, so the type leaves `READ_BY_NO_RUN` (`tests/invariant/test_lib_stubs.py`) and gets its LIB-021 test.

Then a Fable review from the spec and the diff per brief (U1 and U2 together once both are written, if U2's review would
otherwise repeat U1's), the invariant auditor beside it (Sonnet; Opus at the gate), then the commit candidate. Back to the
owner: the gate and close commits, the catalog format change of U2 (a contract), INT-039's and SCO-033's wording, one stage
commit in five.

## Cost

Central about 3.4M (low 2.6M, high 5.8M). Rounds 8, 9 and 10 ran 1.5, 1.1 and 1.7 times their central; the high figure is 1.7
times this one. Usage reserve (W-04): the owner reported no usage limit on 2026-12-12; the 90 percent stop applies if a
limit returns.

## Decisions for the owner (planned defaults apply once the plan is signed off)

1. Theme: (A) the user's own machine, the scope above (default); (B) A and a brief that speeds up the load on the
   gantry's rope, measured first, recordings unchanged bit for bit or stopped, about 0.6M more; (C) instead, the first
   roadmap item: a stepper model with its winding currents, which would close ACC-038 and is where motor heating starts,
   about 1.5M to 2M; the ruled items above then wait or are added.
2. An unfinished design at `validate`: (A) refused with the whole list of what is missing, as the run would refuse it
   (default); (B) passes with warnings, and `--strict` refuses.
3. A type of the user's own (U2): the new catalog entries are (A) optional, so a file written for today's format still
   loads and behaves as it does today (default); (B) required, so an old file is refused and says what to add.
4. The gantry with INT-039: its placeholder hook (5 kg) is below the overload limit (5.216 kg), so the check will flag it:
   (A) shipped at `warn`, as the tip-over check is, until the gantry team names a hook (default); (B) at `fail`.
5. The proof (P1): (A) a blocking item of the gate (default); (B) reported only.

## Assumptions

1. "Then start next round" asks for this plan; the standing rule that no agent starts before a plan is signed off holds.
2. Round 11's branch is cut from main once PR #12 is merged. If the owner prefers to wait with the merge, it is cut from
   `round/10-milestone-7`, and `HEADS` in `tests/invariant/test_inv_stubs.py` names it either way.
3. The mistakes to catch are those the gate reviewer planted or met, and every refusal in `core_wiring.py` that depends on
   the design alone; mistakes that need the case or a run stay where they are.
4. The guide is one page in the repository, for someone who can write YAML and C; no video, no web page, no form editor
   (a roadmap item).
5. "A user's own type" means a new name, values and tiers on one of the shipped models, or a Python plugin (LIB-007). A new
   law of motion for a transmission would need an engine element and is not in this round.
6. U1 and U2 leave every shipped recording bit for bit equal (invariant 6); INV-022's digests move once, by S1.
7. The gantry's baseline gains the rows of INT-039; no other status moves.
8. ENG-029's rope speed, ACC-038, the fidelity items, a second chip and the gantry team's placeholders stay carried
   (`docs/milestones.md`, "After milestone 7") unless decision 1 says otherwise.

## Amendment 1: a machine wholly outside the repository (2026-12-23)

Scope approved by the owner 2026-12-23 ("Add both pieces"), and the plan below with its assumptions the same day ("Start both in
turn"): each brief is dispatched when its wave comes. The goal says "no shipped file edited", and two things stand in its way: `firmware.path` is relative to the
repository and an application needs a line in `firmware/CMakeLists.txt`; no command takes a user's catalog, and the archive
does not record one.

| Brief | Agent, model | Owns | What it adds | Cap | Filtered command while iterating | Estimate all in |
|---|---|---|---|---|---|---|
| F1 firmware beside the design | module-writer, Opus | `firmware/CMakeLists.txt`, `firmware/cmake/`, `core/controller/src/host_build.cpp`, its header and binding, the `Firmware` class of `mechsim/design/schema.py`, the firmware build half of `core_wiring.py`, the firmware check of `preflight.py`, `mechsim/cli.py`, `designs/GUIDE.md`, `docs/spec/des.md`, `fw.md`, `ctl.md`, `fac.md` | An optional field `firmware.application`: a folder beside `design.yaml` with the C sources. The shipped tree builds it for the host and the chip, under the same rules (C11, warnings, includes: invariant 8). Absent, a design builds as today. A command that writes the design's `channels.h`, which today takes a Python script | 110 | `uv run --no-sync pytest tests/unit/test_firmware_presets.py tests/unit/test_preflight.py tests/unit/test_design_guide.py -n 2` | 0.65M |
| C1 the user's parts at the command line, and in the archive | module-writer, Opus | the design loader in `mechsim/design/schema.py`, `mechsim/testing/runner.py`, `core_driver.py`, `mechsim/facade/service.py`, `files.py`, `mechsim/record/archive.py`, `designs/GUIDE.md` (its parts section), `docs/spec/des.md`, `rec.md`, `lib.md` | An optional field `catalog`: a folder beside `design.yaml` with parts files. `validate`, `run`, `suite` and replay read it with no option to give. The archive keeps the text of those files, and of the firmware sources when they lie beside the design, so a run can be repeated from its archive | 110 | `uv run --no-sync pytest tests/unit/test_runner.py tests/unit/test_record.py tests/unit/test_facade_service.py -n 2` | 0.65M |

Each ends with the fast tier once, then a Fable stage review, the Sonnet audit and four green workflows, as the others.

| Wave | Briefs | Why |
|---|---|---|
| 1 | S1, V1, U1 | running |
| 2 | U2, R1, F1 | F1 needs V1; in `design/schema.py` F1 owns the `Firmware` class alone, U2 the rest |
| 3 | C1 | needs U1 and U2 (what a parts file may hold) and F1 (the sources it archives) |
| 4 | P1, a fix brief, the gate | P1 now runs with no file of the repository changed, and `git status` proves it |

Oracles: the arm copied outside the repository with its firmware and a parts file beside it records the same as the shipped arm,
bit for bit, native and emulated; a source that includes anything but the board interface is refused there too; two designs of
one name in two folders do not share a build; an archive's own files, written to a new folder, give the same recording; a parts
file edited after the run does not change what a replay shows. The shipped designs' archives do not change by a byte's worth of
data (INV-022, INV-023).

Cost: 1.3M for the two at round 10's measured rates (the 1.1M first given was too low). The round's central figure goes from
3.4M to 4.7M, low 3.6M, high 8.0M (1.7 times the central, as rounds 8 to 10 ran at worst).

### Assumptions of the amendment

1. Both fields are optional and stated in the design file, not found by a folder's name: the design says what it uses, and every
   design of today loads and records as before.
2. The folders lie beside `design.yaml` or below it; no path leads out of the design's folder.
3. A name in the user's catalog that the shipped one has is an error, never a replacement.
4. `core/` is touched after all: one field of the host build's request. No arithmetic, no digest moves; F1 rebuilds the extension in
   its own worktree and CI runs the sanitizer build.
5. The archive gains entries only for a design that uses either field; its format number goes up only if an older reader would fail
   on them.
6. A chip of the user's own, a user's Python plugin packaged beside the design, and saving firmware or catalog files through the
   browser are not in it.
7. The new design fields and archive entries are contracts: they come to the owner at the gate.

## Amendment 2: the recorded joint reaction carries the rope force the step applied (2026-12-24)

Scope approved by the owner 2026-12-24 ("Add engine fix"), and the plan below with its assumptions the same day ("yes, start the engine
fix after the merge"): dispatched when landing 2 has merged. Found by
R1's stage review: G7 and G9 read 15.2 kg on the hook where the payload pulls 72.6 N (8.51 kg at the factor). Cause, derivation and
measurements: `m8-e1.md`.

| Brief | Agent, model | Owns | What it changes | Cap | Filtered command while iterating | Estimate all in |
|---|---|---|---|---|---|---|
| E1 the rope's force in recorded reactions | module-writer, Opus | `core/engine/src/multibody_provider.cpp` and its header, `rope.cpp`, `rope.hpp`, `core/engine/tests/`, `core/engine/CLAUDE.md`, `docs/spec/eng.md` | The force of a rope in a step's recorded joint reactions is the one the step applied, not the one at its start | 120 | `MECHSIM_JOBS=2 tools/locked_build.sh core debug -LE reference -R 'rope\|taut\|carried\|static'` | 0.45M |

Wave 3, beside C1 after landing 2: no file in common, each in its own worktree. Then a Fable stage review with a balance oracle of its own, the
Sonnet audit, four green workflows, and landing 3 with C1.

Tried on the engine with a trial change (patch kept, not in any branch):

| Case | Payload joint, largest: before, after | Criteria that change status | Bodies move by at most |
|---|---|---|---|
| G5 | 55.85 N, 55.85 N | none of 3 | 3.0e-7 m |
| G6 | 63.00 N, 63.00 N | none of 2 | 9.0e-7 m |
| G7 | 129.48 N, 72.58 N | none | 3.1e-5 m |
| G9 | 129.63 N, 72.58 N | none of 7 | 3.1e-5 m |

G12, G15 and G16 were running when this was written. The round's central figure goes from 4.7M to 5.15M.

### Assumptions of the amendment

1. Ropes only. A payload held by a weld, contacts and air drag are recorded the same way; E1 measures them and reports, and changes none of
   them: the gantry has air drag in every case, so its stored digest would move. The owner decides at the gate.
2. The motion of a run with a rope changes a little too, because the recorded reaction bends the rails in the next step (ENG-052).
3. The load cell reads the corrected force, so firmware sees it. No design or firmware file changes for it.
4. Runs without a rope record bit for bit as before.
5. No tolerance is loosened and no criterion may change its status; either one stops the work and comes to the owner.
6. A push of 2.4 N for one tick stays (G7, 12.061 s): it comes from the rope's damper as accepted in ENG-047, and acts in the motion too. The spec states it.
7. G7 and G9 stay flagged at about 8.5 kg against the 5 kg placeholder.
8. `test_cases/gantry/bridge_baselines/` is a record of its date and is not edited.
9. The new sentence in the engine spec is marked proposed and comes to the owner at the gate.
