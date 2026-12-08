# mechsim/integrity/: contract

Mechanical integrity over a finished run (INT, ADR 0009; the tier 2 Python side of round 5 ruling 5). Rules of each
check: `docs/spec/int.md`, section "Check rules". Schema `schemas/integrity.json` from `config.IntegrityConfig`;
regenerate with `uv run python -m mechsim.integrity.config --write-schema`, never hand-edit.

| File | Holds |
|---|---|
| `plugin.py` | `IntegrityCheck` (ABC: `name`, `tiers` fidelity tiers, `parameters` model, `evaluate(inputs, parameters, tier) -> CheckResult`, `check_tier`), `RunInputs(times, members, materials, temperature, load_factor, minimum_safety_factor, deflection_limit, joints, series, ropes, design_tension)` (`windowed(start)`: every per-sample input from the first sample at or after `start`, TST-044; `until(end)`: up to the last sample at or before `end`, the rows a flagged member keeps), `CarriedLoad(joint, body, force, moment)` (`MemberInputs.carried`: the negated recorded reaction of each carried body, ruling 72), `MemberInputs`, `SectionProperties` (I_y, I_z, c_y, c_z, `single_axis`), `RopeLoads`, `Wrenches` (member frame, (rows, 3) each), `JointLoads` (mount or fastener, world-aligned reaction), `NodeChain(first_body, count, root, parent_body, position, orientation, segment_length, stiffness, carries)` (`to_limits()`; `carries`: the member carries a joint, ruling 71), `MemberInputs.spring_offsets` (rows, N) rad (INT-028), `BodyPoses(positions, orientations)` (`RunInputs.bodies`, `MemberInputs.nodes`), `MaterialView` protocol (= `materials.IntegrityMaterialView`), `Spread`, `CheckRow`, `CheckResult` (`cycle_counts`, `notes`, `series` (subject, value per sample; deflection, SCO-028), `rows_of_tier`), `ForceQuantity`/`TimeQuantity`, `IntegrityError` |
| `beam.py` | `axial`, `normal_stress`, `shear_stress`, `fibre_histories`, `node_moments(member, bodies, offsets=None) -> (moments (rows, N), x_j)` (k times each node body's rotation about z relative to the one before, minus the spring's yield offset; root frame before a clamped node 0, a pinned root's springs from node 1), `carried_at(member, bodies) -> (s, F . y, C)` (rows, n) from the previous row's poses and reactions, `carried_reads(member, loads, moments, bodies, factor) -> CarriedReads(values, positions, found, bound, causes)` and `row_reads(...)` (ruling 75: M(s-), M(s+) of each cluster from the clean samples' lines; bound only for a couple in a cluster, three or more loads, a clamped root's stub; derivation in the section "Moment under a carried load"), `member_normal_stress(loads, section, member, bodies, factor, offsets=None)` (ends, every spring, and on a carrying member every read, INT-005), `member_sections(...) -> [SectionHistory(index, position, corners, present)]` (every section of `member_normal_stress` with its four signed corners and the rows that have a value; fatigue governs by damage and leaves out a read lacking rows, with a line, ruling 75), `carried_couples(member, bodies, item)`, `node_deflection(member, bodies)` (ruling 28: node origins and far end from the clamped root's tangent or the pinned chord), `end_conditions`, `effective_length_factor`, `first_frequency`, `mount_stress`, `peak`; ruling 79: `hogging_intervals(member)` (m, where the own weight's moment hogs, by end conditions), `own_weight_bound(member, gravity)` = 3 rho A abs(g) l^2, `hogging_rows(member, bodies)` (rows with a carried couple applied inside a hogging stretch; the strength check's line `checks/strength.hogging_note`, tier 1's `tier1.node_record` and `tier1.trace_notes`) |
| `checks/*.py` | One check per module, each exporting `CHECK`: `strength` (tiers 1, 2), `deflection`, `buckling`, `fatigue` (`rainflow`, `reversals`, `cycles_to_failure`, `damage`), `fastener` (`rating(name, kind, ratings)`: the one rated-fastening rule of both tiers), `impact` (`events`), `resonance` |
| `registry.py` | `discover()`: modules under `checks/` with `CHECK`, plus entry points `mechsim.integrity_checks`; duplicates and non-checks are errors |
| `config.py` | `IntegrityConfig` (discriminated `checks` generated per registered check plus `RopeSnapEntry` `rope_snap` (tier 2 only, INT-031, ruling 53), `thermal` slot; no halt key, rulings 4, 50), `entries()` (strength and deflection always; `rope_snap` is no check), `rope_snap()`, `load_config`, `parse_config`, `config_for(design_dir)` (`integrity.yaml`, default when absent), `--write-schema` |
| `inputs.py` | `node_chains(model, names=())` (each lumped member's nodes after the neutral bodies, root to tip; by the recorder's body `names` when given; unknown parent or another member's node as parent an `IntegrityError`, INT-006), `recorded_body_count(model)`, `body_names(series)`, `spring_offsets(model, events, rows, first_springs=None)` (first springs from the prepared native document via `RecordingView.first_springs`, else the model with an unknown joint type an `IntegrityError`; per member (rows, N) from the recorded `model_change` events `spring_offset spring <i> value <v>`, in effect from their row; spring order `SPRINGS_PER_JOINT` per neutral body, then member nodes); a flexible build's recorded body count must equal neutral bodies plus nodes, and a flexible run without body poses is an `IntegrityError`; `run_inputs(build, recording, materials, design_load_carried=False)`: body poses from `physics/bodies/*`, members from `BuildResult.members` (+ calibrated frequency from `lumped`), end-loads from `recording.recording.series["physics/members/..."]` by column name, fastenings from `physics.fastenings` with joint reactions, ropes from `physics.ropes` with `physics/ropes/max_tension`, design-load factor, minimum safety factor, accuracy target, ambient temperature; `section_properties` (`second_moment_y`, `fibre_y`, `fibre_z`; single-axis fallback) |
| `table.py` | `evaluate(config, inputs, lines=(), validity=()) -> IntegrityReport` (a flagged `CarriedValidity`: the member's and its mounts' rows from `inputs.until(since)`, flag `not_valid`, detail `not_valid_from`, deflection history NaN after, `not_valid_note`; rulings 69, 72) (subclass of `testing.driver.IntegrityResults(members, ropes)`: rope rows with `snap`, `design_load`; `approximation: single-axis section` member flag; + `checks`, `load_factor`, `notes`, `times`, `cycle_counts()`, `deflection_series(member)` (SCO-028), `report_json()`); `THERMAL_NOTE`, `CARRIED_NOTE` (TST-043), `window_note(start)` (TST-044) |
| `export.py` | `load_case(view, members, design_name, design_version, run_id, *, design_blob=None, evaluate_from=None, joints=None) -> LoadCase` (`to_json`, `to_csv`; member ends `entries` in the member frame, and `joints`: `JointEntry(joint, kind mount|joint, body (parent), child, force, torque, member, combined)` of `JointPeak(quantity, unit, time, magnitude, direction, location)` from the view's `kinematics` and the negated recorded reactions, world frame, location the child origin; `joints` the design file's joint names, None every recorded joint; INT-032, INT-033, spec section "Load handoff"), `design_joints(archive)` (the archived design file's joints; None for no file or a non-HDF5 stand-in), `notes` (no kinematics: joints not exported; all recorded joints), `write_beside(archive, results, recording, metadata)` -> `<run>.integrity.json`, `<run>.load_case.json/.csv` (blob from `metadata.design_hash`, window from the report's first time) |
| `fea_import.py` | `FeaResult`/`FeaMemberResult` (schema `schemas/fea_result.json`; `--write-schema`), `load_result(path)`, `import_results(result, design) -> members` (INT-034, INT-035: version check, member flexible and not open, round-trip write of `calibration` with `source: fea`, idempotent), `FeaImportError`, `main` = `python -m mechsim.integrity.fea_import <result.yaml> --design <design.yaml>` (exit 0, 2; frequencies in Hz only); the `mechsim fea-import` subcommand arrives with the facade method in a following brief (FAC-001) |
| `tier1.py` | Tier 1 party setup (INT-023, INT-028): `enabled(config)` (listed `strength` -> stress, `buckling`, `deflection`, `fastener`; `strength` tier 2 -> `yield_offset`), `tier1_enabled`, `first_springs(native)` (from the prepared native model document: neutral bodies' revolute, prismatic 1, planar 3, fixed, spherical, free 0, other types an `IntegrityError`; then N per member), `limits_table(build, model, config, materials, native)` (member count checked against the document; each member's `nodes` from `node_chains`, null without) (JSON dict, format `mechsim-integrity-limits-1`; unrated `fastener` fastening -> `IntegrityError`), `Tier1Service(designs_root, config=None, design_dir=None)`: `configuration(build)` (None without the file), `(build, model, native)` -> `Tier1Setup(limits, yield_offset, approximations)` or None (no file, no tier 1 check); `YIELD_RULE`, `NOT_EVALUATED` lines, `BEFORE_EVALUATION_KIND` (TST-044), `MODEL_REQUESTS`, `PARTY` |
| `service.py` | `IntegrityService(designs_root, config=None, design_dir=None)`: wired by `testing.core_driver.core_services` as `Services.integrity` (`(build, case, recording) -> IntegrityReport | None`, None without `integrity.yaml` beside the design file, ruling 27); materials from `MaterialSet.from_files(<design folder>/<materials.overrides>)`; the case's `integrity.design_load_carried` and `evaluate_from` shape the inputs and lead the notes |

## Conventions

- End-loads in the member frame (ruling 24); internal axial force -F_start.x, +F_end.x.
- Member axis for direction-dependent strength: the lumped member's placement x in its parent frame (`inputs.member_axes`, ruling 24); body x when the build has no lumped record (rigid build).
- Rigid build (rulings 29, 34, 60): a member with no lumped record and no recorded end-loads gets `loads` None; each
  check reading end-loads gives NaN rows flagged `end_loads_not_evaluated` (`plugin.not_evaluated`), the table NaN
  stress and safety factor, one `rigid_note` per member; the load case leaves it out.
- Node indices by published body names (brief I3): tier 2 the recorder's, tier 1 `tier1.published_names(model,
  native)` (the prepared document's neutral bodies, run-time payload bodies included, then each document member
  entry's nodes: `segments`, plus node 0 when `ends` is simply_supported); table key `bodies` is the exact published
  count, required by the party when any member has nodes. A rigid member with only some end-load series recorded is
  an `IntegrityError` (partial recording).
- Deflection from the recorded node poses times the load factor (ruling 28); a member without nodes (a rigid build) is a NaN row flagged `deflection_not_evaluated` with a note; impact rows flag `impact_margin_below_minimum`.
- Fastener ratings from configuration only in milestone 3 (catalog grade ratings owed, ruling 27).
- Table values at the design load (recorded loads times 1 + allowance from the design file, INT-019), factor 1 when the case carries it (TST-043).
- Strength adds `CarriedReads.bound` (detail `unresolved_moment`, `unresolved_stress`, `unresolved_note`) only where the rule of ruling 75 does not resolve a cluster; fatigue reads `member_sections`, impact `member_normal_stress` (ruling 72).
- `NodeChain.carried` ((body, joint) per carried joint) and each mount fastening's `member` go into the limits table for tier 1 (ruling 75).
- Strength reads the ends and every node spring (k times the relative node rotation minus the yield offset); a member that carries a joint also the moment under the load in each segment (ruling 71); a member without nodes reads its ends with a note (INT-005).
- Safety factors use the minimum strength spread for flags and the table; spreads kept in `CheckRow.margin`.
- Post-run integrity never emits `integrity` events (ruling 26): only the tier 1 party (`core/integrity/`) does.
- Runner: `Services.integrity` result attached to metadata; `IntegrityError` ends the run as `run_failed`;
  `write_beside` after the archive is written.
- Facade: `integrity_results(run_id)`, `load_case(run_id, format)` (FAC-013); `validate` file kind `integrity`.
- `report_json()` keys: `checks`, `cycle_counts`, `load_factor`, `notes`, `table` (R's `to_json`).

## Section index

| Section | File | Line |
|---|---|---|
| Stress from end loads | beam.py | 43 |
| End conditions and frequency | beam.py | 83 |
| Quaternions and node deflection | beam.py | 121 |
| Node moments | beam.py | 204 |
| Moment under a carried load (rulings 71, 75) | beam.py | 254 |
| Member stress and sections | beam.py | 547 |
| Peak and mount stress | beam.py | 661 |
| Section and series readers | inputs.py | 41 |
| Member axes and node chains | inputs.py | 108 |
| Spring offsets | inputs.py | 201 |
| Body count and poses | inputs.py | 266 |
| Run inputs | inputs.py | 325 |
| Carried loads, ropes and joints | inputs.py | 431 |
| Material view | plugin.py | 57 |
| Run inputs | plugin.py | 105 |
| Results | plugin.py | 343 |
