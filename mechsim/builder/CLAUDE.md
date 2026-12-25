# builder/: contract

Model builder (BLD, ADR 0003). Failures raise `BuildError(failures)` listing all; nothing partial (BLD-025).

`build(design, registry, materials, *, chips=None, supported_elements=None, adapter="any", step_importer=None,
base=None, blob=None, rigid_members=False) -> BuildResult`. `base` defaults to the loaded design's folder (`Design._source_dir`); `supported_elements` None accepts all; `blob` defaults
to source_hash, zeros when unset; `rigid_members` builds flexible bodies rigid, member list kept (BLD-033).

## BuildResult (`result.py`)

| Field | Holds |
|---|---|
| `design`, `module_instances` | the Design; instances in KER-009 tick order (`build.module_order`, D1 seeding) |
| `physics` | neutral `PhysicsModel`; None for a draft with open physics (run step stays the 1 ms default) |
| `wiring` | instances (parameters, emits, consumes, mounts, rails, `senses` `Sensing(joint, payload, joint_reaction, body, position, actuate_above, reversed)`, `acts_on` joint, `torque_speed` ((rad/s, N m), ...) from the part curve; BLD-035), `core_type` (the type's `plugin.cpp`; ask it by `wiring.core_type(instance)`, never compare `type` with a name: LIB-008, `tests/invariant/test_known_by_built_in.py`), `length_parameters` (quantity parameters of dimension [length]), bindings (pin, mode, channel), rails, gating, operator_links, `buses` (`BusWiring` name, kind, index, peripheral, clock Hz, pins (pin, bus mode; SPI chip selects as `spi_cs`), devices (component, address or chip-select index)) and `frame_devices` (`FrameWiring` component, channel, clock_pin, data_pin, data_rate Hz), from the design's `buses` and `frame_devices` (SIG-040) |
| `chip` | name, placeholder, bindings, `channels_header` (`channels.h`: `MECHSIM_CH_<SIGNAL>` per binding, then `wiring.serial_macros` per bus device `MECHSIM_CH_<COMPONENT>_BUS` and `_ADDRESS` (I2C, hex) or `_CHIP_SELECT` (SPI), per frame device `_FRAME`; a macro two bindings share fails the build, BLD-043) |
| `members`, `lumped` | structural members (BLD-008: the field brief R records; each with `mounts`, the fixed joints on it); `LumpedRecord` (spans, masses, E I / l of the calibrated section, `calibrated`, recorded calibration, `stiffness_scale`, `mass_scale`) |
| `pending`, `notes` | open-value paths (sorted); non-fatal notes |
| `payload_ropes` | `(design, registry, collector)`: neutral `Rope` of each design rope ending at a case payload (its drag failures and notes into `collector`, BLD-042) (`to_body` = the payload's name, `to_point` = the design's point, from the payload's top face centre); empty without physics (BLD-032) |

`to_json()` is canonical: run-twice byte equality (BLD-026).

## Build order

1. `physics.build_physics`: pending scan, topology (DFS from world), materials, bindings, supports (not rigid);
   stop on pending; bodies (declared mass, else closed forms in `mass.py`), joints, members (section from the design
   or the catalog part, calibrated per BLD-019), contacts, floor, transmissions, ropes, fastenings, overlap;
   validate; supported elements.
2. `wiring.build_wiring`: rails (power_out wires through safety instances), instances, bindings (channel per mode in
   binding order), operator links, chip checks, `channels.h`, buses and frame devices (`_buses`).

## Files

`build.py` (`build`, `module_order`, `unused_value_lines`); `preflight.py` (DES-058: `design_problems(design, registry, root=None, *, failures=None, builds=False) -> list[str]`, what a run refuses whatever the case, no core, no CMake; `validate` tells these lines and `run_case` refuses with them, so a line is worded here alone; the design given as its case runs it, `testing.runner.design_as_run`; an error inside a rule is a line too, `CHECK_FAILED` (`failed_check(error)`), and the other rules go on; `failures` the builder's of a caller that has built, `builds` for a caller that builds the firmware next and so does not ask for the target's name; the core built-ins' pins are the library's `BUILT_INS`, `CHANNELS` restates the board interface's counts, both held by `test_preflight.py`; `names_target(tree, target)`: the target's name as a word in a CMake file of the shipped tree, comments and build output left out; no other tree is asked; a new refusal in `core_wiring.py` that depends on the design alone gets its condition in `run_rules.py`, a line here and a plant in the test; a line that says something is absent, or counts, holds back where an open value could be it; what a run starts goes in the test's `PASSES`); `likely_mistakes.py` (DES-061: `design_warnings(design, registry) -> list[str]`, what a run takes and is likely not meant, and `start_warnings(design, registry, starts)`, the switches a case starts on; no core; asked by `validate`, the list of designs and `runner.run_warnings`, never a reason to refuse; a look per kind of mistake, one that fails is a line, `CHECK_FAILED`, with which `validate` ends with 2 and a run goes on; `TURNED_ROUND` 0.9 of the travel, `OFF_BY` 0.1 of a part's voltage or a motor's current, `LEAST_OF_HIGHEST` 0.1 of a driver's highest voltage, `ASKED_FOR` the ratings known for the voltage a part asks for (of another name less is not told), `OTHER_KIND` 0.5: a number in the part's `placeholders`, and an amplifier's one for a range, has a line only from half down and from double up, the rule that a sound design gets no line before the one that each mistake gets one; the values it says no run reads are found from the runs by the test (`READ`), where a type's new value wants a line; `_Switch.pressed` is `LimitSwitch::convert` of the core and `_reading_at_zero` the wiring's `joint_places` offset, both held by `tests/unit/test_likely_mistakes.py`; a line says what a run does, so a new one gets a run in that test); `run_rules.py` (each condition both `preflight.py` and `core_wiring.py` ask of a design, once: `brake_fault`, `shaft_joint`, `moves_nothing`, `turns_several`, `readable_joint`, `has_curve`, `imu_rates`, `carried_words`, `carried_selections`, `modelled`, `whole_hertz`; its docstring has the five refusals of `core_wiring.py` that keep a statement of their own, and why; `broken_rate(field, rate)`, `rate_fraction`, `SIGNIFICANT_DIGITS`); `held_back.py` (`held_back(design, registry)`: the builder's own functions for one body, rope, transmission or the overlap, asked where nothing they read is open, when `build` gave no model; a new check after `build_physics`'s stop on pending goes there too); `include_rule.py` (FW-006 without CMake: `include_problems(folder, files, board_header) -> [(line, advice)]`, the reading of `firmware/cmake/include_check.cmake` step for step: a change to either is made to both, `tests/unit/test_include_rule.py`, but for `DEEPEST`, which the script needs too); `application.py` (a design's own firmware folder, DES-059: `application_problems(design, header, tree=None) -> list[str]`, asked by `validate` and by the run, the include rule when `tree` is the shipped one; `application_folder`, `application_files`, `application_sources`, `application_digest`, `sources_digest(sources)` the same digest of files already read; `design_channels_header(design, registry)`, the `channels.h` text from the wiring alone, None without firmware or chip; `APPLICATION_TARGET`); `breakable.py` (3 x 3 products and dots elementwise, `_dot`, `_apply`, `_product`, never numpy's `@`, INV-023; `breakable_fastenings(model, names) -> (model, {held body: parent})`, INT-030: each named fastening's held body free under world at its zero-joint world pose, joint name kept, held pair added to the contact exclusions; the run welds it as a payload (ENG-035) and the tier 2 party releases the weld; not fixed, held on the world, a rope end or unknown: `BuildError`; `held_composite(model, held, welds, masses=None, fastening=None) -> (M, I, names)`: everything the weld holds at the reference configuration, below it through any joint, welded to it, lumped members rooted in it (as the engine builds them), ropes hung from it with their far body, recursively (a constraint or rope reaching outside: `BuildError`), I about the held body's com in its frame, `masses` overriding a body's mass (inertia scaled); `weld_gains(model, held, welds, masses=None)`: the native document's weld entry {frequency `WELD_FREQUENCY` 1000 Hz, mass, stiffness M w^2, damping 2 M w, rotational_stiffness I w^2, rotational_damping 2 I w}, written by `CoreDriver` with the case payload at its heaviest scheduled mass); `payload.py` (`with_payload(model, name, carrier, mass, fixed=False, rope=None, starts=None, fitting_mass=None, drag=True)` (`drag` False: the case's `drag: none`, no box drag) (a rope payload needs `fitting_mass`, the rope part's `end_fitting_mass`, LIB-020), BLD-036: box body below the carrier, a fixed child `<name>_fixed` of it when `fixed` (attached at t = 0, never released, ruling 24), else free under world and welded by the adapter; with `rope` (BLD-032) a shackle `<name>_shackle` (`SHACKLE_MASS` 1 g, no shapes) on `<name>_fixed` at the rope's from point, the payload free on `<name>_free` with its top face centre the rest length plus `static_stretch(rope, mass, g)` = (m + mu L / 2) g L / EA below it at the `starts` pose, so every segment starts taut at its static load, the rope from the shackle to that point, never welded); `drag.py` (BLD-042: `body_drag` from the body's one primitive (sphere, box, cylinder; explicit `drag_coefficient`/`reference_area` win; else a failure naming the shape), `rope_drag` (part `diameter`, default C_d `ROPE_COEFFICIENT` 1.2), `environment_entries`, `missing_density` (DES-048 failures, a wind without air density included), `payload_drag(edge)`, `payload_note(name, edge)` (the run's line: coefficient, area rule, com, 1.5 to 150 m/s range at 0.1 m), `speed_range(kind, size)`; a note per default coefficient: Re range `REYNOLDS_RANGES` times nu 1.5e-5 / size); `with_payload` gives the case payload its box drag when the model has `air_density`; `physics.py` (`build_physics`, `primitive_mass`, `lumped_record`,
`element_kinds`, `member_constants`); `mass.py` (closed forms, frames, `z_to`); `structure.py` (`chain_layout`,
`chain_deflection`, `chain_first_frequency`, `loaded_first_frequency`, `node_damping`, `lowest_carried_frequency`, `calibrate` -> `CalibrationScales`, `load_point`, `fastenings`,
`member_mounts`, `rope_element`, `lumped_section`; the linearized engine chain in hinge angles, assembled elementwise
in numpy, solved in the core: `_core.constrained_deflection`, `constrained_lowest_eigenvalue`, `core/structure/`, INV-023;
imported on first use, so the builder imports without the extension, but a build that solves a chain then raises
`CoreNotBuiltError` naming the build step and `mechsim validate` reports the rules not evaluated, BLD-019, INT-038; the core's refusal of a chain is a `ChainError`, `chain_failure(body, root, end, segments, error)` its failure text ("has no bending mode" for `NO_MODE_CAUSES`, else "cannot be solved" with the core's cause), collected in `physics.py`'s calibration, `_member_damping` and `lumped_record` calls and raised as a `BuildError` by `run_damping_lines`);
`run_damping.py` (`stated_ratios(build, registry)` -> name to the ratio the data states; `run_damping_lines(built, run, payload, stated)` -> one line per damped member and transmission of a native run: stated exactly as stated, realised at build time on the build's model, realised in this run on the run's model (end fitting `<payload>_shackle`) plus the case payload when its carrier is in the subtree; BLD-040, BLD-041, PHY-037, ruling 80); `member_mass_lines(built)`, what each flexible body weighs, its section's and its own (BLD-048); `physics.transmission_values(component, registry)` (a transmission's resolved part values, the one source of its stated `damping_ratio`); `wiring.py`; `result.py`.

## Rules

Neutral quantities are written `repr(value) unit` in SI, validated once. Element kinds: `body`, `joint.<type>`,
`shape.<shape>`, `contacts`, `constraint.<type>`, `lumped_member`, `transmission.<type>`, `rope`, `drag`.

- Calibration (BLD-019): E scaled by chain deflection / recorded deflection, then rho by (chain omega / recorded
  omega)^2, both exact on the chain; lumped member only; a scale outside [0.5, 2] adds an approximation note. No
  calibration: built as is, with a note. Calibrated below `structure.calibration_min_segments` (8; 16 clamped-clamped, rulings 20, 32) or pinned-free: build failure.
  Clamped-clamped with calibration: a note, calibration chain layout owed (ruling 16). Segments: the design's, else
  `structure.default_segments` (8; 16 clamped-clamped, BLD-018), always written to the neutral member. Supports:
  root clamped or pinned, end free, roller or clamped (a clamped end needs a clamped root). Rigid builds calibrate nothing.
- Structural damping (BLD-040, ruling 78): `physics._member_damping` after the bodies sets each lumped member's
  `node_damping` = `structure.node_damping(zeta, omega_1, k)` = 2 zeta k / omega_1 (k = E I / l, omega_1 =
  `structure.loaded_first_frequency` of the calibrated chain, unloaded; derivation in its docstring) with a note (c, k,
  omega_1, 1 / (zeta omega_1); a carrying member adds `structure.lowest_carried_frequency` over the span and the realised
  zeta omega_c / omega_1); no ratio or 0: an undamped note. `LumpedRecord` carries `first_frequency`, `damping_ratio`,
  `node_damping`.
- Loop closures (BLD-004): `physics._closures` writes each design closure as a neutral hinge or point constraint, body_a the parent, the child's anchor and axis from the reference configuration; the pair counts as joined in `_check_overlap`. `translate` excludes its contact, refuses a start pose that leaves it open (`closure_gaps`, `StartStateError`, the run's drift threshold) and writes its report line; `constraints` only when the design has closures.
- Transmission damping (BLD-041): `physics.transmission_damping(zeta, k, m)` = 2 zeta sqrt(k m), m the driven body's
  subtree mass at build time; written as the neutral transmission's `damping` when the part's `damping_ratio` is above 0.
  A gear pair passes I = `driven.driven_inertia` (the subtree's inertia about the driven joint's axis, every joint at
  zero) in place of m: D = 2 zeta sqrt(k I) in N m s/rad; `run_damping`'s gear line prints D / (2 sqrt(k I)).
- Joint backlash (BLD-046, ENG-015): `physics._dof` passes the design's value to the neutral DOF; `_check_backlash`
  refuses one on a joint type nothing drives and on a joint a component's `acts_on` holds (a brake).
- Transmissions (BLD-005, BLD-045): built by the form the type's catalog entry declares (`transmission`: belt_pulley,
  lead_screw, gear_pair; none: refused naming the field, LIB-008). `_transmission` writes a gear's `ratio` signed,
  `stiffness` N m/rad, `backlash` rad; a `self_locking: true` gear or belt part or override (`UNLOCKED`) fails the
  build naming the instance; a gear on a non-revolute driven joint fails in the neutral model's check (transmission,
  joint, both types). Belt and lead screw entries unchanged. A part at a tier without `stiffness` (`rigid`) is refused
  naming the tier to choose (`_no_stiffness`).
- Part values: a resolved part holds its tier's and the lower tiers' values only (LIB-006); `build.unused_value_lines(design,
  registry)` = one line per part outside the signal layer that gives more, in `notes` and in the run's report.
- Carried joints (BLD-037, ENG-052): `flexible.carries` joints become `LumpedMember.carries` (their child bodies);
  `_check_carried_travel` (not rigid) fails a joint whose origin over its travel leaves [0, L] along the member frame x
  (prismatic between limits, an open limit unbounded; fixed, revolute, spherical at the placement; planar, free never),
  beyond `TRAVEL_TOLERANCE` (1e-9 m, a placement rotation's rounding).
- Bending plane (BLD-038, ruling 65): `_check_bending_plane` (not rigid) adds a note per flexible body horizontal at
  the reference configuration (frame x normal to gravity) with gravity along its frame z (`PLANE_TOLERANCE` 1e-9 on unit
  vectors): the chain bends about frame z only, so state the frame with y vertical.
- Materials: callers pass `design.schema.design_materials(design)` (the design's overrides applied, MAT-020).
- Fastenings (BLD-031): `PhysicsModel.fastenings`, one per fixed joint (`mount`, the joint's name) and per body
  fastener entry (`fastener`, `<body>_<kind>[_<index>]`); `PhysicsModel.fastening_index(name)`. Not an element kind.
- Ropes (BLD-032): a design rope with both ends on bodies becomes a neutral `Rope`; a `to` end at a case payload is
  a note, not an element, and is listed in `payload_ropes`; the native run hangs the case payload on it
  (`with_payload(..., rope=, starts=)`).
- Reference tests: `tests/reference/lumped_beam_support.py` steps the built lumped member on `_engine` (tests only).
- STEP bodies (BLD-044, round 8 ruling 9): `physics._step_body` reads the geometry's `hulls` (`design.step.obj.read_hull(base / file, file, sha256)`, no OCP) as neutral convex hulls, vertices exact; a hull whose bytes miss the entry's `sha256`, or whose first line is not `# mechsim hull, unit: m`: failure naming it; missing or malformed file, or hulls with no folder: failure naming it; `needs_mesh_contact`, or more than `HULL_COUNT_LIMIT` hull files without the flag (DES-020): failure (BLD-012); declared mass used (the import's check, DES-022); `sha256` checked against the STEP file's bytes (mismatch or missing file: failure; absent with hulls: note; ruling 11); files named relative to the design folder; no hulls and no importer on a release design: failure (`build._unbacked_step_bodies`, ruling 10). With `step_importer` and a base: re-import, cross-check at `result.body_size` (a mismatch fails, BLD-011), the files still win; no hulls and no importer on a draft: no shapes, a note.

## Later

Clamped-clamped calibration layout; loops through flexible bodies, and limits, friction or a motor on a closing joint (ADR 0021).

## Section index

| Section | File | Line |
|---|---|---|
| Checks | physics.py | 111 |
| Bodies and joints | physics.py | 342 |
| Loop closures | physics.py | 543 |
| Overlap | physics.py | 590 |
| Lumped members | physics.py | 648 |
| Transmissions and signals | physics.py | 933 |
| Physics model | physics.py | 1154 |
| Structural damping | structure.py | 162 |
| Instances | wiring.py | 45 |
| Pin bindings | wiring.py | 156 |
| Rails | wiring.py | 203 |
| Operator link and chip | wiring.py | 281 |
| Wiring table | wiring.py | 410 |
