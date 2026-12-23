# mechsim/physics/: contract

Adapter `native/` (`_engine.py`: the only Python importer of `_core_ext.engine`, invariant 5); `neutral.py` is the engine-neutral model (ADR 0003).

## neutral.py

Frozen pydantic v2, `extra="forbid"`. Files: unit strings; models: SI floats; dumps write SI unit strings.
Names `^[a-z][a-z0-9_]*$` (catalog pattern); "world" reserved.

| Name | Does |
|---|---|
| `PhysicsModel` | schema_version 1, design (name, semver, blob), gravity, run, world_shapes, contacts, bodies (min 1), constraints, lumped_members, transmissions, signals, structural_members, ropes, fastenings, `air_density` (optional, > 0; drag data without it is an error naming the owner), `wind` (m/s, default 0); `fastening_index(name)` |
| `RunConfig` | step 1 ms, iteration_cap 50, projection 3, drift 1e-6 m/rad, symmetry and unit-quaternion 1e-12, velocity tolerance 1e-9 m/s and rad/s (engine takes one) |
| `Body` | mass > 0, com, PSD `InertiaTensor` about com, material, parent, `Joint`, shapes (no plane), catalog_part, `drag` |
| `Drag` | ENG-053: shape area/sphere/box/cylinder, coefficient > 0, exactly its shape's fields (`DRAG_SHAPE_FIELDS`: area; radius; face_areas; diameter, length), orientation (drag frame in the body); needs `PhysicsModel.air_density` |
| `Joint` | six types; position, orientation (w-first), axis; `linear`/`angular` empty or exact per `DOF_COUNTS`; spherical, free: no stiffness, rest, limits, backlash; `backlash` per DOF (ENG-015, `BACKLASH_JOINT_TYPES`), one holder per joint with one (`_backlash_problems`) |
| Shapes (`shape`) | sphere, capsule, box, cylinder, convex_hull (spans a volume), plane (world only) |
| `ContactModel` | default stiffness, damping, friction; material-pair overrides; body-pair exclusions |
| Constraints (`type`) | point, hinge; extend the `Constraint` union |
| `LumpedMember` | `Section` (E, I, rho, A, L), clamped/pinned root, free/roller end, segments 8 (ruling 17), roller 1e-3, node_damping |
| Transmissions (`type`) | belt_pulley, lead_screw, gear_pair; shaft revolute, driven per `DRIVEN_JOINT_TYPES`; slip 0; `damping` at the output, default 0 (N s/m prismatic, N m s/rad revolute; PHY-037) |
| `SignalInterface` | load_torque_joints, pose_bodies, drive_joints (revolute/prismatic joints the signal layer may drive besides shaft joints, PHY-034) |
| `StructuralMember` | section, material, supports (min 1, within L), fasteners (opaque), `mounts` (fixed joints on the member, BLD-008) |
| `Rope` | ADR 0016 lumped chain (BLD-032): name, from_body/from_point, to_body/to_point ("world" allowed, not the same body), segments >= 1, axial_stiffness EA (N), damping (strain-rate, N s), mass_per_length (kg/m), rest_length, optional breaking_tension (absent: never snaps, ruling 19), `payload` (default false: true when to_body is the case payload the design names, DES-050; never the world end), optional `drag_coefficient` with `diameter` (both or neither, ENG-053); shares the element namespace; element kind `rope` |
| `Fastening` | BLD-031: name, kind `mount` (a fixed joint, named after it) or `fastener` (a body's fastener entry), body_a, body_b, the held `joint`; own namespace; addressed by index (`fastening_index`), not an element kind |
| `from_yaml`, `to_yaml`, `schema_text` | load, deterministic dump, JSON Schema with `$schema`/`$id` |

`PhysicsModel` cross-checks names and references and lists every failure in one error.

`driven.py` (neutral model only; BLD-041, PHY-037, BLD-035): `driven_subtree(model, root)` and `driven_mass` (the
joint's child subtree and the lumped member chains rooted in it, as the engine masses them); `reference_poses(model)`
(each body's world origin and orientation with every joint at zero); `driven_inertia(model, root)` (that subtree's
inertia about the root joint's axis at zero: a^T I a plus m r_perp^2 per body, each member chain as a uniform bar
over its massed span plus its polar term and roller body; every joint below treated as rigid at zero), the count a
gear pair's damping, its mode line, its run-damping line and the brake's A0 use.

Regenerate after any model change: `uv run python -m mechsim.physics.neutral --write-schema` (staleness test
`tests/invariant/test_schema_physics_model.py`). Example: `schemas/examples/physics_model.pendulum.yaml`.

## Section index

| Section | File | Line |
|---|---|---|
| Field types | neutral.py | 33 |
| Run configuration | neutral.py | 182 |
| Joints | neutral.py | 212 |
| Bodies and collision shapes | neutral.py | 310 |
| Constraints | neutral.py | 478 |
| Contacts | neutral.py | 508 |
| Lumped members | neutral.py | 533 |
| Transmissions | neutral.py | 600 |
| Ropes and fastenings | neutral.py | 651 |
| Signals and structural members | neutral.py | 696 |
| Physics model | neutral.py | 740 |
| Files and schema | neutral.py | 944 |
