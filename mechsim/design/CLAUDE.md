# design/: contract

Design files (DES). Schema `schemas/design.json` from `Design`; regenerate with
`uv run python -m mechsim.design.schema --write-schema`, never hand-edit. Chip definitions: `schemas/chip.json` from
`Chip`; regenerate with `uv run python -m mechsim.design.chip --write-schema`. Examples: `designs/pendulum/design.yaml`
(release), `designs/gantry/design.yaml` (draft), `designs/four_bar/design.yaml` (draft, a loop closure, DES-057).

| File | Holds |
|---|---|
| `schema.py` | models, `cross_check`, `validate_design_file(path, registry=None)`, `load_design(path, registry=None)`, `read_design(path, registry=None) -> (design or None, errors)` (one reading for both), `design_identity(path, registry=None)`, `blob_hash(path)`, `blob_hash_of(content)`, CLI. The design's own catalog (DES-060): `Design.catalog`; `design_registry(design, given=None)` = the run's catalog, asked by whatever has a design and never `default_registry()` in its place (own folder: the registry it was loaded with, another `given` a `DesignError`; none: `given`, else the one it was loaded with, else the shipped one); `design_catalog_files(design)` = `((path, bytes), ...)` that registry was made of; `catalog_beside(folder, given=None)` for a file beside a `design.yaml` (`given` only without that file or its field; one that cannot be read or is refused is a `DesignError` naming it); `in_a_designs_catalog(path)`; context key `catalog` = a `LoadedCatalog` read before in the same run. Validating a loaded design again (a build's field) keeps its catalog |
| `chip.py` | `Chip` (`chips/<name>/chip.yaml`), `PeripheralMode`, `load_chip`, `validate_chip_file`, `load_chips`, `shipped_chips`, CLI |
| `cad.py` | abstract `StepImporter`, `UrdfImporter`, result models (`UrdfShape`, `UrdfMesh`, `UrdfBody`, `UrdfJoint` with placement, axis, limits, damping, friction; `UrdfImportResult.world_meshes`), `cross_check_mass` |
| `urdf.py` | `XmlUrdfImporter` (stdlib XML; `UrdfError` names file and element), `design_name`, `rpy_matrix`, `rpy_quaternion`, `design_document(result, material, process)`, `design_text`, `import_urdf(path, out, material, process)`, `main` (`python -m mechsim.design.urdf`; `mechsim import-urdf` through `Facade.import_urdf`, FAC-021); conventions in the DES-021 row |
| `step/` | STEP import, the optional extra `mechsim[cad]` (DES-017 to DES-020, DES-022, DES-023): `__init__` (no OCP: `StepError`, `CadExtraMissingError`, `step_importer(seed, threshold)` loading the importer lazily, `needs_mesh_contact(volume, hull_volume, count)`, the limits `HULL_EXCESS_LIMIT` 0.05, `HULL_COUNT_LIMIT` 32, `MASS_CHECK_TOLERANCE` 0.05, defaults threshold 0.05, seed 0); `occt.py` (every OCP import: `read_step(path)` -> `SolidsRead` at unit density, `weld`); `hulls.py` (every CoACD import: `decompose`); `importer.py` (`OcpStepImporter(seed, threshold)`, the `StepImporter`; one lock around OCCT and CoACD); `document.py` (no OCP: `import_step(step, out, body, material, *, process, seed, threshold, declared, part, registry, materials, importer)` -> `StepImportOutcome` (removes the body's stale `<body>_hull_<n>.obj` first), `declared_mass(design, body)`, `entry_text`, `body_entry` (the geometry's import record, each hull as `{file, sha256}`), `hull_text` (first line `HULL_HEADER`), `hull_digest(result, index)` (SHA-256 of the written bytes), `write_hulls`, `add_arguments`, `main`; `python -m mechsim.design.step`; `mechsim import-step` through `Facade.import_step`, FAC-023); `obj.py` (no OCP: `read_hull(path, shown=None, sha256=None)` -> `ConvexHull`, the builder's reader, BLD-044: the bytes checked against `sha256` first, then line 1 must be `HULL_HEADER` = `# mechsim hull, unit: m` (another unit refused by name, never rescaled; brief M6-S1)). `read_step` refuses a file whose complete model check reports a failure, wraps any other failure as `StepError` naming the file, and names the file by its name only in `messages` and errors. Body frame = the STEP file frame; `StepImportResult` adds `hull_volume`, `body_size`, `solids`, `file_units`, `threshold`, `seed`, `messages`; `ConvexHull.faces` |

## Model (`Design`, `extra="forbid"`, strict)

| Section | Key points |
|---|---|
| header | name, semver `version`, `source_hash` (40 hex or `unset`), `status` draft or release |
| `open_parameters` | name, dimension (pint or `choice`), owed_by, note, optional `default` (quantity string, choice value, or a mapping for a structured choice; DES-044); release: none |
| `bodies` | material, process, geometry (primitives or step; step: `file`, `mass_check_tolerance`, the import record `hulls` (`HullFile` mappings: `file`, an OBJ path relative to the design file, unique, and `sha256`, the file's 64 lower-case hex; a bare name refused; brief M6-S1), `seed` (0 to 2**32 - 1) and `threshold` ((0, 1]) required with hulls, `file_units`, `needs_mesh_contact` (DES-020 flag, refused at build), `sha256` (the STEP file's, 64 lower-case hex, checked at build); round 8 rulings 9, 11), mass_properties, catalog_part, flexible (section: `shape` rectangle/circle/tube/rectangular_tube, or `area`+`second_moment` (optional `fibre_y`+`fibre_z`), or `area`+`second_moment_y`+`second_moment_z`+`fibre_y`+`fibre_z` (ruling 25), plus `length`, omitted when the catalog part carries `SECTION_PARAMETERS` (`section_part_values`); optional calibration (load at a free tip, else midspan); supports root/end; segments default 8, ruling 17; optional `damping_ratio` (dimensionless in [0, 1), the first bending mode's modal ratio, absent: undamped; DES-047, ruling 78); `carries`: joints whose parent is this body, each carried once, `_check_carries`, ENG-052), fasteners; `Section.area_and_moment()` gives SI A and I_z; `Section.bending_axes()` (I_y, I_z, c_y, c_z) or None (shorthand without fibres); `Section.properties()` / `shape_properties(shape)` give `SectionProperties` (A, I_y, I_z, c_y, c_z, torsion constant, shear areas; None for the area-and-moment form; ruling 25); optional `drag` (`drag_coefficient`, `reference_area`, DES-049; the shape is the one primitive, BLD-042) |
| `joints` | six types, DOF lists per `DOF_COUNTS`; each body child of exactly one joint, no cycles; `bearings` (DES-054, revolute or prismatic only: `BearingDeclaration` name (unique in the design), catalog bearing `part`, `position` and `axis` in the child frame (default the joint's on a revolute joint and for a guide rated in distance; required for a rolling bearing on a prismatic joint), `turns_per_joint_turn` revolute only; `_check_bearings`) |
| `closures` | DES-056, ADR 0021: `LoopClosure` name, `type` hinge or point (`CLOSURE_TYPES`), `parent` (body or `world`), `child` (body), `position` and on a hinge `axis`, both in the parent's frame; the child's place is the builder's (BLD-004), never the file's. Its `_supported` (before validator) refuses other types and fields by name; `_check_closures`: name free among bodies, joints, components, ropes; bodies known; not rigidly fixed (`_rigid_groups`) or joined by a joint other than free, at most one closure per pair of rigid groups; no flexible body on `_loop_bodies` (the tree path between the ends); `_joint_references` naming a closure refused. Left out of dumps when empty (`exclude_if`); the body tree is unchanged |
| `components` | type, part, overrides, mechanical (shaft mounts to joints), signals `instance.pin`; `senses` (DES-043): required on sensor types, forbidden elsewhere; `joint` (OpenName), limit_switch and rotary_limit_switch `position` + `actuate_above` (required), the encoders `reversed`; which targets and fields a type takes is its catalog entry's `senses` (`ComponentType.sensing()`, LIB-008), never its name; `position` is `LengthOrAngle`: a float in metres, or an `AngleValue` (float subclass, radians) when written with an angle unit (rad, deg, mrad, turn, ...); no unit or another dimension refused; `_check_switch_dimension` against `SWITCH_JOINT_DIMENSIONS` (prismatic a length, revolute an angle): a position or a type `resolution` of the other dimension, or a switch on any other joint type, is an error naming the component and the joint; an open position takes either dimension until resolved; load_cell may name `payload` (case payload name, weld force) or `joint_reaction` (a design joint, else a case payload read at its fixed joint `<payload>_fixed`, ruling 24) and serial_imu `body` instead of `joint`, exactly one target; `acts_on: {joint}` required on a type whose catalog entry declares `acts_on: joint` (`brake`), forbidden elsewhere |
| `wiring` | `Wire{source, destination}` as `instance.port`; ports are the type's electrical pins; connectivity only in v1 (DES-041) |
| `pin_bindings` | every signal bound once, MCU pins unique, mode suits direction (a bus mode is refused here); pin and mode in the chip's pin map (DES-029) |
| `buses`, `frame_devices` | DES-053, ADR 0018: `I2cBus`/`SpiBus` (discriminator `kind`): name, `index` 0..3, `peripheral` (chip instance), `pins` (`scl`, `sda` / `sck`, `mosi`, `miso`), `clock` (frequency > 0), SPI `spi_mode` 0..3, `devices` (min 1: `component` + `address` 0..127, or `chip_select {pin, index 0..255}`); `FrameDevice`: component, `channel` 0..3, `pins {clock, data}`, `data_rate` (one of the part's). `_check_buses` (names, indices, addresses, chip selects, channels, components bound once with their part's `serial_device` (bus kind in its `interfaces`) or `frame_device`, MCU pins unique across bindings) and `_check_bus_chip` (pin modes, pin on the bus's peripheral, peripheral listed and of the bus's kind, clock at most `max_clock`; frame clock `digital_output`, data `digital_input`); `bus_pins(design)` lists (path, pin, mode). Absent: builds as before |
| `power` | rails: supply (power instance), `gated_by` (safety instances), `consumers` (instances); controller rail |
| `environment` | gravity, ambient; optional `air_density` (> 0) and `wind` (3 velocities) (DES-048); optional `contact`: `default`, `pairs`, `exclusions` as the neutral `ContactModel`, plus `floor` (normal, offset, world only) (DES-042) |
| `ropes` | name, rope catalog `part` (`ROPE_PARAMETERS`), `from` (body or world, point), `to` (body and point, or a case `payload`), segments 8 (ADR 0016), optional rest_length (DES-046, BLD-032); optional `drag` (`drag_coefficient`; diameter from the part) |
| `materials` | `overrides`: path relative to the design file, loaded with `MaterialSet.from_files` at validation; `design_materials(design)` (shipped records with the overrides applied; the folder is the private `_source_dir` set when loaded with a `base`) is what every build caller passes |
| others | firmware path, `application` (DES-059: the folder of the design's own C files, beside the design file; `Firmware.resolved(base)`, `outside(base)`), chip, tick, `state_codes`/`fault_codes`/`event_codes` (DES-045; event entries `{name, argument}`, argument `axis`/`fault`/`state`/`number`/`none`, ruling 28; `state_name`, `fault_name`, `event_name`, `event_argument`); operator messages (no `heartbeat`); structural |

## Chip (`Chip`, `chip.py`)

name (folder name), family, `status` placeholder or verified, `platform_description` and `svd` (path in the chip
folder or `placeholder`; verified needs both files), optional `platform_overlay` (same rule), `pins` (MCU pin name,
`modes` from `PeripheralMode`, no duplicates; `peripherals`: each bus mode to its instances, required for every bus mode;
optional `renode`: mode to `RenodeHandle {peripheral, index}`), optional `bus_peripherals` (`BusPeripheral` name,
`kind` i2c or spi matching the modes that name it, `max_clock` > 0); `pin_peripherals()`, `bus_peripheral(name)`
(DES-052; `chips/README.md`).
Optional `emulation` (`ChipEmulation | None`; emulated mode requires it, native never reads it; needs `platform_overlay`):

| Field | Rule |
|---|---|
| `machine`, `firmware_preset` | Renode machine name; the firmware tree's CMake preset |
| `vector_table_offset` | 0 to 2^32 - 1 |
| `bus_target`, `bus` (`EmulatedBus`: `peripheral`, `scl`, `sda`) | overlay peripheral; the one I2C bus the board layer opens: an i2c bus peripheral of the chip, pins carrying its modes |
| `frame_source`, `frame_pins` (`EmulatedFramePins`: `clock`, `data`) | overlay peripheral; pins listing digital_output and digital_input |
| `unregister` | Renode paths, unique; default none |
| `build_settings` (`BuildSettings`: `i2c_bus`, `i2c_clock`, `frame_channel`) | CMake cache variable names, all different |
| `channels` | line map: `ChannelMode` (the seven non-bus modes) to the pins of channels 0, 1, ...; unique per mode, each a chip pin listing the mode with a Renode handle for it; `channel_pin(mode, channel)` gives the pin or None |
| `encoders` (`EncoderTimer`: `a`, `b`) | counter channels of a timer's lines, distinct, in the line map, one timer each; default none |

Electrical facts, all required (CTL-013, SIG-014 consume them): `core_voltage`, `brownout_threshold` (both voltage
strings > 0, threshold strictly below core), `adc` (`resolution_bits` 1..32, `reference_voltage` > 0), `counter_bits`
1..64 (timer encoder counter width); SI floats inside.
`PeripheralMode` is the runtime vocabulary (`core/signals/CLAUDE.md`): digital_input, digital_output, counter_input,
adc_input, pulse_output, uart_rx, uart_tx; READ_MODES and WRITE_MODES in `schema.py` split them by direction. The bus
modes i2c_scl, i2c_sda, spi_sck, spi_mosi, spi_miso, spi_cs (`BUS_MODES`: mode to bus kind) are bound only through
`buses`; the signal layer binds them through `BusBinding` (SIG-040).

## Rules

- `${name}` (`OpenValue`) stands in for a quantity (dimension-checked) or a choice field.
- One parse and validation: field, reference and missing-CAD-file errors return together, prefixed by the file.
- Context keys: `registry` (else `default_registry()`), `base` (folder STEP files resolve against), `chips` (name to
  `Chip`, else `shipped_chips()`); an open `firmware.chip` skips the pin-map check.
- Wiring directions: output to input or bidirectional; bidirectional to input or bidirectional; power_out to power_in;
  ground to ground. A signal port carries one connection (its controller-facing signal counts); power and ground
  ports may be shared.
- Mass cross-check: an error equal to the tolerance passes.

## Open

Physical wire properties (a later component type). Error or report for a mass mismatch on the builder's re-import path (BLD-011, BLD-044; the import reports, DES-022): the owner's open ruling.

## Section index

| Section | File | Line |
|---|---|---|
| Mass cross-check | cad.py | 148 |
| Design document | urdf.py | 462 |
| Open values | schema.py | 148 |
| Bodies | schema.py | 301 |
| Joints | schema.py | 870 |
| Loop closures | schema.py | 995 |
| Components | schema.py | 1054 |
| Power, environment, firmware, messages | schema.py | 1253 |
| The design's own catalog | schema.py | 1539 |
| Design | schema.py | 1684 |
| Cross-reference checks | schema.py | 1777 |
| Files and schema | schema.py | 2727 |
