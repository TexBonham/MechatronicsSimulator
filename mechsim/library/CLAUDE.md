# library/: contract

Component types and shipped catalog (LIB). Schema `schemas/component.json` from `CatalogFile`; regenerate with
`uv run python -m mechsim.library.schema --write-schema`, never hand-edit.

## Files

| File | Holds |
|---|---|
| `schema.py` | pydantic models, `load_catalog_file(path, types=None)` (`types`: those other files state, LIB-007; its steps `read_catalog`, `stated_types`, `catalog_file`), `--write-schema`; `TypeForm` is a type's fields, `ComponentType` holds them to each other by `type_problems(kind, unread=())`, every line at once; `refused_types(data)` = the types pydantic refuses as far as they can be read (`ReadType`: stand-ins for what is wrong, `unread` naming it), so that the other faults are told with those of form; a new rule asks `may_hold(unread, section, name)` before it says a thing is missing |
| `catalog/*.yaml` | One file per type: `types:` plus `parts:`; hook validates against `component.json` |
| `plugin.py` | LIB-009 resolution: `resolve_signal_plugin(type, slow_path, base)` -> `SignalPlugin(cpp or python class)`: `plugin.cpp` unless `slow_path` names the type, else `plugin.python`; `signal_component_class` (imported by `pkg.mod:Class`, a `base` subclass defining every `SIGNAL_METHODS`), `slow_path_problems(names, registry, (type, category) pairs)` (duplicate, unknown, no `plugin.python`, no signal-layer instance) and `check_slow_path` raising it; `override_tier_problem(kind, part, tier, parameter)` (LIB-016, every type); `python_calls(cls, base)` of `LAYER_CALLS`; every failure a `PluginError` (ValueError) naming type, module path and cause |
| `slow_path/` | `SlowPathComponent` (Python base: names, faults, clock, `SignalRng` from the clock seed, notes) and the counterparts `LimitSwitch`, `IncrementalEncoder` (also `linear_encoder`), `LoadCell` (`cls(instance, params)` with `make_signal_component`'s keys; operation order in `sig.md`, SIG-030); needs the built extension |
| `registry.py` | `Registry` (types and parts merged from every catalog file; `joined(files)` reads all types before any part, `without(path)`), `load_registry(dir, *extra)` (extra: user catalog folders beside the shipped one), `check_catalog_file(path, registry)` (`validate`: beside the registry and the folder's other files, so a folder loads when each file passes), `default_registry()` (only the default of an entry point given no registry: pass the run's); `BUILT_INS`: per C++ signal-layer built-in the category, parameters (`needs`, `takes`, `optional`, with dimensions), pins (`ports`, `outputs` it drives, `runner` the run feeds; `inputs()`, `driven()`, `rail()`) and declarations (`targets`, `required`, `fields`, `acts_on`) it reads of a type (LIB-008); `FORMS`: the same per transmission form, for a type that declares `transmission`, whose `plugin.cpp` may name no built-in and no other form; both checked at load by `built_in_problem(kind, unread=())` (nothing `type_problems` says as well) and `tier_problem(kind, part)` (`not_given(values, *names)`, which `core_wiring.py` asks too); the built-ins' names (`STEPPER`, `BRAKE`, ...) are its constants; `resolve_part(name, overrides)`; `parameter_override(type, parameter, value)` (LIB-016: dimension or flag checked, returns the value to store) and `substitute_part(type, part)` (LIB-017: part exists and is of that type), both raise `RegistryError`; `fastener_grade(grade, size)` (LIB-039: part `fastener_grade_name(grade, size)` = `iso898_<class>_<size>` of a type of category `fastener`, unknown raises) |

## Model

| Class | Key points |
|---|---|
| `CatalogFile` | `types`, `parts` (either may be empty, not both); parts resolve against the file's types and the validation context's `types` (LIB-007) |
| `ComponentType` | name, semver version, category (adds `front_end`, LIB-026), parameters, tiers, mechanical, electrical, ratings, thermal, failure_modes, optional `serial` (`SerialFacet.outputs`: name, pint dimension; LIB-036), plugin; the declarations a type is known by, all optional (LIB-008), each on its category alone (`DECLARING_CATEGORY`): `senses` (`SensesFacet`: targets, required, optional; `sensing()` gives a joint and no field when absent), `acts_on: joint` (safety), `transmission` (`TransmissionForm`) |
| `QuantityParameter` | `dimension` (pint string, plus `[angle]`: `[angle]`, `[angle] / [time]`, `[length] / [angle]`; `dimensionless` is a ratio only, INV-003), optional default/minimum/maximum as unit strings, stored SI; `minimum_exclusive` (default false) makes the minimum strict; `sweepable` default true |
| `FlagParameter` | `kind: flag`, bool default |
| `Tier` | ordered lowest first; each parameter in exactly one tier; `tier_parameters(t)` is the additive union, `tier_values(t, values)` the values of it (LIB-006), `parameter_tier(name)` |
| Facets | name parameters by reference (mass, pin voltage/current ratings, absolute maximums, holding torque) |
| `Pin` | name, direction (input, output, bidirectional, power_in, power_out, ground), signal_kind; the pins are the ports design wiring connects (DES-041) |
| `PartEntry` | a part as written: `values` unit strings or bools (file schema); optional `serial_device`, `frame_device` |
| `SerialDevice` | LIB-036, ADR 0018: `interfaces` (i2c, spi), `write_policy` (acknowledge default, nack), `spi` (`SpiAccess` read_bit 0..7, read_level 0/1; required with the spi interface, refused without it, ruling 8), `registers` (discriminator `kind`: `constant` value, `control` reset + `fields` {name, low_bit, bits}, `status` reset + `ready_bits` {bit, rate}, `data` reset + output + rate + scale; each name, address 0..255, width 1..4, byte_order little default, signed false default), `rates` (`RateTable` field `register.field`, power_down, codes to rate), `scales` (`ScaleTable` field, codes to `lsb` quantity string), `placeholders` (register to reason); `register(name)`. Required on every part of a type with `serial`, refused on others; lsb parsed with the outputs' dimension into `CatalogPart.serial_scales` (table to code to SI LSB) |
| `FrameDevice` | LIB-037: word_bits 1..32, signed, data_rates (Hz), selections {pulses > word_bits, channel A-Z, gain}, power_up_selection (a selection's pulses), settling_conversions, power_down_time, placeholders (field to reason); front_end parts only |
| `CatalogPart` | resolved part, SI floats; only via `CatalogPart.resolve(entry, type, overrides=None)`; `values` hold its tier's and the lower tiers' parameters only, `unused` the names given above it (LIB-006); carries `serial_device`, `serial_scales`, `frame_device` |
| `CatalogFile.resolved_parts()` | every part resolved at file validation; `component_type(name)` lookup |

## Rules

- No default means required in every part whose tier includes the parameter.
- Category `transmission` needs ratio, efficiency, stiffness, backlash, self_locking, slip (slip default 0); belt_pulley, lead_screw and gear_pair also take `damping_ratio` (tier compliant, default 0, LIB-035, ruling 78).
- `gear_pair` (LIB-040, `plugin.cpp: gear_pair`): mounts `input` (shaft, bound to the shaft joint) and `output` (clamp,
  bound to the driven body on a revolute joint); `ratio` dimensionless, shaft angle over driven angle, its sign the
  direction, in [-1000, 1000] and `nonzero`; `stiffness` N m/rad, `backlash` an angle; `self_locking` default false
  (true refused at build, BLD-045); no rated torque. Part `gear_pair_generic_20to1` (placeholders).
- `QuantityParameter.nonzero` (default false): `check_bounds` refuses exactly 0 for a default, part value or override.
- Category `sensor` needs resolution, noise, delay, sample_rate and at least one failure mode.
- Categories `payload` (needs `mass`) and `end_effector` (needs `capacity` [mass], `events: [attach, release]`) both
  need an `attach` mount; only an end_effector lists `events` (LIB-031).
- `linear_encoder`: the incremental encoder with length `resolution`/`noise` (ruling 32); the wiring builds it from its
  `plugin.cpp` with `linear: true` from the length dimension.
- `rotary_limit_switch` (LIB-041): the limit switch on a revolute joint, `resolution`/`noise` angles, the same plugins
  as `limit_switch` (which keeps length ones and reads a prismatic joint, DES-043). Part `rotary_microswitch_generic`.
- `thermal.held_constant` must be true in v1; plugin needs `python` (`pkg.mod:Class`), `cpp`, or both. Signal types with both run C++ unless the run's `signals.slow_path` names them (LIB-009); `limit_switch`, `rotary_limit_switch`, `incremental_encoder`, `linear_encoder`, `load_cell` carry both.
- `load_catalog_file` errors start with the file path.
- Safety types `estop_relay` and `watchdog` both carry a `heartbeat` input port; `watchdog` has `timeout` and gates its
  rail through `contact_in`/`contact_out` (LIB-019 watchdog half).
- Milestone 2 types (LIB-019, LIB-025, LIB-027): `load_cell` (sensor; `overload_limit` is the force absolute maximum;
  tiers ideal, nonlinear), `load_cell_amplifier` (front_end; `out` binds to an adc_input pin), the analog `imu` withdrawn (LIB-036; `serial_imu` in its place), `brake` (safety; `brake_torque` is the holding torque; the
  joint it acts on is design data, `acts_on`).
- Milestone 3 structural types (LIB-020, LIB-030): `flexible_beam` (category body; `SECTION_PARAMETERS` area,
  second_moment, length, elastic_modulus, density; mass from geometry; a design body takes the section by naming the
  part), `hook` (end_effector; mounts attach and rope), `rope` (category rope; `ROPE_PARAMETERS` axial_stiffness,
  damping (strain-rate, N s), mass_per_length, breaking_tension, rest_length are required; breaking_tension in tier
  `breaking`; optional nominal `diameter` in tier `drag`, the cross-flow width for rope drag, BLD-042). Plugins point at `mechsim.builder.structure`.
- Milestone 4 integrity data (LIB-038, LIB-039): `bearing` (category bearing, `BEARING_PARAMETERS`; tier
  `rated` C, C0, axial_factor, static_factor f0 (0: not given), static_radial_factor X0 and static_axial_factor Y0 (0: not given), roller flag, rating_distance (0: per million revolutions); part-level `load_factor_table` (`LoadFactorPoint` ratio f0 Fa / C0r, e, x, y; bearing category only, ratios increasing, needs f0 > 0); tier `rolling` adds
  rolling_diameter; parts cite datasheet URLs in `source`), `fastener_grade` (category fastener,
  `FASTENER_GRADE_PARAMETERS`: proof_load, ultimate_load, stress_area, pitch; ISO 898-1 classes 4.6 to 12.9, M3 to
  M10). Plugins point at the integrity checks that read them.
- Milestone 4 serial data (LIB-036, LIB-037, ADR 0018): `serial_imu` (sensor, `serial_imu.yaml`; noise and gyro_noise
  are densities; `sample_rate` the highest output data rate; plugin `cpp: serial_imu`, SIG-045) and its part
  `st_lsm6dso` (DS12140 Rev 3); the analog `imu` is withdrawn. `avia_hx711_class` carries the HX711 `frame_device`.

## Section index

| Section | File | Line |
|---|---|---|
| Parameters | schema.py | 129 |
| Facets | schema.py | 223 |
| ComponentType | schema.py | 344 |
| CatalogPart | schema.py | 535 |
| CatalogFile | schema.py | 1113 |
| What can be read of a refused type | schema.py | 1237 |
