# core/physics/native/: contract

`mechsim::physics::native::NativeAdapter`, target `mechsim_physics_native` (-> `mechsim_kernel`, private
`mechsim_engine`), tests `mechsim_physics_native_tests` (ctest names `native.*`, reference `reference.native.*`).
Implements `kernel::PhysicsAdapter` over `engine::MultibodyProvider` + the integrator `make_integrator` gives
(`SemiImplicitEuler`, or `GeneralizedAlpha` when the document names the tier; PHY-020, PHY-038, ADR 0013, ADR 0014, ADR
0017). The public header names no engine type (pimpl); registered as `"native"` in `core/bindings/src/factories.cpp`.

| Call | Does |
|---|---|
| `load(PreparedModel, rate)` | Parses `neutral_model_json` = the engine model document (`src/json.hpp` reader, format `mechsim-native-1`, written by `mechsim/physics/native/translate.py`); `engine_artifact` must be empty; refuses element kinds outside `supported_elements()` (21 kinds, `rope` included); every body index range-checked (`body_index`, ParseError naming the field); optional `substeps` (engine steps per adapter step, h = 1 / (rate substeps), default 1; written by `translate(..., substeps)`); joint `friction` (empty when all zero), `lower`/`upper` (null = open) into the engine joint (ENG-013, ENG-014); a start coordinate past a bound by more than the drift threshold is refused (ruling 43); builds bodies, constraints, `add_lumped_beam`, transmissions, `add_rope` (end points at the start configuration), contact model, starts, payload welds (a payload follows its carrier's start; an entry's optional `weld` {frequency, stiffness, damping, rotational_stiffness, rotational_damping (9 numbers each, row major, the held body's frame)} gives that weld explicit gains, `set_weld_gains`, INT-030; `mass` is informational), rope payloads from the required `rope_payloads` key (missing: refused naming the key; each a free body under world, not welded, listed once, the load end of at least one rope; DES-050); h = 1 / rate; any failure `AdapterError(0, ...)` |
| `step()` | `substeps` engine steps (the tick's inputs re-applied before each after the first, then cleared with the engine drives, so a tick without `set_inputs` applies none; substep s of S applies the drive law blended from the previous tick's (K, D, rest) to this tick's at f = (s + 1) / S (K, D linear, K rest linear; equal K: the rest interpolated), the last at this tick's exactly, a joint undriven last tick at this tick's throughout (ruling 49); health: max drift and iterations); `EngineError` -> `AdapterError(steps, "engine: ...")` (PHY-009); gathers every engine step's events into `outputs().model_changes` and `events()`, each once (ruling 40) |
| `set_inputs()` | Body wrenches on neutral bodies or member nodes (index in the published body list); generalized forces in neutral DOF order (free joints linear first; engine angular first), shaft DOFs through `set_shaft_torque`; body wrenches; joint drives (revolute/prismatic, one per joint, finite, >= 0): the previous tick's engine drives cleared (`clear_joint_drive`), each enabled one set with `set_joint_drive(joint, 0, rest, K, D)` (additive on the model spring, rest = end-of-step rest, ruling 42); engine refusals -> `AdapterError` |
| `outputs()` | Neutral bodies, then member node bodies (member node poses follow the neutral bodies, PHY-003) (`node_bodies`: each member's chain root to tip; X1 names `<member>.node<k>`); shaft joint force = `shaft_load_torque` (PHY-033); constraints neutral only; contact bodies outside the neutral list -> `kWorldBody`; members in the member root frame (ruling 24); ropes `tension` = load end, `max_tension` = largest segment, `slack` = load end zero; `model_changes` = pending spring changes, then the engine's (spring events skipped: listed by the entry with the spring index); transmissions `slip` = slip offset / n; joint drive torque K (rest - q') - D v' |
| `set_spring_offset/_stiffness(i)` | Spring order: each revolute, prismatic, planar DOF, then member nodes root to tip; joint springs through the extras, member nodes through the engine; each listed once in the next tick's `model_changes` |
| `disable_constraint(c)` | Neutral constraints only |
| `release_load(i)` | Payload body index: weld released (a listed rope payload: every rope ending on it, same step); another body index: `AdapterError` naming the body; body count + r: rope r; second release ends the run |
| `set_payload_mass/attachment` | Payload bodies the document names only (DES-050), else `AdapterError` naming the body: welded (`payloads`) or rope-hung (`rope_payloads`, never inferred from topology; not in `outputs().payloads`; mass change keeps the rope's end half-mass); optional `fixed_payloads` (a fixed joint to a carrier body, listed once, else load error): mass change only, no attachment change, not in `outputs().payloads` (TST-052); `kWorldBody` releases (rope-hung: all its ropes); a carrier for a rope-hung payload is an `AdapterError` |
| `set_transmission_slip(t, s)` | s in [0, 1] -> `set_slip` |
| `static_start_record()` | Shared `StaticStartRecord{requested, applied, iterations, largest_change, coordinate, residual}` (ENG-054, PHY-038): optional document key `static_start` (boolean; else ParseError at load) sets `requested`; the first `step()` is held (`MultibodyProvider::hold` per substep), the second applies `MultibodyProvider::static_start` once (`apply_static_start`) after the tick-0 drives (`set_substep_rests`), listing in `undriven` every transmission shaft without an enabled drive; a failure is `AdapterError(1, "engine: static start ...")` naming the coordinate; reset by `load`; bound as `NativeAdapter.static_start_record()` (`values()` the 6-tuple), read by `CoreDriver` after the run; every failure of the solve ends with what to do (`static_start` out, `evaluate_from` set) |
| `integrator()`, `timestep()`, `events()`, `rope_segment_tensions()`, `rope_load_end_tensions()` | Extras for tests (PHY-004, I2); `integrator()` is `backward_euler` or `generalized_alpha` |
| Ropes (PHY-041, PHY-036, ENG-047) | `rope_record()`: `RopeRecord{steps, h, limit, ropes}`, per rope `RopeReport{returned_steps, first_return, share, share_time, turn, steps_over, held_tension}`, kept every engine step (`keep_ropes`), shared like the other records; the document rope's optional `name` becomes `Rope::name`, which the engine's error says |
| Integrator tier (PHY-038, TST-051, ADR 0017) | Optional document keys `integrator` (`backward_euler` or `generalized_alpha`, else ParseError naming it) and `rho_inf` (number) into `StepConfig::scheme`/`rho_inf`, validated at load (`validate_scheme`: rho_inf only 0.5 and only on the tier); `ExtendedIntegrator` holds `make_integrator(config, ExtendedProvider)` (default bit-identical to `SemiImplicitEuler`; the tier refuses elements it does not carry at load, a rope class change at the step, by name); `ExtendedProvider` adds the joint-spring extras to `evaluate`, `evaluate_smooth` and `evaluate_tangent` (force and stiffness) and `evaluate_forces` (force) and forwards every other tier hook; on the tier the load reads `MultibodyProvider::gravity_mode_frequency(q)` and refuses x_b above `tier_bias_refusal` (0.65465, half the bias-lag bound, PHY-039); `apply_static_start` calls `mark_static_start`; `tier_record()` a shared `TierRecord{integrator, rho_inf, steps, class_changes, restarts, gravity_omega, largest_rate, h, bias_bound, balanced_start}` (`keep_tier` per tier step), reset by `load`, bound as `NativeAdapter.tier_record()` (`values()` the 10-tuple), read by `CoreDriver` after the run (`tier_lines`) |
| `contact_activation_record()` | Shared `ContactActivationRecord{h, stiffness (largest K_n), bodies: ContactMass{body, mass, effective_mass}}` per neutral body with a contact shape: the engine's `effective_mass` at the start pose, lowest over its shapes (PHY-039 (6)); reset by `load`; bound as `NativeAdapter.contact_activation_record()` (`values()`) |
| `carried_deflection()` | Per member (document order): the largest `MemberOutput::carried_deflection` of any engine step since load, m (ENG-052, PHY-035); members read optional `carried` (neutral body indices) into `LumpedBeam::carried`; optional top-level `carried_evaluation_start` (s, finite, at least 0) into `MultibodyConfig::carried_evaluation_start` (ruling 74); `carried_record()` a shared `CarriedRecord` per member (deflection, lag ratio, omega h, factor; work, peak force, peak quasi-static deflection, peak ratio, unresolved, unresolved time from the engine's last `MemberOutput`; the only route out, the kernel types do not carry them) read by `CoreDriver` after the run; members read optional `name` and `carried_joints` (names for the refusal); `CarriedRecord::takes(count)` whether the engine takes that many engine steps per step at this run's start (`keep_carried_start`: a copy of the provider with the first step's state and drives; empty before the first step or without a carrying member), bound as `takes_substeps(count)`; ENG-052's refusal ends the step with the count up to which every one runs (`carried_advice`, 100 at most) |
| `efficiency_damping_record()` | Shared `EfficiencyDampingRecord{values}` of `EfficiencyDamping{transmission, error, energy}`, transmission order: each transmission re-solved since `carried_evaluation_start`: summed engine `efficiency_loss_error` B (`error`, J) and `efficiency_loss_energy` E (`energy`, J); no limit here: the line (B > 0.05 E) is decided by `EFFICIENCY_LOSS_ERROR_LIMIT` in `mechsim/physics/native/translate.py`, the one source; engine B widened where the force changes sign or the stop row is capped (engine header (iv)) (E9, ENG-056); reset by `load`; bound as `NativeAdapter.efficiency_damping_record()`, read by `CoreDriver` after the run |
| `driven_scheme_decay()` | `DrivenSchemeDecay{joint, decay}` per joint that carried an enabled drive since load, joint order: the largest engine `JointOutput::scheme_decay` (pi omega h) of any engine step (rulings 44, 45; bound as `NativeAdapter.driven_scheme_decay()`, `scheme_decay_record()` the same values as a shared `DrivenSchemeDecayRecord` that outlives the adapter, reset by `load`, read by `CoreDriver` after the run) |

## Extras (`ExtendedProvider`, implicit through K and D)

| Term | Form |
|---|---|
| Joint spring change | -(K1 - K0)(q - rest0) + K1 offset, stiffness K1 - K0 |

`solve_constraints_factored` is forwarded with the integrator's LU (`system` passes through unchanged).

Joint limits, joint friction, joint drives and joint backlash (optional joint key `backlash`, PHY-040; the published drive
torque of a joint with one is `joint_drive_force`, the mean over the substeps) are the engine's (ENG-013, ENG-014,
ENG-015, ENG-051; ruling 37): no adapter term.

## JSON reader (`src/json.hpp`)

JSON only: duplicate keys, a leading plus, leading zeros, a bare dot, hex, NaN and Infinity, bad escapes and control
characters in strings are ParseErrors; nesting capped at 64 levels; empty or truncated input refused.

## Section index

| Section | File | Line |
|---|---|---|
| Supported elements | src/native_adapter.cpp | 43 |
| End supported elements | src/native_adapter.cpp | 71 |
| Helpers | src/native_adapter.cpp | 75 |
| Joint extras | src/native_adapter.cpp | 281 |
| Engine | src/native_adapter.cpp | 460 |
| Adapter | src/native_adapter.cpp | 631 |
| Inputs | src/native_adapter.cpp | 1203 |
| Step and outputs | src/native_adapter.cpp | 1428 |
| Mid-run changes | src/native_adapter.cpp | 1860 |
| Fixtures and helpers | tests/test_native_adapter.cpp | 37 |
| Load and step | tests/test_native_adapter.cpp | 167 |
| Joint drives (PHY-034) | tests/test_native_adapter.cpp | 246 |
| Friction and limits (PHY-027, PHY-030; engine ENG-013, ENG-014) | tests/test_native_adapter.cpp | 303 |
| Transmissions (PHY-006, PHY-018, PHY-033) | tests/test_native_adapter.cpp | 443 |
| Energy through a limit, a belt and a drive hand-off (PHY-034, ruling 49; ENG-013) | tests/test_native_adapter.cpp | 509 |
| Drives through transmissions (PHY-034, ruling 39; PHY-006, PHY-018) | tests/test_native_adapter.cpp | 725 |
| Payloads and mid-run changes (PHY-006, PHY-008) | tests/test_native_adapter.cpp | 1220 |
| Members and ropes (PHY-004, PHY-007) | tests/test_native_adapter.cpp | 1701 |
| Model change events (PHY-008, ruling 40) | tests/test_native_adapter.cpp | 2050 |
| JSON reader | tests/test_native_adapter.cpp | 2236 |
| Static start (PHY-038; ENG-054) | tests/test_native_adapter.cpp | 2348 |
| Integrator tier (PHY-038, TST-051; ENG-055) | tests/test_native_adapter.cpp | 2707 |
