# mechsim/physics/native/: contract

Translation half of the native adapter (PHY-020): neutral model to the engine model document, build time only.
Stepping is `core/physics/native/`. The only Python importer of `mechsim._core_ext.engine` (`_engine.py`, invariant 5).

| Name | Does |
|---|---|
| `translate(model, step=None, payloads=None, starts=None, substeps=1, evaluation_start=0.0, static_start=False) -> Translation(document, report)` | `.text` is the JSON (sorted keys, deterministic); `report` one line per approximation (SCO-013, `Approximation`: the detail with its plain text, `mode_plain` for an oscillatory mode with `substeps_for`'s advice), at h / substeps; `substeps` written when above 1; `carried_evaluation_start` and `rope_snap_evaluation_start` (PHY-036, ruling 75) written when above 0, refused below 0 or not finite (ruling 74); `static_start: true` written only when requested (ENG-054, PHY-038) |
| `static_start_lines(values, model)` | The run report's one static start note, with its plain text (`_moved(model, label)`: which body, member or rope the engine's coordinate label is, and m or rad), from `NativeAdapter.static_start_record().values()` (requested, applied, solves, largest change, coordinate label, residual, shafts solved free: "static start: <joint> had no drive: solved free" each) when applied, else none; `CoreDriver` puts it in `RunReport.notes` (PHY-038) |
| `scheme_mode(x) -> (kept, ratio)`, `mode_text(x)` | Ruling 45: amplitude kept per period (1 + x^2)^(-pi / atan x), frequency ratio atan(x) / x; the text flags x above 0.2 unresolved; every member, rope swing, belt and gear mode line uses it (a gear's x = omega h at build, omega = sqrt(k / I)); drive lines state the form with x from the engine's scheme decay |
| `prepare.prepare_model(model, starts, step, payloads, substeps=1, evaluation_start=0.0, static_start=False) -> NativeArtifacts(model_json, version, report)` | `PreparedModel(model_json, "", version)` |
| `supported_elements()`, `SUPPORTED_ELEMENTS` | Mirrors `supported_kinds` in `core/physics/native/src/native_adapter.cpp` (test-checked) |
| `element_kinds(model)` | Kinds present, written as `elements` |
| `efficiency_damping_lines(model, values)` | One line per transmission in `NativeAdapter.efficiency_damping_record()` (summed loss-energy bound B and loss energy E from the evaluation start, J): a line when B > `EFFICIENCY_LOSS_ERROR_LIMIT` 0.05 E (ENG-056); `CoreDriver` appends them at the end of a native run |
| `driven_mode_lines(model, decays, scheme=None)` | One line per driven joint from the run's largest scheme decay pi x (`NativeAdapter.driven_scheme_decay()`), `mode_text(x)`; `CoreDriver` appends them at the end of a native run (rulings 44, 45); on the tier `Scheme.mode(x)` (PHY-039) |
| `motor_step_first(lines)` | The run's lines with the advice to raise `substeps` replaced by the later text, for a physics step too long for its steppers (SIG-033, SCO-013) |
| `without_ringing_advice(lines, model, values)` | Drops the advice to follow a carrying member's ringing closer where the run rang beyond `SHAKEN` (PHY-035, SCO-013) |
| `within_reach(lines, substeps, takes)`, `Advice`, `advised(...)` | A plain text that names a number of `substeps`, or says to raise them, is an `Advice`: `wants` the number, and what it says instead where the engine refuses it (`most`, `finest`, `none`; ENG-052, SCO-013). `CoreDriver` passes the run's lines through `within_reach` at the end with `CarriedRecord.takes_substeps`: a line whose own number is taken stays, a refused one names `sure_substeps(takes)`, the count up to which every number is taken, asked from 1 up to `COUNTS_ASKED` |
| Ropes (PHY-041, PHY-036) | `rope_lines(model, NativeAdapter.rope_record().values(), substeps)`: per rope a line where its set came back, one for steps over the limit of the energy of the rope's own motion and stretch; `held_tensions(values)` per rope for `held_rope_lines` (`core_driver.py`) |
| Tier (PHY-039, TST-051) | `translate(..., integrator, rho_inf)`: keys `integrator`/`rho_inf` only on the tier (rho_inf 0.5 when not given); `Scheme(integrator, rho_inf)` (`mode`, `integrates`, `source`) threads every mode line; `tier_matrix(x, rho, bias_jacobian)` the 3 x 3 amplification over (u, h v, h^2 a), `tier_mode` (kept r^(2 pi / theta), ratio theta / x of the principal complex eigenvalue, from the characteristic cubic in closed form, not LAPACK, INV-023), `tier_mode_text` (flag below `TIER_RESOLUTION` 0.99 in either: x above 0.286 at 0.5), `tier_bias_loss` (pi [(1 - af) beta + ((1 - rho)/(1 + rho))^3] x^3), `tier_bias_bound` (0.65465 at 0.5), `tier_lines(values)` (bias parts above `BIAS_LOSS_LIMIT` 1e-3, class changes) from `NativeAdapter.tier_record()`; on the tier a rope finding line (U37) and the unilateral contact line, and no snatch line (ruling 22's figure is backward Euler's; a snatch ends a tier run); on the default tier `contact_activation_lines(model, values)` from `NativeAdapter.contact_activation_record().values()` (h, K_n, [(body, own mass, engine m_eff)]): bodies with K_n h^2 / m_eff above `CONTACT_ACTIVATION_LIMIT` 0.1, written by `CoreDriver` after load |
| `carried_member_lines(model, values)`, `carried_validity_lines(model, values)` | Per carrying member from `CarriedRecord.values()` (14-tuples): the deflection and lag line; the work, peak force, quasi-static deflection and ratio line against `CARRIED_RATIO_LIMIT` (2.04, = `core.CARRIED_RATIO_LIMIT`), plus the not-valid line from the flagged time when unresolved (ENG-052, PHY-035, ruling 69); the ratio is relative to the own-weight shape over max(windowed base, carried weight's static deflection), from the evaluation start (ruling 74); plain text by ratio (`_shaken_plain`): 0 no answer, up to `SHAKEN` 1.2 nothing to do, to the limit right to that factor at best, beyond it not valid with a second line, `STRESS_BY_HAND` of a cantilever on the revolute joint that turns it (`_turned_at_its_wall`), else `STRESS_UNKNOWN`; `without_ringing_advice(lines, model, values)`: beyond `SHAKEN` the member's own ringing line advises no finer step |
| Creep line | Per transmission with efficiency below one: omega_s = `SLIP_VELOCITY`, tau forward and backward as formulas in F, K, D_d, values at the static load (prismatic driven joint: subtree mass times gravity along the world axis) when nonzero; self-locking screw: sag band [0, n F / K] (rulings 47, 48) |
| `member_node_names(model)` | Names of the member node poses after the neutral bodies: `<member>.node<k>`, chain root to tip (pinned root: pin segment first) |
| `output_per_input(transmission)` | n: r, lead / 2 pi, 1 / ratio (signed) |
| `UnmappableElementError(element, reason)`, `StartStateError` | Refusals (PHY-019): also friction, stiffness or limits on a spherical or free joint, limits on a planar joint (ENG-013) |
| `adapter.py` | Engine type re-exports for tests |

## Document (`mechsim-native-1`)

| Key | Content |
|---|---|
| `bodies` | Neutral order (index = neutral body = joint = payload index), then `world.anchor` (fixed) when a constraint names the world; joint `type`, placement, axis, per-DOF `stiffness`/`rest` (coordinate joints), `damping`, `friction`, `lower`/`upper` (null = none) in engine order (free: angular then linear), `backlash` only when one is above 0 (PHY-040; one report line per DOF, `_backlash_lines`); inertia 9 numbers row major |
| `air_density`, `wind` | Written only when the model states an air density (ENG-053); a body's `drag` {shape, coefficient, orientation (normalised), its shape's fields} and a rope's `drag_coefficient`, `diameter` only with drag data; element kind `drag`; one report line per element with drag |
| `neutral_bodies` | Count of neutral bodies |
| `constraints` | Point/hinge, body indices, anchors, axes |
| `members` | `ends`: cantilever (clamped, free), simply_supported (pinned, roller), clamped (clamped, clamped); others refused; `carried` (neutral body indices of `LumpedMember.carries`) only when present; report: per member the ruling 65 out-of-plane line, per carrying member the ENG-052 approximation line |
| `transmissions` | Engine fields; efficiency both directions; damping 0 |
| `ropes` | Engine fields; world ends -1; attachment damping and friction 0 (neutral rope has none) |
| `contact` | null without `contacts`; geometries (world -1), material pairs, exclusions + parent-child pairs on non-free joints, slip velocity 1e-4 |
| `payloads`, `starts` | Body indices; a shaft starts at its driven start / n |
| `static_start` | Optional, `true` only: the adapter's first step starts from the static equilibrium (ENG-054) |
| `rope_payloads` | Always written: sorted neutral body indices of the `to_body` of every rope with `payload` true (DES-050); each must be a free body under world and not welded, else `UnmappableElementError`; the adapter refuses a document without the key |

## Section index

| Section | File | Line |
|---|---|---|
| Plain texts | translate.py | 305 |
| Joints | translate.py | 617 |
| Shapes and contacts | translate.py | 778 |
| Members, ropes and transmissions | translate.py | 969 |
| Loop closures | translate.py | 1874 |
| Model | translate.py | 1974 |
