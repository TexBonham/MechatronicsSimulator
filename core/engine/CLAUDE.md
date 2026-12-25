# core/engine: contract

Namespace `mechsim::engine`; q (nq), v (nv). Eigen only, dense (ENG-001).

## Headers (`include/mechsim/engine/`)

| Header | Holds |
|---|---|
| `step_config.hpp` | `StepConfig { h = 1e-3 s; symmetry_tolerance = 1e-12; scheme = BackwardEuler; rho_inf (optional) }` (ENG-002, ENG-049, ENG-055); `IntegratorScheme { BackwardEuler, GeneralizedAlpha }` |
| `state.hpp` | `State { q; v; t }` |
| `dynamics_provider.hpp` | `DynamicsTerms { mass, bias, force, stiffness, damping, transport }`, `BilateralRows { jacobian, residual, keys }`, abstract `DynamicsProvider` |
| `integrator.hpp` | `Integrator`, `SemiImplicitEuler` (ADR 0013 A, ENG-003); ctor throws `InvalidConfigError`; `GeneralizedAlpha` (ADR 0017, ENG-055; `parameters()`, `acceleration()`, `multipliers()`, `multiplier_keys()`, `starts()`), `GeneralizedAlphaParameters::from_rho_inf`, `validate_scheme`, `make_integrator(config)`, `make_integrator(config, provider)` (refuses at configuration), `restarts()`, `require_smooth_tier(provider, t)` |
| `step_health.hpp` | `StepHealth { max_constraint_drift, converged, iterations, time, step, scheme_restarts, unilateral_passes, unilateral_two_cycles, unilateral_corrected_passes, class_changes, efficiency_resolves }` (ENG-026; restarts ENG-055, summed over `step()`'s passes; `efficiency_resolves` both tiers) |
| `engine_error.hpp` | `EngineError(time, cause)`; `NonFiniteStateError`, `SolverNonConvergenceError`, `DriftError` (+`constraint_index()`), `InvalidModelError`, `InvalidConfigError` |
| `spatial.hpp` | Featherstone 6-vectors (angular first), `Transform` B_X_A (`motion`, `force`, `inverse_*`, `then_from`), `inertia`, `cross_motion/force` |
| `multibody_model.hpp` | `JointType`, `Joint`, `Body`, `LoopConstraint` (Point 3, Hinge 5 rows), `MultibodyModel`, `MultibodyConfig` (test seams `refuse_unstable_carried`, `carried_added_mass`, `carried_momentum`) |
| `multibody_provider.hpp` | `MultibodyProvider`, output structs |
| `transmission.hpp` | `Transmission` (belt, screw, gear), `TransmissionOutput`, `PowerFlow`, `couple` (derivation) |
| `joint_backlash.hpp` | `DriveFlank { side, depth }` from `drive_flank(lead, backlash)`, `flank_force` (spring-damper before the max), `drive_force(lead, rate, K, D, backlash)` = s max(0, K d - D s q'); what a joint's backlash acts on, its dead band, where the max is read and energy (ENG-015, derivation) |
| `collision.hpp` | `ShapeKind`, `shape_kind(name)` (unknown throws, ENG-017), `Shape`, `Pose`, `ContactPoint{point, normal a->b, depth, weight}`, `CollisionLimits` (+ seam `face_manifold`), `PolytopeFace`, `polytope_faces`, `Aabb`, `bounds`, `broad_phase`, `collide(a, pa, b, pb, limits)`, `support` (face-manifold derivation in the header) |
| `contact.hpp` | `ContactParameters{K_n, C_n, mu}`, `MaterialPair`, `Geometry` (neutral sizes, body -1 world), `ContactModel{geometries, default, pairs, exclusions, slip_velocity 1e-4, face_manifold seam}`, `contact_force` (weighted K_n, C_n; Stability derivation), `ContactForce::applied` (the force the step applied), `WeldAttachment`, `weld_force` (`WeldForce`: a weld's start wrench, k, d and `applied`), `PayloadOutput` (derivations in the header, Force in the step) |
| `lumped_beam.hpp` | `BeamSpec`, `add_lumped_beam(model, spec, parent, position, orientation)` (registers `model.members`), `beam_point(beam, x)` (ENG-022) |
| `member_loads.hpp` | `LumpedBeam` (+ `carried`), `member_nodes(beam)`, `MemberOutput` (start/end moment, force, `carried_deflection`, work and validity fields), `carried_ratio_limit`, `carried_window_periods`/`carried_window_bucket`, `member_end_loads` (ENG-030); `CarriedLoadOutput`, `load_nodes`, `carried_pair`, `carried_pair_at` (ENG-052, derivation in the header); `LumpedBeam::name`, `carried_joints` (the design's names, for errors) |
| `rope.hpp` | `Rope`, `RopeOutput`, `add_rope(model, rope, from_world, to_world)`, `rope_segment`, `rope_step_force` (`RopeStepForce`: a segment's start pull, K and D blocks and the force the step applied, one place for all four), `validate_rope_parameters` (ENG-047, ADR 0016) |
| `drag.hpp` | `DragShape { None, Area, Sphere, Box, Cylinder }`, `Drag` (coefficient, area / radius / face_areas / diameter + length, orientation of the drag frame in the body), `drag_shape(name)` (unknown throws), `projected_area(drag, direction)`, `validate_drag`, `DragForce` (k, P, wind; `at(velocity)`: the start's force or the applied one; `generalized` and `damping`: what it puts in f and D) (ENG-053; law, frozen-magnitude form and rope lumping derived in the header) |
| `static_start.hpp` | `StaticStartResult { iterations, largest_change, coordinate, residual, relative_residual, force_scale, torque_scale, weight_scale, moment_scale, residuals, neutral, neutral_directions, noise, evaluations, stalled }`, the solve's constants (cap 400 solves, 1e-9 tolerance, 1e-13 target, s from 0.1 s, max 1e3 s, floor 1e-6 s; gravity scales W, M per kind from the subtrees, a kind at or below 1e4 eps of its own has nothing acting, scales floored at 1e-4 of it); derivation in the header (ENG-054; neutrality in the constrained tangent) |

## DynamicsProvider hooks

`position_size`, `velocity_size`, `evaluate(t, q, v, terms)`, `integrate_positions(q, v, h)` (pure);
defaulted: `solve_constraints(t, h, q, system, v) -> iterations` (0), `solve_constraints_factored(t, h, q, system,
factor, v)` (the integrator's LU of system handed over; default forwards to `solve_constraints`; a wrapping provider
that does not forward it factors again), `project(q, v) -> drift` (0),
`project_positions(t, q, v)` (calls `project`).
Second-order tier (ENG-055), defaulted for a smooth provider: `evaluate_forces(t, q, v, terms)` (mass, bias, force only),
`bilateral_rows(t, q, rows)` (none), `unilateral_elements()` (none), `record_multipliers(rows, lambda, h)` (no-op),
`static_start_applied(state)` (false); `evaluate_smooth` (evaluate), `unilateral_rows` (none),
`unilateral_pass_cap()` (50), `record_unilateral` (no-op); `smooth_class_changed(start)` (false); `step_frame(q_n, q, w, frame, rate)` (empty: B = I,
z = 0; the provider fills B = blkdiag(I, R_n^T R) and z = (0, omega x v_b) for Free joints) and
`step_frame_positions(q_n, increment, q)` (no-op; Free joints from q_n: p_n + R_n Delta_lin, R_n exp(Delta_ang)).

## Step order

1. `evaluate` at (q, v); H finite (else NonFinite), `|H - H^T| <= tol max|H|`, LLT of `selfadjointView<Lower>` (skipped
   when that matrix is bitwise the last one that passed: same outcome).
2. `(H + hD + h^2 K) dv = h (f - (c - c_t)) - h^2 K v` by PartialPivLU, kept while the system matrix is bitwise unchanged
   and handed to `solve_constraints_factored`; `v += dv`. c_t = `DynamicsTerms::transport` (ENG-011: a Free root leaf's frame transport [m c x (omega x v_c); m omega x v_c], set by `evaluate`, empty
   unless a Free body moves; empty: the arithmetic is `h (f - c)` as before). The tier uses c whole.
3. `solve_constraints`: impulses at q so J(q) v = 0; `health.iterations`. In `MultibodyProvider` the rows
   (`solve_constraint_rows`), then `transport_free_velocities` sets v_c = exp(-omega^ h) v_c (records the change in
   `free_carry_`); then the Free position is p_c + h R_{n+1} v_c (`integrate_positions`). Skipped for a body at rest
   at the step start and with omega 0. `record_outputs` forms a Free root's reaction from the pre-carry velocity and
   c - c_t (the step's split).
4. `q = integrate_positions(q, v, h)`; 5. `project_positions` -> drift; 6. commit, `t += h`. Throw leaves state as it was.

## Generalized-alpha tier (ADR 0017, ENG-055, `src/generalized_alpha.cpp`)

Selected by `StepConfig::scheme`; `make_integrator` validates (rho_inf only 0.5 on the tier, refused on the default)
and returns `SemiImplicitEuler` (bit-identical to direct construction) or `GeneralizedAlpha`. Step in the step frame
w = B v (Free joints' linear velocity in the body frame at t_n, header derivation; B = I without a Free joint): full
`evaluate` at (q_n, v_n), F_w = (f - c) + M z; predictor q_p = integrate_positions(q_n, v_n + h a_n / 2, h) then
`step_frame_positions`, v_p = v_n + h a_n; `evaluate_forces` at (q_p, B_p^T v_p), M_w = B M B^T, F_w = B (f - c + M z);
residual and S = (1 - am) M + (1 - af)(gamma h D + beta h^2 K) per the header; saddle point with J(q_p) B_p^T by the
Schur complement (COD, minimum norm); q = integrate_positions(q_p, beta h da, h), Free joints from q_n with the whole
Delta, w = v_p + gamma h da, a += da; end v = B_e^T w, carried a = B_e^T a; `project_positions`;
velocity projection onto J(q_{n+1}) v = 0 in M(q_n). Carried a, lambda keyed to the end state; a step from the last
start state reuses a carried start (rope passes, re-solve) and takes a start-rule start afresh with that solve's terms; any other state starts afresh and counts in `StepHealth::scheme_restarts` (filtered a_0 = A^-1 (f - c - h K v_0),
J a_0 = -Jdot v_0; after `mark_static_start` a_0 = M^-1 (f - c)). Multipliers keyed per row (16 c + row): a removed
row's lambda drops. An element the tier does not carry (a carried joint whose member's parent is not Fixed up to the
world, `carried_parent_fixed`, `unilateral_elements()`) is `InvalidConfigError` naming it and ADR 0017's refusal (ruling 67) at configuration (`make_integrator(config,
provider)`) and each step. Unilateral elements (derivation above `GeneralizedAlpha::factor`):
`evaluate_smooth` leaves contact and joint friction out (provider flag `tier_smooth_`); the smooth step is pass 0;
`unilateral_rows(t, start, q_end, displacement, h)` gives `UnilateralRows` (limits rigid s e_k target -max(gap, 0) / h,
lock rows rigid target 0, joint friction dampers, contact normals w K_n (+ w C_n when lambda_start > 0) and two tangent
dampers mu lambda_start / max(|u_t|, v_s) per start-active point, points new at the trial end with their spring alone);
active set by the end state (one-sided: kept while y >= 0, joined when b - u > 0), re-solved until two sets agree, a
two-cycle holds the changed rows with their spring alone (`StepHealth::unilateral_two_cycles`), cap
`unilateral_pass_cap()` (`iteration_cap`) then `SolverNonConvergenceError` naming the rows; coupled pass: LU of the
smooth block (the smooth step's LU reused when K or P is zero), COD of the (mu, y) Schur complement; positions backward
Euler along every active row (P, friction rows included), Newmark across; rows in the step frame (end-pose
points G B_e^T); a rigid row sets its coordinate and rate
exactly; `record_unilateral` fills limit and lock impulses and `contacts` (rows' impulse / h, what the step applied). Contact point identity
within a step: pair plus the point on the moving body within a tenth of its half diagonal (`tier_key`; a point moving farther in a step is two rows for that step). Cost:
two evaluations, one LU of S per step, one collision of the start pose per step (`tier_start_points_`); per pass one
collision at the trial end and one dense LU unless K or P is zero; rows written into reserved storage. A step whose accepted set has an active row takes one more `evaluate_forces` at the accepted end and one more coupled
solve with the forces linearised there (`corrector_`; the bias at the coupled end state); none without an active row.
`factor`/`solve` split the coupled pass (the correction back-substitutes with its pass's `Factors`); the set
is read again after the correction and a changed set continues the loop (later passes corrected), same cap.
Ropes (`tier_rope_classes`: a segment taut at the start is smooth, a slack one carries nothing; a segment whose
state in step()'s end set differs from its start is `InvalidConfigError` naming rope, segment, direction and the step's
start time (ADR 0017's rule: rope transitions stay on the default tier; diagnosis in the spec);
`tier_evaluate` swaps the smooth set into the mutable `rope_set_` around evaluate); any revisited set closes a cycle
(history since the reset); an empty set is the smooth step; a class change at a step's start (`smooth_class_changed`:
a stop row that acted) takes the start rule's a (`StepHealth::class_changes`, not a restart).
Efficiency loss: the re-solve's stop rows are one-sided rigid rows s e_shaft, key 6 << 40 + r, with the cap
`UnilateralRows::upper` = L h (empty `upper`: no caps); a row past its cap is a fixed impulse (`Factors::capped`: y =
upper in the Schur complement, out of P), back to holding its rate when c upper + u > b; capped keys enter the set as
-1 - key; a cycle holds a capped-capable row at its cap. A stop row that acted (y > 0) makes the next step a class change
(`tier_loss_acted_`, latched per start in `evaluate_smooth`). `evaluate_forces` moves a slipping offset with the shaft
from the step's start (`tier_step_q_`; `slip_offset_` is mutable for it, restored after).
Carried joints (fixed parent only): `add_carried_tier_terms` (evaluate_smooth with K and D,
evaluate_forces force only) adds -dQ/ds (ds/dq) to K (`tier_pair_force` at s -+ 1e-6 L) and the continuous momentum form
-B' v with its tangent in D; `tier_evaluate` clears `carried_momentum_active_` (mutable) around evaluate, so the default
tier's discrete form stays out. The lagged load and its check are unchanged.
Rope iteration (ruling 21): when `smooth_iteration()` names ropes (a segment smooth at the start), pass 0 is iterated:
Newton at the trial end with `evaluate_tangent` (forces, K, D, start classes kept), S refactored, predictor rows;
converged at max|da change| <= 1e-8 s_a, s_a = max(max|a|, max|f_i| / M_ii), or below 1e-6 s_a when the change stops halving (round-off floor), cap `unilateral_pass_cap()` then
`InvalidConfigError` naming the ropes, the change and s_a (`%.3e`), state unchanged; `StepHealth::smooth_iterations`; no smooth rope segment: unchanged bit for bit.
The two-cycle history restarts at the correction (`unilateral_corrected_passes` counts the passes after it);
`check_unilateral` refuses exact indices outside [-1, n) (the key count against the Jacobian's rows: `size()` is it).

## MultibodyProvider

`MultibodyProvider(MultibodyModel, MultibodyConfig = {})` validates both (InvalidModel/ConfigError, t 0).
H by CRBA (lower triangle mirrored), c by RNEA (gravity as base acceleration).
Joint springs (ENG-051): `Joint.stiffness/damping/rest` per v DOF (empty = none); diagonal K, D; f gets
-K(q - rest) - D v; stiffness only on Revolute, Prismatic, Planar.
Joints: Revolute 1/1, Prismatic 1/1, Fixed 0/0, Planar 3/3 [x, y, theta], Spherical 4/3, Free 7/6 [p, quat w-first],
Translation 3/3 [p] (rope nodes);
spherical/free v in child coordinates; quaternions renormalized in `integrate_positions`. Free root without children:
default-tier step per Step order 3 (com velocity carried to the end frame; tier: ENG-055's SE(3) map); other Free joints
keep the explicit velocity transport, with the same position rule.
Joint limits (ENG-013, ruling 43): `Joint.lower/upper` (empty or 1 entry; Revolute, Prismatic only; -inf/+inf open;
lower == upper locks; else InvalidModelError naming the body). Every row J = s e_k (s +1 lower, -1 upper), impulse >= 0,
anticipatory s v >= -max(gap, 0) / h (gap at step start), after the loop rows in each sweep, joint order; a binding row sets
v_k to its target exactly; no position projection for limits. Start coordinate past a bound by more than the drift
threshold: InvalidModelError. `JointOutput.limit_force` = s lambda / h; `limit_overshoot` round-off pass.
Air drag (ENG-053, section Air drag, `drag.hpp`): `MultibodyModel::air_density` (0: none; drag data without it, or
negative or non-finite: InvalidModelError naming the owner), `wind`; `Body::drag`; `Rope::drag_coefficient`, `diameter`
(both or neither). `add_drag_terms` after the ropes: k = c(A(u_s)) abs(u_s), f -= k J^T u_s, D += k J^T J at the com
(J the point Jacobian: world com velocity, a Free body included); a rope segment's cross flow at its mid point, J_m =
(J_a + J_b) / 2, D += k J_m^T P J_m. Recorded reactions take what the step applied,
-k P (v_1 - w) (`drag_cache_`, `DragForce::at`; the start's on the tier). Static start reads it through `evaluate` (wind only). Tier: the law at each evaluation point, D the tangent (`add_drag_tangent`
in `evaluate_smooth`: + k J^T u_hat u_hat^T J; rope segments + k J_m^T r_hat r_hat^T J_m).
Joint friction (ENG-014, ruling 38): `Joint.friction` per DOF (Revolute, Prismatic, Planar), `add_joint_friction`:
c = F / max(|v_start|, `friction_slip_threshold`), f -= c v, D += c; creep v_s L / F published as `friction_creep`.
Drive (ENG-051, ruling 42): `set_joint_drive(joint, dof, rest, stiffness, damping)` stores `drive_*_` per DOF, added
on top of the model spring by `add_joint_drives` (rest = end-of-step rest), persistent, no event;
`clear_joint_drive(joint, dof)`. Backlash (ENG-015): `Joint.backlash` per DOF (Revolute, Prismatic, Planar; empty none),
`joint_backlash(joint, dof)`; `prepare_backlash` sums it into `couplings_` (the transmissions `coupling` reads), and
`add_joint_drives` takes `flank_force` where it is above 0 (0: the old expression, bit for bit), left out while
`drive_cut_` opens the flank: `step()` solves around `settle()` until `change_drive_cut` agrees (no flank pulls); on the
tier a drive's flanks are rows (`push_drive_rows`, key 5 << 40), and a dead band behind a transmission is refused
(`unilateral_elements`); two holders refused (construction, `set_joint_drive`). `joint_drive_force(joint, dof)`: impulse
/ h of the drive through a backlash in the last step (0 on a DOF without one). `JointOutput.scheme_decay` only on joints with a drive (ruling 44,
`drive_omega_squared`: single DOF or a transmission pair's lower root); no mass-matrix work on undriven models.
Constraints: block Gauss-Seidel (per-constraint pseudo-inverse of J A^-1 J^T) until `max|J v| <= velocity_tolerance`,
cap `iteration_cap` (50) else `SolverNonConvergenceError`; then `projection_iterations` (3) Gauss-Newton
min-norm steps; drift > `drift_threshold_m/_rad` (1e-6) throws `DriftError(t, cause, index)`.
`step(integrator, state)`: steps, records `outputs()` (body pose and twists; joint `S^T f` and wrench; constraint
impulse, force, errors; `contacts`; `payloads`), clears inputs. `record_step_forces` puts contacts, drag and welds into the balance and the outputs as the step
applied them: `ContactRecord`, `DragRecord`, `WeldRecord` hold each term's law, its map from v and its start rate from the last `evaluate`, read at the solved velocity (`SolvedStep`; brief M9-E2). G1 and P1, whose digests INV-022 stores, have no weld, contact or drag, so that brief moved neither.
Inputs: `set_generalized_forces(tau)`, `apply_body_wrench(body, torque, force)` world-aligned at the com.
Also `constraint_errors(q)`, `body_states(q, v)`, `neutral_positions()`, `*_offset(b)`.
Hooks write mutable `impulse_`/`error_`; single-threaded (ENG-023).
Step cost (bit-identical reuse only): `kinematics_entry(q, v, positions_only)` memoises `kinematics` for
the 16 most recently used states, keyed by bitwise q and v (positions-only callers, the constraint rows, match on q
alone: world, up, subspace depend on q only), with the rows (`entry_rows`) and H (`entry_mass`) at that q filled
lazily; persistent across steps, cleared by `set_body_mass`, `disable_constraint` and a constraint's `release_load`
(the only writers of `inertia_`, the masses and `constraint_enabled_`); a copied provider gets its own entries
(`KinematicsMemo`, payloads shared). `record_scheme_decay` keeps its LLT (`scheme_llt_`, empty until
first computed) while H at the end state is bitwise the same (a mass or configuration change refactors). Bitwise keys:
`detail::bitwise_equal` (`src/bitwise_equal.hpp`).
`solve_constraint_rows` takes the integrator's LU when handed one, else factors. Measurements in `docs/spec/eng.md`,
Step cost.
Tier hooks (section Second-order tier hooks, end of file): `evaluate_forces` restores the caches outputs read;
`bilateral_rows` = enabled constraints' non-zero rows, key 16 c + row; `record_multipliers` impulse = -lambda h;
`mark_static_start(state)` records the state `static_start` returned for the tier's start rule. `effective_mass(q, body, point)` (PHY-039 (6)): 1 / lambda_max(J W J^T), W the inverse mass with loop rows and transmissions (n v_in - v_out) held; inf when the point cannot move (lambda_max <= 1e-10 lambda_max(J H^-1 J^T), round-off); a non-finite J W J^T throws InvalidModelError. `gravity_mode_frequency(q)` (the tier's bias line): omega_b = sqrt of the largest |eigenvalue| of H^-1 (-dg/dq), g the generalized gravity force, central differences 1e-6; 0 without gravity.
Transmissions: Revolute shaft to Prismatic or (gear) Revolute output; K, D += k, c a b^T in contact, a = [g_k, -1].
Efficiency (ruling 47): gain n (1 + s_w alpha), s_w = min(|omega| / omega_s, 1), omega_s = `friction_slip_threshold`;
explicit gain exact n / eta_f, n eta_b at and above omega_s; g_k = n always and, in the step's first solve, the shaft
gets implicit damping c = |alpha| n |F| / max(|omega|, omega_s) (larger loss at omega = 0). Static sag n F / K
exact; creep tau_f = (n F (1 / eta_f - 1) / omega_s + D_d) / K, tau_b = (n F (1 - eta_b) / omega_s + D_d) / K.
`Static` = shaft at exactly zero speed (or F = 0).
End-rate form (ENG-056, header (iv)): `step()` re-solves once (after its rope passes, with their own)
when any transmission damped at the start ends pass 1 with |omega| >= omega_s and ratio not within
`efficiency_ratio_band` (1e-9) of 1: each such shaft gets -n F - s L (`efficiency_loss`, s = pass-1 sign, F at the
start), no c, and a stop row s omega >= 0 with 0 <= lambda <= L h after the lock rows (`loss_rows_`, `loss_torque_`
active only in step()); otherwise pass 1 bit for bit. `TransmissionOutput::efficiency_damping_ratio` = 1 - lambda /
(L h) when re-solved, abs(omega_end) / max(abs(omega_start), omega_s) when it stands (0 without damping at the start).
`efficiency_loss_energy` = (h L - lambda) abs(omega_end) and `efficiency_loss_error` = beta n abs(F_end - F_start)
abs(omega_end) h (J) on re-solved steps: the loss energy applied and its bound from L frozen at F_start (header (iv));
beta_w = max of both losses for beta when F changes sign in the step, beta_w n (abs(F_start) + abs(dF)) abs(omega_end) h
when the stop row is capped (ratio 0).
`outputs().rope_passes` sums both solves' passes. Cost: two solves on a re-solved step. `StepHealth::efficiency_resolves`
1 on a re-solved step (both tiers). On the tier the stop row is a capped unilateral row (Generalized-alpha tier above).
Self-locking screw (ruling 48): `lock_rows_` from `evaluate` (transmission order), scalar row s omega >= 0 after the
limit rows in `solve_constraints`, absent when the shaft's own torque T (tau, body wrenches, drive and model joint
spring-damper) has T L > 0 (lowering: gain 0); two-sided only at omega == 0 with F = 0 and T = 0 (ruling 55); `TransmissionOutput::lock_torque` = s lambda / h; Locked when P >= 0 and T L >= 0
(published load torque 0). `TransmissionCoupling`: `gain`, `stiffness_gain`, `shaft_damping`, `shaft_torque`, `lock`.
`set_shaft_torque(i, tau)` (per step), `set_slip(i, s)` (persists), `slip(i)`, `transmission_states(q, v)`.
`outputs().transmissions`, `transmission_states`: end state, step's drive (next step's pre-image); `shaft_load_torque`
= g F, the torque the shaft must supply along its + axis (PHY-033; `couple()` keeps the applied sign -g F internally);
`power_flow` not for per-step energy bookkeeping. Slip offsets move only in `step()`.

Static start (ENG-054, `src/static_start.cpp`): `static_start(state)` (`solve_static_start`, and with ropes once more with
each iterate's taut set held through its differences where that finds none; header Ropes) moves state to the static
equilibrium of its pose with the model, pending inputs and drives as they stand (v = 0, t unchanged); pseudo steps
(H + s^2 K_t) w = s r at v = 0, dq = s w, K_t = K + the central-difference geometric part; per iterate (header Neutrality): noise nu measured from D's antisymmetry, T = K_t without entries within nu, J = loop rows plus the
limit/lock rows `solve_constraints` takes as active, blocks = strongly connected sets of T, H and J solved in
dependency order (a balanced, undriven block takes no step), per block Z = null(J_b), neutral = left singular vectors
of Z^T T Z within nu (JacobiSVD of K_r; one nu for all entry kinds, the limit in the header): unloaded ones take a zero step, a loaded one keeps H / s^2 and is "unsupported" at the exit;
accepted when the trapezoid energy change is negative (s doubles, or jumps to 1e3 s), else s quarters; carried loads
at each iterate's static value while `carried_ready_` is false; dampers, friction and the efficiency loss absent (zero at v = 0); a residual left at the cap or below the floor throws
`SolverNonConvergenceError` naming `start_label(dof)` ("body b (name) dof d (velocity index i)", a rope's node by the rope's name) and `slack_ropes_at` the start pose, state unchanged.
Across platforms: agreement within the tolerance, not bit identity; == only where no step reaches a coordinate (header Determinism).
Not called by `step()`: a run without it is bit-identical. Active limit rows at the converged point set their coordinate
to the bound exactly. `hold(state, h)`: the held first step of a static start (v = 0, pose kept, t += h, outputs the
pose's at rest by inverse dynamics with zero accelerations, no impulses; counts as a step; inputs cleared).
Members (ENG-030): `outputs().members` per `model.members`, support-on-member wrench at x = 0 and x = L, moments about
the end point, member root frame axes, from the step's start state like `joints`.
Carried joints (ENG-052, ruling 63; the refusal at the first step is `CarriedLagError`, `subject()` and `numbers()`; `carried_start_taken(state, h)` asks
the same check for another step length on a copy; it is not monotone in h): `LumpedBeam::carried` child bodies of the member's parent (validated at
construction: in range, not a member body or roller, one member each). Load = -(previous step's `reaction_wrench`), the
first step's from Newton-Euler at the start state with zero accelerations (`static_carried_loads`). Rerouted: only F . y
and M_p . z (member frame, ruling 65); axial, out-of-plane and torsion stay on the parent. Force by the lever rule onto
`load_nodes` (x = 0: parent if clamped, pin segment if pinned; spring nodes; x = L: last segment tip); the couple by its
share (header The couple's share): the lever rule between the stations X_m = m l (supports, segment
midpoints) on load node m's body (`CarriedPair::couple_node`, `couple_weight`, `couple_body_lower/upper`), so each spring
carries the tributary average of the couple's moment (the force's part differs at one spring by F (l / 2 -
abs(delta))^2 / (2 l); continuous, mirror-symmetric, second order; the moment's work, quasi-static compliance columns
and the lag's moment rows use it, the force's records and the carried mass keep w; integrity reads around the one
spring it leaves off);
exact opposite on the parent at the same points and bodies, added in `applied_body_wrenches` (so `evaluate`, joint
reactions and end loads see it). Explicit,
one step lagged, not in K, D or H. `outputs().carried` per carried joint; `MemberOutput::carried_deflection` per member;
`carried_generalized_forces(q)` for the energy oracle. Foot point off [0, L] by more than `drift_threshold_m`: InvalidModelError.
Lag stability (header Stability): at the first step, modes of K, M on the loop null space; per joint
`CarriedLoadOutput::inverse_inertia`, `lag_ratio`, `lag_omega_h`, `lag_factor` (damped spectral radius,
`lag_spectral_radius`; one mode `lag_growth_factor`, boundaries `lag_stability_boundary` = (1 + x^2) / 2 and
`lag_stability_lower_boundary` = -(1 + x^2 / 4)); undamped radius > 1 refused (InvalidModelError naming member, joint,
s, r with the branch, radius; ruling 67); `MultibodyConfig::refuse_unstable_carried` is a test seam only. Moment
channel and travel (header Moment channel, Travel): the lag adds (R_P - R_n)^T L (the subtree's
angular momentum rate about the foot point), `rotational_inverse_inertia` published; every coupled joint whose foot
can move is searched over its range (fixed foot: load only; limited prismatic along the member: its interval; else
the whole span): nodes, ends, `travel_grid` 16 samples per node interval, golden section to `travel_search_tolerance`
1e-6 L, each a full re-linearisation with the other joints at load (`foot_travel`, shared with the floor; foot moved
by the joint's own along-member velocity); `CarriedLoadOutput::travel` {position, lag_ratio, lag_omega_h, lag_factor,
radius (undamped), samples (evaluations)}; `CarriedPair::foot` the foot point p. A search, not a bound.
Work and validity (ruling 69, header Work and validity): per carrying member `MemberOutput::carried_work`
(cumulative h Q_n . v_{n+1}), `carried_force`/`peak_carried_force`, `quasi_static_deflection`/`peak_quasi_static`
(node compliances and gravity deflection from the elastic modes at load, `member_compliance_`), `dynamic_ratio`,
`peak_ratio`, `unresolved` + `unresolved_time` above `carried_ratio_limit` = 2 (1 + `carried_validity_margin` 0.02);
information only, nothing clamped. Definition (rulings 74, 77, header Definition),
member-wide over the load nodes: ratio = `relative_deflection` (max over nodes abs(d_a - g_a), `node_deflections`) /
`window_quasi_static` = max(window peak of max over nodes abs(u_qs,a - g_a), `static_floor` = max over the travel of
C(s) W, `carried_travel_floor_` at load, ruling 76; no travel for revolute, fixed, spherical or a cross-axis
prismatic); `window_peak` before the floor; at the peak ratio `peak_position`, `peak_window_peak`,
`peak_relative_deflection`; window N = ln 50 / (2 pi zeta) periods of the first loaded
mode (node damping only; cap 100, undamped gets the cap), a fixed ring of 4 ceil(N) quarter-period buckets
(`member_window_`); evaluated, and the window fed, from `MultibodyConfig::carried_evaluation_start` (s, default 0);
`window_periods`, `window_steps` published; `peak_quasi_static` stays the largest abs(u_qs) since load.
Carried mass (ruling 70 b, header Carried mass): `mass_matrix` adds m_c G^T G per carried joint (G v the
lever-weighted deflection rate at the foot point along member y relative to the parent, `carried_rate_row`; m_c the
carried body's tree subtree, `carried_mass`), at the start-of-step configuration; no added weight, zero along the
parent's rigid motion, no rotary inertia; its force -B q'' goes into the recorded reactions
(`add_carried_inertia_wrenches`). `carried_mass_matrix(q)` for the energy oracle. Stability: the force channel's
abs(r) <= 1/2 per mode; the decision is the coupled radius alone (a guard, not a proof).
`MultibodyConfig::carried_added_mass` false (test seam only) is the one-way pair.
Momentum form: a carriage whose s changed since the previous step's start adds -(B_n - B'_{n-1}) v_n / h
(`add_carried_momentum_force`, B' at the previous s, `carried_previous_position_`, active only inside `step()`), and
the reactions carry the momentum rate; a standing carriage is bit-identical; `carried_momentum` false omits the term.
Mid-run changes (ENG-031 to 034), next step on, each listed in the next step's `outputs().events` (`ModelChange`):
`set_spring_offset(member, node, offset)` (rest = built + offset), `set_spring_stiffness(member, node, k)`,
`disable_constraint(c)` / `release_load(c)` (zero rows; twice throws), `release_rope(r)` (same path); `constraint_enabled`, `rope_attached`.
Ropes (ENG-047, ADR 0016, rulings 14, 15): N segments, N - 1 Translation nodes, end half-masses on the end bodies;
tension-only spring-dampers; K gets k n n^T + (T / d)(I - n n^T), D gets c n n^T for a segment taut by its law at the
step start. Taut set (rope.hpp header, ruling 87): within a step a segment is taut exactly when its
end-of-step length is >= rest; `step()` re-solves from the start with the set read from the end until two agree
(cap `iteration_cap` solves, then `SolverNonConvergenceError`, state restored; `outputs().rope_passes`); a segment
going taut in the step pulls k (d - l) affine, no damper until a step starts taut; a rope that stays taut: 1 pass, bit-identical;
a set that comes back (rope.hpp "A set that comes back", brief M9-E3; `rope_next_set`, `rope_set_returned`, both reading `rope_returns_` and
`rope_judged_`, step-scoped): from return 1 the segments that differed judged by e' = e0 + h n . u with a dead band, from 2 without their T / d term
(`rope_segment_pull`), from 3 one flip a pass, lowest first; `next_taut_set` the decision alone; `rope_return_cap` (4096) solves a settle, then the error names rope and segments; `outputs().rope_returns` in the step;
energy from nothing (rope.hpp, brief M9-E3; `weigh_ropes` after the solve, before anything is recorded): `RopeOutput::energy_share` = made / E, E the energy
of the rope's own motion and stretch (`rope_motion_energy`, an end's mass from `rope_end_mass`; `fixed_to_world`: no common motion), a body's loss shared by its
ropes' pulls; `turn` (segments that pull), `set_returned`; a run whose set has come back ends (`UnresolvedStepError`, `Rope::name`) at the first step with a
share over `rope_energy_limit` (0.1) behind it or at hand; one in which none came back goes on, the adapter's `rope_record()` reports it (PHY-041);
recorded reactions (rope.hpp "Force in the step"): `record_outputs(.., ForceReading::AsApplied)` takes each segment's
force as the step applied it, T n + c n n^T (u_1 - u_0) + h S u_1, u_1 at the solved velocity before a Free root's carry
(`SolvedStep`, one kinematics pass more a step, 0.8 % of G9's engine time), and the attachment's torque at the solved rate
(`SwingMap`: that rate and its Jacobian in D), so a free joint reads 0 and a hanger m (a - g), but for a Free load's step from rest (ENG-011); the held step and the
second-order tier keep the start force (`AtStart`; the tier's contacts are its rows' impulse / h); payload weld, contact and drag as applied too (contact.hpp, drag.hpp); `RopeOutput::tension` is the end state's law;
top attachment damping and friction (spherical joint torque, in D); `set_rope_rest_length(r, L)` (winch);
`outputs().ropes` per segment tension, max, load end, `snatch_omega_h` = sqrt(EA / (L M)) h (flag above 0.2:
first snatch peak about 15 % low); snap (rope.hpp "Snap"): the step whose applied force along a segment, F . n of the
recorded reading (`rope_pulls`, filled by `record_outputs`; the start's on the tier and in a held step), first exceeds
`breaking_tension` releases `to_body` from the next step, event `RopeSnapped` with that force, only in steps starting at or after
`MultibodyConfig::rope_snap_evaluation_start` (s, default 0; document key `rope_snap_evaluation_start`); before it
the exceedance is held, `RopeOutput::held_tension` the largest since load (INT-031, ruling 75).
Ruling 21: swing and belt modes go through K, so they integrate as backward Euler: with x = omega h the mode loses
(1 + x^2)^(-pi / atan x) of its amplitude per period (about pi x; 1 % at 1 ms for a 1 m pendulum) and runs x^2 / 3
slow (1 % at 27 Hz at 1 kHz); `RopeOutput::scheme_decay` and `TransmissionOutput::scheme_decay` publish pi omega h
for the adapter to record. Attachment friction regularised below `MultibodyConfig::friction_slip_threshold` (1e-4).
Load releases (constraint, rope or payload weld, requested or by snap) go through one `release_load` path:
`LoadReleased` + source. `outputs().events` is overwritten every step: a caller running several steps per tick
collects the events after each step.

## Collision and contact (ADR 0002, ENG-016 to ENG-021)

Broad phase: all-pairs AABB in geometry order (plane unbounded). Narrow phase in-house, no library (ENG-018):
closed forms for sphere-sphere, sphere-capsule, capsule-capsule, sphere-box and every shape against a plane (one
contact per penetrating feature: box corners, hull vertices, capsule caps, 4 rim points per cylinder cap); GJK + EPA
(`CollisionLimits`: tolerance 1e-12 m, GJK cap 64, EPA cap 128) for the rest, one contact. Point = midpoint of the
witness points. Face manifold: two polytopes (box, hull) whose reference
face (best aligned with EPA's n; equal dots: lower face index, a's) is within phi / 4 of n and incident face within
phi / 4 of -n_ref (phi the smallest angle to an adjacent face normal; box 22.5 deg) give the incident face clipped by
the reference side planes (Sutherland-Hodgman): a point per vertex, depth below the reference plane (0 above, no force,
weight kept), point = vertex + d n_ref / 2, weight = centroid-fan area share (sum 1), order canonical (a swap gives the same set,
EPA-history free); else EPA's one point. Hull faces in `Shape::faces` (filled by `to_shape`, else computed per call).
`contact_force`: w K_n, w C_n per point, nothing at depth 0; plane forms w = 1 (box on plane 4 K_n, box on box K_n).
Friction: a damper with a frozen rate D_f = mu lambda / max(|u_t|, v_s) (lambda at the start, clamped
at 0) over the whole tangent plane, F = -D_f u_t, D += D_f P: ENG-014's form; bit-identical to the M2 law below v_s.
Seams: `CollisionLimits::face_manifold`, `ContactModel::face_manifold` (false: the one-point form). Empty = no contact only for a geometric answer (separated, touching,
GJK separating within tolerance, flat Minkowski difference); GJK/EPA cap exhaustion or a degenerate EPA face before tolerance throws
`SolverNonConvergenceError` (rethrown by `evaluate` with the step time).
Provider: `set_contact_model(ContactModel)` validates (planes only on the world); `evaluate` adds per contact
G^T F, G^T K_s G, G^T D_s G (G = J_b(p) - J_a(p)); same-body and excluded pairs and depth-0 manifold points skipped; `contacts(q, v)`;
`outputs().contacts`: place and depth at the step's start, force on body a as the step applied it (a pull below h K_n u, u the opening rate, in the one step a contact opens); joint outputs include contact and weld loads.
Payload (ENG-035): `set_body_mass(b, m)` (inertia scaled), `set_attachment(body, carrier, attached, q, f = 1 kHz)`
weld as implicit 6-DOF spring-damper at the payload com captured from q; `set_weld_gains(body, WeldGains{stiffness, damping, rotational_stiffness, rotational_damping})` gives the held weld explicit gains (rotational tensors in the body frame, R K R^T; finite, k > 0, c >= 0, symmetric, K positive definite, C positive semidefinite, else InvalidModelError; no held weld throws; an attach resets them; INT-030's composite weld: block-diagonal, coupled modes damped down to ratio 1 / sqrt(2), a step peaks at most 1.208 times static); `attachments()`, `outputs().payloads` (the weld's force as the step applied it).
Attach and mass
change push `PayloadAttached` / `PayloadMass` into the next step's `outputs().events`; release (attached false) goes
through `release_load(Payload, body)`: `LoadReleased`, index the carrier left; no held weld throws.

## Lumped beam

N segments, spring E I / l at each segment midpoint. `BeamEnds`: Cantilever (clamped root, free end),
SimplySupported (pin segment at the root, `pinned_root`; point constraint onto a prismatic roller at x = L),
Clamped (ruling 16; clamped root, and the roller constraint becomes a Hinge about the beam x axis: point plus two
rotation rows, so the far stub moves with the roller; the axial slide stays free). Clamped-clamped midspan chain value
P L^3 / (192 E I) (1 - 4 / N^2): the 2 % references run at N = 16 (header derivation). `ConstraintOutput::torque` (world, on body_a) gives the
clamped end moment in `MemberOutput::end_moment`. Clamped needs N >= `BeamSpec::min_clamped_segments` (8, ruling 31),
else InvalidModelError; twist and axial slide at the clamped end stay free until ruling 23's six-row constraint (M4).
Euler buckling (ENG-042): N = 8 critical load (2N / L)^2 E I sin^2(pi / 2N) = 0.9872 P_Euler.
Planar bending about root z; two-axis bending plus torsion: next tier. Derivation in the header.

## Tests

Unit: `mechsim_engine_tests`. Reference: `mechsim_engine_reference`, `ctest -L reference`. Contact helpers:
`tests/contact_helpers.hpp`; energy oracle `tests/energy_helpers.hpp` (`mechanical_energy`); carried rigs and the
lever-rule chain value `tests/carried_helpers.hpp`; the balance of a step's recorded forces `tests/reaction_helpers.hpp` (`watch_balance`). Spec tolerances by row: `tests/spec_tolerances.hpp`.

## Conventions

SI, units per field (ENG-004) No threads, unordered containers or fast-math in the step path (ENG-023).

## Section index

| Section | File | Line |
|---|---|---|
| Shapes | src/collision.cpp | 17 |
| Broad phase | src/collision.cpp | 186 |
| Closed forms | src/collision.cpp | 249 |
| GJK | src/collision.cpp | 421 |
| EPA | src/collision.cpp | 589 |
| Face manifold | src/collision.cpp | 749 |
| Narrow phase | src/collision.cpp | 1102 |
| Helpers | src/multibody_provider.cpp | 49 |
| Construction | src/multibody_provider.cpp | 338 |
| Kinematics | src/multibody_provider.cpp | 447 |
| Dynamics | src/multibody_provider.cpp | 577 |
| Transmissions | src/multibody_provider.cpp | 904 |
| Constraints | src/multibody_provider.cpp | 1106 |
| Members, ropes and model changes | src/multibody_provider.cpp | 1382 |
| Static start | src/static_start.cpp | 168 |
| Air drag | src/multibody_provider.cpp | 3352 |
| Inputs and outputs | src/multibody_provider.cpp | 3459 |
| Joint backlash | src/multibody_provider.cpp | 3538 |
| Second-order tier hooks | src/multibody_provider.cpp | 4189 |
| Travel and the moment channel | tests/test_carried_stability.cpp | 302 |
| Work and validity | tests/test_carried_validity.cpp | 45 |
| Two-member finding (ruling 69) | tests/test_carried_validity.cpp | 337 |
| Loaded frequency and carried drive | tests/test_carried_validity.cpp | 465 |
| Flag definition (rulings 74, 77) | tests/test_carried_validity.cpp | 522 |
| ENG-016 detection | tests/test_contact.cpp | 32 |
| ENG-017 unsupported geometry | tests/test_contact.cpp | 209 |
| ENG-020 soft contact | tests/test_contact.cpp | 277 |
| ENG-035 payload change | tests/test_contact.cpp | 430 |
| Travel limits | tests/test_joint_limits.cpp | 74 |
| Joint friction | tests/test_joint_limits.cpp | 508 |
| Joint drive | tests/test_joint_limits.cpp | 651 |
| Zero-stretch coupling and starts on a bound | tests/test_joint_limits.cpp | 965 |
| ENG-019 closed-form contact set | tests/test_reference_contact.cpp | 43 |
| Face manifold oracles 1-8 (briefs M4-E14, M4-E14b) | tests/test_contact_manifold.cpp | 105 |
| ENG-021 rest and hard stop | tests/test_reference_contact.cpp | 195 |
| Chain construction | tests/test_rope.cpp | 37 |
| Tension law | tests/test_rope.cpp | 142 |
| Attachment damping and friction | tests/test_rope.cpp | 191 |
| Winch and slack | tests/test_rope.cpp | 246 |
| Snap | tests/test_rope.cpp | 288 |
| Snap evaluation start | tests/test_rope.cpp | 351 |
| Snap evaluation start by step count | tests/test_rope.cpp | 464 |
| Release and payload mass | tests/test_rope.cpp | 507 |
| Recorded reactions with a rope (brief M8-E1) | tests/test_rope_reaction.cpp | 32 |
| Snap on the applied force (brief M9-E3) | tests/test_rope_reaction.cpp | 780 |
| A set that comes back (brief M9-E3) | tests/test_rope_taut.cpp | 381 |
| Energy from nothing (brief M9-E3) | tests/test_rope_taut.cpp | 771 |
| Applied weld force (brief M9-E2) | tests/test_applied_reaction.cpp | 120 |
| Applied contact force | tests/test_applied_reaction.cpp | 291 |
| Applied drag | tests/test_applied_reaction.cpp | 464 |
| Applied forces together | tests/test_applied_reaction.cpp | 556 |
| Landing on a travel limit | tests/test_applied_reaction.cpp | 677 |
| Idle weld, contact and drag | tests/test_applied_reaction.cpp | 891 |
| Rest on a flank | tests/test_joint_backlash.cpp | 98 |
| Crossing the gap | tests/test_joint_backlash.cpp | 153 |
| The flank pushes and cannot pull | tests/test_joint_backlash.cpp | 295 |
| In series with a transmission | tests/test_joint_backlash.cpp | 551 |
| Energy | tests/test_joint_backlash.cpp | 652 |
| Static start | tests/test_joint_backlash.cpp | 764 |
| What reads the drive | tests/test_joint_backlash.cpp | 818 |
| No backlash | tests/test_joint_backlash.cpp | 957 |
| Refusals | tests/test_joint_backlash.cpp | 984 |
| Settling and tolerances | tests/test_transmission_locking.cpp | 32 |
| Belt efficiency | tests/test_transmission_locking.cpp | 117 |
| Static sag and creep | tests/test_transmission_locking.cpp | 166 |
| Self-locking screw | tests/test_transmission_locking.cpp | 278 |
| Self-locking hold and lift | tests/test_transmission_locking.cpp | 323 |
| Unloaded screw | tests/test_transmission_locking.cpp | 600 |
| Models and settling bound | tests/test_transmissions.cpp | 33 |
| Settling helpers | tests/test_transmissions.cpp | 51 |
| Belt and screw statics | tests/test_transmissions.cpp | 129 |
| Energy and efficiency | tests/test_transmissions.cpp | 233 |
| Gear pair | tests/test_transmissions.cpp | 329 |
| Slip | tests/test_transmissions.cpp | 399 |
| Backlash | tests/test_transmissions.cpp | 480 |
| Back-driving | tests/test_transmissions.cpp | 545 |
| Repeatability and validation | tests/test_transmissions.cpp | 574 |
| Invalid parameters | tests/test_transmissions.cpp | 606 |
