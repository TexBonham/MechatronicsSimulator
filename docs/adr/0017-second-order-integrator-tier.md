# ADR 0017: Second-order integrator tier

Date: 2026-12-08
Status: Proposed (owner reviews; round 6 plan ruling 5)
Closes rulings: round 5 ruling 21 (the scoped milestone 4 item), M4-6 (second-order tier); opens ADR 0013's reserved
"Later tier"
Supersedes: none (adds a tier beside ADR 0013 option A, which stays the default; invariant 6)

## Context
The engine's step is semi-implicit Euler with implicit springs, dampers and contact (ADR 0013 option A; step order in
`core/engine/CLAUDE.md`): `(H + h D + h^2 K) dv = h (f - c) - h^2 K v`, then velocity-level constraints, positions from
the new velocities, projection. Every mode that runs through K or D (lumped beams, belts, rope swing through the
geometric stiffness, drives, contact) is integrated by backward Euler. On u'' + omega^2 u = 0 with x = omega h its
amplification is 1 / (1 - i x): amplitude kept per period (1 + x^2)^(-pi / atan x), about 1 - pi x, and frequency
ratio atan(x) / x, about 1 - x^2 / 3 (round 5 rulings 21, 45). Consequences on record: rope and belt cases run at 50 to
100 microseconds (ACC-037 at 50 microseconds; G12 at 10 substeps); a gantry rail at 1 ms has x = 1.30 and keeps 3.4
percent of its amplitude per period; a 1 m cantilever's first mode (x = 0.051 at 1 ms) loses 15 percent per period;
G12's numerical swing loss (0.16 to 0.18 percent per period at 100 microseconds) exceeds every physical loss, so the
air drag of ruling M4-7 (a relative loss of about 6e-5 per cycle at G12's 0.045 rad, plan "Derived expectations")
cannot be measured on it. Ruled already: backward Euler stays the default; the new tier is selected per run and is
additive (invariant 6); the owner prefers generalized-alpha if the analysis supports it (plan ruling 5, 2026-12-08).
Ruling 21 also found that a global trapezoidal update destabilises the explicit bias terms (gravity, Coriolis) and
is not L-stable for contact, so the tier needs a bias Jacobian and a dissipation control.

## Options
Amplification on u'' + omega^2 u = 0, x = omega h. "Loss" is the amplitude lost per period, "period error" the
relative period elongation, both to leading order in x; every formula and number in this table was checked by a short
numerical script outside the repository (amplification matrices built from the update equations, leading-order
coefficients fitted at x = 0.01 and 0.02, exact values at x = 0.051, 0.2, 1.30 and 1e4), and the pendulum, limit and
energy checks named in Decision were run the same way (round 6 brief A2, 2026-12-08).

| Option | Spectral radius r(x) | Loss per period | Period error | r as x grows | Solves per step | Notes |
|---|---|---|---|---|---|---|
| Backward Euler (today) | (1 + x^2)^(-1/2) | pi x (first order) | x^2 / 3 | 0 (L-stable) | 1 | kept 0.852 per period at x = 0.051, 0.034 at 1.30 |
| (a) Newmark average acceleration (trapezoidal), beta 1/4, gamma 1/2 | 1 for every x | 0 | x^2 / 12 | 1 | 1 | contact and unresolved segment modes ring undamped; bias terms need the Jacobian (ruling 21) |
| (b) Generalized-alpha (Chung and Hulbert 1993), user rho_inf in [0, 1] | below 1, root of the 3 x 3 matrix | pi ((1 - rho_inf) / (1 + rho_inf))^3 x^3 | (1/12 + 3 (1 - rho_inf)^2 / (8 (1 + rho_inf)^2)) x^2 | rho_inf | 1 | rho_inf = 1 is option (a); rho_inf = 0.5: loss 0.1164 x^3, period error x^2 / 8 |
| (c) BDF2 | below 1 | (pi / 2) x^3 | x^2 / 3 | 0 (L-stable) | 1 | two-step: needs a restart after every discontinuity |
| (d) TR-BDF2, gamma = 2 - sqrt 2 | below 1 | 0.0231 x^3 | 0.0404 x^2 | 0 (L-stable) | 2 (one matrix) | two stages: two evaluations, two constraint solves, two rope taut-set passes |
| (e) No new tier, smaller steps | as backward Euler at h / n | pi x / n | x^2 / (3 n^2) | 0 | n | 10 to 20 substeps today; G12 still 0.18 percent per period at n = 10 |

Generalized-alpha parameters (Chung and Hulbert, in rho_inf): alpha_m = (2 rho_inf - 1) / (rho_inf + 1), alpha_f =
rho_inf / (rho_inf + 1), gamma = 1/2 - alpha_m + alpha_f, beta = (1/4)(1 - alpha_m + alpha_f)^2. Checked values:
rho_inf = 1 gives 1/2, 1/2, 1/2, 1/4 (option a); 0.8 gives 1/3, 4/9, 0.6111, 0.3086; 0.5 gives 0, 1/3, 5/6, 4/9; 0
gives -1, 0, 3/2, 1. The measured spectral radius at x = 1e6 equals rho_inf to 1e-4. The step solves
(1 - alpha_m) M a_{n+1} + alpha_m M a_n = (1 - alpha_f) F_{n+1} + alpha_f F_n with d_{n+1} = d_n + h v_n + h^2 ((1/2 -
beta) a_n + beta a_{n+1}), v_{n+1} = v_n + h ((1 - gamma) a_n + gamma a_{n+1}).

BDF2 restarts: with a drive rest set every control tick (steppers, brakes, ruling 66's blend), a contact set evaluated
per step and the rope taut set changing within steps, the gantry's default (control tick equal to the physics step)
would restart BDF2 every step, which is backward Euler again. TR-BDF2's two stages use the same matrix (gamma / 2 =
(1 - gamma) / (2 - gamma) = 1 - 1 / sqrt 2), so its cost is one factorisation, but every stage needs its own force
evaluation, constraint solve and taut-set pass, and it offers no dissipation control; it is the fallback if contact
ringing under rho_inf proves a problem.

| Criterion | (a) Trapezoidal | (b) Generalized-alpha | (c) BDF2 | (d) TR-BDF2 | (e) Substeps |
|---|---|---|---|---|---|
| Second order on springs, lumped beams, belts, taut ropes | Yes | Yes | Yes, between restarts | Yes | No (first order, smaller constant) |
| Unresolved modes and contact | Ring for ever | Damped by rho_inf per step | Damped | Damped | Damped, over-damped resolved modes too |
| Bias terms (gravity, Coriolis) | Need the Jacobian | Need the Jacobian | Need the Jacobian | Need the Jacobian | Explicit, as today |
| Discontinuities, mid-run changes | One-step | One-step, acceleration carried | Restart each | One-step | One-step |
| Solves per step, fixed cost | 1 | 1 | 1 | 1 factorisation, 2 stages | n |
| Owner preference | | Yes (ruling 5) | | | Status quo |

## Decision
Option (b), generalized-alpha, as a second integrator tier behind the engine's integrator interface (ENG-003);
backward Euler (ADR 0013 option A) stays the default. Options (a) and (c) are not built; (d) is the named fallback; (e)
remains available on both tiers through `physics.substeps`.

| Element | Decision |
|---|---|
| Scheme | Generalized-alpha in second-order form on the generalized coordinates (q, v, a), the parameters of Options in rho_inf; `a` is the algorithmic acceleration carried between steps |
| Default rho_inf | 0.5: loss 0.1164 x^3 and period error x^2 / 8 for resolved modes; per step 0.5 on unresolved modes (contact ringing below 1 percent in 7 steps, against 21 at 0.8); still second order. Range [0, 1], 1 the trapezoidal member |
| Run configuration | `physics.integrator`: `backward_euler` (default) or `generalized_alpha`; `physics.rho_inf`: dimensionless, default 0.5, in [0, 1], refused with `backward_euler`. Both in the recording header and the run's determinism key; `physics.substeps` unchanged and allowed on both |
| Linearisation | One linear solve per step: one Newton step on a_{n+1} from the predictor a_{n+1} = a_n, with the Jacobian at the step's start state. The acceleration error after it is O(h^2), so position (beta h^2) and velocity (gamma h) keep global second order. No convergence loop. Checked: rigid pendulum period error 1.226e-6 at 1 ms and 4.905e-6 at 2 ms (ratio 4.0, the formula's values) |
| Effective matrix | (1 - alpha_m) M + (1 - alpha_f)(gamma h (D + C_b) + beta h^2 (K + K_b)); C_b, K_b the bias Jacobian. Non-symmetric in general (Coriolis, M(q) derivative), so a partial-pivot LU (Eigen `PartialPivLU`, fixed sequence) replaces the LLT on this tier; H's symmetry check (ENG-049) stays |
| Bias Jacobian | K_b = d(M(q) a_n + c(q, v) - f_x(q, v)) / dq and C_b = d(c - f_x) / dv for the explicit terms (gravity, Coriolis and centrifugal, the configuration derivative of M, explicit applied forces): forward differences of the provider's inverse dynamics, one evaluation per DOF and argument (2 nv), perturbation sqrt(eps) max(1, abs(q_i)) applied in the tangent space through `integrate_positions` (quaternions stay unit); fixed order, deterministic. Springs, dampers, contacts, ropes, drives and transmissions keep their analytic K and D. An analytic RNEA derivative is a later optimisation behind the same hook. Gravity's part is symmetric (a Hessian); without K_b the one solve is a fixed-point step: pendulum amplitude drift over 200 periods 2.3e-6 against 4.0e-9 with it |
| Second-order force classes | Joint springs and drives (ENG-051; the per-substep blend of ruling 66 unchanged, inputs held over the step so F_{n+1} = F_n for them), lumped beam springs, transmissions' stiffness and lossless gain, rope segments for a fixed taut set, payload welds, soft contact for a fixed contact set, the bias terms through K_b and C_b, applied wrenches and generalized forces (held over the step) |
| End-of-step first-order rows | Kept, with the reasons: loop constraints (velocity rows, then projection; drift as ENG-024 to ENG-026); joint limits (ruling 43) and the screw lock (ruling 48) as anticipatory rows; contact onset and release (the set is read at the step's start, no event location); the rope taut-set iteration (ruling 89: the set is re-solved within the step, the onset is first order); the efficiency switch (rulings 47, 66) and regularised friction (ruling 38), whose coefficients are frozen at the step's start rate; carried loads (ENG-052), explicit and one step lagged. Each is first order at its event or switch and second order between events |
| Impulses and the acceleration | A constraint, limit or lock impulse dv on v_{n+1} is folded into the acceleration as a constant force over the step, a_{n+1} += dv / (gamma h), and into the positions by the Newmark share, q_{n+1} = integrate(q_n, v_n + h ((1/2 - beta) a_n + beta a_{n+1}^pred) + (beta / gamma) dv). Checked: a mass resting on its limit under gravity stays at d = 0, v = 0, a = 0 to round-off for 1000 steps at rho_inf 0.5 and 0.8 |
| Limit and lock row target | Landing on the bound (ruling 43) through the Newmark position update: s v_{n+1} >= s v_pred - (gamma / beta)(max(gap, 0) / h + s v_tilde), v_tilde the predicted position velocity; backward Euler's -gap / h is the special case. Checked: a drop from 1 cm lands on the bound (penetration 4e-21 m), then rests with v and a zero |
| Start | The consistent acceleration M a_0 = f - c at t = 0 (one extra solve). On E11's static start (ruling 87) it is 0 and exact: the tier's natural start. A start that displaces an unresolved mode from its equilibrium overshoots in velocity (physical energy up to 27 percent above the start at x = 10, x^2-growing beyond, rho_inf 0.5), so the run publishes an approximation line for every mode with x above the flag displaced at the start |
| Events and mid-run changes | `a` is carried through contact onset, taut-set changes, limit engagement and every ModelChange (ENG-031 to ENG-034, rope snap, load release, payload mass): no re-solve. The carried `a` lacks the new stiff force, which avoids the consistent start's overshoot: from a zero acceleration on the new mode the physical energy never rises for a pure displacement or a pure velocity start at any x, and at most 4.4 percent over all start phases (rho_inf 0.5, at x about 0.56), against x^2 growth with a consistent acceleration; the one-step velocity error is at most h (1 - gamma) times the acceleration jump, decaying with the spurious root |
| Energy oracle (ruling 66, restated) | The tier conserves resolved modes rather than dissipating them, and its physical energy is not monotone during transients (non-normal amplification). Restated: with no drive and no input, (i) a run with no event and every displaced mode resolved, from a consistent start: energy at every step at most E_0 (1 + 1e-9) (pendulum at 0.02 and 0.5 rad over 20 periods: never above E_0); (ii) a run with events: energy at every step at most E_0 (1 + 0.05), the largest transient over all x and start phases with a carried acceleration at rho_inf 0.5 being 4.4 percent, and at the run's end at most E_0. Proposed |
| Approximation line on the tier (replaces ruling 45's line when the tier is on) | Per oscillatory mode (members, rope swing, belts at build; driven joints at the run's end, as PHY-031): x = omega h, rho_inf, the amplitude kept per period r^(2 pi / theta) and the frequency ratio theta / x, with r and theta the modulus and argument of the principal eigenvalue of the tier's 3 x 3 amplification matrix (exact, computed at build); to leading order 1 - pi ((1 - rho_inf) / (1 + rho_inf))^3 x^3 and 1 - (1/12 + 3 (1 - rho_inf)^2 / (8 (1 + rho_inf)^2)) x^2. Flagged unresolved where the frequency ratio falls below 0.99 or the amplitude kept per period below 0.99: at rho_inf 0.5, x above 0.286 (frequency; the amplitude reaches 0.99 only at x = 0.458). `scheme_decay` publishes the tier's loss per period |
| Reference oracles (proposed, T4; derived at rho_inf 0.5, h = 1 ms) | (1) Rigid pendulum, L = 1 m, 0.02 rad (x = 3.13e-3): period within 0.01 percent of the amplitude-corrected closed form (scheme 1.23e-6) and amplitude after 20 periods within 0.01 percent of the release (scheme 7.2e-8; peak sampling x^2 / 8 = 1.2e-6). (2) Cantilever first mode, the ENG-039 rig (omega_1 about 51 rad/s, x = 0.051), no node damping: simulated frequency within 0.1 percent of the lumped eigenfrequency (scheme 0.033 percent) and first-mode amplitude after 20 periods within 0.1 percent of the start (scheme 0.031 percent; backward Euler keeps 0.852 per period). ENG-039 and ENG-041's 3 percent against the continuum stays. (3) Rope pendulum of ACC-037 at 1 ms (x = 3.14e-3, T_N = 2.0004181 s): period within 0.1 percent of T_N (unchanged; scheme 1.23e-6) and amplitude after 20 periods within 0.1 percent of the release (from 2 percent at 50 microseconds). (4) Energy oracle as restated above |
| Gantry and suite cases on the tier | G12 (rope swing, the x belt, air drag) at 1 ms with substeps 1: swing x = 5.15e-3, scheme loss 1.6e-8 per period against drag's 6.3e-5; ACC-037 at 1 ms; E13's drag references at 1 ms. Every other case stays on backward Euler with its current step; X1 lists any gantry case it moves, and a moved case's baseline is regenerated |

## Consequences
- Engine (E12, ENG-003 and new ENG rows): `integrator.hpp` gains `GeneralizedAlpha` beside `SemiImplicitEuler`, with
  the carried acceleration in the integrator; `step_config.hpp` gains the scheme and rho_inf; `dynamics_provider.hpp`
  gains a defaulted bias-Jacobian hook (forward differences through `evaluate` and `integrate_positions`) and a
  scheme-aware row target in `solve_constraints`; `multibody_provider.cpp` changes the limit and lock row targets, the
  rope taut-set re-solve (each pass one LU solve) and the carried-load lag analysis.
- Re-derived for the tier in E12, not assumed: the carried-load lag spectral radius and its refusal (ruling 67; the
  boundary (1 + x^2) / 2 is backward Euler's), the taut-set iteration's monotone convergence (ruling 89 used the
  M-matrix I + h^2 W K; the cap and the error on non-convergence stay), ruling 89's eight-segment bracket margin, the
  snatch flag threshold (ADR 0016 amendment), and the efficiency and friction energy arguments of rulings 47 and 66.
- Native adapter: `integrator()` returns `generalized_alpha` on the tier; the approximation lines above; the recording
  header names the scheme and rho_inf. Testing schema (TST-040): the two run-configuration fields.
- Cost per step: one LU (about twice an LLT's flops), 2 nv extra inverse-dynamics evaluations for the Jacobian, one
  extra solve at t = 0. Estimated 2 to 4 times a backward Euler step at the gantry's size against 10 substeps for G12
  and 20 steps for ACC-037's 50 microseconds; P1's profile and P2 replace the estimate.
- Baselines: unchanged by default (backward Euler stays the default and is bit-identical); only cases moved to the
  tier are regenerated, each listed.
- Round 5 step-size workarounds that go on the tier: ACC-037's 50 microsecond step, G12's 10 substeps. Those that
  stay: substeps on backward Euler runs, the snatch flag (re-derived), the unresolved-mode flag (with the tier's
  threshold), regularised friction and the frozen-rate efficiency switch (first order at their switch).
- Determinism (invariant 4): fixed operation sequence, no convergence loop beyond the existing capped constraint and
  taut-set solves, fixed finite-difference perturbations, LU with partial pivoting on the same machine.

## Open items
- True stick state (ruling 38) and full two-way coupling (rulings 69, 70): after milestone 5 (plan ruling 8,
  `docs/milestones.md`), not in this ADR.
- Analytic bias Jacobian (RNEA derivatives): an optimisation for P2 or later, behind the same hook.
- Event location for contact onset and taut-set changes (second order through events): not planned.
- Whether the gantry's remaining cases move to the tier: X1 and the owner, case by case.
- TR-BDF2 as a third tier: only if contact ringing under rho_inf is found to matter.
