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
is not L-stable for contact, so the tier must evaluate the bias terms at the step's end, keep contact and the other
unilateral elements L-stable, and control the dissipation of unresolved modes.

## Options
Amplification on u'' + omega^2 u = 0, x = omega h. "Loss" is the amplitude lost per period, "period error" the
relative period elongation, both to leading order in x; every formula and number in this table was checked by a short
numerical script outside the repository (amplification matrices built from the update equations, leading-order
coefficients fitted at x = 0.01 and 0.02, exact values at x = 0.051, 0.2, 1.30 and 1e4), and the pendulum, limit and
energy checks named in Decision were run the same way (round 6 brief A2, 2026-12-08).

| Option | Spectral radius r(x) | Loss per period | Period error | r as x grows | Solves per step | Notes |
|---|---|---|---|---|---|---|
| Backward Euler (today) | (1 + x^2)^(-1/2) | pi x (first order) | x^2 / 3 | 0 (L-stable) | 1 | kept 0.852 per period at x = 0.051, 0.034 at 1.30 |
| (a) Newmark average acceleration (trapezoidal), beta 1/4, gamma 1/2 | 1 for every x | 0 | x^2 / 12 | 1 | 1 | unresolved segment modes ring undamped |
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
evaluation, constraint solve and taut-set pass, and it offers no dissipation control; it is the fallback if the
unresolved modes' ringing under rho_inf proves a problem.

| Criterion | (a) Trapezoidal | (b) Generalized-alpha | (c) BDF2 | (d) TR-BDF2 | (e) Substeps |
|---|---|---|---|---|---|
| Second order on springs, lumped beams, belts, taut ropes | Yes | Yes | Yes, between restarts | Yes | No (first order, smaller constant) |
| Unresolved smooth modes | Ring for ever | Damped by rho_inf per step | Damped | Damped | Damped, over-damped resolved modes too |
| Bias terms (gravity, Coriolis) | At the step's end (predictor) | At the step's end (predictor) | At the step's end | At each stage's end | Explicit, as today |
| Discontinuities, mid-run changes | One-step | One-step, acceleration carried | Restart each | One-step | One-step |
| Solves per step, fixed cost | 1 | 1 | 1 | 1 factorisation, 2 stages | n |
| Owner preference | | Yes (ruling 5) | | | Status quo |

## Decision
Option (b), generalized-alpha, as a second integrator tier behind the engine's integrator interface (ENG-003);
backward Euler (ADR 0013 option A) stays the default. Options (a) and (c) are not built; (d) is the named fallback; (e)
remains available on both tiers through `physics.substeps`. Every number below comes from a short script run outside
the repository for this ADR (named in brackets; round 6 brief A2 and its fix round, 2026-12-08).

The step is split in two parts that share the default tier's machinery. The smooth part is generalized-alpha: one
linear solve for the algorithmic acceleration `a`, which is carried between steps. The impulsive part is a backward
Euler velocity correction at the step's end. It covers the unilateral elements and the velocity-level rows; it never
enters `a`, and it uses the default tier's symmetric matrix and its Gauss-Seidel row solve unchanged.

| Element | Decision |
|---|---|
| Scheme | Generalized-alpha in second-order form on (q, v, a), the parameters of Options in rho_inf |
| rho_inf | Default 0.5: loss 0.1164 x^3 and period error x^2 / 8 for resolved modes, 0.5 per step on unresolved smooth modes (beam segment modes, the chain's transverse and axial modes). Range [0, 0.7]: above 0.7 a start from rest gains energy (7.1e-3 at rho_inf 0.8, x 0.641; 2.0e-2 at 0.9) [zerostart.py] |
| Run configuration | `physics.integrator`: `backward_euler` (default) or `generalized_alpha`; `physics.rho_inf`: dimensionless, default 0.5, in [0, 0.7], refused with `backward_euler`. Both in the recording header and the run's determinism key; `physics.substeps` unchanged and allowed on both |
| Smooth solve: where things are evaluated | Predictor q_p = q_n + h v_n + (h^2 / 2) a_n, v_p = v_n + h a_n (Newmark's update with a_{n+1} = a_n). Residual r = (1 - alpha_f)[M(q_p) a_n - (f - c)(q_p, v_p)] + alpha_f [M(q_n) a_n - (f - c)(q_n, v_n)], with f the smooth forces (below) and c the bias (gravity, Coriolis, centrifugal). Matrix S = (1 - alpha_m) M(q_n) + (1 - alpha_f)(gamma h D_n + beta h^2 K_n), with M, K and D at the start state exactly as the default tier assembles them. One solve: a_{n+1} = a_n - S^-1 r, then Newmark's d and v updates. No iteration beyond the capped rope taut-set passes |
| Symmetric matrix, no bias Jacobian | S is symmetric positive definite (M, K, D as today), so the step keeps the LLT and the constraint solve keeps J A^-1 J^T symmetric: no finite differences, no perturbation rule for quaternions. The bias is in the residual at the predictor, not in the matrix; the lag this leaves is bounded by x_b = h sqrt(lambda_max(M^-1 dg/dq)) for gravity and h times the largest joint angular rate for the velocity terms. Measured with no bias Jacobian and a zero start [predictor.py]: rigid pendulum (L 1 m, x_b 3.13e-3) at 1 ms period error 1.226e-6 at 0.02 rad and 1.149e-6 at 0.5 rad, amplitude after 20 periods -1.6e-6 and -1.5e-6, energy never above the start; at 2 ms 4.904e-6 and -9.0e-6. Short pendulums at 1 ms (0.1 rad): x_b 0.03 period 1.1e-4, amplitude -6.5e-4; x_b 0.1 1.2e-3, -2.5e-2; x_b 0.3 1.0e-2, -0.55, no energy rise up to 0.3; at x_b 1.0 a rise of 2.4e-3. Rule: an approximation line for x_b above 0.03; a build-time gravity x_b above 0.3 is refused (InvalidConfigError); the velocity part is published at the run's end and flagged above 0.3 |
| Inertia at the predictor | The residual's M(q_p) a_n term is required: with M(q_n) in the residual a double pendulum (1 and 0.5 rad, 10 s) loses 7.06e-3 of its energy at 1 ms and 3.58e-3 at 0.5 ms (first order); with M(q_p), 4.87e-6 and 1.11e-6, and never gains [predictor.py]. One inverse-dynamics pass at (q_p, v_p, a_n) gives M(q_p) a_n + c(q_p, v_p) |
| Evaluations and cost per step | Default tier: one `evaluate`, one LLT. This tier: one full `evaluate` at the start (H, K, D, f, c, as today), one force-only evaluation at the predictor (inverse dynamics and the smooth forces, no matrix assembly), one LLT of S; plus, only on steps with an active unilateral element or a velocity-level row, one LLT of the default tier's matrix for the correction (below); plus the capped taut-set passes and E10's single re-solve where they apply. Wall-clock cost is measured by E12 and P2, not estimated here |
| Smooth force classes (generalized-alpha) | Joint springs and drives (ENG-051; the per-substep blend of ruling 66 unchanged; inputs held over the step), lumped beam springs, transmissions' stiffness and lossless gain, rope segments taut at both the start and the end of the step, payload welds, the bias in the residual, applied wrenches and generalized forces (held over the step), joint friction's regularised damping (ruling 38, its coefficient frozen at the step's start rate, unchanged) |
| Impulsive classes (backward Euler correction at the step's end) | Soft contact (always); joint limits and the screw lock row (rulings 43, 48); loop constraints (velocity rows); rope segments whose state differs between the start and the end of the step (transitions). Each is first order and L-stable |
| Correction | After the smooth solve (q_s, v_s), one backward Euler correction dv with q_{n+1} = q_s + h dv, v_{n+1} = v_s + dv: A dv = h F_u(q_{n+1}, v_{n+1}) + J^T lambda, with A = H + h D + h^2 K (the default tier's matrix at the start state, smooth and unilateral terms together, LLT), F_u the unilateral forces linearised as today, their active set read from the end state and re-solved until two agree (ENG-047's rule and cap; a damper acts only in a step that starts active, and a two-cycle keeps the spring alone, ruling 89), and lambda the block Gauss-Seidel row impulses on J A^-1 J^T with today's targets (limits: s v >= -max(gap, 0) / h, then a binding row's coordinate is projected onto its bound with no velocity change; loops: J v = 0, then projection). `a` stays a_{n+1} from the smooth solve: the impulse never enters it, so the next step does not replay it, and no re-initialisation is needed |
| Rope taut set on the tier | The smooth solve takes the segments taut at the start; a segment whose smooth end is slack leaves the smooth set (re-solve, ENG-047's cap) and becomes a transition handled by the correction with its set read from the end. A segment taut at both ends is smooth, so the swing through the geometric stiffness keeps second order |
| E10's loss torque (ENG-056) | Pass 1 is the tier's step. On steps where E10's rule finds a transmission leaving the band, the step is solved once more with that transmission's loss as a torque of magnitude L against the pass-1 direction in the residual (held over the step) and its efficiency damping out of D, at most one re-solve per step in total, as E10 rules; `a` comes from the accepted solve |
| Start | a_0 = 0: no extra solve, bounded. From rest (pure displacement) and from equilibrium (pure velocity, the static start of E11 with initial velocities) the physical energy of every mode never rises at rho_inf up to 0.7 [zerostart.py]; the consistent start rises by order x^2 (27 percent at x 10, amp.py and pend.py of the first round). The zero start costs a one-time velocity error h (1 - gamma) times the true start acceleration, which leaves the period oracles unchanged. A start that both displaces and moves a mode can rise (4.4e-2 at x 0.557, rho_inf 0.5) [energy3.py]: a run on the tier whose start displaces a mode above the unresolved flag, or gives velocities to displaced coordinates, gets an approximation line naming the mode. The static start is not required |
| Mid-run changes | `a` is carried through every ModelChange (ENG-031 to ENG-034, rope snap, load release, payload mass) and every event; impulses never enter it |
| Energy oracle (ruling 66, on the tier, no allowance) | With no drive and no input, starting from rest or from equilibrium, total mechanical energy at every step is at most E_0 (1 + 1e-9) on every case, events included. Evidence at rho_inf 0.5, 0.8 and 1 [unilateral.py]: a 1 cm drop on a unilateral spring-damper at x_c 0.05 to 100, damping ratio 0 and 0.5, heights 0.01 and 0.1 m, 5 s: largest rise 4.2e-15 (round-off of E_0); a mass dropped onto a tension-only spring (rope transitions) at x 0.2 to 100: largest rise 6.7e-16 (re-initialising `a` to the consistent value after a transition instead rises 9.2e-2, rejected); pendulums, elastic pendulum and double pendulum above: no rise |
| Limit landing (ruling 43, inelastic on both tiers) | Oracle: a 1 cm drop onto a joint limit at 1 ms lands on the bound and stays: impact speed -0.4414 m/s, the landing step's speed -0.0674 m/s (toward the bound: -gap / h, the backward Euler landing), no upward speed at any later step (exactly 0), position never below the bound, final q and v exactly 0, at rho_inf 0.5, 0.8 and 1 [unilateral.py] |
| Approximation line on the tier (replaces ruling 45's line when the tier is on) | Per smooth oscillatory mode (members, rope swing, belts at build; driven joints at the run's end, as PHY-031): x = omega h, rho_inf, the amplitude kept per period r^(2 pi / theta) and the frequency ratio theta / x, from the principal eigenvalue of the 3 x 3 amplification matrix (exact, at build); to leading order 1 - pi ((1 - rho_inf) / (1 + rho_inf))^3 x^3 and 1 - (1/12 + 3 (1 - rho_inf)^2 / (8 (1 + rho_inf)^2)) x^2. Flagged unresolved below a frequency ratio or an amplitude kept per period of 0.99: at rho_inf 0.5, x above 0.286 (the amplitude reaches 0.99 at x 0.458) [pend.py, first round]. Unilateral elements keep ruling 45's backward Euler line. Plus the x_b line above |
| Reference oracles (proposed, T4; rho_inf 0.5, h = 1 ms, zero start) | (1) Rigid pendulum L 1 m, 0.02 rad: period within 0.01 percent of the amplitude-corrected closed form (measured 1.226e-6, margin 80) and amplitude after 20 periods within 0.01 percent of the release (measured -1.6e-6, margin 60). (2) Cantilever first mode, ENG-039 rig (x 0.051), no node damping: frequency within 0.1 percent of the lumped eigenfrequency (scheme 3.3e-4, margin 3) and first-mode amplitude after 20 periods within 0.1 percent of the start (scheme 3.1e-4, margin 3); ENG-039 and ENG-041's 3 percent against the continuum stays. (3) ACC-037's rope pendulum at 1 ms: period within 0.1 percent of T_N and amplitude after 20 periods within 0.1 percent of the release. Derived on the elastic pendulum with its axial mode in K at x 0.3 to 100 (the chain's axial mode at 1 ms) [predictor.py]: period error against the rigid period at the loaded length at most 5.59e-6 (at axial x 100; at most 1.27e-6 up to x 10), amplitude at most -2.74e-6, no energy rise: margin 180 on the period and 360 on the amplitude, the tolerance being set by T_N's own straight-mode error (ADR 0016), not the scheme. (4) The energy oracle and (5) the limit landing above. (6) Bit identity of the default tier (invariant 6): 1000 state vectors of an existing engine fixture identical with the tier compiled in and not selected |
| Gantry and suite cases on the tier | G12 (rope swing, the x belt, air drag) at 1 ms with substeps 1: swing x 5.15e-3, scheme loss 1.6e-8 per period against drag's 6.3e-5 [bus.py, first round]; the gantry rail at x 1.30 (ruling 45) keeps 0.877 of its amplitude per period on the tier against 0.0335 under backward Euler [amp.py]. ACC-037 at 1 ms; E13's drag references at 1 ms. Every other case stays on backward Euler with its current step; X1 lists any gantry case it moves, and a moved case's baseline is regenerated |

## Consequences
- Engine (E12, ENG-003 and new ENG rows): `integrator.hpp` gains `GeneralizedAlpha` beside `SemiImplicitEuler`,
  carrying `a`; `step_config.hpp` gains the scheme and rho_inf; `dynamics_provider.hpp` gains a defaulted force-only
  evaluation at a given (q, v, a) (inverse dynamics plus the smooth forces) and a split of the force classes into
  smooth and impulsive; `multibody_provider.cpp` runs the correction with today's matrix and row solve, moves rope
  transitions and contact into it, and carries E10's re-solve. The default tier's step is unchanged and bit-identical.
- Re-derived for the tier in E12, not assumed: the carried-load lag spectral radius and its refusal (ruling 67; the
  boundary (1 + x^2) / 2 is backward Euler's), the taut-set iteration's convergence on the smooth solve (ruling 89 used
  I + h^2 W K; the correction keeps that matrix), ruling 89's eight-segment bracket margin, and the snatch flag
  threshold (ADR 0016 amendment; snatch is a transition, so first order on both tiers).
- Native adapter: `integrator()` returns `generalized_alpha` on the tier; the approximation lines above; the recording
  header names the scheme and rho_inf. Testing schema (TST-040): the two run-configuration fields.
- Baselines: unchanged by default; only cases moved to the tier are regenerated, each listed.
- Round 5 step-size workarounds that go on the tier: ACC-037's 50 microsecond step, G12's 10 substeps. Those that
  stay: substeps on backward Euler runs, the snatch flag, the unresolved-mode flag (with the tier's threshold), and
  first-order contact, limits and loops (as on the default tier).
- Determinism (invariant 4): fixed operation sequence, no convergence loop beyond the existing capped constraint and
  taut-set solves and E10's single re-solve, symmetric LLT factorisations as today.
- A mechanism closed by loop constraints stays first order at its rows on the tier; a case that needs second order
  through a constraint force models it with tree joints.

## Open items
- True stick state (ruling 38) and full two-way coupling (rulings 69, 70): after milestone 5 (plan ruling 8,
  `docs/milestones.md`), not in this ADR.
- The correction is a second symmetric solve in the same step on steps with an active impulsive element, not one
  combined solve (a combined form is non-symmetric); the owner confirms this reading of the fix ruling.
- rho_inf above 0.7: refused until a start rule without an energy rise is found for it.
- Event location for contact onset and taut-set changes (second order through events): not planned.
- Whether the gantry's remaining cases move to the tier: X1 and the owner, case by case.
- TR-BDF2 as a third tier: only if the ringing of unresolved smooth modes under rho_inf is found to matter.
