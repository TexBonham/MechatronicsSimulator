# ADR 0017: Second-order integrator tier

Date: 2026-12-08
Status: Accepted (owner 2026-12-12, at the round 6 gate; round 6 plan ruling 5); amended 2026-12-12 (round 6 ruling 35); amendment of 2026-12-13 (round 7) and amendment of 2026-12-18 (round 8) accepted by the owner 2026-12-22 ("go with default for all"); amendment of 2026-12-22 (round 9, no kernel pin) accepted by the owner 2026-12-23 ("Accept defaults")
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
| (b) Generalized-alpha (Chung and Hulbert 1993), user rho_inf in [0, 1] | below 1, root of the 3 x 3 matrix | pi ((1 - rho_inf) / (1 + rho_inf))^3 x^3 | (1/12 + 3 (1 - rho_inf)^2 / (8 (1 + rho_inf)^2)) x^2 | rho_inf | 1 factorisation; 2 force evaluations; on steps with an active unilateral element one coupled solve | rho_inf = 1 is option (a); rho_inf = 0.5: loss 0.1164 x^3, period error x^2 / 8 |
| (c) BDF2 | below 1 | (pi / 2) x^3 | x^2 / 3 | 0 (L-stable) | 1 | two-step: needs a restart after every discontinuity |
| (d) TR-BDF2, gamma = 2 - sqrt 2 | below 1 | 0.0231 x^3 | 0.0404 x^2 | 0 (L-stable) | 1 factorisation; 3 force evaluations; 2 stage solves | two stages: two constraint solves, two rope taut-set passes |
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
(1 - gamma) / (2 - gamma) = 1 - 1 / sqrt 2), so its cost is one factorisation and two stage solves, which is no more
than generalized-alpha's count once the unilateral elements need their own solve; the cost argument does not decide
between them. The two were run through the same oracles (table below); that comparison decides.

| Criterion | (a) Trapezoidal | (b) Generalized-alpha | (c) BDF2 | (d) TR-BDF2 | (e) Substeps |
|---|---|---|---|---|---|
| Second order on springs, lumped beams, belts, taut ropes | Yes | Yes | Yes, between restarts | Yes | No (first order, smaller constant) |
| Unresolved smooth modes | Ring for ever | Damped by rho_inf per step | Damped | Damped | Damped, over-damped resolved modes too |
| Bias terms (gravity, Coriolis) | At the step's end (predictor) | At the step's end (predictor) | At the step's end | At each stage's end | Explicit, as today |
| Discontinuities, mid-run changes | One-step | One-step, acceleration carried | Restart each | One-step | One-step |
| Solves per step, fixed cost | 1 | 1 factorisation, 2 evaluations, plus a coupled solve on steps with an active unilateral element | 1, restarts | 1 factorisation, 3 evaluations, 2 stage solves | n |
| Owner preference | | Yes (ruling 5) | | | Status quo |

## Comparison on the oracles (fix round 2)
Both schemes at h = 1 ms, rho_inf 0.5 for generalized-alpha, each with the rule set stated in its column, run by
`final.py` (oracles O1 to O8 on top of `compare.py`) and `loopab.py`, `startbe.py` and `amp.py` for the rows marked.
TR-BDF2's rules: bilateral rows at each stage's end, soft contact in each stage with its set read from the stage's
end, a binding limit put on its bound with zero row velocity at the stage's end, no carried state. Generalized-alpha's
rules are the Decision table's.

| Oracle | Generalized-alpha (Decision) | TR-BDF2, naive stage rules | TR-BDF2, fair rules (reviewer, check17f.py) |
|---|---|---|---|
| Limit landing, 1 cm drop | No upward speed after landing (0), position never below the bound, rests at q = v = 0 | Same | not re-run |
| Soft contact, 1 cm drop, x_c 1 to 100, damping ratio 0 and 0.5, 2 s | Largest energy rise 1.1e-15 of E_0 | Energy rises to 890 E_0 | not re-run: the 890 E_0 rise is the trapezoid stage on a unilateral spring, the defect generalized-alpha had before its backward Euler rule; that rule was not applied to TR-BDF2 |
| Soft contact, start at rest (one coordinate) | v exactly 0, the spring carries the full weight (1.000000) | v 3.6e-16 h g, 1.000000 | not re-run |
| Soft contact, rest on a 30 degree incline held by a spring (two coordinates) | Static start: max v 3.3e-13 h g; filtered start: 1.4e-5 h g; load 1.000000 | 1.5e-12 h g, 1.000000 | not re-run |
| Distance-row pendulum, 1 m, 0.1 rad, 20 periods | Period +1.24e-6, amplitude -6.5e-7, largest energy rise 4.8e-11 of the swing energy [loopab.py] | Period -2.6e-5, amplitude -4.0e-2 | Row force in the trapezoid's explicit half (a carried multiplier): period +1.31e-7, amplitude -4.0e-8 (one pass); +4.02e-7, -1.57e-8 with two passes |
| Four-bar (double pendulum with Coriolis terms closed by a distance row), 10 s | Largest energy rise 1.6e-6 J at 1 ms, 4.0e-7 J at 0.5 ms, 1.0e-7 J at 0.25 ms against a 0.143 J swing (second order); end -3.5e-7 J; drift 4e-16 m [loopab.py] | No rise; end -1.78e-3 J at 1 ms, -8.9e-4 J at 0.5 ms (first-order loss) | not run |
| Rope proxy (elastic pendulum, axial x 100), 0.02 rad, 20 periods | Period +5.6e-6, amplitude -1.8e-6, no rise | Period -3.0e-5, amplitude -1.6e-2, rise 3.1e-6 | Two passes per stage: period +3.97e-7, amplitude -1.43e-8 |
| Displaced and moving start, every phase, x 1e-3 to 1e4 | No rise (filtered start, one linear mode, rho_inf 0, 0.25, 0.5, 0.6) [startbe.py] | No rise [startbe.py] | as naive |
| Rail at x 1.30, amplitude kept per period | 0.877 [amp.py] | 0.959 [amp.py] | as naive |
| Rigid pendulum, 0.02 rad, 20 periods | Period +1.23e-6, amplitude -6.4e-7 | Period +1.25e-7, amplitude -3.9e-8 | as naive |

With naive stage rules TR-BDF2 fails the soft-contact drop, the distance-row pendulum and the rope proxy. With fair
rules (a carried multiplier in the trapezoid's explicit half, a second pass per stage; numbers from the reviewer's
`check17f.py`, re-run for this round) it is as accurate as generalized-alpha or better on smooth motion: the
distance-row pendulum, the rope proxy, the rigid pendulum and the rail. Its contact behaviour under a backward Euler
rule was not run. The recommendation therefore does not rest on accuracy. It rests on cost: generalized-alpha needs
about 2 force evaluations per step, a fair TR-BDF2 about 5 plus a carried multiplier (reviewer's count). It also
rests on one rule set instead of two stage rule sets. TR-BDF2 at fair rules is the documented alternative.

## Decision
Option (b), generalized-alpha, as a second integrator tier behind the engine's integrator interface (ENG-003);
backward Euler (ADR 0013 option A) stays the default. Options (a) and (c) are not built; (d) is the documented
alternative (comparison above); (e) remains available on both tiers through `physics.substeps`. Every number below
comes from a short script run outside the repository for this ADR (named in brackets; round 6 brief A2 and its two
fix rounds, 2026-12-08).

One step is one generalized-alpha solve for the carried algorithmic acceleration `a`. It includes the smooth forces
and the bilateral rows, the rows' multipliers being smooth forces. On steps where a unilateral element is active,
that solve is coupled with a backward Euler impulse for the unilateral elements. The impulse never enters `a`.

| Element | Decision |
|---|---|
| Scheme | Generalized-alpha in second-order form on (q, v, a), the parameters of Options in rho_inf |
| rho_inf | 0.5 only in milestone 4: loss 0.1164 x^3 and period error x^2 / 8 for resolved modes, 0.5 per step on unresolved smooth modes. Any other value is refused by name until it is validated. The earlier range claim [0, 0.6] is withdrawn: the filtered start shows no energy rise at 0, 0.25, 0.5 and 0.6 on one linear mode [startbe.py], but rope transitions under the coupled rule (one coordinate, x 100, 0.1 m drop) are clean at rho_inf 0, 0.2, 0.5, 0.52 and 0.55 and rise 1.7e-2 at 0.4 and 0.80 at 0.6 of g H, not monotone in rho_inf [check17g.py, re-run] |
| Run configuration | `physics.integrator`: `backward_euler` (default) or `generalized_alpha`; `physics.rho_inf`: dimensionless, default and only accepted value 0.5 in milestone 4, refused with `backward_euler`. Both recorded in `RunIdentity` and the archive's root attributes, on the tier only; the run id carries neither, as for `physics.substeps` and `static_start` (amended 2026-12-13, round 7 ruling 31); `physics.substeps` unchanged and allowed on both. Cases with rope transitions (a segment going slack and taut) stay on the default tier until E12's rope-transition gate oracle passes on the tier; it failed on an oblique slack-to-taut transition, so a transition on the tier ends the run with `InvalidConfigError` naming the rope, the segment and the direction (amended 2026-12-13, ENG-055) |
| Smooth solve: where things are evaluated | Predictor q_p = q_n + h v_n + (h^2 / 2) a_n, v_p = v_n + h a_n. Residual r = (1 - alpha_f)[M(q_p) a_n - (f - c)(q_p, v_p)] + alpha_f [M(q_n) a_n - (f - c)(q_n, v_n) + J(q_n)^T lambda_n], with f the smooth forces, c the bias, lambda_n the bilateral multipliers carried from the previous step. Matrix S = (1 - alpha_m) M(q_n) + (1 - alpha_f)(gamma h D_n + beta h^2 K_n) at the start state, as the default tier assembles M, K and D. Inertia at the predictor is required: with M(q_n) in the residual a double pendulum loses energy at first order (7.06e-3 at 1 ms, 3.58e-3 at 0.5 ms; 4.87e-6 and 1.11e-6 with M(q_p)) [predictor.py] |
| Bilateral rows (loop closures and every always-active row) | Inside the smooth solve at the end state, multipliers weighted like the other forces (Arnold and Bruls 2007): S da + (1 - alpha_f) J(q_p)^T lambda = -r, J(q_p) beta h^2 da = -phi(q_p); then the post-step position projection, then a velocity projection onto J v = 0 in the mass metric (both as today). The saddle-point system is symmetric with S symmetric; it is solved through the Schur complement J S^-1 J^T that the block solver already forms. Carried: `a` and lambda. Measured: distance-row pendulum above; four-bar energy rise second order (Comparison). Without the weighting (the multiplier unweighted, old constraint force carried in `a`) the distance-row pendulum loses 6.4e-2 of its amplitude at 1 ms and 3.3e-2 at 0.5 ms [loopvar.py] |
| Bias without a Jacobian | S carries no bias Jacobian, so it stays symmetric and needs no finite differences. A bias mode of frequency omega_b (x_b = omega_b h) then lags. Its loss per period is pi [(1 - alpha_f) beta + ((1 - rho_inf) / (1 + rho_inf))^3] x_b^3, (pi / 3) x_b^3 at rho_inf 0.5. Its spectral radius first exceeds 1 at x_b 1.31 at rho_inf 0, 0.5 (1.245 at 0.6). Checked against the amplification matrix at x_b 0.01 to 0.3: 1.047e-6 against 1.047e-6 at 0.01, 2.667e-2 against 2.827e-2 at 0.3 [lag.py]. Rule: an approximation line where the formula's loss per period exceeds 1e-3 (x_b above 0.0985 at rho_inf 0.5, 0.107 at 0.6); refusal (InvalidConfigError) above half the stability bound (x_b 0.655 at 0.5, 0.62 at 0.6). The gravity part is read at the start pose from the eigenvalues of M^-1 dg/dq over the tree coordinates. It misses gravity modes closed through a loop, which live on the constrained manifold, and pose changes during the run; the velocity part (h times the largest joint angular rate) is published at the run's end and flagged by the same loss formula |
| Unilateral elements | Soft contact, joint limits, the screw lock row, and rope segments whose state differs between the start and the end of the step (transitions). Each is first order and L-stable at the step's end, its active set read from the end state and re-solved until two agree (ENG-047's rule and cap; a damper only in a step that starts active, a two-cycle keeps the spring alone, ruling 89) |
| Coupled solve (steps with an active unilateral element) | Unknowns: the smooth da and the unilateral impulse dv. Positions: q_{n+1} = q_p + beta h^2 da + h dv + P (q_n + h v_s - q_s), with P the mass-metric projection onto every active row, friction rows included (amended 2026-12-12). Along an active row the position is therefore backward Euler's q_n + h v_{n+1}; elsewhere it is Newmark's. Velocities: v_{n+1} = v_p + gamma h da + dv. The smooth balance sees the end state through K and D; the impulse M dv = h F_u(q_{n+1}, v_{n+1}) is linearised. One linear system: a dense LU on the active rows' Schur complement over the smooth LLT. `a` = a_n + da, never dv. Rigid limits and the lock row are the stiff limit of the same rule: row target s v >= -max(gap, 0) / h on the backward Euler normal position, so the landing is on the bound with no projection |
| Why coupled, not split | A split (smooth solve, then a separate correction) gains energy when a stiff smooth spring couples to a body in contact: a two-body drop (smooth spring x_s 0.1 to 100 on a contact at x_c 1 to 100) rises to 3.0e3 times 2 m g H with the correction's matrix holding the smooth stiffness, 3.7e3 without; coupled, 0 [contact2.py] |
| Rest on soft contact (finding 2) | With the backward Euler normal position, a body at rest on soft contact stays at v = 0 with the spring carrying its full weight: one coordinate exactly 0 and 1.000000; two coordinates (a 30 degree incline held by a horizontal spring) max v 3.3e-13 h g from a static start, load 1.000000 [final.py]. The earlier position share h dv left v = -h g / 2 at rest |
| Rope taut set on the tier | Segments taut at both the start and the end are smooth (in S), so the swing through the geometric stiffness keeps second order; transitions are unilateral (above). Measured on one coordinate only (check17g.py); the multibody gate is E12's rope-transition oracle |
| E10's loss torque (ENG-056) | Pass 1 is the tier's step. On steps where E10's rule finds a transmission leaving the band, the step is solved once more with that transmission's loss as a torque of magnitude L against the pass-1 direction in the residual (held over the step) and its efficiency damping out of D, at most one re-solve per step in total, as E10 rules; `a` and lambda come from the accepted solve |
| Start | Backward-Euler-filtered: a_0 = A^-1 (f - c - h K v_0), A = M + h D + h^2 K the default tier's matrix, one solve. On a static start (E11: the residual is zero, so no mode is displaced) a_0 = M^-1 (f - c), the smooth balance, which keeps a body resting on contact exactly at rest (3.3e-13 h g against 1.4e-5 h g with the filtered form on the incline) [final.py] |
| Mid-run changes | `a` and lambda are carried through every ModelChange (ENG-031 to ENG-034, rope snap, load release, payload mass); a removed row's multiplier is dropped |
| Energy oracle (ruling 66, on the tier, by force class) | No drive, no input. Elastic and unilateral classes (springs, lumped members, taut ropes, contact, limits): the rise above E_0 at most 1e-9 of E_0. Measured: soft-contact drop 1.1e-15 of E_0 [final.py]; two-body drop on stiff smooth and contact springs 0 [contact2.py]. Bias-driven motion (gravity and velocity-dependent inertia terms): the rise above E_0 at most (omega h)^2 times the swing energy, with no secular growth (the largest rise over 100 periods at most twice that over the first 10). Dissipation is legitimate and is not bounded here. Measured against the bound at 1 ms: the four-bar rises 1.576e-6 J on a 0.1434 J swing, 1.10e-5 of it, against (omega h)^2 = 2.58e-5 (period 1.236 s); the largest rise over 100 and 323 periods equals that over the first 10 (1.576e-6 J) [check17f.py, re-run]. The tree double pendulum rises 9.2e-7 J from rest at (0.3, 0.9) rad, 2.0e-7 of its potential range, and 1.7e-5 J from the moving start (1, -2) rad/s, 2.85e-6. The bound is (omega h)^2 = 3.35e-5 with omega = sqrt((2 + sqrt 2) g) for the faster linear mode; these runs cover 10 s only, so their secular check is not made [check17f.py, re-run]. Distance-row pendulum 4.8e-11 of the swing energy [loopab.py]; rigid pendulum and rope proxy no rise [final.py]. The default tier's ruling 66 oracle holds for the cases that ruling lists (limits, transmissions, the screw lock, a rope load). The default tier's rigid pendulum itself rises about x / 2 of its swing energy: 1.568e-3 against x / 2 = 1.566e-3 at 1 m, 1 ms [check17f.py, re-run] |
| Limit landing (ruling 43, inelastic on both tiers) | 1 cm drop at 1 ms: no upward speed after landing, position never below the bound, final q and v exactly 0 [final.py] |
| Approximation line on the tier (replaces ruling 45's line when the tier is on) | Per smooth oscillatory mode (members, rope swing, belts at build; driven joints at the run's end, as PHY-031): x = omega h, rho_inf, the amplitude kept per period r^(2 pi / theta) and the frequency ratio theta / x, from the principal eigenvalue of the 3 x 3 amplification matrix (exact, at build); to leading order 1 - pi ((1 - rho_inf) / (1 + rho_inf))^3 x^3 and 1 - (1/12 + 3 (1 - rho_inf)^2 / (8 (1 + rho_inf)^2)) x^2. Flagged unresolved below 0.99 in either: at rho_inf 0.5, x above 0.286 [pend.py, first round]. Unilateral elements keep ruling 45's backward Euler line. Plus the bias line above |
| Reference oracles (proposed, T4; rho_inf 0.5, h = 1 ms) | (1) Rigid pendulum L 1 m, 0.02 rad: period within 0.01 percent of the amplitude-corrected closed form (measured 1.23e-6) and amplitude after 20 periods within 0.01 percent (measured -6.4e-7). (2) Distance-row pendulum, 1 m, 0.1 rad: the same tolerances (measured 1.24e-6, -6.5e-7) and no energy rise beyond 1e-9 of the swing energy (4.8e-11). (3) Four-bar with Coriolis terms: constraint drift below the drift threshold (4e-16 m) and the bias-driven energy bound above (measured 1.10e-5 of the swing against 2.58e-5, no secular growth over 323 periods). (4) Cantilever first mode, ENG-039 rig (x 0.051), no node damping: frequency within 0.1 percent of the lumped eigenfrequency (scheme 3.3e-4) and first-mode amplitude after 20 periods within 0.1 percent (scheme 3.1e-4); ENG-039 and ENG-041's 3 percent against the continuum stays. (5) ACC-037's rope pendulum at 1 ms: period within 0.1 percent of T_N and amplitude after 20 periods within 0.1 percent, against the rope proxy at axial x 100: period 5.6e-6, amplitude -1.8e-6 (margins 180 and 560); the tolerance is set by T_N's own straight-mode error (ADR 0016). (6) The soft-contact drop and rest, the two-body drop and the limit landing, with the numbers above. (7) For E12's gate, rope transitions on the tier: a load dropped onto a rope (one segment and the default chain, slack to taut and back, x up to 100, drops 1e-4 to 0.1 m) with the rise above E_0 at most 1e-9 of E_0; until it passes, rope-transition cases stay on the default tier. (8) Bit identity of the default tier (invariant 6): 1000 state vectors of an existing engine fixture identical with the tier compiled in and not selected |
| Gantry and suite cases on the tier | G12 (rope swing, the x belt, air drag) at 1 ms with substeps 1: swing x 5.15e-3, scheme loss 1.6e-8 per period against drag's 6.3e-5 [bus.py, first round]; the gantry rail at x 1.30 (ruling 45) keeps 0.877 of its amplitude per period against 0.0335 under backward Euler [amp.py]; G12's belt x is computed by the build-time line and not stated here. ACC-037 at 1 ms; E13's drag references at 1 ms. Every other case stays on backward Euler with its current step; X1 lists any gantry case it moves, and a moved case's baseline is regenerated. Built (amended 2026-12-13): the tier refuses G12 at load, a carried joint on a member whose parent moves (the y rail carries the trolley and travels on the x rail; ENG-052, ENG-055); milestone 4 runs ACC-037 and E13's drag references on the tier, every gantry case stays on backward Euler and no baseline moved |
| Cost per step | Default tier: one `evaluate`, one LLT. This tier: one full `evaluate` at the start, one force-only evaluation at the predictor, one LLT of S with back-solves for the bilateral Schur complement; on steps with an active unilateral element, one coupled solve (dense LU over the active rows' Schur complement); plus the capped taut-set passes and E10's single re-solve. TR-BDF2 would take one factorisation, three evaluations and two stage solves. Wall-clock cost is measured by E12 and P2 |

## Consequences
- Engine (E12, ENG-003 and new ENG rows): `integrator.hpp` gains `GeneralizedAlpha` beside `SemiImplicitEuler`,
  carrying `a` and the bilateral multipliers; `step_config.hpp` gains the scheme and rho_inf; `dynamics_provider.hpp`
  gains a defaulted force-only evaluation at a given (q, v, a) and the split of force classes into smooth, bilateral
  and unilateral; `multibody_provider.cpp` adds the weighted saddle-point solve, the coupled unilateral solve with the
  backward Euler normal position, the velocity projection, and E10's re-solve on the tier. The default tier's step is
  unchanged and bit-identical.
- Re-derived for the tier in E12, not assumed: the carried-load lag spectral radius and its refusal (ruling 67), the
  taut-set iteration's convergence in the coupled solve (ruling 89), ruling 89's eight-segment bracket margin, and the
  snatch flag threshold (snatch is a transition: first order on both tiers).
- Native adapter: `integrator()` returns `generalized_alpha` on the tier; the approximation lines above; the recording
  header names the scheme and rho_inf. Testing schema (TST-040): the two run-configuration fields.
- Refused on the tier at load (round 10, fix round of brief M7-B1; status proposed, for the owner's review): a transmission
  with a dead band above zero, its own backlash or its output joint's. Its spring-damper is a smooth force here, and a
  one-sided spring in the trapezoid stage gains energy, the finding contact was moved to unilateral rows for. The
  refusal names the transmission and backward Euler as the tier to use (ENG-055).
- Baselines: unchanged by default; only cases moved to the tier are regenerated, each listed.
- Round 5 step-size workarounds that go on the tier: ACC-037's 50 microsecond step (done: ACC-037 runs on the tier at
  1 ms); G12's 10 substeps stay while the tier refuses G12 (amended 2026-12-13). Those that stay: substeps on backward Euler runs, the snatch flag, the unresolved-mode flag (with the tier's threshold), and
  first-order contact and limits (as on the default tier).
- Determinism (invariant 4): fixed operation sequence, no convergence loop beyond the existing capped constraint and
  taut-set solves, E10's single re-solve and, since round 8, the iterated smooth step on a step whose start has a
  smooth rope segment (amendment of 2026-12-18), each a function of the state alone, so a run repeats bit for bit on one
  machine.

## Amendment 2026-12-12: positions projected over every active row (round 6 ruling 35)

The E12b review found that with the projection onto the active normals alone a friction-held body drifts by
-h a / 2 per step, because only the normal rows took the backward Euler position. The Coupled solve row's
projection P therefore runs over every active row, friction rows included. In the same fix round a Free joint's
linear velocity is carried in the step frame (the body frame at t_n) for the whole step, with the transport term
added to the force and one configuration update from q_n. Owner confirmed at the round 6 gate, 2026-12-12; brief
E12b-fix, `docs/queue.md` round 6 ruling 35.

## Amendment 2026-12-13: what milestone 4 ships on the tier (round 7; accepted 2026-12-22)

Briefs E12b2, E12b2b and E12c finished the tier and made it selectable per run (ENG-055, PHY-038, PHY-039). The
Decision table is amended in place where marked; the rest is recorded here.
- Ships: `physics.integrator: generalized_alpha` with rho_inf 0.5 only; ACC-037's rope pendulum and E13's drag
  references on the tier at 1 ms; the approximation lines (smooth modes from the amplification matrix, the bias line
  with its refusal above x_b 0.6547, class changes, the rope line, the default tier's contact line); refusals by name
  for rope transitions, a carried joint on a member whose parent moves, and the gravity-mode bound.
- Does not ship: any gantry case on the tier (G12 refused, above); rope transitions (reference oracle 7 failed on an
  oblique slack-to-taut transition, 2.0e12 J from 10.17 J before the refusal was added); taut-throughout ropes inside
  the elastic class (U37, not met in milestone 4: 6.5e-7 of E_0 at 1 ms when a light node turns within a step; round 7
  ruling 21; met in round 8, amendment of 2026-12-18).
- Active-set loop rules added by E12b2 (round 7 ruling 17): a revisited set closes a cycle; an empty set is the smooth
  step; a step whose smooth class changed takes the start rule's `a` (`StepHealth::class_changes`).
- The default tier's contact activation line uses each body's own mass for m_eff (round 7 ruling 30); the engine's
  m_eff replaced it in round 8 (amendment of 2026-12-18).
- Bit identity of the default tier (reference oracle 8, invariant 6): checked within one build by test and against the
  parent build by a hash compared by hand (E12c: G1's numeric datasets, P1's archive); stored and repeatable since
  round 8 (INV-022, amendment of 2026-12-18).

## Amendment 2026-12-18: what milestone 5 adds on the tier (round 8; accepted 2026-12-22)

- U37 met (briefs M5-E17, E17c, E17d; round 7 ruling 21's default, decision 4 of the round 8 plan): on a step whose
  start has a smooth rope segment the tier's smooth step (pass 0) is iterated with Newton's method at the trial end
  (`evaluate_tangent`, the true derivative of the smooth class's force there, checked against finite differences);
  a fixed convergence test; the cap `unilateral_pass_cap()` of 50 past which the run ends with `InvalidConfigError`
  naming the ropes, the iteration count and the change in scientific notation (invariant 7); with no smooth rope
  segment the step is the old one. U37's bound is against E_0: the start rule's first step sheds 4.5e-7 of E_0 at 1 ms
  and single steps after it can rise by up to 1.09e-7 of E_0 at 1 ms (2.7e-8 at 0.5 ms, 4.6e-9 at 0.25 ms), so the
  energy stays at or below E_0 without being monotone; the snatch case converges at step 0 in 10 iterations and ends at
  a taut-to-slack transition by name. Newton is quadratic for undamped ropes; the tangent omits the q-derivative of a
  rope's damping force, so a damped rope converges linearly at a small rate, the fixed point unaffected. The tier's
  other rope references need at most 2 iterations a step (ACC-037 at 1 ms 1.87 on average); U37 at most 4.
- The engine's m_eff for the contact activation line (round 7 ruling 30; PHY-039 (6)): `MultibodyProvider::effective_mass`
  = 1 / lambda_max(J W J^T) at the shape frame's origin at the build's reference pose, every transmission held rigid
  (round 8 ruling 15: the energy reading; the alternative, bounding by the transmission's stiffness, is the owner's);
  infinite below a floor of 1e-10 of lambda_max(J H^-1 J^T), a non-finite matrix an `InvalidModelError`; it crosses the
  native boundary as a number and the run's driver writes the line. On G1 no body is flagged with it.
- The default tier's stored bit identity (INV-022): G1's and P1's numeric datasets hashed and compared with values
  stored per platform and compiler, required on Linux gcc (round 8 ruling 16). The recordings move across machines
  with numpy's OpenBLAS kernels (G1's lumped members' calibration in the build; round 8 ruling 17), so the CI jobs pin
  `OPENBLAS_CORETYPE=Haswell` and the stored values are those kernels'; invariant 4 across machines holds only with the
  kernels pinned. The Windows digest is printed, not stored (one value under the pin so far).
- The static start (ENG-054, round 8 brief E17b, both tiers): an exact equilibrium is static without a solve, by a
  per-kind gravity scale; a real load under 1e4 eps of the kind's largest gravity scale is left unsolved (stated in
  ENG-054).

## Open items
- What was run on one or two coordinates only: rope transitions under the coupled rule (one coordinate); soft-contact
  rest and drops (one and two coordinates); the bias lag (one linear mode); the start rule (one linear mode). The
  four-bar and the tree double pendulum are the only multi-coordinate nonlinear runs. E12 repeats each on the engine.
- `physics.rho_inf` other than 0.5: refused until validated, given the non-monotone rope-transition result.
- Rope-transition cases on the tier: refused by name; reference oracle 7 failed on an oblique transition (amended
  2026-12-13). Taking them up needs a transition rule that passes item 7, oblique cases included.
- Taut-throughout ropes (U37, round 7 ruling 21): closed in round 8 by iterating the smooth class (amendment of
  2026-12-18).
- G12 on the tier: needs carried joints on a member whose parent moves (refused in milestone 4); G12's belt x is
  computed by the build-time line once G12 runs on the tier.
- The engine's m_eff for the contact line (round 7 ruling 30) and a stored bit-identity check for the default tier:
  closed in round 8 (amendment of 2026-12-18). Open: whether m_eff bounds a compliant transmission by its stiffness
  (ruling 15, the owner); the Windows digest stored once it is shown stable under the pinned kernels; a build whose
  calibration does not depend on BLAS kernels, or the pin inside mechsim, so a user's recording matches across machines
  (ruling 17).
- TR-BDF2's contact behaviour under a backward Euler rule: not run.
- True stick state (ruling 38) and full two-way coupling (rulings 69, 70): after milestone 5 (plan ruling 8).
- Event location for contact onset and taut-set changes (second order through events): not planned.
- Whether the gantry's remaining cases move to the tier: X1 and the owner, case by case.

## Amendment 2026-12-22: the recording no longer follows numpy's kernels (round 9; accepted 2026-12-23)
This replaces the round 8 amendment's statement that CI pins `OPENBLAS_CORETYPE=Haswell` and that the stored digests
belong to those kernels.

- Decision: the lumped chain's solves (its static deflection and first frequency: BLD-019, BLD-040) run in
  `core/structure`, in C++ with Eigen at the build's baseline instruction set. Among the kernels tried they were the only
  calculations that changed G1's archive. The binding is two plain-number functions,
  `mechsim._core.constrained_deflection` and `constrained_lowest_eigenvalue`.
- Decision (brief M6-D2, from the gate audit): the other numpy calls that follow the CPU and feed the archive or the files
  beside it are plain arithmetic too: the bearing check's load sharing (`@`, `pinv`), gravity's magnitude (`norm`), the
  second-order tier's mode lines (`eigvals`), the node springs' angles (`arctan2`) and the bearing load powers. No shipped
  archive had moved with them; `G1-seed1.integrity.json`, beside the archive, had, in a last digit (Haswell against
  Prescott).
- Decision: no job pins OpenBLAS's kernels. INV-023 checks that G1 and P1 each give one digest of the archive, and one of
  each file beside it, under every kernel and numpy feature set tried.
- Consequence: G1's stored Linux digest moved once. The gantry's calibrated values moved by at most 5.2e-13 relative.
- Consequence: a build that solves a chain needs the compiled extension; without it the build ends in
  `CoreNotBuiltError`.
- Not covered: glibc picks variants of its math functions (`sin`, `cos`, `atan2`, `exp`, `log`, `pow` and others) by CPU,
  and the core and the Python build both call them. Without FMA and AVX2 some results differ in the last bit. The arm's
  A3 recording moves; G1's and P1's do not, but only because they meet no differing input. The MSVC runtime is
  unmeasured. The owner ruled on 2026-12-23: invariant 4 (Decisions row 55) is promised within one x86-64 feature level.
  Each run records it (REC-029).
