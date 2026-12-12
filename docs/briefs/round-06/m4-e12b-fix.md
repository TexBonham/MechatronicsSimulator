# M4-E12b fix round: the Free joint's frame in the coupled solve; positions over every active row

(E12b2, ropes and E10's
loss on the tier, and E12c, the adapter, keep their names.)

Review of ceb2915 (`docs/briefs/round-06/review-m4-e12b.md`): accept with fixes, do not land until this round is
green. The coupled solve matches ADR 0017 in its unknowns, velocities, single system, `a` without dv, pass 0,
set rule and two-cycle. Two blockers and two majors, each with the reviewer's numbers and specification.

Agent: module-writer (Opus), fresh, in the E12b worktree `/home/user/MechatronicsSimulator-06-e12b` on
`wip/06-e12b` (tip ceb2915; engine targets built in `debug` and `debug-sanitize`). Read first: the brief
`docs/briefs/round-06/m4-e12b.md` (in the worktree), ADR 0017 (the "Coupled solve" and "Unilateral elements"
rows), the section "Second-order tier" of `docs/spec/eng.md`, `core/engine/src/generalized_alpha.cpp` in full, the
tier's provider section and `integrate_positions_on_tier`, `test_generalized_alpha_unilateral.cpp`. The
reviewer's probes are `/home/user/scratch-06-e12b-review/probe.cpp` and `frame.py` (read both first: `frame.py`
is a working script of the fix below, with second-order ratios 3.999). Call cap 130; at the cap stop and report
with a handoff note. One new commit on top ("M4-E12b-fix: the step frame for Free joints; positions over every
active row"), no trailer, no push. Files: those of the E12b commit.

## 1. Blocker: the Free joint's linear velocity must live in one frame for the whole step

The cause is wider than the contact rows. On the tier `a` holds smooth forces only, in body components, and the
bias is evaluated at the predictor velocity v_p, which contains the increment the impulse then removes
(`generalized_alpha.cpp:495-501`). A sphere resting on a plane and spinning about a horizontal axis gains
-(h^2 / 6) omega x g per step: h omega g t / 6 = 0.02453 m/s after 0.3 s at 50 rad/s (engine 0.02456; the
reviewer's script 0.024559, and 2e-16 in step-frame coordinates). Rolling down the slope the acceleration is
+1.5 to +14.5 percent high as omega goes from 10 to 52 rad/s (oracle 14); a tumbling box gains 1.212e-5 of its
energy in free flight, before any contact, identical with mu 0 (oracle 11): one planar motion on a Free joint
gains 1.353e-5 where the same motion on a Planar joint gains 7e-16. The `row_transport` hook cannot fix it.

Build (the reviewer's specification, from `frame.py`): for every Free joint, the linear velocity is carried in
the step frame, the body frame at t_n, for the whole step. With E = R_n^T R(q), B = blkdiag(I, E) on the joint's
six coordinates (angular block in body rates, unchanged; linear block rotated), and z = (0, omega_b x v_b):
- w = B v; M_w = B M B^T; rows G B^T; F_w = B [(f - c) + M z], at the start state too;
- predictor, residual, S and the coupled solve as now, on w, with the transport operators T = V = I; delete
  `row_transport`;
- one configuration update from q_n with the step's total increment: R = R_n exp(Delta_ang^), p = p_n + R_n
  Delta_lin (state how this sits with E12a2's `integrate_positions_on_tier`, which it replaces or reduces to);
- at the end: v = B_e^T w with B_e at the end rotation; the stored a = B_e^T (a_n + da); the start rule's a_0
  from F_w.
Derive in the header why z appears (the body-frame transport term the step frame removes), that the scheme's
second order survives (the reviewer's script: self-convergence ratios 3.999), and what the stored `a` means
between steps (its frame changes with the body: the B_e^T map is the carry). Other joint types are untouched;
a model without a Free joint steps bit-identically to ceb2915 (assert it on E12a's oracle fixtures).
Re-measure and keep E12a2's oracles 13 to 15 (free flight second order with ratio 4, the Free bob against the
Planar bob, the free-body speed against its formula): their numbers may improve; report before and after.

## 2. Blocker: a friction-held body drifts in position

Only `normal` rows get the backward Euler position (`generalized_alpha.cpp:255-274`: ADR 0017's own wording,
"P the mass-metric projection onto the active normals"). A block held by joint friction of 10 N under a 5 N
load: q = -2.450e-3 m after 1 s while the sum of h v is +5.0e-5 m; a box held by contact friction on a 20
degree slope: -1.60e-3 m against +8.1e-5 m: a drift of -h a / 2 per step that the default tier does not have,
because where the impulse holds the velocity the Newmark position still takes the smooth acceleration's h^2
term. Rule: the projection P runs over every active row, friction rows included (joint friction, contact
friction's two tangent directions per point, the lock row, limits): along every active row's direction the
position is the backward Euler one, q_n + h v_{n+1}. Derive that this keeps the energy oracle (a position that
follows the end velocity along a dissipative row cannot gain energy) and state what it does to second order
(none is claimed along an active unilateral row). This amends the ADR's "Coupled solve" row: write the amended
sentence in the spec section and list it in the report as an ADR 0017 amendment for the owner (do not edit the
ADR file). Tests: both of the reviewer's probes: the displacement over 1 s equals the sum of h v to 1e-12 and
the creep is ENG-014's v_s L / F; oracle 7's creep check asserts position as well as velocity
(`test_generalized_alpha_unilateral.cpp:478`).

## 3. Majors

- End-state points carry G at q_end and then get the start-pose transport (`generalized_alpha.cpp:244-247`):
  gone with `row_transport`; make sure every row's Jacobian, depth and transport refer to one stated pose.
- The predictor's rate in the bias (oracle 10 at 0.05 kg: theta_y drifts 3.8e-3 rad/s with omega_y 7e-5; with mu
  0 the tail is 0.65 rad/s against 3.6e-5; the predictor rate h alpha = (7.2, 0, 1.8) rad/s gives a gyroscopic
  torque of 1.6e-3 N m on a body that the impulse then stops): in coupled passes evaluate the bias at the
  previous pass's end state, not at the unconstrained predictor (the reviewer's proposal, not run: build it,
  measure oracle 10's 0.05 kg case and the spinning-sphere probe with and without, and keep it only if it
  removes the drift without costing the pass-0 bit identity or the energy oracles; say what you kept).

## 4. Oracles to correct

- Oracle 10: 1e-5 rad/s was the default tier's tail on E14's rope fixture; on this guide fixture the default
  tier itself gives 1.044e-4 rad/s (the tier 1.036e-4: friction relaxation, not a defect). Assert the tier's
  tail within 5 percent of the default tier's on the same fixture, at 4.536, 0.5 and 0.05 kg, and the body's
  rotation over the run against the sum of h omega (1e-9 rad), which is what catches a frame drift.
- Oracle 11's tumbling box: keep 1e-9; it must pass after item 1. Oracle 14: 2 percent and 1 percent; must pass.
- Minor: the contact point identity reach (a tenth of the moving geometry's half-diagonal) is a tuned number,
  stated; a point jumping farther becomes two rows for one step: say in the spec section what that costs (one
  step of a doubled row with the spring alone?) and test the case.

## 5. Cost (not a blocker; do what is cheap)

Four collision passes per step against one (the start pose is re-collided every active-set pass), a second LU,
quadratic row appends: cache the start pose's collision for the step, reserve the row containers, and report
the step's cost at 1, 4 and 16 points before and after.

## Commands

Filtered: `MECHSIM_JOBS=4 tools/locked_build.sh core debug -R 'generalized_alpha|second_order|unilateral'`. Once
at the end: `MECHSIM_JOBS=4 tools/locked_build.sh core debug-sanitize -LE reference -R
'generalized_alpha|integrator|step_config|energy|contact|limits|unilateral'`, `tools/locked_build.sh core debug -L
reference -R 'second_order'` one pattern at a time, `python3 tools/traceability.py --write` then the check. No
full suite (W-09). Every test green at the commit: no oracle is committed failing this time; if one cannot be
met, stop and report it with numbers instead of committing.

## Report

Under 300 words: items 1 to 5 with the measured numbers (the spinning sphere's drift, oracle 14's acceleration
and normal force, oracle 11's energy, the two friction probes' displacement, oracle 10 against the default
tier, E12a2's oracles 13 to 15 before and after, the cost table); the ADR amendment's sentence; the commit hash
and call count.
