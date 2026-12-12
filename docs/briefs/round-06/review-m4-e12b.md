# Review: M4-E12b (unilateral elements on the generalized-alpha tier: contact, limits, the lock row, friction)

Reviewer: Fable (the E12a reviewer, resumed), read-only. Review from the ADR, the spec and the diff, never the
writer's summary. Commit ceb2915 on `wip/06-e12b` in `/home/user/MechatronicsSimulator-06-e12b` (`git show --stat
HEAD`; base e251951, the fourth integration head). The brief: `docs/briefs/round-06/m4-e12b.md` (in the
worktree). The specification: ADR 0017's rows "Unilateral elements", "Coupled solve", "Why coupled, not split",
"Rest on soft contact", "Limit landing", "Energy oracle"; the section "Second-order tier" of `docs/spec/eng.md` as
edited. Call cap 35. Change nothing; scratch under `/home/user/scratch-06-e12b-review/`. Builds exist in the
worktree (`debug`, `debug-sanitize`, engine targets): re-run with `ctest --preset debug -R
'generalized_alpha|unilateral'` from the worktree; do not start a full build.

The writer committed three oracles failing, with no tolerance loosened: 10 (the face manifold on the tier: the
tail of the angular rate 1.0e-4 to 2.3e-4 rad/s against 1e-5, energy rise 0), 11's tumbling box (energy rise
1.2e-5 of E_0 against 1e-9) and 14 (the rolling sphere: acceleration +12 percent against 2, normal force off 6.4
percent against 1). Its diagnosis of 14: contact impulses act in the step's end frame while the smooth
increments (gravity in a rotating body frame, weighted by gamma) mix the start and end frames; a frictionless
sphere spinning in place at 50 rad/s about a horizontal axis drifts 0.025 m/s sideways in 0.3 s; a new provider
hook `row_transport` maps the end velocity to the start frame and cut that drift from 0.17 to 0.025 m/s; "a full
fix needs the Free joint's tier velocity in a start or world frame during the coupled solve".

Check, with file:line and severity (blocker, major, minor):
1. The coupled solve against the ADR (`generalized_alpha.cpp`, the tier's provider section): the unknowns da and
   dv; the positions q_p (+) [beta h^2 da + h dv + P (...)] with the backward Euler normal position; velocities
   v_p + gamma h da + dv; the impulse linearised; one linear system; `a` never takes dv. The writer's precise
   forms: the smooth step is pass 0 of the active-set loop (a step with nothing active is E12a's bit for bit); a
   one-sided row stays active while its impulse is >= 0 and joins when its law is violated at the current end
   state; a new end-state point's start depth is its end depth plus the row times the tangent displacement
   (replacing h u, which broke energy at x_c = 100); contact point identity within a step by geometry pair and
   distance (a tenth of the moving geometry's half-diagonal: a tuned number? what happens at the manifold's
   vertex-count changes); a two-cycle keeps the changed rows active with the spring alone; contact friction with
   the start-state normal force; rigid rows set coordinate and rate exactly. Each: right, and stated in the
   spec section?
2. The three failing oracles, which decide the fix round. (a) Oracle 14 and the frame mismatch: derive it. On the
   tier the Free joint's velocity is the body twist; the configuration update is the SE(3) exponential (E12a2);
   in the coupled solve, which frame does each term live in (the predictor's v_p, the smooth increment gamma h
   da, the impulse dv, the row Jacobians G at q_p or q_n)? Show the spurious term for the spinning sphere (the
   writer measured 0.025 m/s in 0.3 s at 50 rad/s after its `row_transport` hook, 0.17 before) and specify the
   fix: is it enough to express the Free joint's linear velocity in a frame fixed over the step (the start
   frame or the world frame) inside the coupled solve and transport it exactly at the step's end, as brief E15
   is doing for the default tier (`docs/briefs/round-06/m4-e15.md`: transport by the step's rotation, position
   with the end rotation and end velocity), and does second order survive? Give the update equations. (b)
   Oracle 11's box: the same cause, or the contact identity rule, or the manifold's point switching (first order
   and L-stable should not gain energy)? Find out with a probe if cheap. (c) Oracle 10: energy rise 0 and a tail
   of 1e-4 to 2.3e-4 rad/s: is 1e-5 the wrong bound for the tier (the brief took it from the default tier's
   measured 2e-6 to 7e-6, where backward Euler damps the rocking; on the tier the rocking mode is second order
   and nearly undamped while no unilateral transition occurs), in which case say what the right oracle is
   (decay rate against the scheme's own rho_inf and the contact damping), or a defect?
3. The passing oracles: 1 (limit landing exact), 2 (drops: rise 0), 3 (rest: incline filtered start 2.2e-6 h g
   against the ADR's 1.4e-5, load 5.8e-7 against the 1e-6 tolerance: close to its bound), 4 (no split seam was
   built: acceptable?), 5 and 6 (bit identity with nothing active), 7 (friction stops: 0.250494 m against 0.25;
   0.204367 against 0.203874), 8 (the lock row with efficiency 1 because efficiency below one is still refused:
   does that test the lock row's own rule?), 9, 12, 13. Any vacuous assertion.
4. Invariant 6: the writer added two `if (!tier_smooth_)` guards in `evaluate()` around joint friction and
   contact (outside its listed files): on the default tier is `tier_smooth_` always false and the expression
   order unchanged (bit identity: E12a's oracle 9 passes; read the diff)?
5. Refusals that remain (ropes, efficiency below one, carried joints) and the hand-over list for E12b2 (a capped
   row kind for E10's loss; rope transitions as rows in the same loop).
6. Cost: the tier at 1, 4 and 16 contact points is about 4 to 5 times the default tier's step in debug (7.9e-4
   against 2.0e-4 s; 9.7e-3 against 2.1e-3 s): where does it go (collision passes per active-set pass, the dense
   LU), and is anything quadratic in the point count that need not be?

Report: verdict (accept, accept with fixes, reject), findings in the order above, and under "Fix round" the
concrete specification for the frame fix and for oracles 10 and 11. Under 500 words.
