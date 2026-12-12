# Review: M4-E12a (second-order tier, smooth part: generalized-alpha in the engine; ENG-003, ENG-055, ADR 0017)

Reviewer: Fable (general-purpose), read-only. Review from the ADR, the spec and the diff, never the writer's
summary. Commit 9ac9e0d on `wip/06-e12` in `/home/user/MechatronicsSimulator-06-e12` (`git show --stat HEAD`; its
parent db34665 is the static start, not under review). The brief:
`/home/user/MechatronicsSimulator/docs/briefs/round-06/m4-e12a.md`. The specification:
`docs/adr/0017-second-order-integrator-tier.md` (Decision table), rows ENG-003, ENG-055 and the new section
"Second-order tier" of `docs/spec/eng.md`, round 6 ruling 17 in
`/home/user/MechatronicsSimulator/docs/queue.md`. Call cap 35. Change nothing; scratch under
`/home/user/scratch-06-e12-review/`. The worktree's `debug` build was deleted by the writer for disk space; the
`debug-sanitize` build of the two engine test targets exists: re-run with `cd
/home/user/MechatronicsSimulator-06-e12 && ctest --preset debug-sanitize -LE reference -R
'generalized_alpha|integrator|step_config'` (no rebuild needed unless a file changed; do not start a full build:
the disk is nearly full and the machine is shared). Independent checks of the scheme are best done in a short
Python script of your own (numpy is in the worktree's environment: `uv run python`), not by rebuilding.

Check, with file:line and severity (blocker, major, minor):
1. The scheme against the ADR, line by line (`core/engine/src/generalized_alpha.cpp`, the provider section the
   commit appends): the parameters from rho_inf; the predictor; the residual r with inertia at the predictor and
   the alpha_f weighting of the start-state terms including J(q_n)^T lambda_n; the matrix S at the start state;
   the saddle point with the multiplier weighted by (1 - alpha_f) and the position-level row J beta h^2 da =
   -phi(q_p); the updates of q, v, a; the position projection and the velocity projection (the writer used
   M(q_n) for the velocity projection: is that what "in the mass metric, as today" means on the default tier,
   and does it cost order?); the start rule a_0 = A^-1 (f - c - h K v_0) and lambda_0. Build the 3 x 3
   amplification matrix yourself for the linear oscillator and confirm the writer's numbers (leading
   coefficients 0.1164 x^3 and x^2 / 8; 0.877 kept per period at x = 1.30; spectral radius 0.501683 at x = 1e4
   and 0.5 only in the limit): the writer changed the brief's oracle 2 on that ground: is the change right?
2. The writer's choices the ADR does not make, each: sound, and stated in the spec section? (a) the engine has
   no distance row, so the distance-row pendulum is a point row on a planar bob: does that still test "a
   bilateral row inside the solve"? (b) J a_0 = -J' v_0 by a central difference over plus and minus h along v_0:
   accuracy and determinism; (c) S factored by LU although the ADR calls it symmetric: why, and does it matter;
   (d) the force-only evaluation is a full `evaluate` with the output caches restored: is every cache restored
   (the carried-load lag, E10's records, the scheme-decay record, the rope taut set, member outputs, events), so
   the default tier and the recorded outputs are untouched; cost; (e) the carried `a` and lambda keyed to the
   state a step ended on, a repeated step reusing them: correct under E10's re-solve and the adapter's substeps;
   (f) `mark_static_start(state)` added for E12c and E11 to call: the right seam?
3. Manifold joints: how q_p and the beta h^2 da term are applied on a spherical or free joint (the engine's
   `integrate` of a velocity increment): second order kept? Is there a test with a spherical joint, as the brief
   asked?
4. Oracles 3 to 8 and 11, 12: each derived in its comment and asserting the raw quantity; the tolerances in the
   spec section (T4) with the ADR's and the engine's numbers. The writer changed oracle 5's fixture (the ADR's
   crank-rocker never rises above E_0, so there was nothing to measure; links 0.5, 0.5, 0.5 m, pivots 0.3 m
   apart, released 1 rad from hanging): does the new fixture have Coriolis terms and a real loop, and is the
   order-2 check (ratios 3.98, 3.99) meaningful? Oracle 6: the ADR's moving-start rise 1.7e-5 J is not reproduced
   (the engine shows no rise): which is right? Recompute the double pendulum's moving start with your own script
   (generalized-alpha, rho_inf 0.5, 1 ms, 10 s) and say.
5. Invariant 6, bit identity of the default tier: how is it asserted in the tests (the brief forbade golden
   files), and is the writer's FNV-hash comparison against a build of db34665 reproducible from what is in the
   report? Read the diff of `multibody_provider.cpp` and the headers for any change on the default path (a
   reordered operation, a changed temporary, a new virtual call that changes inlining is fine; a changed
   floating-point expression is not).
6. Refusals (scope item 7): every unilateral element kind refuses the tier by name at configuration, none falls
   back silently; rho_inf other than 0.5 refused; rho_inf with backward Euler refused.
7. Mid-run changes on the tier (oracle 12): `a` and lambda carried; the energy jump at a constraint removal
   equals the writer's -(7/72) m g^2 h^2: re-derive that number or say it cannot be re-derived from the test's
   comment.
8. Labels and cost: three reference tests carry `long` (34 s, 174 s, 180 s in debug): acceptable for the
   reference tier's budget on CI (W-08, TST-047), or should the fixtures be shortened? The measured step cost
   (1.45 and 1.28 times the default tier in a sanitized debug build): plausible against the ADR's count (2
   evaluations)?

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do, and
what E12b must know. Under 500 words.
