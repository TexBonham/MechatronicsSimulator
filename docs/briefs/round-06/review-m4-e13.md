# Review: M4-E13 (air drag; ENG-053, DES-048, DES-049, BLD-042)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
Commit 4e5553a on `wip/06-e13` in `/home/user/MechatronicsSimulator-06-e13` (`git show --stat HEAD`; base
0f345fa). The brief: `docs/briefs/round-06/m4-e13.md` (in the worktree), with the coordinator's additions (drag
follows a Free body's world velocity; refused by name on the generalized-alpha tier; a static start sees drag
only through a wind). Spec: rows ENG-053, DES-048, DES-049, BLD-042, LIB-020 as edited, round 6 rulings 1 and 2
in `/home/user/MechatronicsSimulator/docs/queue.md`, the owner's ruling M4-7 (realistic air drag) and M4-5
(sourced stand-ins). Call cap 30. Change nothing; scratch under `/home/user/scratch-06-e13-review/`. Builds and
a synced environment exist in the worktree (`ctest --preset debug -R drag`; `uv run ...`); do not start a full
build.

Check, with file:line and severity (blocker, major, minor):
1. The force law (`core/engine/src/drag.cpp`, the provider's "Air drag" section): F = -c abs(v_rel,start)
   v_rel,end as a damping c abs(v_start) on the point's translational velocity through its Jacobian, wind on
   the right-hand side; which velocity for a Free body after brief E15 (the world velocity of the com: test a
   spinning, translating body: the force must not rotate with the body frame); the reference point (com) and no
   torque from drag (stated?); a point leaving rest gets no drag in its first step (stated). The projected-area
   shapes: sphere, box (sum of abs(v_hat_i) A_i: re-derive: exact for a box), cylinder (d l sin(theta) + (pi d^2
   / 4) abs(cos(theta))), evaluated at the start-of-step direction: the area is frozen with the speed: is the
   element still dissipative for any end velocity (the force is along -v_end with a non-negative coefficient:
   yes if so built: confirm in the code)? Rope segments: cross-flow only, the segment direction at the step's
   start, A = d l.
2. Oracles, recomputed independently in a short script: terminal speed (the writer: 12.786711852544 m/s at 1 ms
   and 4 ms against the closed form to 13 digits, through the adapter 12.786711852527); drag alone v_k = v_0 /
   (1 + k c v_0 h / m) to 1e-12; the pendulum: the writer departed from the brief: "gravity on the revolute
   pendulum is explicit, so the step has no secular amplitude loss; I measured that loss with a no-drag control
   run instead of using ruling 45's formula" (kappa 0.320000 per cycle, measured slope 0.320129, worst gap on 1 /
   Theta_n 1.8e-4, the scheme's own loss 8.3e-8 per cycle against a drag term of 3.2e-2): is the claim about the
   scheme right for a rigid revolute pendulum on the default tier (ADR 0017 says the default tier's rigid
   pendulum rises x / 2 of its swing energy: a gain, not a loss: is the control run the right correction, and is
   kappa = (8/3) c L / m asserted against the raw slope within the row's 5 percent); the wind and rope cases;
   the energy oracle (never increasing with drag and no input: with a wind the air does work: how is that
   handled).
3. The writer's open issue: "static start cannot solve a rope in a wind: drag's non-symmetric tangent reads as
   difference noise and the solve refuses it; the rope oracle settles dynamically instead; the static start is
   tested on a steady wind load it can hold". Is a refusal the right behaviour (an error naming it, invariant 7)
   or a defect of the static start's neutrality rule that brief E11f's design should absorb (the tangent of a
   wind load on a rope is not symmetric: a follower-type force)? What should the ENG-054 row say, and is a
   follow-up needed before the gantry uses the static start with drag on (the gantry has no wind: confirm that
   with no wind, drag contributes nothing to a static start and the solve is untouched bit for bit).
4. Data and build side: the neutral model's drag fields and schema, the design schema's environment air density
   and drag declarations, `mechsim/builder/drag.py` (shape-derived data; explicit coefficient and area win; the
   Reynolds note line per body), the payload: "the case payload gets box drag whenever the model states an air
   density": is that the rule the rows state (BLD-036, BLD-042), and does a shipped case's result change if a
   design later states a density (none does today: confirm no shipped design or case changes and G3 is
   byte-identical: the writer ran no gantry comparison: run G3 once against a run on the base commit if a base
   build is at hand, else check that no drag element exists in the prepared document of a shipped case). Drag
   data with no air density is a build error naming the body.
5. Sources (ruling M4-5): the 3 mm rope's diameter is marked placeholder; the default drag coefficients and
   Reynolds ranges are "the spec row's proposed values; I read no source for them": are they labelled
   "placeholder, not sourced" everywhere they appear (catalog, schema descriptions, rows), and which standard
   references would source them (name them for the gantry-team inputs file).
6. The tier: one refusal line for drag on the generalized-alpha tier with a test; nothing else of the tier
   touched. Invariant 6: a model without drag data steps bit-identically to the base (how asserted).
7. Invariants 2, 3, 5, 7; T4 (tolerances in the rows); the stubs converted (ENG-053, DES-048, DES-049, BLD-042);
   the C++ and Python rules.

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do. Under
450 words.
