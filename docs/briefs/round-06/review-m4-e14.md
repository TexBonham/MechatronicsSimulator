# Review: M4-E14 (face-contact manifold for boxes and hulls; ENG-016, ENG-019, ENG-020)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
Commit 2a97d34 on `wip/06-e14` in `/home/user/MechatronicsSimulator-06-e14` (`git show --stat HEAD`; parent a122a41,
the static start, not under review). The brief: `/home/user/MechatronicsSimulator/docs/briefs/round-06/m4-e14.md`;
the diagnosis it answers: `/home/user/MechatronicsSimulator/docs/briefs/round-06/report-g16-light.md`. Spec: rows
ENG-016, ENG-019, ENG-020, ENG-021, ENG-027 as edited (`docs/spec/eng.md`), the derivation comments in
`core/engine/include/mechsim/engine/collision.hpp` and `contact.hpp`, ADR 0002, round 5 rulings 23, 43, 66 in
`/home/user/MechatronicsSimulator/docs/queue.md`. Call cap 35. Change nothing; scratch under
`/home/user/scratch-06-e14-review/`. The writer built only the engine targets (`debug` and `debug-sanitize`): `cd
/home/user/MechatronicsSimulator-06-e14 && ctest --preset debug -R 'contact|collision|manifold'` re-runs the
tests without building (if the preset's test list needs a build, `MECHSIM_JOBS=4 tools/locked_build.sh core debug
-R 'manifold'`; a machine-wide build lock may make it wait). Geometry checks are best done in your own numpy
script.

Check, with file:line and severity (blocker, major, minor):
1. The manifold (`collision.cpp`): reference and incident face selection, the face-contact threshold (the writer
   chose: a face counts within phi / 4 of the normal, phi the smallest angle to an adjacent face's normal, 22.5
   degrees on a box, reasoning that a direction is classed with the nearer of the face normal and the bisector
   towards the adjacent face): is that a derived rule or a tuned number in disguise; what happens exactly at the
   threshold (a contact switching between one point and a manifold from step to step: is the force continuous
   there, and if not, how large is the jump for a box tilting through 22.5 degrees on another); the tie rule and
   the canonical point order (swap symmetry); Sutherland and Hodgman clipping with degenerate inputs (a vertex on
   a clip plane, an incident edge parallel to a side plane, zero-area overlap, faces of a hull with more than
   four vertices, the reference face smaller than the incident one); depth of each point measured from the
   reference plane; points above the plane kept at depth 0 for the weights. Test your own cases against a
   brute-force overlap polygon (for example shapely-free: intersect two convex polygons numerically).
2. The force law (`contact.cpp`, the provider's contact loop): weights as area shares by the centroid fan, sum 1;
   F_i = w_i (K_n d_i + C_n d_i') clamped at zero; friction per point. Re-derive the three claims of the brief's
   rule 2 that the writer was to prove in the header: uniform depth gives K_n d with zero moment about the
   centroid; continuity of force and moment when the vertex count changes; the limit as the overlap shrinks to
   an edge or a corner. The writer says the loop skips depth-0 points: with the weights computed over all
   vertices, is the force then still continuous as a point's depth crosses zero (yes for the spring; the damper
   term C_n d_i' on a point at depth 0 moving inward: what does the code do, and is that the source of the
   residual instability below)?
3. The residual failure, which decides the follow-up brief. The writer reports that G16 at 0.05 kg still ends
   non-finite (5.423 s against 5.397 s), and that a harsher fixture (the box starts flush and is pushed in at 300
   m/s^2) diverges at 0.05 kg with the manifold, and gives the cause as: "a point whose normal damping pushes its
   force to zero drops out, so the force no longer cancels between the edges; in the G16 run the rope goes slack
   and the four points switch on and off each step". Test that explanation: with K_n 1e5 N/m, C_n 1000 N s/m, h
   1 ms and m 0.05 kg the damper's step ratio C_n h / m is 20 and the damping ratio C_n / (2 sqrt(K_n m)) about
   7; the clamp at zero force makes each point a unilateral element whose active set is read at the step's start
   (ADR 0017 and round 5 ruling 89 describe the end-state rule the rope's taut set uses: re-solve until two sets
   agree, a damper only in a step that starts active, a two-cycle keeps the spring alone). Build the one-point
   and the four-point recurrences for a light box on a clamped spring-damper contact (one translational and one
   rocking coordinate) in a script: does the start-state active set with the implicit damper produce the on-off
   cycle and growth at these numbers, and does an end-state active set (iterate until the set agrees) remove it?
   Say what the follow-up brief must build: the active-set rule for contact points on the default tier, and
   whether the damper needs the "only in a step that starts active" rule.
4. Oracles: the brief's eight; which did the writer weaken (the fixture of oracle 5 "starts at the static
   overlap moving at 0.01 m/s" instead of being carried into contact: does the committed test still exercise the
   one-point defect it was written for (would it fail on the parent commit?), and is the harsher variant recorded
   as a known failure (an expected-failure test, a comment, or nothing)? The growth-factor derivation (G = h a mu
   C_n b / (2 I) = 0.75 / m for a cube: growth below 0.375 kg; measured 1.22 at 1 kg, 1.78 at 0.5 kg, 5.7 at 0.05
   kg; the model misses the growth at 0.5 to 1 kg): is the derivation right as far as it goes, and is the gap
   stated in the row?
5. Existing tests changed: the hull-box and concentric hull-hull cases in `test_contact.cpp` and the box-box
   face case in `test_reference_contact.cpp` now expect four points with a quarter of K_n each: each change
   justified by the rule, none hiding a regression. The plane forms untouched (every floor contact keeps its
   bits: G3 is bit-identical by the writer's run; G16 nominal differs in 39 data sets, rope tension by 7.5e-3
   relative at most, the frame and payload contact from 6148 rows and 12.5 N to 10522 rows and 3.1 N).
6. Not fixed, by the writer's report: a cylinder cap flat on a box face keeps EPA's one point and diverges for
   light bodies, and at 4.536 kg the box and cylinder pair hits EPA's 128-iteration cap at the first step (an
   error). Is the second a pre-existing defect on the parent commit (run the writer's fixture mentally or read
   the test), and how serious for shipped designs (which shipped shapes are cylinders against boxes)?
7. Invariants 4 (canonical order, no iteration-history dependence), 6 (default behaviour of non-face contacts
   bit-identical), 7; T4 (tolerances in the rows); the C++ rules.

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do, and
under "Follow-up" the rule the next brief must build with the numbers from your script. Under 500 words.
