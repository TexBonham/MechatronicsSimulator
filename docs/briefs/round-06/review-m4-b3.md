# Review: M4-B3 (clearance design rule, INT-016; B2's minors)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
The commit under review is the tip of `wip/06-b3` (f5a8c51) in `/home/user/MechatronicsSimulator-06-b3`
(`git show HEAD`; base `round/06-milestone-4`). The brief: `docs/briefs/round-06/m4-b3.md`. Spec: the rows
"Clearance (INT-016)" and "Tip-over (INT-018)" of the section "Build-time design rules" in `docs/spec/int.md`,
ADR 0002 (contact scope), ADR 0009. Call cap 30. Change nothing; scratch scripts go under
`/home/user/scratch-06-b3-review/` and run with `uv run python` from the worktree (the extension there is built;
do not rebuild).

Check, with file:line and severity (blocker, major, minor):
1. The distance query (`mechsim/integrity/rules/clearance.py`). The writer implemented GJK distance in Python
   because the engine's narrow phase is boolean GJK plus EPA and the rule stays outside the engine boundary. Is
   that reading of the engine right (`core/engine/CLAUDE.md`, "Collision and contact"), and is a second
   implementation acceptable against the brief's "the result must equal what the contact code would see"
   (shape conventions: box half extents, capsule and cylinder axis, hull vertices, local frames: do they match the
   neutral model and the engine's)? Re-derive the termination rule (lower bound v . w / abs(v), stop within
   1e-10 m, the bound returned): is the returned value never above the true distance; what happens on touching or
   degenerate simplices, on the 256-iteration cap? The support functions per kind, the cylinder especially (the
   row says "within its tolerance below" and then states none: find the tolerance or report the dangling
   reference). Probe with your own cases the tests do not hold (a rotated box against a capsule, a cylinder
   edge-on, a hull): compare with closed forms or brute force.
2. Never reading high (the property the rule promises). (a) The prismatic cell: the row claims that at fixed
   revolute coordinates the swept body over a cell is the Minkowski sum with the cell's segments and that GJK on
   it gives the cell's least distance. Check the claim when prismatic joints sit on both sides of the common
   ancestor, and when a prismatic joint sits below a revolute one (its world axis then turns between rotary
   samples: is that inside the between-samples bound, "plus the travel of the cell's prismatic joints below that
   joint"?). (b) The rotary bound: sum over the path's revolute joints of r_max delta / 2, r_max at the sample.
   Is it rigorous for two revolute joints in series (the outer turn moves the inner axis), for revolute joints on
   both sides, for a body whose shapes are far from the axis; is r_max taken over every shape that the joint
   moves on that side of the pair, or only the pair's own body (only the pair's bodies matter: confirm that is
   what the code does and that it is enough)? (c) The unlimited revolute joint sampled over the whole turn; the
   one-sided limit. Construct one adversarial case of your own (least distance strictly between samples, two
   joints) and run it: value at or below the truth, within the stated bound.
3. Exclusions and errors: jointed pairs (and `include_jointed`), `ignore`, a body without shapes, a mesh as the
   error, a spherical or other unsampled joint on the path as the error naming it, the configuration cap counted
   as configurations. The brief asked the rule to skip pairs the design's contact environment declares as
   intended contacts; the writer did not ("the rule inputs carry no contact model") and states so in the row.
   How much plumbing is it really (`mechsim/integrity/rules/` inputs, `rules_for_build`), and is leaving it open
   acceptable for this landing or a defect (which shipped designs have exclusions that the rule would now flag)?
4. The gantry: 21 pairs judged, none flagged at 0 m; the least is frame/lift_carriage 0.0100 m. Reproduce that
   number by hand from `designs/gantry/design.yaml` (shapes, poses, the lift travel), or say what cannot be
   reproduced. The seven hook pairs are ignored because `hook_swing` is spherical and unlimited: is ignoring
   them, with the owed swing limit recorded in `docs/gantry-team-inputs.md`, the right handling, or should the
   rule report an unjudged pair in the run's report (invariant 7: is anything silently skipped)? Time the rule on
   the gantry build (`uv run mechsim validate designs/gantry/design.yaml test_cases/gantry/G3.yaml`, and the rule
   alone): it runs before every run; report seconds.
5. B2's five minors (brief, second section): each done as asked? The tip-over row now calls the bound rigorous
   and gives an argument: is the argument right? The `sampling.py` helper: shared by both rules, the cap an
   error. The new tip-over refusal of a base not fixed to the world: does any shipped design or test now fail?
6. Invariants and rules: 2 (nothing gantry-specific under `mechsim/`), 3 (units in the YAML, schema
   regenerated), 5 (no engine import), 7, R-18 and T4 (every tolerance in the row, derived or proposed; the stub
   converted, not deleted without a test citing INT-016).

Report: verdict (accept, accept with fixes, reject), findings in the order above, each with what a fix must do.
Under 450 words.
