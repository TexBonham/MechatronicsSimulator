# Review: M4-B2 (build-time design rules)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
The commit under review is the tip of `wip/06-b2` in `/home/user/MechatronicsSimulator-06-b2` (`git show HEAD`).
The brief: `docs/briefs/round-06/m4-b2.md`. Spec rows: INT-014, INT-015, INT-017, INT-018, INT-038 and the check
rule rows the writer added (`docs/spec/int.md`), ADR 0009 (build-time design rules), ruling M4-5 in
`docs/queue.md`, round 5 ruling 27 (the absent-file pattern). Call cap 25. Change nothing.

Check, with file:line and severity (blocker, major, minor):
1. INT-038, the frame: rules read the design and its build, never a run; listed under `rules:` of
   `integrity.yaml`, absent key means nothing changes (the writer reports the pendulum archive's hash equal
   before and after: how is that asserted in a test); a `fail` row ends `mechsim run`, `mechsim suite` and
   `mechsim validate` before any simulation, before the firmware host build, with a report line and a nonzero
   exit; `warn` rows are report lines in the run's report and archive; a rule that cannot be evaluated is an
   error, never a pass. The writer wired the hook through `mechsim/testing/runner.py`, `core_driver.py` and
   `mechsim/facade/files.py` (the brief named "the pre-run hook where the runner and `mechsim validate` call
   them"): minimal and in the right layer? The writer says `validate` runs the rules on case files only because
   a draft design alone has unresolved open values: is that stated in the row?
2. The four rules, each re-derived against its code and tests: support spacing (span over section depth 2 c in
   the bending plane; which plane when the section is not symmetric); cantilever ratio; misalignment
   (acos(abs(a . b)) in the world frame; the run-out travel tan(angle) against a clearance); tip-over (the
   combined centre of mass projected along gravity onto the support plane, the convex hull of the footprint,
   the signed margin, the sampled joint configurations and the 8-joint limit, the design load placed at the
   payload's body, a tilted gravity). Boundary cases (exactly at the limit) and the oracles of the brief:
   recompute the tip-over oracle m x / (M + m) against a / 2 and the 1 mrad misalignment numbers.
3. The gantry: tip-over reads -0.0520 m against 0 m and is shipped at `warn` with the finding recorded (the
   footprint is the four posts' positions; the 0.5 m y travel takes the load outside it). Reproduce the number
   by hand from the design file's masses and geometry (or say what cannot be reproduced), and say whether the
   footprint assumption is a fair reading of the design or an artefact (posts fixed to a floor or a table would
   not tip): how should the finding be worded for the gantry team? Support spacing 12.5 against 20 on both
   rails: where does the default limit 20 come from, and is its source cited as a replaceable stand-in?
4. Errors and invariants: invariant 2 (nothing gantry-specific under `mechsim/`), invariant 3 (units, schema
   regenerated), invariant 7, R-18 (rows state the rules and their limits; the stubs converted; tolerances
   derived or proposed).
5. The writer notes an existing defect it did not fix: `IntegrityService` keeps the default designs root when
   `--design` points elsewhere, while the new `rules_for_build` takes the run's root. Confirm and say how
   serious it is (which runs read the wrong `integrity.yaml`).

Report: verdict (accept, accept with fixes, reject), findings in the order above. Under 400 words.
