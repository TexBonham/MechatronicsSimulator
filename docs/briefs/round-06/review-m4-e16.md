# Review: M4-E16 (the carried couple's share on a lumped member; ENG-052)

Reviewer: Fable (general-purpose), read-only. Review from the brief, the row and the diff, never the writer's
summary. Commit 1d2a970 on `wip/06-e16` in `/home/user/MechatronicsSimulator-06-e16` (`git show --stat HEAD`; base
4f1130b). The brief: `/home/user/MechatronicsSimulator/docs/briefs/round-06/m4-e16.md`; the ruling: round 6 ruling
42 in `/home/user/MechatronicsSimulator/docs/queue.md`. Call cap 30. Change nothing; scratch under
`/home/user/scratch-06-e16-review/`. Builds exist in the worktree (`ctest --preset debug -R carried -LE long`); do
not start a full build. Independent checks in your own numpy script: build the lumped chain's stiffness yourself
(rigid segments, rotational springs at (j + 1/2) l, pinned ends as the member states) and load it.

The writer's rule: the couple M_z is split by the lever rule between the stations X_m = m l (the supports and the
segment midpoints), each share on load node m's body, so that each spring carries the tributary average of the
continuum's moment; the force keeps its lever rule (no bias, only a symmetric lumping error). Check, with
file:line and severity (blocker, major, minor):
1. The rule against the brief's four properties, re-derived in your script: continuity in s (no jump across a
   hinge or a station); mirror symmetry; convergence to the continuum closed form for force plus couple at the
   writer's order (measured -3.388e-7, -7.10e-8, -1.95e-8, -4.66e-9 at N = 8, 16, 32, 64 for s = L/3: about second
   order); the stated lumping errors (the couple's e_C = (C_z / 2 EI) G'(l^2/4 - delta^2), zero at the stations;
   the force's at midspan; the own weight's -w L^2 l^2 / (192 EI)): right? Is "the spring carries the tributary
   average of the continuum's moment" what the shares achieve, or a different statement?
2. G15's configuration at N = 8: the writer gives 5.1488e-5 m against the continuum's 5.2287e-5 m, -1.53 percent;
   recompute it in your script (F = 60.215891 N, C = 1.6560697 N m, s = 0.250024 m, the rail's span, section and
   modulus from `designs/gantry/design.yaml` and its catalog section). Note the writer's shipped-case numbers come
   from its own worktree's design, where the payload hangs at the joint (G15 rail_y 5.22723e-5 to 5.22928e-5 m;
   safety factors G15 24.0135 to 24.0152, G16 30.294 to 30.430): plausible for the near-zero couple there?
3. `multibody_provider.cpp` was edited outside the brief's list (the writer: "only the moment's share changed:
   `add_carried_wrenches`, the C4 lag's moment rows, the work record's moment row and the quasi-static moment
   columns"): check each is the same rule as `member_loads.cpp`'s (one source of the weights, not two copies that
   can drift); the pair stays internal (the parent gets the exact opposite at the same points); the carried mass
   (M3-E7d) and the momentum form (M3-E7e) use force weights only (the couple has no mass term: right?).
4. Tests whose values changed: the C4 test's own pivot recurrence now uses the new moment share (s / (L/2) before
   the hinge and 1 beyond it became s / L: the test's recurrence must be built independently of the engine's
   code: is it, or does it now copy the engine's rule?); in the between-nodes rig and the first carriage of the
   two-carriage rig I_c went from 0.01492 to 0.035 because under the new rule 0.01492 peaks at the tip node and the
   interior-peak case it tested no longer arises: is changing the fixture's inertia legitimate (it keeps the test
   testing an interior peak) and stated in the test; does the C4 search still have a test with an interior peak
   between nodes? The state hash of fixture (c), which carries a couple, changed as expected; (a) and (b) without
   a couple are bit-identical.
5. The adapter's approximation line still says "lever rule" for the moment (the writer's open issue): what should
   it say, and is it a must-fix for this landing (a run's report states a wrong rule).
6. Invariants 4, 6 (a force without a couple bit-identical), 7; T4 (the tolerances in the row); the C++ rules.

Report: verdict (accept, accept with fixes, reject), findings with what a fix must do. Under 400 words.
