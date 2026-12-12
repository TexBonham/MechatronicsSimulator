# Review: M4-U (URDF import) with M4-F (FEA load handoff)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diffs only, never the writers'
summaries. U: the tip commit of `wip/06-u` in `/home/user/MechatronicsSimulator-06-u`; F: the tip commit of
`wip/06-f` in `/home/user/MechatronicsSimulator-06-f` (`git show HEAD` in each). Briefs:
`docs/briefs/round-06/m4-u.md`, `m4-f.md`. Spec rows: DES-021, 022, 024, 027, 037, 051 (`docs/spec/des.md`),
ACC-035 (`acc.md`), INT-032 to INT-035 with the "Load handoff" section the writer added (`int.md`), DES-034,
DES-035, BLD-019, FAC-001 and TST-034 (the CLI imports only facade modules). Call cap 30. Change nothing.

U, with file:line and severity (blocker, major, minor):
1. Frames, re-derived: URDF's joint `origin` (xyz, rpy fixed-axis: R = Rz(yaw) Ry(pitch) Rx(roll)) in the parent
   link frame; the inertial origin and the inertia tensor's axes; how `mechsim/design/urdf.py` maps them onto the
   design's placement and inertia conventions; the hand-computed rotation in the test (recompute it). An
   inertial frame rotated against the link frame: is the tensor rotated, or refused?
2. Joint types and limits (fixed, revolute, continuous, prismatic, floating, planar; mimic and unknown types
   refused by name; a revolute or prismatic joint without limits), structure errors (each named in the brief)
   and whether each has a test; name mapping collisions.
3. The oracle: `tests/fixtures/urdf/pendulum.urdf` must be hand-written, not derived by code under test; the
   neutral-model equality to 1e-12 and what the test supplies that URDF cannot carry (the writer lists gravity,
   the damping parameter, a process); the period: imported 1.1598180 s, shipped 1.1598180 s, closed form
   1.1596536 s: is the ACC-035 assertion against the shipped case's own tolerance, and is "identical to the last
   printed digit" asserted or only printed?
4. The writer's decisions: `import-urdf` is not a CLI subcommand (the CLI may import only facade modules; a
   follow-up brief adds a facade method) and runs as `python -m mechsim.design.urdf`; a `--process` flag beside
   `--material` (DES-037); mesh references kept in the result and a header comment, a link without collision
   primitives given an open geometry so the design is a draft; no gravity in URDF, the z-up default written.
   Is each stated in a row, and is any a silent behaviour?
5. Determinism of the written file; units explicit (invariant 3); nothing design-specific (invariant 2).

F:
6. INT-032 and INT-033: the export now covers joints and mounts with a world location, direction, magnitude,
   the time of each peak, force and torque peaks separately and a combined instant for mounts, the evaluation
   window, the design blob hash, errors in place of zero rows. Re-derive the cantilever oracle (root force P,
   moment P L, directions in the stated frame) and check the G15 entry count is read from the design.
7. INT-034, INT-035, DES-035: the result file's model and generated schema; the write-back through the
   round-trip YAML writer (comments and key order elsewhere preserved, idempotent, nothing written on a version
   mismatch or an unknown member); the stiffness cross-check at 1e-6; the oracle's expected `stiffness_scale` and
   `mass_scale` from the lumped chain's own discretisation (re-derive for the segment count used).
8. The writer wired `fea-import` into `mechsim/cli.py` calling integrity directly: does that break FAC-001 or
   the TST-034 invariant test (`git -C /home/user/MechatronicsSimulator-06-f grep -n "import" mechsim/cli.py`
   and the test that pins the CLI's imports)? If it does, it is a blocker for landing as is: say what the minimal
   fix is (drop the subcommand and run as a module like U, pending the facade follow-up). The writer's other open
   issues: the facade's `load_case` call passes no blob hash, evaluation start or design joints, so the
   FAC-013 output has a null blob and lists run-time payload joints; `validate` does not recognise the
   `fea_result` file kind: which of these must be fixed before landing and which belong to the facade follow-up?
9. R-18 and the tolerances the writer put in `int.md`: each derived or marked proposed.

Report: one verdict per brief (accept, accept with fixes, reject), findings in the order above, then the scope of
the facade follow-up brief in three lines. Under 500 words.
