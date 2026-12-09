# Review: M4-E11 with E11b (static start; ENG-054, PHY-038 static-start half, TST-048)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
Commits db34665 and a122a41 on `wip/06-e11` in `/home/user/MechatronicsSimulator-06-e11` (`git diff
7087346...HEAD`; the base 7087346 is the second integration head). The brief:
`/home/user/MechatronicsSimulator/docs/briefs/round-06/m4-e11.md`; the coordinator's ruling that produced E11b is
round 6 ruling 26 in `/home/user/MechatronicsSimulator/docs/queue.md` (the solve runs after the first control
tick: a held first step, the solve at the start of the second with the drives published at tick 0). Spec: rows
ENG-054, PHY-038, TST-048, ENG-047, ENG-051, ENG-056 (`docs/spec/` in the worktree). Call cap 30. Change nothing;
scratch under `/home/user/scratch-06-e11-review/`; the worktree's `debug` build and Python environment exist
(`MECHSIM_JOBS=4 tools/locked_build.sh core debug -R 'static'` re-runs the tests; `uv run ...`; do not run the
full suite; the machine is shared).

Check, with file:line and severity (blocker, major, minor):
1. The solve (`core/engine/src/static_start.cpp`). The writer's description: pseudo steps (H + s^2 K) w = s (f -
   c) at v = 0 through the provider's own constraint solve, dq = s w, which it calls Newton on K dq = r
   regularised by H / s^2; a step accepted when the potential energy falls "by the trapezoid rule" (s doubles),
   else s quarters; a 400-solve cap; converged when the residual is within 1e-9 of the largest applied force.
   Re-derive: is the converged point independent of s and of H (the regularisation must not move it); is the
   acceptance test sound for unilateral elements (a rope going taut, a limit, contact: the potential is not
   smooth there); can it stall or cycle (a rope exactly at rest length; a contact that opens and closes between
   iterates); is the iteration deterministic (no tolerance-dependent branch that differs between platforms: the
   Windows and Linux runs must give identical bits, invariant 4: look for comparisons of nearly equal energies);
   is the residual test dimensionally consistent across force and torque coordinates? What forces are in f: the
   brief lists gravity, joint springs, member node springs, compliant transmissions, ropes (taut set of ENG-047),
   limits and contact in step form, applied loads, joint drives as springs about their rests (ENG-051), a
   breakable fastening's weld (I6), carried loads on members (ENG-052: the lagged pair at statics), and E10's
   loss torque (zero at zero velocity: is that stated and true in the code)? Anything the first real step sees
   that the solve does not is a transient the static start was meant to remove: find the list by reading
   `evaluate` against the solve.
2. The error cases (invariant 7): non-convergence, and a coordinate with residual force and nothing to balance
   it (a free body under gravity) is an error naming the coordinate; a coordinate that comes to rest on a limit
   or contact is not an error and lands on the bound exactly (`==` asserted).
3. Ruling 26 as built (`MultibodyProvider::hold`, the adapter): the held first step publishes the start pose,
   zero velocities and the start state's reactions; time advances; with substeps the hold is one adapter step;
   the solve at the second step uses the drives published at tick 0; a joint with a drive declared and none
   published is solved free and named in the report line; `run_config` refuses an evaluation start earlier than
   2 h naming both fields. Is the hold really free of side effects on the carried-load lag (ENG-052 takes the
   previous step's reactions), the rope taut set, E10's records, the scheme-decay records, integrity (the tier 1
   party sees a held row: no crossing from it), the stepper model (a stepper that sees zero shaft motion for one
   tick), sensors (an encoder sees the jump from the start pose to the solved pose between rows 1 and 2: is that
   stated)? With the option off: bit identity (how is it asserted; is the `hold` path unreachable)?
4. The eight oracles of the brief and the E11b additions: each derived in its comment, each asserting the raw
   quantity; recompute two by hand (the series compliance m g / k_b + n^2 m g / K_d in the engine's ratio
   convention; the rope segment tensions). The 1e-9 tolerances in the rows (T4).
5. Records and identity: the run-configuration field, the run identity, the archive attribute, the report line;
   `mechsim/record/archive.py` and `reader.py` (outside the brief's list: minimal, and old archives still read);
   the binding addition; TST-048 as a new row with its stub converted; the PHY-038 stub left xfail for its
   integrator half: is the half that is built tested under another marker so it is not invisible?
6. The measured results the writer reports for brief X1 (not asserted): G16's lift sags 3.92e-4 m at the second
   row (belt 3.911e-4 m at about 48.5 N plus 7.96e-7 m of shaft turn); the rope's peak in the first 0.1 s is
   48.77 N against 44.529 N static, though row 2 reads 44.529 N; the x and y shafts are solved free (not
   energised at tick 0); G16 still loses 108 steps at 7.4 s. Is the 48.77 N peak a defect of the static start (a
   force the solve missed) or the case's own motion starting; say what you can tell from the code and one run
   (`uv run mechsim run designs/gantry/design.yaml test_cases/gantry/G3.yaml --set physics.static_start=true`,
   about 20 s).

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do. Under
450 words.
