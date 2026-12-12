# Review brief: M4-E12b2 and E12b2b (drag, ropes, E10's loss and carried joints on the second-order tier)

Stage review from the spec and the diff (W-02), Fable, fresh, read-mostly. Subject: `wip/07-e12b2` in the worktree
`/home/user/MechatronicsSimulator-07-e12b2`, on f37391a (landing 2): 1df7841 (Parts A air drag and B ropes), 4736355 (Part
C E10's loss torque), c7f3789 (Part D carried joints on fixed parents). Diff: `git diff f37391a c7f3789` (17 files,
about 2050 insertions; `core/engine/`, `docs/spec/eng.md`). Briefs of record: `docs/briefs/round-07/m4-e12b2.md` and
`m4-e12b2b.md`; ADR 0017 as accepted (rows "Unilateral elements", "Coupled solve", "Rope taut set on the tier", "E10's
loss torque", "Energy oracle", "Reference oracles" 5, 7, 8); round 7 ruling 17 (`docs/queue.md`). The writers' reports
are condensed in your prompt. Your scratch: `/home/user/scratch-07-e12b2-review`. Call cap 70. Build only through the
filtered command below; the machine is shared (R2 and K3b run): `MECHSIM_JOBS=2`.

## Check, in this order

1. Invariant 6: the default tier bit-identical. The writers touched shared code: `MultibodyProvider::step` (one counter
   line), `slip_offset_` made `mutable` (the slip defect fix in `evaluate_forces`), `test_drag.cpp`'s refusal test.
   Confirm no default-tier path changes (oracle 8, U28: 1000 steps of a rope with drag, a lossy belt and a carried
   cantilever, bit-identical; check what it hashes and run it).
2. Part A (drag): the residual's exact drag at both evaluation points, the tangent with the area held in D, the
   start-of-step drag records restored by `evaluate_forces`, and the header's argument that the left-out terms cost at
   most O(h^2) in force. A2's deviation (the "a tenth of the default tier" check on position, since the default tier's
   velocity is exact for drag alone): right?
3. Part B (ropes): the classes (taut at start and end smooth with geometric stiffness in K; every other segment a
   one-sided row with ENG-047's spring alone; a segment smooth earlier in the step and slack at its end held as a row);
   ruling 17's three rule changes (a revisited set closes a cycle; an empty set is the smooth step; a class-change
   step takes the start rule's `a`, counted in `StepHealth::class_changes`): sound, and does the third keep second
   order between class changes? B1 to B5's numbers; B3's coefficient at m_r / M = 0.05 (0.855 of x^2 / 8, not derived):
   derive it if you can (the non-proportional critical axial damper is the writer's candidate), or say whether the
   assertion at 1e-4 only is enough.
4. Part C (E10's loss): the stop row with an impulse cap L h (`UnilateralRows::upper`), the box treatment in the active
   set, a cycle holding at the cap; the class change after an acting stop row; at most one re-solve per step
   (`StepHealth::efficiency_resolves`); the slip-offset defect and its fix (a force error of 2 N per rad/s against 10 N:
   also present on the default tier, or tier-only?); the tier bounds proposed for U29 to U33 (T4) with their
   derivations: leaving rest's closed form omega_k = k h w - (1 - gamma) h (w - a_0), the creep's 40 steps from the
   spectral radius 0.498, the coast, the capped case needing 1 N m. Are the derivations right, and are the proposed
   bounds no looser than the physics needs?
5. Part D (carried joints): K's rank-one term -dQ/ds (ds/dq), the continuous momentum form -B' v with its tangent in D,
   the discrete form kept out of the tier; the refusal of moving parents and its derivation (the lagged load as a
   negative damping r x^2 / (2 (1 - r)) per step, offset by backward Euler's x^2 / 2 while r < 1/2, the tier with no
   first-order loss): right? D1 and D2's numbers; D3 (energy with the carriage moving) is handed off: say what it
   must assert.
6. Spec (R-18): U20 to U35 rows, ENG-055's text and the "Not yet on the tier" paragraph; traceability; ENG-055 still a
   strict expected failure until E12c.

Build and run (filtered): `MECHSIM_JOBS=2 tools/locked_build.sh core debug -R 'generalized_alpha|drag|rope|transmission|carried'`.

## Verdict

Accept, accept with fixes, or reject, with findings by severity (blocker, major, minor) at file:line with evidence,
separating what these commits must fix (D3 included, if you judge it needed before landing) from what belongs to E12c
or the owner.
