# M8-E1, fix round

The invariant audit's three texts (ENG-047's scope, ENG-030's "start state", the two bounds in no row) are done by the coordinator in `docs/spec/eng.md` on `wip/11-land3`
(563761b), which holds your ebfb417. The stage review (`/home/user/coord-tools/review-m8-e1.md`) accepted the change; its own oracle goes to round-off. What is left:

First: `git merge --ff-only wip/11-land3` on `wip/11-e1`, so that both go on from one text. No arithmetic changes in this round; if a test shows that one must, stop and report.

1. **ENG-047's cell, the root joint (review L1).** Too wide for a load on a Free joint that starts from rest and turns within its first step: 2.3e-4 N off at 1 ms on 2 kg, 3.3e-7 N at
   0.1 ms, 7e-15 N in every later step. Find the term (the review's guess: m omega_1 x v_1, the frame's turn in a step from rest), then either test that step
   with its size or say in the cell what is left out.
2. **The push bound c e_0 / h, and "never a push" without a damper (review L2)** hold for motion along the segment. The set is read from the true end length, the force from
   the stretch along the start direction, so a cross rate u_t adds up to (k + c / h)(h u_t)^2 / (2 l). Say so in `rope.hpp` and in the "Rope chain" row, with the term, derived by you.
3. **Header comments (audit 2, review L3):** `multibody_provider.hpp:94` and `member_loads.hpp:210`: the start state but for a rope's force.
4. **Tests nobody has (review L5)**, in `test_rope_reaction.cpp`, each to the row's 1e-9: the rest length changed every step (one segment and eight); the step in which a rope snaps; a step
   of 0.1 ms; a rope beside a closed loop, beside a self-locking lead screw and beside a joint backlash. Beside a contact the balance is off by the contact's own start-of-step
   force, which is stated and stays: no test. If one of them does not hold, that is a finding, not a bound to widen.
5. The attachment's rate map is written twice, as a vector in `swing_rate` and as a matrix in `add_rope_terms`: one place, if it stays bit for bit (your tests and G1's digest, G7's
   recording).
6. **Cost (review L4):** one more kinematics pass a step in every run with a rope. Measure G9 with `tools/realtime_factor.py` before and after, three runs each, nothing else running
   beside it if you can. Above 2 %, take the velocities from the Jacobians at the cached start kinematics.

Builds: filtered `debug` while iterating, `debug-sanitize` on the rope tests alone at the end, then the extension. CI runs the rest.
