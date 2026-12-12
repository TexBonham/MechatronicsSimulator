# Review: M4-E15 (a consistent Free-joint update on the default tier)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only, never the writer's summary.
Commit 717bc2f on `wip/06-e15` in `/home/user/MechatronicsSimulator-06-e15` (`git show --stat HEAD`; base e251951,
the fourth integration head before the static start's last commits). The brief: `docs/briefs/round-06/m4-e15.md`
(in the worktree). Spec: the Free joint's row, ENG-003's note and the "Second-order tier" section's paragraph on
the default tier's free body as edited (`docs/spec/eng.md`), round 6 rulings 29 and 33 in
`/home/user/MechatronicsSimulator/docs/queue.md`. Call cap 30. Change nothing; scratch under
`/home/user/scratch-06-e15-review/`. Builds exist in the worktree (`debug`, `debug-sanitize`); re-run with `ctest
--preset debug -R 'free_joint|joints|integrator|energy'` from the worktree; do not start a full build. The
writer's before and after runs of the shipped cases are in `/home/user/scratch-06-e15/before/` and `after/`.

This brief changes the default tier's results on purpose for every model with a moving Free body (the one
exception this round to "the default tier stays bit-identical"). Check, with file:line and severity (blocker,
major, minor):
1. The split of the bias. The writer: for a body, V x* I V = [omega x I_c omega + m c x (omega x v_c); m omega x
   v_c]; the first term is the gyroscopic torque and stays explicit; the rest is a force m omega x v_c at the
   com, which is the frame transport; exact for any com offset c. Re-derive it in the engine's spatial
   convention (body twist at the joint origin, com at offset c) and confirm that what the code removes from the
   bias is exactly the transport and nothing physical.
2. Where the transport enters. The writer: `solve_constraints` takes the transport back out of the solved
   velocity (S^-1 h c_t), solves the constraint rows in the start frame, then rotates the com velocity v_c <-
   exp(-omega^ h) v_c; the position is then p_c + h R_{n+1} v_c; rotating after the solve, because rotating first
   would turn the start frame's impulse into the end frame (an error of h omega x g per step under gravity).
   Check: (a) which omega is used for the rotation (start or end rate) and that R_{n+1} is built with the same
   one, so that R_{n+1} v' = R_n v exactly with forces off; (b) the "S^-1 h c_t taken back out": the implicit
   solve (H + h D + h^2 K) dv = h (f - c) - h^2 K v included the transport force in c; subtracting its solved
   effect afterwards is exact only by linearity: is it, with unilateral rows and the E10 re-solve in the same
   step (the transport removed once, at the right pass)? It costs one extra LU per step while a Free body moves
   (the writer's open issue): is that LU of the same matrix already factorised (a re-solve, not a
   re-factorisation), and should the transport instead never enter c (cheaper and exact)? (c) contact and rope
   rows: their Jacobians are formed at the start state; the impulse they give is in the start frame; after the
   rotation the velocity is in the end frame: consistent for the next step's contact evaluation? (d) joint
   outputs and recorded reactions (the Free joint's reaction, payload forces, rope tensions): do they see the
   transport term's removal (a recorded force that used to include m omega x v_c)?
3. The oracles: recompute two independently in a short script of your own (a free body spinning at 19.4 rad/s
   moving at 0.97 m/s: straight and constant speed to round-off; the rolling sphere: normal force m g cos a and
   acceleration (5/7) g sin a: the writer reports errors of 1.4e-5 and -0.05 percent against 21.8 times and +36
   percent before: "21.8 times" contradicts the 28 N against 9.2 N of the brief's defect statement: which
   fixture, and is the before number real?). Oracle 6 (Free bob against Planar bob: 1.3e-14 and 1.9e-11 apart
   after; 4.8e-7 and 7.0e-4 before). Oracle 7's values identical before and after (peak tension 9.906592749803
   N, ACC-037's period and amplitude): plausible that a rope-hung payload's references do not move at all in the
   printed digits? Oracle 8: the hashes for fixtures without a moving Free body equal the parent's.
4. The failing test the writer left: `test_contact_manifold.cpp:1147` ("a box tumbling to rest on a plane and on
   a box never gains energy", from brief E14b). The writer's account: the test's energy measure counts a
   corner's spring energy (1/2) K d^2 at the step the corner enters, before any force has acted, so whether it
   passes depends on where the impact falls within a step; moving the start height by 0.2 to 0.8 mm makes the
   parent engine fail the same assertion (a rise of 3.8e-2 J) and this commit pass at 0.8 and 1.0 mm. Verify
   that account (is the rise the entry step's (1/2) K d^2 with d up to v h: for K_n 1e5 N/m and v about 1 m/s
   that is 5e-2 J, the right size), and specify the correct oracle: the energy balance must count the contact's
   elastic energy consistently (compare at steps after the first force has acted, or bound the rise by the
   entry energy (1/2) K (v_n h)^2 per newly entered point, or measure only the mechanical energy plus the work
   done by contact forces), so that it is a statement about the engine, not about phase. Is there a real energy
   gain hiding behind it (the implicit penalty spring at entry: backward Euler on a spring that switches on
   mid-step: can the scheme itself gain up to that much, and does ruling 66's oracle elsewhere cover it)?
5. The writer edited `test_reference_second_order.cpp:770` (E12a2's test of the default tier's free-body speed
   growth (1 + x^2)^(N/2), now constant speed to 1e-12): right, and the spec section's "for the record"
   paragraph rewritten to match (the G16 light-payload anomaly's explanation becomes history)?
6. The angular part, left as it is: the rotational energy rises by exactly (1/2) h^2 g^T I^-1 g per step (g the
   gyroscopic torque), 1.25 percent over 1 s for the test's tumbling body: stated in the row as a known
   first-order behaviour with that formula? Is 1.25 percent per second on a tumbling body acceptable to leave
   (it is the explicit gyroscopic term; the tier is the remedy), or does it need its own follow-up?
7. Shipped cases: statuses unchanged, G3 byte-identical, criteria moving in the sixth to ninth digit (G12's
   swing 0.0127934 to 0.0127939 rad): spot-check two numbers from the archives in the scratch folders.
8. Invariants 4 and 7; T4; the C++ rules; the statement for brief E12b that the tier's Free update is already
   consistent ("the tier's Free velocity and SE(3) position update are expressed in the same frame, so this
   defect is not present there"): the E12b review found the opposite inside the coupled solve (ruling 35): say
   which statement the spec should carry.

Report: verdict (accept, accept with fixes, reject), findings in the order above with what a fix must do. Under
450 words.
