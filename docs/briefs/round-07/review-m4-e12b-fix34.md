# Review brief: M4-E12b fix rounds 3 and 4 (the set after the correction; the round 6 merge; the owner's bounds)

Stage review from the spec and the diff (W-02), Fable, fresh, read-mostly. Subject: `wip/06-e12b` in the worktree
`/home/user/MechatronicsSimulator-06-e12b`:
- 980607f "M4-E12b-fix3: the set after the correction; the coupled factors reused" (never reviewed; the previous
  review ended at 83c44cb, `docs/briefs/round-06/review-m4-e12b.md` and the re-reviews recorded in the round 6 queue,
  rulings 35, 38, 39);
- 238a815, the merge of the round 6 head 9294643 (the content of main) into the branch;
- d37299c "M4-E12b-fix4: oracles U10 and U18 on the owner's bounds (rulings 38, 39)".
Briefs of record: `docs/briefs/round-06/m4-e12b.md`, `m4-e12b-fix.md`, `docs/briefs/round-07/m4-e12b-fix4.md` (in the
coordinator's checkout `/home/user/MechatronicsSimulator`). ADR 0017 as accepted (with the "every active row"
amendment): read it in the coordinator's checkout. The owner's rulings: `docs/queue.md` in the coordinator's checkout,
round 6 rulings 38 and 39 and "Owner answers (2026-12-12)". The writer's report is in your prompt. The previous
reviewer's probes are in `/home/user/scratch-06-e12b-review` (`probe.cpp`, `frame.py`); the writer's bit-identity probe
is in `/tmp/claude-0/s/701120927851/scratchpad/bitid/`. Your own scratch: `/home/user/scratch-07-e12b-review`. Call cap 60.

## Check, in this order

1. Fix round 3 (980607f), unreviewed: the active set re-read after the position correction, and the coupled
   factorisation reused. When is the reuse exact, and is there a step where the set changes after the correction but
   the reused factors belong to the old set? U19 (a flat box dropped spinning, mu 0 and 0.5: every recorded normal
   force at or above 0) is the oracle; say whether it can catch a wrong reuse, and if not, probe it.
2. The merge (238a815): per conflicted file, is the resolution right? Above all: (a) the default tier must be exactly
   the round head's (the writer's probe hashes two fixtures against a build of the round head; check the probe hashes
   what matters, and run it once); (b) the tier's Free update is `step_frame_positions` from q_n, so E15's default-tier
   Free rule does not reach it: confirm nothing of E15 or E15b was needed on the tier (the tier's own fix round 1 did
   the step frame); (c) air drag refused on the tier, carried joints refused, as ADR 0017 and E12a's refusals say.
3. Friction on the tier: the writer reports the tier keeps its own backward Euler impulse friction rows, two tangents
   per point active at the step start, damper mu lambda_start / max(|u_t|, v_s) (E14b's law per point), and never
   calls `add_contact_terms`. Is that consistent with ADR 0017 ("unilateral elements by a backward Euler impulse") and
   with E14b's dissipativity argument? U7 and U14 still pass.
4. U10 and U18 against rulings 38 and 39 exactly: the decay-rate fit (slope of log|tail| over [1.8, 2] s), the
   monotone envelope, the tail bound v_s / a = 2e-3 rad/s and its derivation, the energy bound kept, the rotation
   reference composed step by step from exp(h omega^) (implemented as the exponential, not a first-order sum?), the
   default tier's gap at most 1e-15, the tier's growth over [1, 2] s at most 1e-7; U18's envelope not growing (1 ms to
   4 s), E_s below 1e-5 of K_n delta^2 / 2 with the stated I and pivot, the order-3 fall per halving, the 1 ms energy
   rise reported not asserted. Are the asserted quantities the ones the rulings name, and could any pass vacuously?
5. The writer's open items:
   - the tier's rotation gap at 0.05 kg, 2.6e-6 rad, against the earlier reviewer's 4.4e-7 rad: which composition is
     right, and does it matter for the growth bound;
   - U18 at 0.25 ms: the envelope at 2 s only 3 percent below that at 1 s; is "not growing" a meaningful assertion
     there, or does it need a longer run;
   - on the DEFAULT tier, the 0.05 kg guide fixture shows a per-step energy rise of 3.86 of K_n delta^2 / 2 (printed
     only, present before this brief). Measure where it comes from (which element, which steps), whether it is a
     default-tier defect, and whether any shipped case can hit it (the gantry after X1 has no frame-payload contact;
     G16 runs a light payload). Diagnose and size it; do not fix it.
6. Spec: the U1 to U19 engine cells match the merged head; the three changed cells (U14, U15, U17) are explained;
   ENG-055 stays a strict expected failure until E12c.

Build and run (filtered): `tools/locked_build.sh core debug -R 'generalized_alpha|unilateral'` with `MECHSIM_JOBS=4`
(K2 shares the build lock: expect waits).

## Verdict

Accept, accept with fixes, or reject, with findings by severity (blocker, major, minor) at file:line with evidence,
separating what the E12b branch must fix before it lands from what belongs to E12b2, E12c or the owner.
