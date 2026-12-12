# M4-E12b2-fix: the oblique rope transition, the first-step start rule, an oracle for Part D, minors

Review of E12b2 and E12b2b (`docs/briefs/round-07/review-m4-e12b2.md`; findings in `docs/queue.md`, round 7, E12b2):
accept with fixes; Part B has a blocker; Parts A, C and D are sound in the code. The reviewer's probes are in
`/home/user/scratch-07-e12b2-review` (open `p2.cpp` to `p7.cpp`, `b3.py` and `ga_patched.cpp` first); the invariant audit
found two minors. The default tier was confirmed bit-identical by the reviewer against f37391a's engine on four
fixtures.

Agent: module-writer (Opus), FRESH (this brief is the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-e12b2` on `wip/07-e12b2` (tip c7f3789; builds present). Read first: this brief;
`docs/briefs/round-07/m4-e12b2.md` and `m4-e12b2b.md`; the tier's section of `docs/spec/eng.md` (U20 to U35, the E12b2
elements section); `core/engine/src/generalized_alpha.cpp` (about 560 to 720: the active-set loop, the class-change
start at 602 to 611, `start = start_` at about 590); `multibody_provider.cpp` (`tier_rope_classes` and
`smooth_class_changed` about 3745 to 3830, the rope rows in `unilateral_rows` about 4263 to 4288). Call cap 120; at the cap
stop with a handoff note. Commits per item group, no trailer, no push; author the configured identity (check `git config
user.name` gives Tex Bonham). The machine is shared: `MECHSIM_JOBS=2`.

## 1. Blocker B1: an oblique slack-to-taut transition blows up on the tier, silently

U23's own rope (1 kg bob, anchor 2 m up, N 8, 0.01 kg/m, EA 1e6 so axial x = 1, undamped), 1 cm slack, the bob given a
horizontal speed, 2 s at 1 ms: at 0.5 m/s the energy reaches 2.0e12 J from E_0 10.17 J with node speeds 2.3e6 m/s and no
error; at 0.05 m/s 5.9e11 J; N 6 at 0.5 m/s 4.9e11 J; 5 cm slack at 2 m/s 9.9e11 J; at h 0.25 ms a rise of 1.9e-3 J; a
damped rope (N 4, 0.05 kg/m, 2000 N s/m) 6.2e-3 J at the step after first taut. The default tier rises in none. Taut
swings, EA 1e4, 0.2 kg/m and N 1 or 2 hold. Trace (0.5 m/s): the rise starts at step 42, 27 steps after first taut;
steps 42 to 47 are class-change steps taking the start rule's `a`, the largest `a` 9.8, 4.8e4, 5.2e5 m/s^2, the tension
507, 888, 3.1e4 N, the step energy +0.019, +0.067, +84, then +1.5e8 J at step 48. Candidates (not isolated): the row
direction frozen at the start pose on a light node that turns within the step; the predictor evaluation at q_p with a
large `a`; the class-change start itself.
Required: diagnose (probe the candidates in your scratch `/home/user/scratch-07-e12b2-fix`), fix, and extend U23 with the
oblique cases (N 8, EA 1e6, 1 cm slack, horizontal 0.05 and 0.5 m/s; 5 cm slack at 2 m/s; the damped rope) under the
same bound, the rise above E_0 at most 1e-9 of E_0. If no fix holds within this round: the fallback is ADR 0017's own
rule ("until it passes, rope-transition cases stay on the default tier"): a rope segment changing class on the tier ends
the run with an error naming the rope, the segment and the time (invariant 7), taut-throughout ropes stay carried, the
spec's rows say which, and U23's oblique cases assert the error. Either way, U23's "met" in the spec stands only if the
oblique cases pass.

## 2. Major M1: the first step's efficiency re-solve reuses a stale start

The re-solve of a first step reuses `start_` (`generalized_alpha.cpp` about 590, `start = start_;`), whose a_0 was
filtered with pass 1's rest damper, so the shaft's rate is short for good: theta at step 100 is 3.8760 against
w t^2 / 2 = 3.8889 (the default tier exact). The reviewer's scratch fix (`ga_patched.cpp`: recompute the start rule when
a fresh `start_` is reused, `if (start.fresh) { start = start_rule(); }`) gives omega_100 = 77.7777777777781 against
77.7777777777778 and theta exact, a lossy hoist reversal unchanged. Apply it (or its equivalent, derived), restore U29 to
E10's own 1e-9 on the tier (withdraw the proposed closed-form bound), rerun U33's lift and U8 and update their cells. The
same reuse skipped the class-change rule on a first step whose rope classes change between `step()`'s solves: the one
fix covers both; say so.

## 3. Major M2: an oracle that can see Part D's momentum form and K term

On U35's rig the momentum form moves the midspan history by 1.85e-7 m against U35's bound 1.127e-6 m, so U35 passes
with the term absent or sign-flipped. Build D3: on a fixed-parent rig with the carriage at constant speed,
E = T (with (1/2) v^T B v) + V, less the trapezoid sum of (Q . v - (1/2) v^T B' v) dt, stays within the ADR's bias-driven
bound and falls by at least 3.5 per halving of h; size the rig so the integral of (1/2) v^T B' v is at least 100 times
the tolerance (U35's rig is far too small); show the balance fails with the `carried_momentum` seam off (one build of
each, in the report); undamped, or with the damper's work counted.

## 4. Minors

- `docs/spec/eng.md:85` (ENG-053): "a rope's drag is refused by name while the tier refuses ropes" contradicts the
  lifted refusal: replace (the invariant audit's wording: "a rope segment's drag takes the same form (Elements of brief
  M4-E12b2, Part A)"), consistent with item 1's outcome.
- U28's row: it compares two integrators in one binary, so it cannot see a default-tier change made by a diff; reword
  it (and note that the cross-commit check is done at review).
- U25 (B3): replace the "open" note with the reviewer's derivation: an undamped linear 4-segment chain under the same
  scheme and crossing measurement gives 0.850 x^2 / 8 (ratio 3.989) from the straight-line start and 1.0000 from the
  first mode shape (`b3.py`); the straight start excites the transverse modes at 44, 80 and 105 rad/s, whose own h^2
  phase drift shifts the bob's crossings. Keep the assertion at 1e-4, or start the 0.05 case in the mode shape and
  assert there too.
- Part D's refusal text (the comment above `carried_parent_fixed` and the spec): u''' = -omega^2 u' drops a 1 / (1 - r);
  the growth is r x^2 / (2 (1 - r)^2); the threshold and conclusion unchanged.
- U34's two numbers are swapped (cantilever 7.5e-17, pinned-pinned 2.4e-15); the header of
  `test_generalized_alpha_carried.cpp` says "U34 to U36".

## Commands

`MECHSIM_JOBS=2 tools/locked_build.sh core debug -R 'generalized_alpha|drag|rope|transmission|carried'`; once at the end
`tools/locked_build.sh core debug-sanitize -LE reference -R 'generalized_alpha|rope|carried'` and `tools/locked_build.sh
core debug -LE 'reference|long'`. Before each commit: `python3 tools/traceability.py`, `python3 tools/check_imports.py`.

## Report

B1's diagnosis and the fix or the fallback, with every oblique case's numbers on both tiers; M1's numbers; D3's balance
and its failure with the seam off; the minors; test counts; commits.
