# M4-E12b fix round 5: the two-cycle history at the correction; U19 that can fail

Review of fix rounds 3 and 4 (`docs/briefs/round-07/review-m4-e12b-fix34.md`; reviewer's probes in
`/home/user/scratch-07-e12b-review`, open `probe2.cpp` and `probe3.cpp` first): accept with fixes, no blocker, two
majors in fix round 3, minors from the review and the invariant audit. The merge, the tier's friction rows, the reuse
of the coupled factors and the U10 and U18 bounds were found right and are not to be touched.

Agent: module-writer (Opus), FRESH (the earlier E12b writers' transcripts are long; this brief is the handoff), in
the worktree `/home/user/MechatronicsSimulator-06-e12b` on `wip/06-e12b` (tip d37299c, pushed; engine built in
`debug` and `debug-sanitize`). Read first: this brief; the section "Second-order tier" of `docs/spec/eng.md` (rows U10,
U18, U19, ENG-055); `core/engine/src/generalized_alpha.cpp` lines 560 to 720 (the active-set loop and the correction)
and the function `check_unilateral`; `core/engine/tests/test_generalized_alpha_unilateral.cpp` around lines 579, 984
and 1169 to 1208. Call cap 50. One commit "M4-E12b-fix5: the two-cycle history reset at the correction; a U19 that
discriminates", no trailer, no push; author the configured identity (check `git config user.name` gives Tex Bonham).

## 1. Major M1: a false two-cycle after the correction (`generalized_alpha.cpp:640-660`)

After the position correction the active set is read again, but `earlier_set` and `have_earlier` still hold the
uncorrected history. If the corrected re-read drops the row that joined in the last pass, `next_set == earlier_set`
fires and ruling 89's hold keeps that row on its spring alone, although the corrected iteration would settle without
it. The reviewer's sweep (60 spinning plates: 0.05, 0.3, 1 kg; mu 0 and 0.5; rates up to 60 rad/s; 40607 corrected
steps): the set changed after the correction 8 times and 7 were declared two-cycles; with `have_earlier = false` set
where `correcting = true` (variant `ga_reset.cpp`): 0 two-cycles, 9 changed-set passes, at most 3 passes per step, no
negative normal force, no throw. This contradicts the spec text fix round 3 added ("a changed set continues the loop
within the same cap") and inflates `StepHealth::unilateral_two_cycles`. Fix: reset the two-cycle history at the
correction (the reviewer's one line, or an equivalent you derive and state). Rerun the reviewer's sweep once (build it
from `probe2.cpp` against your head in your own scratch `/home/user/scratch-07-e12b-fix5`) and report the counts.

## 2. Major M2: U19 cannot catch fix round 3

On U19's two fixtures the set never changes after the correction (0 of 6686 corrected steps), and with the re-read
removed (fix round 2's behaviour) the streams are bit-identical. Add the reviewer's discriminating fixture to U19
(`probe3.cpp`, plate 18): a 0.05 kg plate, half sizes 0.1, 0.05, 0.02 m; K_n 1e5 N/m, C_n 1e3 N s/m, mu 0; h 1 ms,
1 s; start height 0.134564 m, tilt 0.719775 rad about the axis (1, 0.4, 0) (normalise it), body rates (-44.1396,
6.1128, 42.9192) rad/s. Fix round 2's behaviour records a least normal force of -1.405e-2 N; the head records 0.
Assert on it: every recorded normal force at or above 0, the count of steps whose set changed after the correction
(at least 1, so the oracle exercises the code it names), and the two-cycle count after M1's fix (0 on this fixture;
check what the reviewer's sweep gives for it). Show in the report that the new assertions fail on a build with the
re-read removed and pass on the head (one build of each). Correct U19's spec cell (its "9 and 6 with more than one
pass" are ordinary active-set passes) and reword the test comment "exact: y >= 0 for every one-sided row in the
accepted set", which is false for a row held on its spring alone.

## 3. Minors

- `test_generalized_alpha_unilateral.cpp:984`: the "growth over [1, 2] s" is computed as the window's largest gap
  minus the gap at 1 s, which for a falling gap is one step's change (-6.4e-11), not the change over the window
  (-7.2e-8 at 0.05 kg). Keep the metric (it is right for the bound) and say what it is, in the comment and in U10's
  spec cell.
- U17's spec cell: the normal force moved from 5e-14 to -4.6e-15 and 1.0e-13 with no cause given; give the cause
  (the merge, or a later fix round) or re-measure.
- `test_generalized_alpha_unilateral.cpp:579`: a ternary (`free ? "Free" : "Prismatic"`): an if/else (project rule).
- `generalized_alpha.cpp` `check_unilateral` (about lines 120 to 135): add `rows.keys.size()` against
  `jacobian.rows()` to the size test, and check that the `exact_position` and `exact_velocity` indices are in range,
  so a malformed provider is `InvalidModelError`, not undefined behaviour (invariant 7); one unit test each.
- The contact-point match reach (0.05 times the geometry's bounding-box diagonal): the header comment says "a tuned
  reach, docs/spec/eng.md", but the spec states no value. State it in the spec (where the tier's contact records are
  described) with its reason, or remove the claim.

## Commands

Iterate: `tools/locked_build.sh core debug -R 'generalized_alpha|unilateral'`, `MECHSIM_JOBS=4` (K2 shares the build
lock); once at the end `tools/locked_build.sh core debug-sanitize -LE reference -R 'generalized_alpha|unilateral'`.
Before the commit: `python3 tools/traceability.py` (`--write` if lines moved), `python3 tools/check_imports.py`.

## Report

Each item with file:line; the sweep's counts after M1; U19's new numbers and the fail-on-fix-round-2 demonstration;
test counts; the commit.
