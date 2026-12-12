# M4-E12b fix round 4: the round 6 head merged; oracles U10 and U18 on the owner's bounds (rulings 38, 39)

(E12b2, ropes and E10's loss on the tier, and E12c, the adapter, keep their names and follow this brief.)

The owner ruled on 2026-12-12 (`docs/queue.md`, round 6 rulings 38 and 39, and "Owner answers (2026-12-12)"):
U10's two bounds and U18's tail bound were ill-posed, and the reviewer's replacements stand. This round merges the
round 6 head into the parked branch, puts the ruled bounds into the spec and the tests, and re-measures. No engine
algorithm change is asked for; if the merge forces one, it is stated in the report with its numbers.

Agent: module-writer (Opus), fresh, in the E12b worktree `/home/user/MechatronicsSimulator-06-e12b` on `wip/06-e12b`
(tip 980607f, fix round 3, not yet reviewed; engine targets built in `debug` and `debug-sanitize` before the
merge). Read first: this brief; `docs/briefs/round-06/m4-e12b.md` and `m4-e12b-fix.md` (in the worktree); ADR 0017
on `origin/round/06-milestone-4` (accepted 2026-12-12, with the "every active row" amendment; read it there with
`git show origin/round/06-milestone-4:docs/adr/0017-second-order-integrator-tier.md`); the section "Second-order
tier" of `docs/spec/eng.md` (oracle table U1 to U19); `core/engine/src/generalized_alpha.cpp`;
`core/engine/tests/test_generalized_alpha_unilateral.cpp` (U10 and U18). Call cap 120; at the cap stop and report
with a handoff note. Commits, no trailer, no push: the merge commit, then one commit "M4-E12b-fix4: oracles U10 and
U18 on the owner's bounds (rulings 38, 39)". Author is the repository's configured identity (check
`git config user.name` gives Tex Bonham before the first commit).

## 1. Merge the round 6 head

`git fetch origin round/06-milestone-4 && git merge origin/round/06-milestone-4` (9294643, the content of main
after PR #8). The branch was cut at landing 4; landings 5 to 9 changed the engine since: E14b (contact friction
implicit at every contact point, ruling 32), E15 and E15b (the default tier's Free update: velocity transported by
the step's rotation, position moved with the end rotation and end velocity, rulings 33 and 36), E16 and E16b (the
carried couple's share), C4, P2 (step performance), X1. Resolve every conflict so that:
- the default tier is exactly the round head's: after the merge, every core test that passes on the round head
  passes unchanged, and a model run on the default tier is bit-identical to the round head (assert this on two
  fixtures the tier's tests already use, a contact case and a Free-joint case, by comparing against a build of
  the round head or a stored hash taken from it; say which);
- the tier keeps E12b and its three fix rounds (the step frame for Free joints, positions over every active row,
  the bias at the coupled end state, the set after the correction).
State in the report, per conflicted file, what each side changed and how it was resolved. Then answer, with a
probe if needed: does E14b's contact friction law reach the tier's contact rows after the merge, or does the tier
keep its own impulse friction rows (ADR 0017: unilateral elements by a backward Euler impulse)? Either can be
right; the report says which, and U7 and U14 must still pass.

After the merge, once: `tools/locked_build.sh core debug -LE 'reference|long'` (all core tests but the reference and
long labels). Then traceability: `python3 tools/traceability.py --write` if line numbers moved.

## 2. U10 on ruling 38 (spec row and test)

Replace U10's tolerance cell in `docs/spec/eng.md` and its assertions with the reviewer's statement as ruled. Both
tiers damp the rocking tail with the same element (the stick-regime friction damper against the contact's restoring
moment), so the tail's size is the landing transient's leftover rotation times that rate, and no ratio of tails is
physical. At 4.536, 0.5 and 0.05 kg:
- decay rate of the rocking tail over [1.8, 2] s within 5 percent of the default tier's on the same fixture
  (measured before the merge 0.504, 0.496, 0.507 1/s against 0.504, 0.493, 0.511); use the test's existing tail
  definition, fit the rate as the slope of log|tail| over the window, and state the fit in the test's comment;
- the tail's envelope falls monotonically over [1, 2] s (per oscillation peak, or per sample window if the tail is
  not oscillatory; say which);
- the tail below v_s / a = 2e-3 rad/s (derive the bound in the comment: the slip speed v_s over the fixture's
  lever a);
- the per-step energy rise at most 1e-9 of K_n delta^2 / 2 (kept; measured 0);
- rotation: the gap between the body's rotation and the rotation composed step by step from exp(h omega^) (the
  step's own body rates), not the vector sum of h omega. The default tier's gap against the same reference at
  most 1e-15 rad (measured 3e-18 to 4e-17: this proves the reference); the tier's gap grows by at most 1e-7 rad
  over [1, 2] s (measured 1.9e-9, 1.3e-8, 4.4e-7 rad and falling; the drift before fix round 1 was 3.8e-3 rad).

## 3. U18 on ruling 39 (spec row and test)

Option A with the fraction 1e-5. Keep U18's mean-tilt bound (theta_y over [1, 2] s below 1e-6 rad at h = 1, 0.5,
0.25 ms) and its per-step energy bound at 0.5 and 0.25 ms, and the mu 0.5 case under the same energy bound. Replace
the tail's "within a factor 2 of the default tier's at 0.25 ms" and drop the per-step energy bound at 1 ms with:
- the swing about the wall normal does not grow: at 1 ms run to 4 s and assert its envelope at 4 s at most its
  envelope at 1 s (measured 3.82e-3 and 3.02e-3 rad/s); at 0.5 and 0.25 ms keep the 2 s run and assert the
  envelope at 2 s at most that at 1 s;
- the swing's energy, E_s = I omega_s^2 / 2 with omega_s the tail's envelope and I the box's moment of inertia about
  the swing axis through the contact pivot (state axis and pivot in the comment), below 1e-5 of the contact's
  elastic scale K_n delta^2 / 2, delta the static compression of the fixture's contact, at all three step sizes.
  The reviewer measured 1.1e-6 of it at 1 ms: if your definition gives above 3e-6 at 1 ms, stop and report both
  definitions before asserting anything;
- the tail falls by at least 8 per halving of h (order at least 3; measured 3.48e-3, 2.60e-4, 2.45e-5 rad/s);
- the 1 ms per-step energy rise falls by at least 8 from 1 ms to 0.5 ms (kept; measured a factor of about 370).
The 1 ms per-step rise (1.84e-12 J against the old 1.1e-12 J bound) is reported, not asserted. The excitation
itself (the two-solve rule's residual in the landing transient) is recorded in the spec row as a known item.

## 4. Re-measure and record

Every oracle's "Engine" cell in the spec table reflects the merged head (U1 to U19; U15's wall times on this
machine, printed only). Rows whose numbers did not move say so. ENG-055 stays a strict expected failure until E12c
makes the tier selectable per run; say if any stub turned green.

## Commands

Iterate: `tools/locked_build.sh core debug -R 'generalized_alpha|unilateral'`; once at the end:
`tools/locked_build.sh core debug-sanitize -LE reference -R 'generalized_alpha|unilateral'`, with `MECHSIM_JOBS=4`.
Before the commit: `python3 tools/traceability.py`, `python3 tools/check_imports.py`. No Python test runs are needed
unless the merge touched `mechsim/`.

## Report

Merge conflicts and resolutions; the friction answer; before and after numbers for U10 (each bullet, each mass) and
U18 (each bullet, each step); the bit-identity check of the default tier; test counts of the full core run and the
sanitize run; commits made; anything left open.
