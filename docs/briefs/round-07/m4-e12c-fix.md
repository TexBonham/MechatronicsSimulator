# M4-E12c fix: the E12c review's fixes, and landing 6 merged into the branch

Round 7. E12c (aef95b8, cb8e4eb on `wip/07-e12c`) made the second-order tier selectable per run. The stage review
(`review-m4-e12c.md`, Fable) accepts with fixes: one blocker (the `debug-sanitize` preset does not build), a wrong test
citation, behaviour stated in the spec with no test, weak tests and stale text. The physics, the formulas (re-derived
independently), the bit identity against the parent and G12's refusal (a real limit of the tier: rail_y carries the
trolley and travels on rail_x) all check out. The invariant audit (Sonnet) found two minors, items 7 and 8 below.

Agent: module-writer (Opus), fresh, in the existing worktree `/home/user/MechatronicsSimulator-07-e12c` on `wip/07-e12c`
(cb8e4eb; E12c's writer is finished). Read first: this brief; ADR 0017; `docs/spec/phy.md` (PHY-038, PHY-039),
`docs/spec/tst.md` (TST-051), `docs/spec/eng.md` (ENG-055); `core/physics/native/CLAUDE.md`; the files named per item.
Call cap 80; at the cap stop with a handoff note. Commits, no trailer, no push; author the configured identity (check
`git config user.name` gives Tex Bonham). `MECHSIM_JOBS=2`, `-n 2`; C++ builds through `tools/locked_build.sh` (the lock is
shared; a queued build waits).

## Part 0: merge the round head first

`git merge --no-ff origin/round/07-milestone-4` (landing 6, 20bb7ef or later: R2 to R2d added the run configuration's
`controller.renode` fields and the emulated-mode archive fields). Expected conflicts: `mechsim/testing/driver.py` and
`mechsim/testing/runner.py` (adjacent `RunConfig` and `RunMetadata` fields: keep both sides' fields), `docs/spec/
traceability.md` (take either side and regenerate: `python3 tools/traceability.py --write`); regenerate
`schemas/test_case.json` from the model even where it auto-merges. Commit the merge alone, then run
`uv run pytest -n 2 tests/unit/test_runner.py tests/unit/test_test_case_schema.py tests/unit/test_native_tier.py -q`.

## Items

1. Blocker: `core/engine/tests/test_generalized_alpha.cpp:807` (`Eigen::VectorXd q = free_provider.neutral_positions();`)
   trips clang-tidy's `misc-const-correctness` under `debug-sanitize`; make it `const`, then run the sanitizer build in
   full for the engine and adapter tests: `MECHSIM_JOBS=2 tools/locked_build.sh core debug-sanitize -R
   'native|generalized|ENG-055|drag'` (ninja stopped at that line, so the other engine test objects were not checked by
   tidy: fix whatever else it reports the same way).
2. `docs/spec/phy.md:68`: PHY-039 cites `tests/unit/test_native_tier_lines.py`; the file is `tests/unit/test_native_tier.py`.
3. Tests for behaviour the spec states (R-18); each worked in the reviewer's probes (`/home/user/scratch-07-e12c-review`:
   `refuse.py`, `extras.py`, `g12.py`), nothing in the suite catches a regression:
   a. the gravity-mode refusal at load (PHY-039 (3), `native_adapter.cpp:1066-1076`): the example pendulum at a rate
      giving x_b above the bound is refused naming omega_b, x_b and the bound, one giving x_b below it loads, and backward
      Euler loads at both (the reviewer: 9 Hz loads at x_b 0.603, 8 Hz refused at 0.678);
   b. the joint-spring extras on the tier (PHY-038, `native_adapter.cpp:311-323`, `394-409`): a slider on a spring,
      `set_spring_stiffness` mid-run changes the period to the new stiffness's within x^2/8, `set_spring_offset` moves
      the mean (the reviewer: 2 kg, 200 to 800 N/m, 1 ms, period +5.1e-5 against x^2/8 = 5.0e-5);
   c. a carried joint on a moving parent refused at load through the adapter (PHY-038; today only the engine test at
      `test_generalized_alpha.cpp:336`): a small design or the gantry G12 itself, the message naming the member and body;
   d. the bias line's velocity part (`largest_rate`, `keep_tier`) through the adapter, not only `tier_lines` on hand-made
      tuples.
4. Weak tests: `tests/unit/test_native_tier.py:122-127` asserts the message of the `--set` refusal and covers
   `physics.rho_inf` too; `test_the_contact_lines_follow_the_tier` asserts at 1 ms unconditionally (no `if` around the
   assertion); `test_a_run_without_the_fields_is_the_stated_default_bit_for_bit`'s docstring states that it compares two
   runs of the new code and that the comparison against the parent build was made by hand (E12c and its review: G1's 94
   datasets and P1's 47 identical).
5. Stale text: `core/engine/src/generalized_alpha.cpp:466`, the refusal's "(E12b2)" (it reaches the G12 error) becomes
   the ADR 0017 row it applies; `mechsim/physics/native/translate.py:642-646`, the rope snatch line (ruling 22's backward
   Euler figure) is not written on the tier, where a slack-to-taut transition ends the run (assert it absent on the tier,
   present on the default tier).
6. Round 7 ruling 30 (planned default): the default tier's contact activation line stays as built in milestone 4 (each
   body's own mass for m_eff, stated in the line); the engine's m_eff, 1/lambda_max(J H^-1 J^T) at the shape's reference
   point, is milestone 5's. Add one clause to PHY-039 saying the line's mass is the body's own and over- or under-states
   m_eff; no code change.
7. Audit minor: pin the bias bound's two copies equal in a test (`native_adapter.cpp:444` `tier_bias_refusal` against
   `translate.tier_bias_bound`, through the binding or a parsed constant).
8. Audit minor and round 7 ruling 31 (planned default): TST-051 states that the run id deliberately carries no tier,
   as for `substeps` and `static_start`: the tier is in `RunIdentity` and the archive's root attributes, and two tiers of
   one case id written to one folder overwrite each other.

## Run

Filtered runs while iterating; at the end, once each: the sanitizer command in item 1; `uv run pytest -n 2 -m "not
long_run" -q` (the whole non-long suite); ACC-037 and the two bit-identity long tests; ruff, `ruff format --check`, mypy
(`uv run --no-sync mypy`), `python3 tools/check_imports.py`, `python3 tools/traceability.py`.

## Report

Part 0's conflicts and how each was resolved; each item done with its evidence (the new tests failing on a mutation
where cheap); the sanitizer result; test counts; commits.
