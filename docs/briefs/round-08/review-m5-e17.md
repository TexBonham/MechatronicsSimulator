# Review brief: M5-E17 and M5-E17c (U37 on the tier, the stored default-tier digests, the engine's m_eff)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/08-e17` at 3cf0546, cut from
landing 2 (47a77a6); commits 50275d6 (E17) and 3cf0546 (E17c). Diff: `git -C /home/user/MechatronicsSimulator-08-e17
diff 47a77a6 3cf0546`. Briefs of record: `docs/briefs/round-08/m5-e17.md`, `m5-e17c.md`; ADR 0017 (its round 7
amendment and Open items); round 7 rulings 21 and 30 (`docs/queue.md`). The writers' reports are condensed in your
prompt. E17c's `debug-sanitize` build and ctest are still running in the background (logs in `/home/user/scratch-08-e17c/`:
`san-build2.log`, `san-ctest.log`, `san-ref.log`); read them if finished, do not start another sanitizer build.

Use the worktree `/home/user/MechatronicsSimulator-08-e17` read-only (builds in place; no edits, no commits, no
`uv sync`); do not touch `build/debug-sanitize` while the background build runs. Probes in
`/home/user/scratch-08-e17-review/`. `MECHSIM_JOBS=2`, `-n 2`. Call cap 50.

## Check, in this order

1. **U37 (ruling 21's default).** The smooth step iterated with Newton's method at the trial end (`evaluate_tangent`,
   `generalized_alpha.cpp`): what is iterated, the convergence test, the cap (`unilateral_pass_cap()`, 50), the run
   ending with `InvalidConfigError` naming the rope at the cap (invariant 7). Is the tangent the true derivative of
   the smooth class's force at the trial end (a probe: finite differences against it on one rope)? U37's measured rise
   at 1, 0.5, 0.25 ms (-4.5e-7, -1.5e-7, -4.5e-8 of E_0, at or below E_0) and the snatch (step 0 in 10 iterations at
   -2.9e-5 of E_0, step 2 ending taut to slack): rerun U37 once. Does a negative drift meet ADR 0017's elastic class
   (rise at most 1e-9 of E_0), and is a loss of 4.5e-7 of E_0 within the class's stated loss, if it states one? The other
   tier references (ACC-037, the period-halving runs, E13's rope in a wind) unchanged, with the printed iteration counts.
2. **The default tier untouched (invariant 6).** Nothing E17 changed runs on the default tier (show where the iteration
   is gated); INV-022's test (`tests/invariant/test_default_tier_digest.py`): what it hashes (G1's numeric datasets,
   P1's archive), the per-platform, per-compiler stored values, `MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST=1` in the
   `python` and `python-windows` jobs; the Windows value is not yet stored, so the first Windows CI run fails by design
   and prints the digest for the coordinator to record: is the failure message enough to do that, and does a missing
   value fail rather than skip under the variable? The one-ulp scratch check (E17c's report). INV-022's row.
3. **The engine's m_eff (ruling 30).** `MultibodyProvider::effective_mass` = 1 / lambda_max(J H^-1 J^T) at the
   shape's reference point at the build's reference pose; passed through the native adapter and the bindings as a
   number (invariant 5: nothing engine-typed crosses); the contact line now written at run time by `CoreDriver`
   (`mechsim/testing/core_driver.py`): is that the right owner, and does the line still appear where PHY-039 says? The
   closed forms (free body m; sphere off its centre of mass; pendulum bob I_pivot / L^2 along the tangent; a belt
   carriage m + J / r^2; a point on a shaft axis infinite) and G1's re-listed bodies (none flagged now: lift_carriage
   and hook 1.14662 kg, trolley and lift_motor_shaft 1.65769 kg, rail_y and y_motor_shaft 2.42258 kg, rail_x,
   x_motor_shaft and frame infinite). Is "infinite" handled without a division by zero or a NaN in the line?
4. **Spec and tests (R-18).** ENG-055's section (the iteration, the counts), PHY-039, INV-022, ENG rows touched;
   traceability; contract `CLAUDE.md` files (`core/engine`, `core/physics/native`, `mechsim/physics/native`). The ADR
   0017 sentences the writer proposes (E17c's report): do they say what was built?
5. **clang-tidy and the sanitizer.** E17c ran clang-tidy clean on three files; four more and `native_adapter.hpp`
   (outside the header filter) were pending. Run clang-tidy on the pending files from `build/debug`'s compile commands
   (not the sanitizer build). Read the sanitizer logs if they have finished.

Run, in the worktree, once each: `ctest --test-dir build/debug -R "U37|generalized|effective mass"` (find the names);
`uv run --no-sync pytest tests/invariant/test_default_tier_digest.py tests/unit/test_native_tier.py -n 2 -q` with
`MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST=1`.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-08-e17-review/review.md` and return it as your final message.
