# Gate: reference tier (round 7, milestone 4)

Agent: reference-validator (Sonnet). Read-only; call cap 20. W-09: the reference tier is not re-run in the cloud
container; you read CI's output on the round branch's gate head `ab1a629` (the coordinator gives the hash and the workflow
run ids in the prompt). Checkout `/home/user/MechatronicsSimulator` on `round/07-milestone-4` (read the specs and tests
there; build nothing). Scratch `/home/user/scratch-07-gate/` (create it; save logs there and grep; never print a whole log).

1. C++ engine reference tier: the `cpp` workflow's Linux jobs (g++ and clang) run `ctest -L reference` under the sanitizer
   preset. Job ids from `gh api repos/TexBonham/MechatronicsSimulator/actions/runs/<run>/jobs`, logs from
   `gh api repos/TexBonham/MechatronicsSimulator/actions/jobs/<job>/logs`. Every reference-labelled test: name, pass or
   fail, time; the two compilers' counts.
2. Python reference tier: the `python` workflow's fast and long tiers run `tests/reference`. Counts (passed, xfailed,
   failed), time, every failure.
3. Printed values: for round 7's new reference rows (the second-order tier: ENG-055's oracles U20 to U37 with E12b's
   unilateral elements and E12b2's drag, loss and carried joints; PHY-039's approximation-line formulas; ACC-037's rope
   pendulum on the tier at 1 ms, oracle 5; E13's drag references on both tiers, ENG-053) say which print their closed form
   and measured value and which only assert, from the test source, with the asserted tolerance and the spec row that
   states it (T4). The round 6 rows as before (static start ENG-054, face manifold ENG-016, E10 ENG-056, the couple's share
   ENG-052).
4. Emulated mode: the `emulated` workflow's `renode` job on the gate head: the C++ Renode cases (`ctest -L renode`) and
   `pytest -m renode` counts and times; CTL-022's run-twice results (`identical=True` lines for G1 and G2); CTL-015's
   printed table (G1 to G4, native against emulated); any skip (the job sets `MECHSIM_REQUIRE_RENODE=1`, so a skip is a
   failure).
5. Determinism: the invariant tier's run-twice test in the `python` workflow, and any difference between the g++ and
   clang printed values for one test (compiler-dependent results are a finding unless the row states them).

Report per the agent's format: misses first with the spec row; then one line per reference case (ID, closed form,
measured, tolerance, pass or miss) where printed; counts and times per job; what was not checkable from the logs. Under
600 words.
