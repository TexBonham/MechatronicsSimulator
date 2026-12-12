# Gate: reference tier (round 6)

Agent: reference-validator (Sonnet). Read-only; call cap 20. W-09: the reference tier is not re-run in the cloud
container; you read CI's output on the round branch's gate head `<HEAD>` (the coordinator gives the hash and the
workflow run ids in the prompt). Checkout `/home/user/MechatronicsSimulator` on `round/06-milestone-4` (read the
specs and tests there; build nothing).

1. C++ engine reference tier: the `cpp` workflow's Linux jobs (g++ and clang) run `ctest -L reference` under the
   sanitizer preset. Fetch their logs: `gh api repos/TexBonham/MechatronicsSimulator/actions/runs/<run>/jobs` for
   the job ids, then `gh api repos/TexBonham/MechatronicsSimulator/actions/jobs/<job>/logs` (save to
   `/home/user/scratch-06-gate/`, create it, and grep there; never print a whole log). Every reference-labelled test:
   name, pass or fail, time; the two compilers' counts.
2. Python reference tier: the `python` workflow's fast and long tiers run `tests/reference`. From their logs: the
   counts (passed, xfailed, failed), the time, every failure.
3. Printed values: where a reference test prints its closed form and measured value (round 5's BLD-015 to 019,
   LIB-032, the chain statics, the rope pendulum, the damping cases), list them; for round 6's new reference rows
   (static start ENG-054, air drag ENG-053, the face-contact manifold ENG-016, the second-order tier where it is on
   the round branch, E10's efficiency loss ENG-056, the carried couple's share ENG-052 after E16) say which print
   and which only assert, from the test source, with the asserted tolerance and the spec row that states it (T4).
4. Determinism: the invariant tier's run-twice test result in the `python` workflow, and any difference between
   the g++ and clang printed values for one test (compiler-dependent results are a finding unless the row states
   them, as ENG-016's EPA cap does).

Report per the agent's format: misses first with the spec row; then one line per reference case (ID, closed form,
measured, tolerance, pass or miss) where printed; counts and times per job; what was not checkable from the logs.
Under 600 words.
