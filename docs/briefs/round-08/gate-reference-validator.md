# Gate: reference tier (round 8, milestone 5)

Agent: reference-validator (Sonnet). Read-only; call cap 20. W-09: the reference tier is not re-run in the cloud
container; you read CI's output on the round branch's gate head `090019d` (code of 6869547) (the coordinator gives the hash and the workflow
run ids in the prompt). Read the specs and tests from `/home/user/MechatronicsSimulator-08-coord` (the round branch;
build nothing). Scratch `/home/user/scratch-08-gate/` (create it; save logs there and grep; never print a whole log).

1. C++ engine reference tier: the `cpp` workflow's Linux jobs (g++ and clang) run `ctest -L reference` under the sanitizer
   preset. Job ids from `gh api repos/TexBonham/MechatronicsSimulator/actions/runs/<run>/jobs`, logs from
   `gh api repos/TexBonham/MechatronicsSimulator/actions/jobs/<job>/logs`. Every reference-labelled test: name, pass or
   fail, time; the two compilers' counts.
2. Python reference tier: the `python` workflow's fast and long tiers run `tests/reference`; the `python-cad` job runs
   the STEP tests with the extra. Counts (passed, xfailed, failed), time, every failure.
3. Printed values, round 8's new reference rows (say which print their closed form and measured value and which only
   assert, from the test source, with the asserted tolerance and the spec row that states it, T4): the gear pair
   (BLD-045's oracles: the two modes, the sag, the damping, the brake's hold band, the switch's crossing time); STEP
   import (DES-018's mass properties, DES-019's hulls, the L-section at rest on its hulls, BLD-044); the arm
   (`tests/reference/test_arm_references.py`: shaft torques in ACC-050's window, the gear twist, FK, the stall bounds of
   ACC-054); the tier (ENG-055's U rows, U37 now met, the smooth iteration counts; PHY-039's line formulas, which E17b
   prints; the engine's m_eff closed forms, PHY-039 (6)); the static start on an exact equilibrium (ENG-054, E17b).
4. Emulated mode: the `emulated` workflow's `renode` job on the gate head: the C++ Renode cases and `pytest -m renode`
   counts and times; CTL-022's run-twice results; CTL-015's table and pin differences; G12 emulated (its worst tick
   against 5120); the arm's A3 in both modes and FW-070's worst tick; any skip (a skip is a failure there).
5. Determinism: INV-022's stored default-tier digests on Linux-gcc and Windows-msvc (the `python` and `python-windows`
   jobs with `MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST=1`), the invariant tier's run-twice tests, ACC-045's arm run twice; any
   difference between the g++ and clang printed values for one test.

Report per the agent's format: misses first with the spec row; then one line per reference case (ID, closed form,
measured, tolerance, pass or miss) where printed; counts and times per job; what was not checkable from the logs. Under
600 words.
