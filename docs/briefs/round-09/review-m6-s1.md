# Review brief: M6-S1 (STEP hull files hashed with their unit required; a fixed payload taking a mass change; STEP values printed in CI)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/09-s1` at 9fdb791, one commit on
e790e8d: `git -C /home/user/MechatronicsSimulator-09-s1 diff e790e8d 9fdb791`. Brief of record:
`docs/briefs/round-09/m6-s1.md` (in the worktree). The writer's report is condensed in your prompt.

Use the worktree `/home/user/MechatronicsSimulator-09-s1` read-only (finished; builds in place, the cad extra synced):
no edits, no commits, no `uv sync`. Probes in `/home/user/scratch-09-s1-review/`. `MECHSIM_JOBS=2`, `-n 2`; two writers
(D1, H1) run beside you. Call cap 45.

## Check, in this order

1. **Item 2, the fixed payload's mass change** (TST-052, the adapter's `fixed_payloads` key,
   `core/physics/native/src/native_adapter.cpp`, `core_driver.py`). Derive the oracle yourself: a carrier held still,
   m_1 attached at t = 0 as a fixed child, a change to m_2 at t_c; the support reaction m_1 g before, m_2 g after (the
   writer's test reports exact values within 1e-9; does the test hold the carrier by a joint or a servo, and is "exact"
   plausible for that path?). The run before t_c bit-identical to the run without the fault? The carried inertia changes
   as the welded path does (TST-015, TST-020)? A fixed payload's change on a moving carrier (momentum: does the carrier's
   velocity jump or not, and what does the row say)? A release to 0 kg still welded-then-freed as before (ruling 24)?
   The new document key optional and absent for every shipped design, so no recording moves (INV-022's digests: run the
   digest test once with `OPENBLAS_CORETYPE=Haswell`)? C++ rules (braces, no ternaries, clang-tidy).
2. **Item 1, hulls** (DES-019, BLD-044, `obj.py`, `document.py`, `schema.py`, `physics.py` `_step_body`). The hash
   checked before the hull is read, on the exact bytes; a mismatch and an absent header each refused naming the file;
   the header the first line exactly, metres only, no rescale. The decision that the hash covers the file bytes only
   (the convex flag, seed and threshold stay design data): sound, given what BLD-044 trusts from the entry? Is there a
   path where a hull is read without the check (the facade, the viewer, an import that writes then builds)? `mechsim
   import-step` writes both; a core install without the extra still builds a STEP body (a test proves it without OCP).
3. **Item 3, CI** (`.github/workflows/python.yml` cad job, INV-020's row and test). The new step reruns the whole cad
   marker with `-rP`: is a second run needed, or would `-rsP` on the existing step do (cost, and INV-020's exact
   strings)? Each STEP test's print line: ID first, measured value and bound, greppable.
4. **Spec and tests (R-18).** DES-019, BLD-044, TST-052, INV-020 and anything else edited; traceability; the contract
   `CLAUDE.md` files (`core/physics/native`, `mechsim/design`, `mechsim/builder`, `mechsim/testing`).
5. Anything the landing will trip on: the writer did not run `debug-sanitize -LE reference`. Build and run the touched C++
   tests under it once (`cmake --preset debug-sanitize` in the worktree's own build directory, then `ctest --preset
   debug-sanitize -R payload`) if the build fits in about 10 minutes; otherwise say so.

Run, in the worktree, once each: `uv run --no-sync pytest tests/unit/test_fixed_payload_change.py tests/unit/test_step_build.py
tests/unit/test_step_import.py tests/unit/test_design_schema.py tests/invariant -n 2 -q` with `OPENBLAS_CORETYPE=Haswell`;
`uv run --no-sync pytest -m cad -n 2 -q -rP | grep -E "^(DES|BLD)-"` for the print lines.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-09-s1-review/review.md` and return it as your final message.
