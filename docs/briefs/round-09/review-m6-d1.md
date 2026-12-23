# Review brief: M6-D1 (the lumped chain's solves in the core; recordings independent of the CPU, INV-023)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/09-d1` at 6963873, two commits on
e790e8d: `git -C /home/user/MechatronicsSimulator-09-d1 diff e790e8d 6963873`. Brief of record:
`docs/briefs/round-09/m6-d1.md`. The writer's report is condensed in your prompt.

Use the worktree `/home/user/MechatronicsSimulator-09-d1` read-only (finished; the extension built in place, debug built;
a `debug-sanitize` build may still be running there: leave it): no edits, no commits, no `uv sync`. Probes in
`/home/user/scratch-09-d1-review/`. `MECHSIM_JOBS=2`, `-n 2`; other writers run beside you. Call cap 45.

## Check, in this order

1. **The solver** (`core/structure/src/constrained.cpp`). Derive both results yourself: influence^T theta for K theta =
   load a on the null space of the constraint rows; the lowest lambda of K x = lambda M x there, as 1 / the largest mu of
   M x = mu K x through L^-1 M L^-T with K = L L^T. The two-pass solve and transpose: does it give L^-1 M L^-T? The
   mechanism test (eigenvalues against size * eps * max) against numpy's `matrix_rank` rule it replaces: same verdict for
   every support pair the builder reaches? A stiffness that is not positive definite returns 0.0: which chains reach
   it, and did the old code return the same? `HouseholderQR` without pivoting on the constraint rows: what happens with
   linearly dependent constraints (can the builder make them?), and with `rows >= count` returning a 0-column basis
   (a deflection of 0: right, or an error the old code raised)? Check each against scipy on random chains, 1e-12.
2. **No runtime dispatch.** The writer claims Eigen at the baseline instruction set, coefficient-based products and
   vector solves only. Does any path still reach a dispatched library (Eigen with BLAS or LAPACK enabled, an OpenMP
   build, glibc `memcpy` aside)? `math.sqrt` is exact. Do the Windows and clang builds use the same path? Is the matrix
   assembly in Python free of dispatched reductions (`np.vstack`, `sum`, `@`, `np.outer`)?
3. **INV-023's test** (`tests/invariant/test_cpu_dispatch_digest.py`). Does each setting really apply (the child reports
   its kernel and features; numpy 2.5 ignores the names AVX512F and AVX2)? Would it catch a new `@` in the build path?
   Its run time, and on which CI jobs. The writer shows it failing on the old `structure.py`: repeat that in a scratch
   copy if cheap.
4. **What is left: libm.** The writer found that glibc picks FMA variants of its own functions by CPU: masking FMA or
   AVX2 moves A3's digest, not G1's or P1's. INV-023 states it as not covered. Is the statement right and complete
   (which functions, `sin`, `cos`, `atan2`, `exp`, `pow`, from the C++ core or from Python; the MSVC runtime, the likely
   cause of round 8's two Windows digests)? What does it mean for invariant 4 and Decisions row 55 ("one platform and
   build"), and what would closing it take? Say whether it blocks this landing. It goes to the owner either way.
5. **Closed forms and results.** BLD-019's and BLD-040's reference tests unchanged and within their tolerances; the neutral
   JSON's largest change 7.1e-13, called the old value's own error: confirm on the 50 Hz member. No acceptance baseline
   moves (`test_cases/*/baseline.yaml`). INV-022's new Linux digest is stored with its reason; the Windows line and
   the workflow tie read right.
6. **Contract and boundary.** The builder now needs the compiled extension to solve a chain (`_core()` imported on first
   use, `CoreNotBuiltError` without it): which commands worked without the extension before and no longer do (validate,
   import, replay, score)? `tools/check_imports.py` allows `mechsim.builder` to reach `mechsim._core`: by rule or by a gap
   (the import is through `importlib`, which a static check does not see)? Invariant 5: plain arrays only.
7. **Spec, contract files, C++ rules (R-18).** BLD-019, INV-022, INV-023; `core/structure/CLAUDE.md`; `core/bindings` and
   `mechsim/builder` `CLAUDE.md`; braces, no ternaries, clang-tidy; the library's tests in ctest under both presets.
8. Anything the landing will trip on. It merges onto landing 2 (`wip/09-land2`); only `traceability.md` conflicts.

Run, in the worktree, once each: `ctest --preset debug -R "^structure\."`; `uv run --no-sync pytest
tests/invariant/test_cpu_dispatch_digest.py tests/invariant/test_default_tier_digest.py -n 2 -q`; `uv run --no-sync pytest
tests/unit/test_builder_structure.py tests/reference -k "lumped or beam or calibrat or member" -n 2 -q`.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-09-d1-review/review.md` and return it as your final message.
