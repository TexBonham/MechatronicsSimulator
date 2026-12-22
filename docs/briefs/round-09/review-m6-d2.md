# Review brief: M6-D2 (the gate audit's findings: archived text off numpy's kernels, three build and run messages)

Narrow stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject:
`git -C /home/user/MechatronicsSimulator-09-d1 diff 3291e1d ae451ec` (three commits on `wip/09-d2`). Brief of record:
`docs/briefs/round-09/m6-d2.md`. The worktree `/home/user/MechatronicsSimulator-09-d1` is finished and its extension
built: use it read-only (no edits, commits or `uv sync`; `UV_SYSTEM_CERTS=1`, `UV_NATIVE_TLS` unset). Probes in
`/home/user/scratch-09-d2-review/`. Call cap 25.

## Check, in this order

1. **Bearing load sharing (`mechsim/integrity/checks/bearing.py`).** Derive the minimum-norm answer yourself: about the
   centroid the stiffness is block diagonal, K_jk = sum_i P(e_j x p_i) . P(e_k x p_i). Is the decoupling exact with the
   free axis projected out and for bearings whose centroid is computed in floating point? Compare with the old code
   (`git show 3291e1d:mechsim/integrity/checks/bearing.py`) on random layouts: 1, 2 and 3+ bearings, collinear,
   coincident, free axis along and across the line, scales 1e-3 to 10 m, a near-singular layout on each side of the
   1e-12 rank tolerance. The rank tolerance now compares K's eigenvalues with max(largest, n): the same cut as the
   old `rcond` on the 6 x 6 matrix? The residual's meaning unchanged? The Jacobi loop: convergence, the termination
   claim, NaN input (the `not ... <=` test), 50 sweeps.
2. **Tier mode (`mechsim/physics/native/translate.py`).** Derive a2, a1, a0 from `tier_matrix`; the single real root
   and the bisection's bracket (is there exactly one sign change on (0, 1 + max)? when three real roots exist?); the
   (0, 0) return; the decay exponent (pi / theta on the squared modulus). Compare with `eigvals` over x 1e-6 to 1e3 and
   `rho_inf` 0 to 1, both `bias_jacobian` values.
3. **The rest of item 1.** `math.atan2` mapped per row in `beam.py`: cost on a long run (G16's rows)? Is any numpy
   `@`, `dot`, `linalg`, `arctan2`, `exp`, `log`, power whose value reaches the archive left? Grep `mechsim/` yourself.
   numpy's own dispatched loops (`sin`, `cos`, `sqrt`, `sum` pairwise) in recorded values: covered by INV-023's
   `NPY_DISABLE_CPU_FEATURES` run? INV-023's whole-byte comparison: does the archive hold anything that varies by
   design (time, path)?
4. **Item 2.** The brake lines: right brakes, right masses, no line without a change. **Item 3.** `ChainError` collected
   at each call, message names the body; does it hide another `ValueError`?
5. **Item 4.** The stored Windows digests, the variable on `python-windows`, INV-022's text.
6. R-18 and T4: spec rows match the code; no tolerance changed in a test alone; traceability.

Run once: `uv run --no-sync pytest tests/unit/test_integrity_bearing.py tests/unit/test_native_tier.py
tests/unit/test_fixed_payload_change.py tests/unit/test_builder_structure.py tests/invariant/test_cpu_dispatch_digest.py
-n 2 -q`.

Verdict: accept, accept with fixes (each with file:line and why), or reject; findings by severity with evidence. Write it
to `/home/user/scratch-09-d2-review/review.md` and return it as your final message.
