# Review brief: landing 3 (E1's fix round, and the coordinator's own commits)

Narrow, Fable, fresh (round 7: cheaper than resuming a probe-heavy transcript), read-only. Worktree, head and extension are in the prompt. E1 and C1 were each reviewed and
accepted (`/home/user/coord-tools/review-m8-e1.md`, `review-m8-c1.md`, the latter with its re-check at the end): do not repeat them. No edit, no commit, no `uv sync`, no checkout.
Scratch `/home/user/scratch-11-land3-review/`, removed at the end by its name. `-n 2` at most, slow commands in the background or side by side. Every shell:
`export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`, `uv run --no-sync`. Call cap 25.

## Check, in this order

1. **E1's fix round**, `git diff 563761b fd3a96e`, brief `m8-e1-fix.md`. Review findings L1, L2, L3, L5 and the nit: settled or not. Of L1 the derivation: the sum of m (a - g) misses the root's
   reaction by m (R_1 - R_0) v_1 / h in the one step a Free load leaves rest. Is that the engine's (ENG-011), and is the recorded reaction the right one of the two? Of L2 the
   bound (k + c / h)(l - sqrt(l^2 - (h u_t)^2)): derive it, sign and case (starting slack, starting taut) included. `SwingMap`: the two forms agree, and the matrix is unchanged bit for bit.
2. **The new tests** hold what their names say: would each fail if the correction were left out of its case (loop, lock, backlash, snap, winch)? One probe of your own, on the binding.
3. **The spec text** of ENG-047, ENG-030 and the "Rope chain" row after both rounds, read as one: true, no stronger than the code, each new clause marked proposed.
4. **The coordinator's commits**, which no one has read: 0f72393 (a run's copy of its firmware compared with the build's bytes and written again; "cannot be read"), 563761b (spec), 054d759 and
   0327072 (the gantry's baseline and its note in `test_cases/gantry/README.md`). For the baseline: G15's six values from a run of your own, one other case unchanged; the README's sentences true.
5. **The two pieces together.** A design with parts, firmware and a rope of its own: `validate`, `run`, replay; the archive holds what ran.

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence and the fix; what held; what you did not check. Write it to `/home/user/coord-tools/review-land3.md` as well.
