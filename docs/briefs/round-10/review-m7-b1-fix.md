# Review brief: M7-B1's fix round (engine), and the suite command's refusals

Narrow second review, Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-10-v1`, detached at b08ef1a
(`wip/10-land6`), Python extension built from it: no edits, no commits, no `uv sync`. Diffs:

- The fix round: `git diff db7cef6 d83d933`; its brief `docs/briefs/round-10/m7-b1-fix.md`; the first review
  `/home/user/scratch-10-b1-review/review.md` with its probes.
- The coordinator's: `git show 82f4d0e 849da11 90df2c5` (audit marks, BLD-047's open masses, the suite command's refusals).

Scratch `/home/user/scratch-10-fix4-review/`. A full test run shares the machine: one pytest at a time, `-n 1`; probes `-j1`.
Call cap 35. Every shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`; Python through `uv run --no-sync`.

## Check, in this order

1. **The law, F = s max(0, K d - D s q'), on both tiers.** Derive it; probe it with your own numbers, not the tests'. The
   author says the first review's reference moved the massless part without a force when the far flank catches it, so that
   its 65 and 146 ms are the law's times and not the part's. Decide who is right, by your own reference.
2. **The approximation as stated.** After the flank lets go the law takes the part as settled at the rest; a real part
   follows with D / K. Is the statement in ENG-015, the header, the ADR amendment and the report line right, and can a user
   reading a run's report tell when it matters? Judge whether the simple law is good enough for version 1.
3. **The default tier's active set** (`MultibodyProvider::step`): opening and closing flanks within the step, lowest DOF
   first. Ends for coupled flanks, also with other unilateral rows in play (limits, contacts, friction, self-locking
   screws, loop closures)? What happens at the iteration cap: an error (invariant 7) or a silent wrong set? Determinism?
4. **The published force** equals what the body received on both tiers, substeps included; `b = 0` publishes what it did.
5. **The refusals**: a transmission with backlash on the second-order tier; a joint that is one transmission's output and
   another's shaft. Named, at load, reached from a file, right text.
6. **The two open issues the author names.** (a) A transmission's own damper can pull on a flank (ENG-043, default tier):
   how large in a case a user would build (a belt with 0.1 mm play and damping ratio 0.05 to 0.5)? (b) The second-order
   tier's contact rows use "damper only if pushing at the start", the rule that was F1: does it harm a contact with
   damping there, by a probe? For each: leave, state, or fix before the gate, with why.
7. **b = 0 is the old engine, bit for bit,** after this change to `step`.
8. **The tests changed because the law changed:** is each weaker than before, and rightly?
9. The coordinator's commits.

## Report

Accept, accept with fixes or reject, for the engine part and for the coordinator's; findings by severity with file:line,
evidence and the fix; what held; what you did not check. Full text to `/home/user/scratch-10-fix4-review/review.md` too.
