# Review brief: M7-L1 (closed loops in a design file; the 32-hull limit rechecked at build)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/10-l1` at 402bbac on e65dd00:
`git -C /home/user/MechatronicsSimulator-09-s1 diff e65dd00 402bbac`. Brief of record: `docs/briefs/round-10/m7-l1.md` (in the
worktree). The writer's report is condensed in your prompt.

Use the worktree `/home/user/MechatronicsSimulator-09-s1` read-only (finished, extension built): no edits, no commits, no
`uv sync`. Probes in `/home/user/scratch-10-l1-review/`. `-n 2`; other agents share the four cores. Call cap 45. Every
shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`.

## Check, in this order

1. **The geometry** (`_closures` in `mechsim/builder/physics.py`; `closure_gaps`, `_started` in
   `mechsim/physics/native/translate.py`). Derive the child's anchor and axis from the reference configuration yourself.
   Probe with rotated placements, a world parent, a hinge about a skew axis, a spatial loop, and a prismatic joint whose
   axis is rotated: does the gap check agree with the engine's own drift at the first step? Bodies on joints with more than
   one freedom are taken at zero: is a start coordinate for one possible, and then missed?
2. **The oracles** (`tests/reference/test_four_bar.py`, `four_bar_support.py`). Derive the coupler and rocker angles, the
   rates and the position bound yourself. The writer replaced the brief's energy statement (one-signed, dissipative) by a
   derived first-order term plus a second-order remainder: check that derivation, and whether each test would fail on a
   real error (a wrong anchor by 1e-4 m, a missing row, a force applied to one body only). Is the full turn really covered
   on both sides?
3. **The refusals** (`_check_closures`, `LoopClosure`). Is each needed, and does anything the engine cannot carry get
   through: two closures on one pair, a closure that makes a rigid (overconstrained) or already closed loop, a closure on a
   free body, a payload attached to or released from a loop's body, a weld breaking in the loop, a rope or a contact in
   it? "Already joined by a joint" refuses a slider-crank variant or a parallel linkage anyone would write?
4. **The closure's force** in joint reactions, mounts, bearings, the load-case export and tier 1. The writer lists what
   does not see it in ADR 0021 and in a report line: is the list complete, and is each one said where a user reads it?
5. **Invariant 6.** A design without `closures` builds the same bytes; the schema's default hides the empty list
   (`exclude_if`): does the round trip of a design file, the design hash or the web editor see a change?
6. **Spec and ADR** (R-18): DES-056, DES-057, BLD-004, DES-020, BLD-012, BLD-022; ADR 0021 against the template and
   ADR 0003; tolerances stated as proposed; the contract files.

Run, once each: `uv run --no-sync pytest tests/unit/test_loop_closures.py tests/reference/test_four_bar.py
tests/unit/test_step_build.py tests/invariant -m "not long_run" -n 2 -q`; both cases with `uv run --no-sync mechsim run`.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-10-l1-review/review.md` and return it as your final message.
