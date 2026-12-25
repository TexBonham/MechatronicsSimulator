# Review briefs of wave 1 (round 12): E2, V2, R2

One Fable review each, fresh, from the spec and the diff alone (W-02), a Sonnet audit beside it. Read-only: no edit in any worktree, no commit, no `uv sync`, no checkout. Worktree, head and base are in the prompt. Every shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`, `uv run --no-sync`, `-n 2` at most, slow commands in the background. Scratch
`/home/user/scratch-12-<brief>-review/`, removed at the end by its name. The full text also to `/home/user/coord-tools/review-m9-<brief>.md`. "Before": `/home/user/MechatronicsSimulator-10-v1` at 6df5dda with a current extension. Report: accept, accept with fixes, or reject; findings by severity with file:line, evidence and fix; what held; what you did not check.

## E2 (call cap 45)

1. The formulas, by your own derivation from the step the code solves: weld, contact (a point in and out of the set, weights, friction above and below v_s, a contact that opens), drag of a body and of a rope segment, with wind. Term by term against the code. One place per term, or two that can part?
2. An oracle of your own in Python on `mechsim._core_ext.engine`: the sum of m (a - g) over all bodies against the root joints, every step, for a machine that is caught by a weld, hits a plate, falls through air and hangs on a rope, 1 ms and 0.1 ms, before and after.
3. Who reads these forces: the load cell, the carried load of the next step, `physics/contacts/force`, a breakable fastening, the rated load and its settle time, impact, the browser. Each the applied one, once? Anything that relied on the start's?
4. What must not move: a model with none of the three, bit for bit; motion other than through ENG-052; criteria and flags of G7, G9, G15, A5, A7 by your own runs. The new digests: does the reason given account for them?
5. The spec: true as a whole, no stronger than the code; the second-order tier and the static start.

## V2 (call cap 45)

1. A design that ran and is now refused: the costly error. Every shipped design and case, the lift, the turntable, and at least twenty of your own at the edges (open values, a user's types and parts, slow-path plugins, no firmware, another firmware tree, emulated).
2. A refusal lost: each of the 54 places the writer lists: is "design alone" right, does the run still refuse it, in which words, and before anything is built?
3. The include rule in two languages: attack the corpus. A file the build takes and `validate` refuses is the costly side.
4. The property test: does it add and swap as it says; seed a rule taken out and see it fail.
5. Told once, one pass, beside an open value: with files of your own.

## R2 (call cap 35, with T2's tests if they are there)

1. `rated_load:<tool>` against the row, the report's line and a hand value; every way it cannot be read; `validate` and the run agree; sweeps; the baseline's entry.
2. The rise over a time: the definition against its spec row at 1, 0.1 and 5 ms; the first samples; a plateau; two rises; what a slow rise inside the window does. Without the field: row for row as before on every shipped case.
3. G7 and G9: is the event the catch, and is what the row says of it right? The guide's text, followed by hand.
