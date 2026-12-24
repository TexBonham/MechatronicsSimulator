# Review brief: M8-E1 (the rope force in a step's recorded joint reactions)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree, head and base are in the prompt (branch `wip/11-e1`, base a9d4b6c). Brief:
`docs/briefs/round-11/m8-e1.md` in `/home/user/MechatronicsSimulator-10-coord`. Spec: the rows the diff changes in `docs/spec/eng.md`, ENG-035, ENG-047, ENG-052, ENG-054, SIG-014.
"Before" is `/home/user/MechatronicsSimulator-10-v1` at a9d4b6c with a current extension; "after" the branch's own.

Scratch: `/home/user/scratch-11-e1-review/`, removed at the end by its name. No edit in any worktree, no commit, no `uv sync`, no checkout. Four cores are shared:
`-n 2`, builds through `tools/locked_build.sh` with `MECHSIM_JOBS=2` only if you must build at all; probes through the Python binding `mechsim._engine` need none. Every shell:
`export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`, `uv run --no-sync`. Call cap 45.

## Check, in this order

1. **The formula, by your own derivation.** Start from what the step solves (read it in the code, not in the brief) and derive the force each rope segment put on its two ends
   over the step: starting taut, starting slack inside the active set and ending taut, starting taut and ending slack, leaving the set. Then the reaction of
   every joint from the balance of its subtree with that force. Compare with the code term by term, the geometric stiffness and the torque of the top attachment
   included. Is there one place that states the rope's terms, or two that can drift apart?
2. **An oracle of your own**, not the writer's: in Python on `_engine`, sum over all bodies of m (a - g) against the recorded reactions at the world joints, each step, for a chain on a
   moving carriage with a payload that goes slack and is caught, one segment and eight, at 1 ms and 0.1 ms. Before: the size of the error. After: round-off.
3. **What reads the reaction.** The load cell (SIG-014), the next step's carried load (ENG-052, so the motion too), the integrity checks, the load-case file, the held step of a
   static start, the restart of a snapshot, the second-order tier. Is each fed the corrected force, once, and never a mix?
4. **Nothing else moves.** Runs without a rope: every dataset bit for bit before and after (G1, P1, A1, the four-bar). The stored digests untouched.
5. **The gantry's rope cases.** G7 yourself, before and after: criteria, the payload joint against m abs(a - g) at each tick, rated load, largest stress; then judge the writer's table for
   the others. A criterion that changed its status is a stop.
6. **Bounds.** Any tolerance, count or stored value changed in a test: is it in the spec row, and is it derived or fitted?
7. **What stays wrong**, item 5 of the brief: the weld, contacts and drag, and the damper's push for one tick. Are the writer's numbers right, and is the spec sentence no
   stronger than the code?
8. Style: C++20, no raw owning pointer, braces everywhere, no ternary, warnings as errors on MSVC too (a name that hides another, an unused parameter).

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence and the fix; what held; what you did not check. Write the full text to
`/home/user/coord-tools/review-m8-e1.md` as well.
