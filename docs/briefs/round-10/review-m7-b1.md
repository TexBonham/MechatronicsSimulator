# Review brief: M7-B1 (joint backlash in the engine), and the coordinator's own last commits

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-10-v1`,
detached at 29584c1 (`wip/10-land6`), Python extension built from it: no edits, no commits, no `uv sync`. Diffs:

- B1: `git diff 6b0f7c9 2f78b8f`; brief `docs/briefs/round-10/m7-b1.md` (rules 1 to 4, oracles). Engine code: matters most.
- The coordinator's: `git show dd2ea97`, `git show cb595e5`, `git show bce26e1` (S1 and P1 review fixes), `git show 29584c1`
  (BLD-047). Small product changes no one else has looked at.

Your own scratch: `/home/user/scratch-10-b1-review/`. A full test run is going in `-10-b1`; one pytest at a time, `-n 1`, until
it ends. If you need a C++ probe, build it in your scratch folder against the worktree's sources, `-j1`. Call cap 55. Every
shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`; Python through `uv run --no-sync`.

## Check, in this order

1. **The definition.** Derive the joint with free play b yourself: drive (stiffness, damper, rest, feed-forward), friction,
   limits, passive damping, a transmission in series (its own backlash b_t, ratio, damping), which side each acts on, and
   what the recorded joint coordinate and reaction then mean. Compare with `joint_backlash.hpp` and ENG-015. Is anything
   on the wrong side of the play? Is the damper's cut at the flank stated and right in both directions of travel?
2. **Energy and convergence.** Reproduce at least the rest, crossing, reversal and energy oracles by your own numbers, on
   both tiers. Try stiff cases (omega h from 0.05 to 50), a load reversal at each step phase, a start inside the gap and
   at both flanks with the static start on and off, a gravity load against a sinusoidal drive.
3. **Interactions the author's branch could not see.** Loop closures (ADR 0021, L1's last fixes came later): a joint with
   backlash inside a closed loop, or as the closed joint. Lumped members, substeps, run-twice identity, `--set` on a
   backlash, the four-bar and arm designs with a nonzero joint backlash through `mechsim run`.
4. **b = 0 is the old engine, bit for bit,** by construction and not only by the digest.
5. **The refusals.** Each one: necessary, named, reached from a design file? Is the refusal of a brake's joint right, or is
   there a state the model does carry?
6. **The older defect the author reports.** A transmission's own backlash on the second-order tier gains energy (worst
   ratio 1.16 at omega h 0.5, 2.7 at 2). Confirm it. Recommend one: refuse it now with an error, or make its flanks
   unilateral rows as the new drive's; say what the second would take. No shipped case meets it.
7. **LIB-023's new sentence,** PHY-040, BLD-046, BLD-047, the ADR 0003 amendment: right, complete, marked proposed?
8. **The coordinator's commits.** Any way left for a suite to end without its error or with a wrong baseline; BLD-047's
   line for open overrides and missing parts.

## Report

A verdict per part (accept, accept with fixes, reject), findings by severity with file:line, evidence and the fix, what you
probed that held, what you did not check. Write the full text to `/home/user/scratch-10-b1-review/review.md` as well.
