# Review brief: M7-S1 (test runner), M7-P1 (engine speed, stepper torque), the fixes of the last review

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-10-v1`,
detached at 6c2afde (`wip/10-land5`), extension built: no edits, no commits, no `uv sync`. Diffs:

- S1: `git show 9881d6b` and `git show 0a3b5f4`; brief `docs/briefs/round-10/m7-s1.md`. Product code: matters most.
- P1: `git show 6bab9e1` and `git show c5cba4d`; brief `m7-p1.md`.
- Fixes: `git show 6c2afde`.

Your own scratch: `/home/user/scratch-10-s1p1-review/`. One pytest at a time, `-n 2`; other agents share four cores and 15 GB.
Call cap 45. Every shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`; Python through `uv run --no-sync`.

## Check, in this order

1. **S1, the brake (TST-052).** Rederive the brake's stiffness and damping, its sag, and that the switch of brakes keeps the
   hold, slip and delay state whatever the time of the change (during a delay, a slip, the tick of an engage, two changes in
   one step, a change to a very small mass, a change at t = 0). Is the switch on the right row for substeps, for party rates
   that differ and in emulated mode? Are designs without a mass change bit-identical by construction, not only by the runs?
   Is the Python slow path the right place, or does it cost a run that had none (say how much)?
2. **S1, baselines (TST-027).** Every way a suite can fail with and without `--write-baseline`: any traceback left, any
   baseline written that should not be, any error said twice or not at all?
3. **P1, LIB-022.** Rederive the pull-out method: the ramp's rate and the inertia torque's bound, what "pull-out" means at a
   constant step rate, the derived band. Are the curve points the sourced graphs' numbers? Is the claim about the last
   speed point right (no torque above a curve's last speed), and is it a defect of the model or of the test? Same for the
   half-step finding.
4. **P1, ENG-029.** Does the test time the engine alone and take the noise out honestly? Would it pass by luck or fail by
   load on a CI machine? Is any case judged that the spec row does not name, or left out without being said?
5. **The fixes.** The noise unit check (`_noise_problems`), the Hz written back, the spread in degC: right for every shipped
   type and case? Anything newly refused that was right before?
6. **Rules.** Spec edits in the same commit, proposed marks, nothing loosened, invariants 2, 3, 4 and 7.

## Report

A verdict per part (accept, accept with fixes, reject), findings by severity with file:line, evidence and the fix, what you
probed that held, what you did not check. Write the full text to `/home/user/scratch-10-s1p1-review/review.md` as well.
