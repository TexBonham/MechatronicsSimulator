# M5-A2b: the A2 review's fixes (the payload's offset in the arm's oracles, the stall bound, two missing criteria)

Round 8, milestone 5. A2 (`m5-a2.md`; `wip/08-a2` at b9e66c3) wrote the arm's suite and converted ACC-044: all nine
cases pass natively. The stage review (Fable, `/home/user/scratch-08-a2-review/review.md`; read it whole, with
`probe2.py` and `probe3.py` beside it) accepts with fixes; the audit (Sonnet) found nothing. The review corrects A2's
finding c: the engine applies the gear's efficiency (the published shaft load in cruise is F / (n eta),
`transmission.hpp:28`); the arm's oracles omit the case payload's offset (the 0.1 m box hangs with its centre
d = 0.0773 m from the wrist's origin, perpendicular to link 2, BLD-036), which adds m_p g d sin(theta_1 + theta_2) to both
joint torques. Round 8 ruling 14 (coordinator, for the owner): the stepper's stall is judged as built, the drive torque
read back against the part's pull-out curve with no separate viscous subtraction (the catalog curve is taken as net;
SIG-033 the owner's to revisit). Same rule as A1 and A2: nothing under `core/`, `mechsim/` or `schemas/`. The pin
rebinding for the emulated case (review F4) is K5c's, not yours: leave `designs/arm/` pin bindings and `channels.h`
alone.

Agent: module-writer (Opus), fresh, in the existing worktree `/home/user/MechatronicsSimulator-08-a2` on `wip/08-a2`
(b9e66c3; A2's writer has finished; environment synced; `uv run --no-sync`). First `git merge --no-edit wip/08-land4`
(A1b's last round: one line a tick, FW-070's count; expected to merge cleanly), then rerun the arm's suite once to
confirm nothing moved. `-n 2`. Call cap 70; past 55 calls write a handoff note and stop at a clean commit. Commits on
`wip/08-a2`, no trailer, no push; check `git config user.name` gives Tex Bonham.

## Fixes, in order (spec first, T4: oracles and tolerances in the rows)

1. **F1, the payload's offset.** `docs/spec/acc.md` ACC-048 and ACC-054 (and any other arm row with a torque form, and
   the arm parameters row): the general form gains m_p g d sin(theta_1 + theta_2) on both joints (d from the payload box
   per BLD-036, derived in the row), or the row says the form is for a payload on the link axis and bounds the
   difference; at the extended pose the term is zero (ACC-050 unaffected; say so). Recompute ACC-048's target-pose
   torques (the review: tau_1 4.491, tau_2 1.179 N m against the row's 4.7239, 1.4118) and keep its budget an upper
   bound. `test_cases/arm/A9.yaml:8,17,18`: the header's figures as the corrected closed form gives them (the review
   recorded -3.50 N m, -0.538 rad, 0.221 N m; derive, do not copy).
2. **The stall bound (F1, ruling 14).** ACC-054's closed-form stall payload and angle without the viscous subtraction
   and with the offset term (the review: about 1.988 kg closed form; the model lifts 1.8 kg through horizontal and
   stalls at 1.9 kg). Derive the bound; if the model's threshold and the closed form still differ by more than the
   torque ripple you can derive (the review saw about 4 % at the gear's resonance), find why (which branch of the
   stepper's comparison fires, `core/signals/src/stepper.cpp:174,192`) and state the reconciled bound with its margin;
   if it cannot be reconciled in about 20 calls, state both figures and the gap in the row for the owner, and do not
   change the case's 2.5 kg.
3. **F2, the stall reference test.** `tests/reference/test_arm_references.py:216-248`: bracket the reconciled bound
   within about 5 % each side (below: no fault, above: encoder_mismatch) and assert the stall angle against the closed
   form.
4. **F3, two row clauses without a criterion.** ACC-053's "stop at the deceleration limit"
   (`test_cases/arm/A8.yaml:58-64`): a lower bound, no fault before the derived time of a stop at the deceleration
   limit (the review: 16.3 + 0.4 = 16.70 s; measured 16.736 s; derive it in the row), or steps present to then.
   ACC-051's "engage within 20 ms" (`A6.yaml:57-74`): a criterion that the motor shafts are at rest by the derived time
   (engage delay plus the stopping time under the brake), or the row states that the drop is the evidence of
   engagement (as the gantry's G9); prefer the criterion if the cases can express it.
5. **F6, ACC-044's search** (`tests/acceptance/test_arm_stubs.py:300-331`): add a file-name check and the terms
   `two[-_ ]joint`, `two[-_ ]link`, `shoulder`, `elbow` for code files (allow the one existing comment in
   `core/engine/tests/test_joints.cpp:304` by path, stated); drop `\bARM_[A-Z]` in favour of the arm's own prefixes so a
   CPU macro (`ARM_MATH_CM7`) cannot fail it.
6. **F7, nits.** `A5.yaml:11` names the reference test; FW-070's stub reason (`test_arm_stubs.py:388`) no longer says
   A2 measures it (K5c does); the sag test's docstring says why the recorded end point is not held to 2 % (the homing
   origin); `tests/CLAUDE.md:27` wrapped.

Regenerate `test_cases/arm/baseline.yaml` through the suite (`mechsim suite test_cases/arm --write-baseline`) after the
case edits.

## Run

While iterating: `uv run --no-sync pytest tests/acceptance/test_arm_stubs.py tests/reference/test_arm_references.py
-n 2 -q` and with `-m long_run`; scratch runs in `/home/user/scratch-08-a2b/`. At the end, once:
`uv run --no-sync pytest -n 2 -m "not long_run"` (A2's last fixes were not covered by a full run). Traceability
`--write`; ruff, `ruff format`, mypy.

## Report

Each fix done or not with its evidence: the corrected torques and stall bound (closed form against the model), the new
criteria and their measured values, the search's new terms, the baseline diff, test counts, commits; anything for the
owner (SIG-033, the gap if any).
