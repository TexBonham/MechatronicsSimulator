# M8-R1 fix round

On resume, same worktree and branch. From the audit (Sonnet, at 7ad834b), both read again in the code by the coordinator:

1. `payload_loads` (`mechsim/integrity/inputs.py`): a payload of the run whose weld force or carrier is not in the recording gives no
   carrier, and the report then says "the run has no payload on any body". An `IntegrityError` that says the load could not be read, as
   the fixed joint's path has it; with a test.
2. `rating` after an evaluation start past the last sample, or on a run that broke off before it: the window is empty, `peak` gives 0
   and the row reads 0 kg with no flag. No row, and a note that the tool was not judged because no sample is left; with a test.
3. `ROUND_OFF` (`checks/rating.py`) is tied to INT-039's cell by no test (`docs/spec/README.md`, "Changing a tolerance"), and the flag's tests
   sit at 1e-6 either side: one test that ties it, one at the edge.
4. `run_inputs` reads the payload and the tools for every design with an `integrity.yaml`, listed `rating` or not, so an error there ends
   a run that never asked for the check. Read them only where the check is listed, or show that no design can meet the error otherwise.

From the stage review (Fable, at 7ad834b: accept with fixes; its text is `/home/user/coord-tools/review-m8-r1.md`):

5. A payload the run releases or picks up by a weld reads 3.07 % high at its first sample while it hangs at rest (2 kg reads 2.06146 kg;
   4.9 kg on a 5 kg tool is flagged). Do not count a weld's samples within its settle time, 25 / w with w the weld's own angular
   frequency (4 ms at 1 kHz, the figure the test already uses), after each hold begins and after the run's start for a weld held from t = 0.
   The constant is named and tied to INT-039's cell; the row says it, and says what is lost: a real peak inside those few milliseconds.
   Tests: a released payload at 98 % of the capacity with no `evaluate_from` gives no flag; the skip starts again at a second hold; a load
   above the capacity after the settle time is still flagged. If the settle time leaves no sample, item 2's note applies.
6. When the run reports an unresolved snatch on the rope that holds the payload (the engine's flag, omega_s h above 0.2, its first peak
   about 15 % low), the row carries a label and the line a clause; the spec row says so. A rope that holds something else adds nothing.
7. `score.py`, `range_line`: `max` over a list that starts with NaN returns NaN, so the line is missed. Any finite sample at or past the
   limit gives the line, the peak over the finite ones; a test with NaN first, last and alone.
8. The line for a motor turned past its last speed by its load while its driver is off says "the model loses the motor at any load": word it
   so that it is right for a motor that is off too (the model gives no torque there).
9. INT-039's row says what is not judged: a payload on a body fixed rigidly to the tool's body (one note names that body), a design whose
   `integrity.yaml` does not list `rating`, and, with two tools, the one without the payload, which gets no line. No code for these; they
   go to the owner at the gate. `docs/spec/int.md` only: `designs/GUIDE.md` belongs to the other two branches, the coordinator adds the
   sentence at the landing.

Not in this round: the review's F1 (15.2 kg on G7 and G9). The coordinator traced it (`/home/user/coord-tools/rope-trial/`): the engine
records a joint's reaction with the rope's force at the step's start, not the force the step applied, so a segment that starts just short
of its rest length and ends taut records a push that never acted. The motion is right. With the applied force recorded, G7's payload pulls
72.58 N at most, 8.51 kg at the factor. Nothing in the check changes for it: no rule about slack ropes here.

Rules as in the brief: stay in `/home/user/MechatronicsSimulator-09-s1` on `wip/11-r1`; spec edits in the same commit; INT-039 and SCO-033 stay
marked proposed; filtered tests while iterating, one run of the changed files' tests with the invariant tier at the end (`-n 2`), the full
tier is CI's. Commit as Tex Bonham, no trailers, push. Report: what changed per item, the numbers, what you could not do.

## One item more (2026-12-24, after 4d1b8ee)

The brief's 25 / w was the continuous weld's. At one engine step a tick, the default, the first counted sample of a payload at rest still reads
0.41 % high, so a payload of exactly the tool's capacity is flagged: the first thing a user checks. The settle time becomes the engine's own,
25 h / ln(1 + w h), h the run's engine step (backward Euler lets the critically damped weld die by 1 / (1 + w h) a step): 12.6 ms at 1 ms,
5.1 ms at 0.1 ms, 25 / w in the limit. h from the recording (`physics/steps` per tick and the tick's length), so nothing new is handed in.
Edit INT-039's cell and rule: what is lost is now a real peak in those milliseconds. Tests: a released payload of exactly the capacity, at
rest, no `evaluate_from`, is not flagged at one step a tick and at ten; one 1 % above it is, at both.
