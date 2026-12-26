# M9-E3, part 2: a rope's taut set that always settles

On `wip/12-e3` from 77a184c (part 1: the snap on the applied force). From the writer's trace, whose findings stand here as given: 30 of 30 failing steps on turning bodies have exactly one set consistent by the linear end stretch e' = e0 + h n . u_1, 29 of them none by the true length; the fall at rest length is decided by round-off; with `m9-e3.md`'s rule and a dead band 29 of 400 random
rigs still fail, where flipping the transverse term with the set breaks the proof in `rope.hpp`.

Within the plan (decision 5 (A)): every step that settles today is the step it was, since the next set is a function of the last one, so a set that returns never settles today. The rules below begin at the first return and end with the step.

1. **First return.** The segments that differ between the sets of the cycle, from here the judged ones, are judged by e' against the dead band; the others as today, by the true length. A segment that begins to differ later joins them.
2. **Second return.** The judged segments' transverse term (T / d)(I - n n^T) leaves K and the applied force for the rest of the step, in the set or out of it. Then, with the damper aside, the stretches solve e' = q - h^2 W K e'_+ with one fixed W = J A^-1 J^T, A the step's matrix without the judged pulls: I + h^2 W K is a P-matrix (W positive semidefinite, K a positive diagonal), so one set
   exists and only one. Check that reading of the code before you build on it (the other segments' true lengths are outside it).
3. **Third return.** Flip only the lowest judged segment that is inconsistent, in rope and segment order (Murty's least-index rule): it ends for a P-matrix. Give the count it can take and what `iteration_cap` does to it; a cap of its own if it needs one, with the reason.
4. **The damper.** A segment that starts taut carries (k + c / h) e' - (c / h) e0: at e' = 0 a jump down, so that with a damper no set or two may exist. Say when; every rig of the trace with 20 N s runs, but look for one that does not (c large, a segment barely taut at the start). Where no set exists the run ends in an error that says so with the time, the rope and the segments, and what the user can
   do (a smaller step), not "did not settle within 50 passes".
5. **What it costs**, in `rope.hpp`'s note and ADR 0016's amendment, each with a bound derived and measured: how far short of l a segment in the set may truly end (the arc); the force left out by item 2 and the angle or energy it moves in one step; that a slack segment pulls nothing. A step settled by items 1 to 3 is an approximation (invariant 7): is there a place to report how many there were
   without a new dataset in the recording? If there is, one line of the run's report; if not, say what it would take.

Oracles: the four rigs and the 44 of your trace, 2 s at 1 ms and 0.1 ms, 400 random ones, 1 s at 1 ms: every one runs to its end or ends in item 4's error with no set existing (all sets enumerated up to 8 segments); the committed test holds the three rigs that `m9-e3.md`'s rule left, the four-bar, the load off its centre, the fall, and ten random ones, and stays under 30 s in `debug`. In every step the
balance of `test_rope_reaction.cpp`, 1e-9. Energy with no input never rises by more than the bound of item 5. Convergence with the step towards a run at 0.01 ms, at the order the row states. No shipped case reaches a first return: show it by counting (G5 to G16, the rope designs), and they are bit for bit 77a184c's.

Also, left from part 1: `debug-sanitize -LE reference` on the final code; G5, G6, G12, G15 and G16 before and after part 1 (events, statuses, `held_tension`); `long_run` tests of ropes, ACC-029 and ACC-030; the cost of the extra kinematics pass, timed on G7.

Not yours: `held_rope_lines` (`core_driver.py`) and the table's `snap` flag (INT-022), which read the law's tension: say in two sentences what each would have to read, and whether the recording has it.

Files, bounds, spec marks and the iteration command as in `m9-e3.md` ("proposed, brief M9-E3"). If the P-matrix argument fails on the code, or a rig fails without a proof that no set exists: stop, leave part 1 as it stands, report.

Report: the proof in five sentences; failing runs before and after, by rig family; the bounds with the measured worst; what is reported to the user; commands and counts, and what you did not run; commit and whether pushed.
