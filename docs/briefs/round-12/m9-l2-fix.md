# M9-L2, fix round

On `wip/12-l2` from e5f48a8. From the stage review (`/home/user/coord-tools/review-m9-l2.md`: accept with fixes, F1 to F8 and its table of better wordings), the audit, CI, and the coordinator's own runs below. E3's second fix round runs beside this one; the join with it comes after (`m9-join.md`), not here.

**What the coordinator measured (F1's open question: is the turntable's failure at 50 and more `substeps` the machine's or the tool's?).** The tool's. T1, least torque margin and lost steps:

| Physics step | `substeps` | `enough_torque`, N m | Case |
|---|---|---|---|
| 1 ms | 1 | 0.237 | pass |
| 1 ms | 28 | 0.079 | pass |
| 1 ms | 50 | -0.029 | fail, a step lost |
| 1 ms | 280 | -0.316 | fail, 16 steps lost |
| 0.1 ms | 1 | 0.111 | pass |
| 0.1 ms | 10 | 0.093 | pass |
| 0.02 ms, 0.01 ms | 1 | 0.095, 0.093 | pass |

The stepper takes all the pulses of a controller tick at once (`signals/pins/table_driver.step`: 8 in one row, then none until the next tick; at 0.1 ms too) and renews its drive once a physics step, so within a tick it is pulled to a place half a full step away. One engine step smooths that; many follow it. An independent integration (two masses, the sine detent, the motor's damping) gives a margin of 0.04 with the pulses even, -0.02 with them in bunches. So: at the default
the margin is far too good (0.24), at the advised 28 about right, beyond that worse again and at last wrong. `rates: {physics_step: 0.1 ms}` converges, but cannot be advised to all: ten times the rows (the gantry: 70 KB each), and the arm's static start ends in an error there. The cure (a tick's pulses spread) is an engine and signal piece for the owner, not yours.

1. **F1, modes that are followed.** No "fine enough", no plain "Nothing to do". A part with damping of its own: the share, and nothing to do. One without: what stops its ringing is the time step alone, so it rings longer in truth; give it its damping if you know it (name the field a reader can write, tried on the turntable's own part type and on a shipped one; if a user's type cannot have one, say what can be done). SCO-013's sentence likewise.
2. **The driven joint.** When its ringing dies out too soon, the motor's peak torque reads too low: the line says so (turntable 0.237 against about 0.08; the lift's peak 0.19, 0.29, 0.39 N m at 1, 7, 70). When the design has a stepper and the run has more than one engine step per controller tick, one more line: a controller tick's pulses reach the motor all at once, where a real one gets them evenly, so the finer the step, the harder it jerks: steps lost at more `substeps` than a line advised may not be real. Say it in your words,
   see it on T1 at 28, 50 and 280, and that a run at the default has no such line.
3. **F2, F3, F4**: as the review says: "or more", "raise `substeps` until this line is gone", the jerk "by 15 % or more, and a slack rope may show jerks that are not real", the strike "about ..., more far from its centre". Run the snatch case at the count it advises.
4. **One rule for the advised count** (audit): no line advises above 100; SCO-013 says it for all lines, and says which lines go at the advised count and which do not.
5. **F5 and the review's table:** take its wordings, or better ones; where you keep yours, say why in the table for the owner. The words `floor`, `closure`, `tip-over`, `clearance` go or are explained; the two lines on what rides on a flexible body become one; the measure "(0.38)" that asks nothing goes from the plain text; "about 170" where you know it. `GUIDE.md` explains `substeps` in two or three sentences where it speaks of the lines: what it is, that the run takes that many times as long and the recording stays as big, which number to take when several
   lines name one, and what item 2 says of a stepper. The guide stays one page; its tests hold.
6. **F6:** the spec says for which names 240 holds. **F7:** `own_lines` returns a line of unknown wording as a plain string; the tests' samples of foreign lines come from their makers, so that a changed word at the source fails L2's own test (seed the component-mass line and see it). **F8:** "its" for several subjects; no "100 %" for less than all; the count when `substeps` is 100 or more.
7. **CI, `python-windows` on e5f48a8:** `test_run_lines.py:351` takes `min` of the folder's files, on Windows `baseline.yaml` (`[A-Z]*` matches it there). Take a case by the runner's own rule.
8. **T1 and T2, `no_lost_step`:** `at_most 0.5` passes at -16 steps. Within 0.25 of 0, as the lift's; look in `GUIDE.md` and the other designs' cases for the same mistake and name what you find.

Oracles as before: details to the letter, datasets, statuses, digests and baselines unmoved, on G1, G12, A5, the lift, the turntable. The table `m9-l2-lines.md` brought up to date: it goes to the owner.

Run: the tests of `m9-l2.md`, then `tests/unit` and `tests/invariant` without `long_run` once at the end, after the last change. `ruff format --check .`, `ruff check .`, `mypy mechsim`, `/home/user/coord-tools/section_lines.py .`, `tools/traceability.py --write` last; read what each prints. Commit as Tex Bonham without attribution lines, push `wip/12-l2`. At most 60 calls. Scratch removed at the end by its name.

Report: per item done or not, with the test's name; the new texts of items 1 to 3 as printed; commands and counts, what you did not run; commit and whether pushed.

**Corrected 2026-12-25.** The cause given above and in item 2 (the pulses of a tick in one bunch) is not what loses the steps: the writer's runs show it is the motor's pull, renewed once per physics step. Item 2 was done with the true cause.
