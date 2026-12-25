# M9-T2, fix round

On `wip/12-t2` from 2ba7499. From the invariant audit (items 1 to 5) and the stage review (`/home/user/coord-tools/review-m9-t2.md`, the rest).

1. **ACC-055 lacks the bounds of the turntable's own criteria** (audit 1, T4): 1.7944 rad within 0.5 deg, minimum -0.4 rad, missed steps 0.5, torque margin 0 (`cases/T1.yaml:14`, `emulated/T2.yaml:14`). Into the row, each with where it comes from (1.7944 = 10664 pulses less 0.3 rad); what is the reviewer's choice is called that, not derived after the fact.
2. **The home angle's whole-step equality** is held at 1e-9 relative (`test_user_machine.py:128`): the row says so (audit 2).
3. **Named constants** for the tolerances of both machines (audit 3; the owner wants them changeable), each naming its row.
4. **"Two pins swapped"** exchanges the order of two binding lines, each signal keeping its pin (audit 4). Swap the pins (PJ0 and PJ1); the reordered lines may stay as a case of their own if `validate` should tell them, with the row saying which is which.
5. **`RENODE_MARKED`** (`tests/invariant/test_inv_stubs.py:16`, yours for this round) gets the new `renode` test, and INV-020's row its clause: without it a dropped marker is noticed by nothing (audit 5).
6. **The homing step is not held** (review M1, `test_user_machine.py:126`): with 5 pulses a tick in the C the test passes; the 4 is a divisor on both sides. Read the pin series per tick: with the direction low every tick sends 4, with it high 8 until 10664 are out (both constants stated in the test as the firmware's, not read from the recording); the window
   (381 to 383) stands on the count of homing ticks. The seeded 5 has to fail.
7. **The largest torque** (review M2) is Newton's law on a sample the run chose. Assert its instant against the pin series (the tick in which the direction turns, by the firmware's constants), and say in the row that the torque is the shaft's, net of the motor's own drag, and that the instant's accelerations are the run's. A value free of the run (the
   reviewer names an impulse balance over the turn) only if it comes out in a few lines with a derived bound; else say that size is not held, with the two seeds that pass (gearbox stiffness, motor drag).
8. **"Stops at the missing name"** (review M3, `test_user_copies.py:180`) is tried on the first case only: one case per part a test names, so that `rope_1_16in_7x19_304` and `stepperonline_23hs22_2804s` are in it.
9. **A mistake's words on one line** (L1): matched on the line that names the mistaken file, not in the whole answer.
10. **A docstring without the pattern, or a module's or class's mark** (L4): a reference test that cites LIB-021 and is not found by `references()` fails a test that names it, and does not stop the file from loading.
11. **Texts:** the window is three steps wide and does not see a sensor's resolution (L3); line 36's comment is untrue of the rope (L5); `fastener_grade`'s parts keep their names, in the row (L5); ACC-055's and LIB-008's long sentences split into value, bound, reason (L7). LIB-008 says of `rope`, `flexible_beam` and `stepper_behavioral` that their closed form is taken from the copy's
    own data, so that only the missing name shows the copy ran.

Not taken: L6 (bites nothing), L9 unless it is one line.

`tests/CLAUDE.md` (audit 6) is the coordinator's, at the landing.

Seeds go in as tests where they are cheap (a copy of the C with 5 a tick), else in the report. Run: `tests/acceptance/test_user_machine.py` with `renode`, `tests/reference/test_user_copies.py`, `tests/unit/test_library_user_copies.py`, `tests/invariant` without `long_run`, `ruff`, `mypy`. The fast tier's growth stays under 40 s.

Report per item: done or not, the test's name, the seed that now fails; times; commands and counts, and what you did not run; commit and whether pushed.
