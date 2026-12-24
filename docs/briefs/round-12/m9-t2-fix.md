# M9-T2, fix round

On `wip/12-t2` from 2ba7499. From the invariant audit (items 1 to 5) and the stage review (`/home/user/coord-tools/review-m9-t2.md`, the rest).

1. **ACC-055 lacks the bounds of the turntable's own criteria** (audit 1, T4): 1.7944 rad within 0.5 deg, minimum -0.4 rad, missed steps 0.5, torque margin 0 (`cases/T1.yaml:14`, `emulated/T2.yaml:14`). Into the row, each with where it comes from (1.7944 = 10664 pulses less 0.3 rad); what is the reviewer's choice is called that, not derived after the fact.
2. **The home angle's whole-step equality** is held at 1e-9 relative (`test_user_machine.py:128`): the row says so (audit 2).
3. **Named constants** for the tolerances of both machines (audit 3; the owner wants them changeable), each naming its row.
4. **"Two pins swapped"** exchanges the order of two binding lines, each signal keeping its pin (audit 4). Swap the pins (PJ0 and PJ1); the reordered lines may stay as a case of their own if `validate` should tell them, with the row saying which is which.
5. **`RENODE_MARKED`** (`tests/invariant/test_inv_stubs.py:16`, yours for this round) gets the new `renode` test, and INV-020's row its clause: without it a dropped marker is noticed by nothing (audit 5).

`tests/CLAUDE.md` (audit 6) is the coordinator's, at the landing.
