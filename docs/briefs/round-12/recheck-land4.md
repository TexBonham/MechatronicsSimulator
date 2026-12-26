# Narrow re-check before landing 4: E3's second fix round, L2's fix round, and the two joined

One fresh Fable on `wip/12-land4`, worktree `/home/user/MechatronicsSimulator-10-land` (its extension is current; the head is in the prompt). Read-only, the general rules of `review-wave1.md`. The reviews before this one: `/home/user/coord-tools/review-m9-e3-recheck.md` (F1 to F9), `/home/user/coord-tools/review-m9-l2.md` (F1 to F8); the fix briefs: `m9-e3-fix2.md`, `m9-l2-fix.md` (with its correction at the end), `m9-join.md`. Not repeated: what those found to hold. "Before" E3: `/home/user/MechatronicsSimulator-10-b1` (5c159d1).

**E3** (`git diff 23b3997..7229132`)

1. The energy the share is a share of (`rope.hpp`, "Energy from nothing"; `rope_end_mass`, `rope_motion_energy`, `weigh_ropes`): your own derivation, then an oracle of your own on at least three kinds, one with a body that turns under gravity and an attachment off its center in all three axes. The loss split between ropes by their pull: does the sum hold on bodies that turn, and on a rope from a body to itself or to its own parent?
2. The first re-check's F1 again with rigs of your own: a light rope on a heavy body that turns, translates, or both (at least 40 at 1 ms): the worst gain in one step of a run that passes without a line, against the rope's own energy. And the other side: sound rigs that now end or have a line because E is small (a load that hangs at rest under a moving trolley, a swing at its turning point, a rope between two bodies that move as one, a light bracket on a hinge). A run that passed on 5c159d1 is what it was, bit for bit, and ends nowhere earlier.
3. The rows and texts of the change: true, and no stronger than what you found.

**L2** (`git diff e5f48a8..7ad28c1`)

4. Each finding F1 to F8: closed? The new sentences by runs of your own where a number or an advice is new: the turntable at 1, 28, 50, 280 and with a damped gear; "the peak torque reads too low" on one more machine than the turntable and the lift; the stepper's line where the gear is damped (none) and at the default (none).
5. The guide's paragraph on `substeps`, as somebody who reads nothing else: can they do what it says, and is every number in it so?

**Joined** (the merge commits and what follows them)

6. `rope_lines` and `held_rope_lines` in two texts: true against the engine's record; the advised count on five ropes of your own that pass the limit; many ropes, one over and one not. Nothing of either branch lost in the merge: compare each side's diff with the joined tree in the files both touched (`translate.py`, `core_driver.py`, `phy.md`, the contract files).
7. The engine's error for a rope that is too fast says "use a smaller physics step": with what the guide tells, does a user know what to write?

One C++ build at a time outside the worktree's own folders, at most 2 jobs; about 15 GB of disk free, keep it small and delete it. At most 34 calls. Verdict per part, findings by severity with file:line, how to see each, the least fix. Text to `/home/user/coord-tools/review-m9-land4.md`.
