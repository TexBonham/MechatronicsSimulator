# Fix brief: M7-B1 after its stage review (for its author, on resume)

The review's full text: `/home/user/scratch-10-b1-review/review.md`, probes and patched copies beside it (`probe1.cpp` to
`probe3.cpp`, `pub.py`, `patched/`, `patched2/`). Verdict: rest, energy at D = 0, b = 0, the refusals and the closed loops
hold; the drive's damper is wrong on both tiers when the body leaves the flank faster than the part behind it follows.

Worktree `/home/user/MechatronicsSimulator-10-b1`, a new branch `wip/10-fix4` from `wip/10-land6` (db7cef6: your work
merged onto L1's, V5's and S1's later changes, the audit's marks, BLD-047). Run `MECHSIM_JOBS=2 uv sync --locked` first.
Commit as Tex Bonham, no trailers; do not push. Owned files: `core/`, `mechsim/physics/`, `docs/spec/eng.md`,
`docs/spec/phy.md`, the ADR 0003 amendment, ADR 0017 where F4 needs it, `tests/unit/test_joint_backlash.py`, engine and
adapter tests; `mechsim/builder/physics.py` only if F8 needs it. Not `mechsim/facade/`, `mechsim/builder/build.py`.

## Ruling (coordinator's, proposed to the owner at the gate)

One law on both tiers, that of a massless part between the drive and the body: with d the depth past the flank, s the
direction the flank pushes, q' the body's speed, F = s max(0, K d - D s q') for d >= 0, plus the feed-forward as rule 3 has
it, and 0 in the gap. My brief's rule 2 let the flank pull; that was wrong. With b = 0 nothing changes, bit for bit: there
the drive is bilateral, as before. Derive for yourself what the feed-forward does to the cut (the part's balance decides
whether it enters the max) and state it in the header and ENG-015.

## Items

1. **F1, F2.** The law above on both tiers. The reviewer's one-line fix of the tier (`push_drive_rows`: the row's damper
   whenever d >= 0) and clamp of the default tier (`drive_force`: zero force, K and D when s F < 0) are verified crudely; you
   own the right form. On backward Euler decide where the cut is read (start of step or in the step) and show it neither
   chatters nor adds energy. ENG-015's rule 2, the header, the adapter's approximation lines, PHY-040, the ADR amendment.
2. **F3.** The published drive torque equals the force the body received over the step, on both tiers, or the row says what
   it is; a test on each tier with damping (m dv / h on one free body).
3. **F4.** A transmission with a backlash above 0 on `generalized_alpha` refused at load by name (one more
   `unilateral_elements` entry), for every transmission type, with its spec row (ENG-043 or ENG-055), an ADR 0017 line, a
   test in the engine and one from a case file; replace the open row you wrote in `eng.md`. Search first for every shipped
   design, case and test that would meet it, and list what you found. The text says which tier to use instead.
4. **F8.** A joint that is one transmission's output and another's shaft, with a backlash: refused at load by name (it
   would throw at the first drive, mid-run). A test.
5. **Tests from the reviewer's oracle, not from the code.** An independent reference: the massless part with its own
   coordinate, dt = h / 500. The step of the rest by 5 mm from the flank (b = 2 mm, m = 1 kg, K = 4000 N/m, h = 1 ms) at
   damping ratios 0.3, 1 and 3 on both tiers: peak speed and the time the far flank is reached, with a bound derived from
   the scheme's order, not from what you measure; the two tiers converge to each other as h falls; energy never above the
   start's with damping.
6. **What the review did not reach, a check each** (a test where cheap, else a probe reported): a planar joint with a drive
   in the engine; lumped members and `physics_substeps` with a backlash; a self-locking screw's shaft with a joint
   backlash; whether the recorded joint force and torque on the tier include the flank row (`record_unilateral`).

Iterate on filtered tests; one pytest at a time, `-n 2` at most; C++ `-j2`. At the end once: `debug-sanitize` with
`-LE reference` through `tools/locked_build.sh`, the engine reference tests that touch drives and transmissions, and the
Python tests of `physics`, `builder`, `joint_backlash`, the default-tier digest and run-twice; not the whole suite (the
coordinator runs it). Call cap 70. Report: the law as built, each item with evidence, bounds and measured values, what
you did not run.
