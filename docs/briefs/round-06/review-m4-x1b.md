# Review: M4-X1b (the gantry's baseline regeneration), resumed X wave reviewer

Reviewer: the Fable reviewer of X1a and X1a2, resumed. Read-only; call cap 25. Worktree
`/home/user/MechatronicsSimulator-06-x1` at 245caa7 (X1b, on top of the coordinator's merge 2d3fc81 of landing 8:
E16 and E16b); review `git diff 2d3fc81 245caa7` against the brief `m4-x1b.md` and your own X1a2 re-review. The
writer's scratch is `/home/user/scratch-06-x1b/`; the E16 reviewer's chain scripts are in
`/home/user/scratch-06-e16-review/` (read-only; `chain.py`, `reads.py`).

Questions:
1. G15's target: the continuum's maximum over the span under own weight, F and C at the foot, 5.2378018e-5 m at s =
   0.25 m (peak at x = 0.25816 m), 5.2376625e-5 m at 0.250024 m; E16's 5.2287e-5 m is the mid-span value. Check the
   couple's sign and the double integration independently, and whether the maximum is the quantity the calibrated
   chain's largest node reading represents.
2. The chain under E16's share reads 5.29668e-5 m at its largest node (0.28125 m), +1.13 percent above that target;
   the writer says the couple tilts the rigid mid-span segment so its node reads above the station, an error first
   order in the segment length (E16 stated second-order convergence at the station). Is the mechanism right, and is
   it stated anywhere a reader of INT-006 or ENG-052 would find it? G15 measures 5.29801e-5 m, +1.150 percent of the
   2 percent band.
3. The mirror case: the copy flips the hang point and also moves the frame's two end-post boxes 6 cm in -y (else the
   copy fails BLD-022, the lift carriage overlapping a post). Is it still a test of the couple's share, and is the
   bound 1.913e-7 m derived from the asymmetries that remain (measured 2.484e-8 m, predicted 2.67e-8 m)?
4. The regeneration: 99 entries, 30 moved, no status change, each at its predicted value; the writer's one missed
   prediction (no micrometre moves outside G15, because carried bodies do not ride the deflected member): consistent
   with the one-way coupling of record?
5. G8's rail_x safety factor 88.01 to 30.81 under E16b's widened stub bound (the minimum with the foot at 0.0252 m):
   a conservatism of about 2.9. Should ruling 43's optional follow-up (adding the known v_0 C back to sample 0) be
   done before the round's PR, or recorded as conservative?
6. ACC-045 converted: G1 twice with the same seed, identical archive sha256, files, recording and report; another
   seed a different archive, a different start a different recording. Does the seed change anything but the
   metadata in G1, and does the test assert what criterion 6 says?
7. The rows: ACC-030, ACC-038 (upper bound T_p + 7.7e-5 N m), ACC-045, SIG-033, TST-048.

Verdict: accept, accept with fixes (list), or reject, under 450 words.
