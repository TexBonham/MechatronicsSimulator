# Review brief: M4-K4 (the anti-sway policy on the IMU)

Stage review from the spec and the diff (W-02), Fable, fresh, read-mostly. Subject: `wip/07-k4` in the worktree
`/home/user/MechatronicsSimulator-07-k4`: 747d318 (the prediction, committed before the policy ran), 8f58383 (the policy,
the IMU driver's BDU and validity rules, ACC-026 split), 55cd45a (the hand-over hold, the baseline regenerated), on
e2c76ef (landing 4). Diff: `git diff e2c76ef 55cd45a`. Brief of record: `docs/briefs/round-07/m4-k4.md` (coordinator's
checkout `/home/user/MechatronicsSimulator`); the K3 review's notes for K4 (`docs/queue.md`, round 7, K3). The writer's
report is condensed in your prompt. Your scratch: `/home/user/scratch-07-k4-review`. Call cap 60. The machine is shared:
`-n 2`; no core build (`uv run --no-sync`; the extension is synced).

## Check, in this order

1. The prediction before the code (747d318 alone): L = 0.37 m and its parts, omega_0, the gain c = L omega_0 (zeta 0.5),
   the Coulomb decrement 4 a / g, the linear tail exp(-2.574 t), the measured theta_0 on G12 before the change (x 0.012424,
   y 0.005181, E-stop 0.04770 rad), the gyroscope budget (noise 957 microrad/s at 416 Hz, resolution, delay 3.4 ms, phase
   lag and its cosine), the deadband 3 sigma and the residual swing it leaves, the axis mapping and signs from the IMU's
   mounting. Re-derive each; was anything tuned to the result (compare 747d318's numbers with what the later commits
   changed)?
2. The measured settle against the prediction plus one period; whether "move_settle_x 0 s" means the criterion as G12
   defines it (the settle window's start, the band) or an artefact of where the window starts.
3. The policy (`gantry.c`): rate feedback only after each axis's profile ends (a deviation from the brief, recorded: is
   its reason sound?), saturation within the acceleration limit, cruise, slow zones and travel; the outer position loop
   (omega_p 1 rad/s, critically damped, the Hurwitz check in fw.md); the hand-over hold (quiet 6 sigma for one period,
   offset within 2 mm, then brake and hold): does it end every case inside the 1 cm accuracy (G2, G3), and can it trap
   the cart off target? Off in NOT_HOMED, HOMING, FAULT and without a valid IMU sample. Invariant 1: sensor values only.
4. The IMU driver: CTRL3_C 0x44 first; `valid` only with no configuration write pending and a burst not all zero; an
   all-zero burst after a sample reconfigures (the K3 review's notes).
5. ACC-026's split: `test_acc_026_move` converted (FW-033), `test_acc_026_estop` strict xfail with its reason; the
   E-stop finding (cart coasts 4.8 mm, swing 0.0512 rad keeps only the scheme's loss, about 1232 s) and its gantry-team
   row; the spec rows (R-18).
6. The baseline: one status change (G12 `move_settle_x` fail to pass); values moved in G5, G6, G7, G9, G12, G15, G16 with
   causes in the README; G7 `resumed_x` 0.400028 to 0.396107 m (the policy's offset still returning at the case end:
   inside 1 cm, but is a case ending mid-return the right state to baseline?); G16 arrived within the 2 mm band.
7. The one acceptance failure the writer left: `test_phy_stubs.py::test_g7_on_native_states_its_efficiency_lines_by_the_rule`
   asserts G7's efficiency-loss share 0.052 plus or minus 0.01 (round 6 ruling 20); G7 now reads 0.0648 (0.00284 of
   0.0439 J) because the policy moves the cart after G7's moves. Is the new value right, and what should the spec and the
   test now state (re-derived, not refitted)?
8. Tests: `test_gantry_sway` (9 cases) and the sensor tests: can each fail?

Runs: from `firmware/`, `ctest --preset host -R 'sway|sensors'`; `uv run --no-sync pytest tests/acceptance -k 'G12 or
acc_026 or acc_025 or g7_on_native' -q -n 0`.

## Verdict

Accept, accept with fixes, or reject, with findings by severity (blocker, major, minor) at file:line with evidence, item
7's re-derived value and statement, and what belongs to R2, R3, the owner or the gantry team.
