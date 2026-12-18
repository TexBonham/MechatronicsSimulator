# M4-K4c: the anti-sway policy at rest (the 3 Hz hook component, the hand-over), K4b re-review minors

Re-review of K4b (`docs/queue.md`, round 7, K4; the re-reviewer's probes in `/home/user/scratch-07-k4b-rereview`:
`probe_g12.py`, `an.py`, `probe2.py`, `probe_gate.cpp`, `g12.npz`, `g12_pins.npz`): the four majors of the K4 review are
fixed and reproduce; one new major and six minors. K4 does not land before this round and a re-review.

Agent: firmware-builder (Opus), FRESH (this brief, `m4-k4.md` and `m4-k4b.md` are the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-k4` on `wip/07-k4` (tip d74d380; builds present; an untracked `runs/` folder is
scratch: delete it first). Read first: this brief; the two earlier briefs; `docs/spec/fw.md` (FW-033's rows, above all
"the filtered policy's first runs" and the re-prediction); `firmware/app/gantry/gantry.c` 900 to 1130; `gantry_config.h`;
`firmware/tests/test_gantry_sway.cpp`. Call cap 90; at the cap stop with a handoff note. Commits per item, no trailer, no
push; author the configured identity (check `git config user.name` gives Tex Bonham). `-n 2`, `MECHSIM_JOBS=2`.

## 1. Major: the policy never comes to rest in G12

On the re-reviewer's G12 run both axes still step at 20 s (6 s after x's arrival, 7.5 s after y's): the longest gap
without a step between 14.1 and 20 s is 0.81 s on x and 0.20 s on y, where the hold needs 1.22 s quiet; y dithers a step
every 60 to 90 ms on target, x is 0.61 mm short at 19.9 s. Two causes, neither in the sensing budget: (a) a 3.0 Hz
component in the hook's rate that the swing angle does not have (raw about 5000 to 8500 microrad/s in both planes over 14
to 20 s, filtered 4111 on x and 5299 on y over 16 to 20 s, inside the filter's pass band, corner 5.05 Hz), present in K4's
record from 5.2 s; (b) the 32.5 Hz residual after the filter peaks at 4084, 3694, 3310 microrad/s on the y plane over 12
to 15 s (the fw.md row compared an rms, 0.0023 rad/s, with the deadband). The filtered rate is past the 2870 deadband on 41
to 66 percent of ticks over 16 to 20 s.
First diagnose (a): G12 with the rate gain at 0 (is the 3 Hz component there without the policy; what is it: derive the
mode from the design, the hook on the rope's last segment and the payload, or the rope's own; give its frequency by
formula against the measured 3.0 Hz). Then fix so each axis comes to rest: the rate path rejects what the swing angle
does not carry (a filter or notch designed from the derived frequencies, its lag at omega_0 budgeted, a re-prediction
row dated and written before the run, the original rows kept as written), and the hold's quiet test uses a measure the
residual cannot keep above its threshold (derive it from peaks, not rms). Correct the fw.md row "the filtered policy's
first runs" (the deadband statement is false as written; "the hook's x rate" means gyroscope x, the y swing plane; its
maximum is 0.109 rad/s rms at 12 to 13 s). Assert in G12 and G16 (acceptance tests) that each axis stops stepping within
a derived time after its arrival (the hold engages), and that the tail still follows the re-predicted law.

## 2. Minors

1. Nothing fails with the bias gate removed (`-DGANTRY_SWAY_BIAS_SPREAD_URAD_S=1000000000`: 14 of 14 sway cases pass), yet
   the gate is needed (the re-reviewer's pendulum probe from 0.08 rad, no offset: with the gate the cart stays within 138
   steps after the swing is quiet, without it it wanders 714 steps and steps until tick 12611 instead of 7278). Add the
   0.08 rad case with the after-quiet excursion asserted within the hold band; show it fails with the gate removed.
2. The re-prediction's pass rule 0.2: its own derivation (a phase shift within 0.5 rad, cos 0.878) gives 0.12; 0.64 rad
   (acos 0.8) has no source, and its premise (a rate error within the deadband) fails by item 1. State the rule from its
   derivation (0.12, or a bound derived from the measured residual after item 1's fix) in the new re-prediction row.
3. Record in the re-prediction row that K4b's row could not be shown to predate its run (it shares a commit with the
   filter); this round's re-prediction goes in its own commit before the run.
4. The learned offset is unbounded (`gantry.c:969`): a stuck or constant reading has zero spread and is learned as offset,
   silencing the policy with no event. Clamp it to a datasheet multiple (DS12140's zero-rate level, state the multiple) and
   log an event past it.
5. A 1 dps offset pushes the cart more than 10 mm off before it is learned (`test_gantry_sway.cpp:538`): add to the gantry
   team's row in `docs/gantry-team-inputs.md` (learning before the first move, while not homed, is their option to rule).
6. `tests/unit/test_serial_wiring.py:111` never calls `component_parameters`: test the x, y, z offset to vector mapping at
   `mechsim/testing/core_wiring.py:493`.

Then the gantry baseline regenerated once, canonically, every moved entry with its cause; G7's share (`phy.md`, ruling 24)
re-recorded once if it moves, with the cause.

## Report

The 3 Hz diagnosis with its derived frequency; the fix and the re-prediction; each axis's time to rest in G12 and G16;
the minors; the baseline's moved entries; test counts; commits.
