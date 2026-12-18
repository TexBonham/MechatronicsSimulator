# Review brief: M5-A1 (the two-joint arm: design, firmware, spec rows; acceptance criterion 5)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/08-a1` at eca656c, one commit
on 8e2660f (landing 1, which carries G1's `gear_pair` and `rotary_limit_switch`). Diff: `git -C
/home/user/MechatronicsSimulator-08-a1 diff 8e2660f eca656c`. Brief of record: `docs/briefs/round-08/m5-a1.md`; the
study it rests on: `docs/briefs/round-08/report-a0.md` (sections 3 to 7); round 8 rulings 1 to 8 (`docs/queue.md`,
"Round 8 rulings"). The writer's report is condensed in your prompt.

Use the writer's worktree `/home/user/MechatronicsSimulator-08-a1` read-only (finished; environment synced, firmware
built): no edits, no commits, no `uv sync`. The writer's scratch cases and `hold_analysis.py` are in
`/home/user/scratch-08-a1/`. Your probes and runs in `/home/user/scratch-08-a1-review/`. `MECHSIM_JOBS=2`, `-n 2`
(other agents build beside you). Call cap 50.

## Check, in this order

1. **Criterion 5's rule.** Nothing under `core/`, `mechsim/` or `schemas/` in the diff; every changed file in the
   brief's allowed list (`tests/invariant/test_schema_design.py` gained "arm" in the shipped-design list: test code).
   Invariant 2: the arm only under `designs/`, `test_cases/`, `firmware/` (and tests).
2. **The oracles, recomputed by you from the design file** (masses from the catalog parts the design names, lengths,
   centres of mass): the worst-pose torques tau_1 = 6.9393 N m and tau_2 = 1.6691 N m with every mass the links carry
   (the writer's m_E = 0.905067 kg: elbow motor, gear, brake, encoder, switch, motor shaft); the shaft load torques
   tau / N; the holding, brake and pull-out margins (pull-out at the case speed through the reduction, from the
   stepper part's curve); the stall and brake-slip payloads; the IK for (0.40, 0.10) m elbow-up; the resolutions; the
   end-point sag from the gear stiffness. Any number that disagrees, with your derivation.
3. **The design file.** Units explicit; status draft; placeholders named (the gear parts, the brakes); both brakes on
   the motor shafts with vcc and release pins; switches as `rotary_limit_switch` with positions in rad; every switched
   or encoded revolute joint placed with zero twist about its axis and started inside (-pi, pi] (G1's carried reader
   limit); the pin bindings on the H7 chip file as shipped; the gantry's power, E-stop and watchdog chain.
4. **The firmware** (`firmware/app/arm/`): C11, fixed-width types, includes only from `board_interface/` (invariant
   8); the state machine, codec and queues; the workspace check and the IK (fixed point or on the command tick: which,
   and its numeric accuracy against the closed form across the reachable set, not only at (0.40, 0.10)); the two
   profiles synchronised; brake release and engage; E-stop; the encoder-mismatch supervisor and stall detection (the
   2.5 kg overload of ruling 4); the tick budget on the H7 (FW-070 a stub: is anything on the command tick likely to
   pass 5120 cycles?). Curly braces, no ternaries. The host tests (`firmware/tests/test_arm.cpp`, 14 cases): what each
   would catch.
5. **The native runs** (the writer's S1 to S3 in the scratch folder): rerun S3 (the extended pose held at 0.575 kg)
   and check the shaft torques against the oracles and the end-point drift; the creep to the oracle with a time
   constant of about 6 s (ruling 47): is that the engine's stated behaviour?
6. **Spec and tests (R-18).** ACC-046 to ACC-054, DES-055, FW-062 to FW-071 and the arm parameters row: each with its
   tolerance and source; stubs strict xfail; traceability. `channels.h` equal to the builder's output (FW-071's test).
7. **Owner items.** The shoulder brake margin 1.44 against the 1.5 minimum (ruling 3 assumed 1.74 without the elbow
   brake and encoder): what is the smallest data-only fix (a brake torque override within the part's limits, LIB-016)?
   The shoulder pull-out margin 1.73 against A0's 2.03. The driver current (ruling 8).
8. **For A2** (the arm's cases, references and baseline): what A2 must know (the writer notes `pose:wrist` reads
   displacement from the extended pose; ACC-050's window starts about 5 s after arrival). `firmware/CLAUDE.md` does
   not list the arm: what it needs.

Run, in the worktree, once each: `uv run --no-sync mechsim validate designs/arm/design.yaml`; `ctest --test-dir
firmware/build/host -R arm` (or the writer's host build directory); `uv run --no-sync pytest tests/unit -k arm
tests/invariant/test_schema_design.py -n 2 -q`; S3 once.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-08-a1-review/review.md` and return it as your final message.
