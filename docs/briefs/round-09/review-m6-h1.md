# Review brief: M6-H1 (the H7's facts in its chip file; an emulated binding refused off its pin's line)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/09-h1` at b962a13, two commits on
e790e8d: `git -C /home/user/MechatronicsSimulator-09-h1 diff e790e8d b962a13`. Brief of record:
`docs/briefs/round-09/m6-h1.md`. The writer's report is condensed in your prompt.

Use the worktree `/home/user/MechatronicsSimulator-09-h1` read-only (finished; builds in place): no edits, no commits, no
`uv sync`. The pinned Renode: `MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`; stop
every Renode child you start and no other. Probes in `/home/user/scratch-09-h1-review/`. `MECHSIM_JOBS=2`, `-n 2`; other
writers run beside you. Call cap 45.

## Check, in this order

1. **The line map against the firmware.** `channels` and `encoders` in `chips/stm32h7/chip.yaml` must be what the board
   layer does, not what the old code said: read `firmware/board/stm32h7/board.c` and `board.cmake` line by line and
   compare every channel of every mode (digital in and out, encoder timers and their A and B lines, ADC, pulse
   outputs). A wrong row here makes the new check approve a wrong pin. Does any test tie the two together, so an edit
   to `board.c` alone fails? If not, say what the cheapest such test is.
2. **The binding check** (CTL-039, `line_refusals`, `emulated_refusals`). Does it cover every bound mode? The writer says
   the frame channel's and the I2C bus's pins are not checked "because they are not pin bindings": can a design still
   run silently on the wrong pin through them (a bus on a peripheral the board layer does not open, a frame source on
   other pins)? Is there a run path that skips `emulated_refusals` (the CLI, the facade, `run_mode`, the C++ runtime
   used directly)? Encoder line B: wrong counter channel, swapped A and B. The messages name the binding, its pin and
   the pin the channel uses.
3. **Facts left in code (invariant 3).** Search `mechsim/`, `core/controller/renode/` and `tools/` for any H7 name,
   address, preset, peripheral or `MECHSIM_H7_` string still spelled in code. Would a second chip with a different
   encoder numbering, frame source and settings run with a chip file and a board layer only? Name what would still
   need code.
4. **The schema** (DES-052, `chip.py`, `schemas/chip.json`). Each field's validation (malformed values refused by a
   message naming the field); `encoders` and `unregister` optional: what happens when a design binds an encoder on a
   chip without `encoders`; the block absent refused for emulated mode and accepted for native.
5. **Nothing moved.** The writer reports identical digests for G1 and A3, emulated and native, against the base. Confirm
   the comparison is against the base commit's run; rerun A3 emulated once if the budget allows.
6. **Spec and tests (R-18).** DES-052, CTL-039, CTL-009 and CTL-032 consistent with each other; traceability. The writer
   left four files describing the old code: `mechsim/testing/CLAUDE.md`, `mechsim/design/CLAUDE.md`, `chips/README.md`,
   `chips/stm32h7/README.md`. List what each must say; the fix round does them.
7. Anything the landing will trip on.

Run, in the worktree, once each: `uv run --no-sync pytest tests/unit -k "chip or emulated or wiring or ctl" -n 2 -q`;
`uv run --no-sync pytest tests/invariant -n 2 -q` with `OPENBLAS_CORETYPE=Haswell`.

## Verdict

Accept, accept with fixes (each with file:line and why), or reject. Findings by severity, each with its evidence.
Write the review to `/home/user/scratch-09-h1-review/review.md` and return it as your final message.
