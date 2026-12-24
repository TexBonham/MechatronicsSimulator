# P1's result: a machine by someone who had only the guide

2026-12-24, on landing 3 (af3a92b), `git status` of the worktree empty before and after. A fresh Opus agent, 27 calls, 243K. Its folder: `/home/user/my-slide/` (`lift/`, six
`mistakes/`); its machine becomes ACC-055's fixture. **The proof holds:** a belt-driven vertical lift with a motor, belt and gripper part of its own and its own firmware,
homed, lifted and held, validated, ran and scored from the command line alone, no shipped file touched. Its hand numbers against the recording: hold 0.1062 N m
(both), belt stretch 0.185 mm (0.1853), grip holding 4.905 N (both), grip accelerating 5.105 N (mean 5.109).

It kept to its limits: the guide, `README.md`, the board header, seven catalog files, `chips/stm32h7/chip.yaml`, parts of the gantry's design, of three cases and of `arm.c`, all named by the
guide or by a file it names.

## Where it stopped, and what comes of it

| | What was missing | Goes to |
|---|---|---|
| A | The report says nothing of a tool within its rating; "checked and fine" looks like "never checked". With 1.5 kg on a 1 kg gripper: a FLAGGED note under `PASS`, exit 0; no criterion can ask for it | P2 (the line), P3 (guide), the owner (gate decision 1) |
| B | A hanging load starts on a belt without stretch and drops: 7.79 N on the grip at 13 ms, 1.6 times the load, so a 0.7 kg part is flagged on a 1 kg gripper. `static_start` needs a brake; `validate` calls a case valid that the run refuses for it | P2 (validate), P3 (guide) |
| C, D | No sliding joint, no held part in the guide | P3 |
| E, F | Whether a pressed switch reads high, which way DIR turns: guessed, rightly | P3 |
| G | What to take for values a data sheet lacks; `viscous_damping` taken for drag | P3 |
| H | `missed_steps` while moving reads up to 0.6 without a lost step (SCO-031 says so, the guide does not) | P3 |
| I | No list of what a criterion can read | P3 |
| J | "unresolved at this step" without what to do; `physics.step: Extra inputs are not permitted` without what is permitted; the approximation lines are written for the authors | P2, P3, the owner (gate decision 11) |

Six mistakes, three told by `validate`. Not told: the switch on its wrong side, the switch below the end stop (both numbers are in the file), the driver at 8 microsteps with firmware
for 16 (gate decision 5). Told, with noise: every catalog error in pydantic's wrapping, twice in `validate`, ten times in `run`. "Torque curve must start at speed 0" does
not say what to put there; "unknown body 'gripper'" does not say that it is a part on `carriage`.

One correction of its report: two wrong names in two criteria are told together; only a quantity that is not written right hides the checks of the names.
