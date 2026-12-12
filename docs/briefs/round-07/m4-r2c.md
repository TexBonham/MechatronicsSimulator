# M4-R2c: the Renode runtime, Parts D and E, and the encoder wrap (ruling 22)

R2 (`docs/briefs/round-07/m4-r2.md`; read it in full: Parts D and E, the rules and the commands bind this brief) and
R2b (`m4-r2b.md`) committed on `wip/07-r2`: Part A b6832a4, Part B 851c285, the client's failure modes 4a82d5e (ruling
19, CTL-034), Part C 9fa4c82 (the pin map with the callback barrier, CTL-035), clang-tidy and sanitizer fixes e0bc414.
The coordinator merged the round head into it (aef0922: landing 4, the gantry on the buses and the H7, the coupling
digest's serial fields). Parts A to C are in stage review beside you (read-only, in another worktree).

Agent: module-writer (Opus), FRESH (this brief, R2's and R2b's briefs and the commits are the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-r2` on `wip/07-r2` (tip aef0922; builds present but stale after the merge). Read
first: the three briefs; `git log --oneline 851c285..aef0922`; `core/controller/renode/` as it stands;
`chips/stm32h7/mechsim_overlay.repl`, `models/MechsimI2CTarget.cs` and `models/MechsimHX711.cs` (the image and log
addresses; the HX711 model's registers are 32-bit only); `firmware/board/stm32h7/` (the encoder timers);
`core/signals/` (`SerialDevice`, `FrameChannel`); `mechsim/testing/` (the run configuration). Pinned Renode in
`/home/user/scratch-07-r1`; your scratch `/home/user/scratch-07-r2c`. Call cap 150; at the cap stop with a handoff note.
Commits per part, no trailer, no push; author the configured identity (check `git config user.name` gives Tex Bonham).
`MECHSIM_JOBS=2`; kill every Renode child and test process you start before you stop.

## 1. Ruling 22 (round 7, planned default): the encoder wrap

Renode 1.17.1's STM32 timer throws when an encoder count goes below 0 or above the auto-reload value, which ends Renode
and the run (R2b); the board layer starts its counters at 0, so the gantry's first homing move toward its min switch
would end an emulated run. Start the board layer's encoder timers at mid-scale (0x8000, auto-reload 0xFFFF): the board
layer reports per-tick deltas, so nothing the firmware sees changes, and +-32767 counts is +-0.55 m at 60000 counts per
metre against the gantry's 0.5 m travel. FW-039's text and its host test (the start value); the FW-039 stub converted
if the exact-count criterion now holds across a run that would have wrapped from 0; the Renode behaviour recorded in
`chips/stm32h7/README.md` and as a proposed ADR 0019 open item for the owner (a count past the range still ends the
run, by name).

## 2. Part D: buses and frames (route 2), as R2's brief states it

Before each `run_for` the I2C target's register image (and NACK flag) for each bound device from the signal layer's
`SerialDevice` state, after it the write log applied to the `SerialDevice`; the HX711 frame source's word and ready flag
from `FrameChannel`, its pulse-count log applied after (32-bit accesses). `bus_stuck` and `bus_corrupt` refused by name;
`bus_nack` through the NACK flag. Record the cross-mode differences for CTL-015 (bus timing is the board layer's service
speed, the R1b review; CTRL3_C; NACK timing; `peripheral_epoch` with `latency_ticks` above 0). CTL-024, FW-050, FW-051,
FW-052 converted where the runtime now does what they name.

## 3. Part E: wiring, determinism, the gantry emulated, as R2's brief states it

The run configuration's emulated fields (`controller.mode`, `controller.renode.path`, the quantum, the startup limit,
the timeouts), schemas regenerated (a contract change for the owner); the bindings and the runner; the chip's handles
mapped so a counter channel gets its A and B lines; directory images built with the `stm32h7` preset and the design's
`-D` bus, frame and clock settings; PWM duty cycles and CAN refused by name (CTL-009's remainder). Then the gantry
emulated: G1 run twice, identical recordings (CTL-022); G1 to G4 run once emulated and once native, every pass criterion
of each compared (CTL-015: the tolerance is not set and is the owner's: record every difference with its size, do not
assert a tolerance you invent); the wall time of each emulated case against R2's prediction (7.5 to 12.5 minutes for the
four). Every Renode-needing test skips without `MECHSIM_RENODE_PATH`. CTL-010 and CTL-022 converted if met.

## Report

Each part done or handed off; the encoder fix and its run; the cross-mode table for G1 to G4 (criterion, native,
emulated, difference); the wall times; stubs converted; test counts; commits; proposed ADR 0019 edits; a handoff note if
any.
