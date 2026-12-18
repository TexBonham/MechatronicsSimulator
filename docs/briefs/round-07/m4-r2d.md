# M4-R2d: the Renode runtime, Part E finished (the gantry emulated, CTL-022, the cross-mode table)

R2, R2b and R2c (`docs/briefs/round-07/m4-r2.md`, `m4-r2b.md`, `m4-r2c.md`; read all three: Part E, the rules and the
commands bind this brief) committed on `wip/07-r2` up to 86fcb2e: the runtime's lifecycle, lockstep, faults, the client
patch, the pin map, the encoder wrap (ruling 22), route 2 for buses and frames (CTL-036, `serve_bus_images`,
`PinInputs::bus_image` and `frame_word`, `PinOutputs::bus_log`), the review majors, and Part E in part:
`Case.controller.renode` (path falling back to `MECHSIM_RENODE_PATH`, quantum, startup limit, four timeouts; schema
regenerated), `RunConfig.renode`, the driver accepting emulated mode, `core_wiring.emulated_runtime` (the chip's handles,
counter pair (2i, 2i + 1) on one timer, the `stm32h7` image built with the design's `-D` settings), refusals by name
(duty-cycle PWM, CAN, SPI, a second bus or frame channel, `bus_stuck`, `bus_corrupt`), Python bindings.

Agent: module-writer (Opus), FRESH (the three briefs and the commits are the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-r2` on `wip/07-r2` (tip 86fcb2e). Read first: the briefs; `git log --oneline
aef0922..86fcb2e` and the messages; `mechsim/testing/core_wiring.py` (`emulated_runtime`, `_target_image`); the run
configuration in `mechsim/testing/`; the R2 review's notes (`docs/queue.md`, round 7, R2). Pinned Renode in
`/home/user/scratch-07-r1`; your scratch `/home/user/scratch-07-r2d`. Call cap 150; at the cap stop with a handoff note.
Commits per item group, no trailer, no push; author the configured identity (check `git config user.name` gives Tex
Bonham). `MECHSIM_JOBS=2`, `-n 2`; kill every Renode child and test process you start before you stop.

## Items, in order

1. R2c's handoff checks first: `_target_image` passing `-DCMAKE_C_FLAGS` may drop the preset's CPU flags, and the preset
   may ignore `-B`: check the built image's flags (the compile lines, the ELF's attributes) against the `stm32h7` preset's;
   confirm the frame pins (PE2, PE3) are not in `chip.bindings` twice.
2. The whole unit and invariant tiers once (`uv run pytest tests/unit tests/invariant -q -n 2`): R2c added runtime-side
   pin fields (`bus_image`, `frame_word`, `bus_log`), and the coupling digest's field-set test (K3c, ruling 20:
   `tests/unit/test_payload_digest.py`) asserts the bound fields equal its stated tuple. Decide by REC-028 whether each new
   field crosses the coupling (then it joins both canonical forms in a stated order, with the per-field digest test, and
   the gantry baseline's digests are regenerated canonically with no measured value moving), and fix what fails.
3. Python tests for the emulated refusals (CTL-009's stub converted) and a `renode` pytest marker that skips without
   `MECHSIM_RENODE_PATH` (as the browser marker does), so other jobs skip them by name.
4. The gantry emulated: one G1 case run with `controller_mode: emulated` first (fix what breaks; the gantry design is on
   the H7 since K3); then CTL-022, G1 run twice emulated with identical recordings; then CTL-015's table, G1 to G4 run once
   emulated and once native, every pass criterion of each with its native value, emulated value and difference, and the
   wall time of each emulated case against R2's prediction (7.5 to 12.5 minutes for the four). CTL-015's tolerance is the
   owner's: record, do not assert a tolerance you invent; the cases' own pass criteria are asserted as in native mode.
   Show where a period's transmitted UART bytes land against native (ADR 0019 decision 3; the R2 review).
5. The kernel time in `ControllerError` (CTL-019: the simulated time, which differs from Renode's virtual time after a
   freeze, slow-down or brownout hold), with a test.
6. The contract `CLAUDE.md` files of `mechsim/testing/` and `core/bindings/` for the emulated fields; CTL-010 converted
   if met (interrupt semantics only in emulated mode).

## Report

The image-flag check; the digest decision per field; the G1 run and CTL-022; the CTL-015 table and wall times; stubs
converted; test counts; commits; proposed ADR 0019 edits; a handoff note if any.
