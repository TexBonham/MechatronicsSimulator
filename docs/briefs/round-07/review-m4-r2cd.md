# Review brief: M4-R2c and R2d (the encoder wrap, buses and frames emulated, the wiring, the gantry emulated, CTL-015)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/07-r2` after its landing-4 merge
aef0922: 67293b6 (ruling 22, the encoder wrap), f6f2fea (Part D, route 2, CTL-036; the fixes of the Parts A to C review),
86fcb2e (Part E in part: `controller.renode`, the wiring, the refusals), 98cedb3 (the target image's CPU flags; the five
new pin fields in the coupling digest), 6dd3fde (the gantry emulated, CTL-022, CTL-015's table, the startup hold, the
kernel time in errors). Diff: `git diff aef0922 6dd3fde` (57 files, about 2400 insertions). Parts A to C were reviewed
(`docs/briefs/round-07/review-m4-r2.md` and its findings in `docs/queue.md`, round 7, R2): check those findings' fixes
too. Briefs of record: `m4-r2.md`, `m4-r2b.md`, `m4-r2c.md`, `m4-r2d.md` (coordinator's checkout
`/home/user/MechatronicsSimulator/docs/briefs/round-07/`); ADR 0019; ADR 0018's emulated-mode row; rulings 19, 20, 22.
The writers' reports are condensed in your prompt. Use your own detached worktree (`git -C /home/user/MechatronicsSimulator
worktree add --detach /home/user/MechatronicsSimulator-07-r2cd-review 6dd3fde`, removed when you finish); pinned Renode in
`/home/user/scratch-07-r1`; scratch `/home/user/scratch-07-r2cd-review`. Call cap 70. `MECHSIM_JOBS=2`, `-n 2`; kill every
Renode child you start.

## Check, in this order

1. The Parts A to C review's fixes: the quadrature phase reset (and its per-phase test, both directions), the Linux-only
   Renode test target and the non-Linux refusal test (not compiled here: read it), the probe firmware for the target only,
   the debug magic first, the group signalled after a reaped leader, the version query's timeout, the tightened
   closed-connection test, the README's exits list, the kernel time in `ControllerError` (CTL-019).
2. Ruling 22: encoder timers at 0x8000; the runtime's net count since reset and the run ending before Renode's timer would
   throw; FW-039 converted: can its test fail?
3. Route 2 (CTL-036): the signal layer's `serve_bus_images` (register images, NACK while unpowered or in a `bus_nack`
   window, at most 4 devices; the frame word), the runtime's change-only image writes and log replay (reads logged so a
   read clears the ready bits as natively), the overlay addresses read from the overlay file; the differences from native
   the writers list (write then read in one period reads the old image; a read-only-register write NACK not reproduced;
   NACK immediate; a frame read while not ready sends no pulses). Invariant 1: does anything of true state reach an image?
4. The wiring (86fcb2e, 98cedb3): `controller.renode` fields and the kept top-level `controller_mode`; the schema change;
   `_target_image` now keeping the preset's CPU flags (the writer found the image had been compiled for the default ARM
   core and could not have run); the counter pair (2i, 2i + 1) on one timer; the refusals; the five new pin fields in both
   canonical forms (ruling 20, REC-028) and the baseline regenerated with no measured value moving (check the diff touches
   only digests).
5. The gantry emulated (6dd3fde): the USART index default, the startup hold (CTL-029: UART bytes and counter deltas held
   until the firmware's first tick, because Renode's USART drops bytes before the firmware enables it): is it right that
   native and emulated now differ by one tick for a command at 0 s, and is it stated? CTL-022 (G1 twice, byte-identical):
   can its test fail? CTL-015's table (G1 to G4, every criterion in both modes, differences of 1 ms and 3.5e-8 m): how is
   CTL-015 "converted" with its tolerance not set (what does the test assert)? The wall times (333 s for the four).
6. Spec and tests (R-18): CTL-024, 029, 036, FW-039, 050, 052 converted, CTL-009, 015, 022 converted, CTL-010 kept;
   the contract `CLAUDE.md` files; Renode-needing tests skipping by name without `MECHSIM_RENODE_PATH`, and what makes
   R3's job fail on a skip (`MECHSIM_REQUIRE_RENODE`).
7. Anything R3 (the CI job with Renode) or the gate will trip on.

Run (in your worktree): `MECHSIM_JOBS=2 tools/locked_build.sh core debug -R 'renode|controller'` with
`MECHSIM_RENODE_PATH` set; the CTL-022 test once.

## Verdict

Accept, accept with fixes, or reject, with findings by severity at file:line with evidence, separating what must be fixed
before landing from what belongs to R3 or the owner.
