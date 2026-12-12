# Review brief: M4-R1 (the STM32 H7 chip and target build)

Stage review from the spec and the diff (W-02), Fable, read-mostly. Subject: `wip/07-r1`, commits eab5631 (section 0:
lock, overlay, the two Renode-side models, smoke sources) and ddd3001 (board layer, `stm32h7` preset, CI, FW-034 to
FW-039, tests), on top of `wip/07-coord` 82e7de5. Brief of record: `docs/briefs/round-07/m4-r1.md`; mechanism ADR 0019
(accepted 2026-12-12; decisions 0 to 3 and the Consequences) and ADR 0018's "Outputs are per tick". The writer's report
is in your prompt (its feasibility record was not filed as a repository file; treat the text in the prompt as the
writer's claims to check).

Worktree for reading and runs: `/home/user/MechatronicsSimulator-07-r1` (do not commit there). The pinned Renode
release and the External Control client sources are in `/home/user/scratch-07-r1`; use your own scratch directory
`/home/user/scratch-07-r1-review` for anything you build or run. Call cap 60.

## Check, in this order

1. Feasibility (the gate risk of ADR 0019 decision 3): rerun `chips/stm32h7/smoke/run_feasibility.sh` once against
   the pinned release and compare every criterion of ADR 0019's decision 0 table with the writer's numbers. Read the
   two C# models and the overlay: does each model do what the criterion tests, or could a pass come from the test
   itself (for example the NACK by unregistering a slot: is that what a real NACK looks like to the firmware's I2C
   driver, NACKF set, and does it hold for a register write and a read alike)?
2. `tools/renode.lock`: version, URLs and SHA-256 values match the files in the scratch directory; the source
   archive's licence covers the client (MIT, Antmicro) and the two models' use of Renode's peripheral interface.
3. Timing (ADR 0019 decision 2): the SysTick phase (first expiry at T/2), one application tick per period, the step
   burst's window W = T/2 - 2q - e with directions set first. The writer reports the ADR's arithmetic is wrong (with q
   and e up to T/10, W is at least 2T/10, so the burst needs at least 40 kHz, not 27 kHz): check it and say which is
   right. The writer also reports Renode's SysTick counts RELOAD cycles per period where silicon counts RELOAD + 1:
   state which value the board layer uses, what follows on Renode and on silicon over a long run (a drift of one cycle
   per tick is one extra tick every 64000 ticks at 64 MHz), and whether the choice is documented where R2 will find
   it.
4. The board layer against ADR 0019's Consequences list (zero fill before each tick, constant and debug blocks,
   fault record written kind last, encoder input filter off, no RTC or backup domain), and against the brief's
   deferrals (no edit of `board_interface/mechsim_board.h`; the 3.0 fields are R1b's). Symbol names chosen for the
   blocks (`mechsim_board_constants`, `mechsim_board_debug`) are passed to K2: note if they conflict with anything.
5. Firmware rules and invariant 8: C11, fixed-width types, the application includes nothing outside
   `board_interface/`, vendor code only under `firmware/board/stm32h7/` with its licence files, unmodified;
   `firmware_include_check` covers the new board directory. FW-007 and FW-008: the same application sources and
   warning flags on host, `arm-none-eabi` and `stm32h7`; the toolchain file's new `MECHSIM_FW_CPU_FLAGS` keeps the old
   `arm-none-eabi` preset's behaviour.
6. Spec and tests: FW-034 to FW-039 say what the code does; each host test actually checks its row (not a restatement
   of a constant); the five Python strict stubs name their owner (R2 or R3) and are correctly marked. Traceability.
7. CI: the `firmware` job's new steps build the `stm32h7` preset and the `nm` checks fail if the blocks move.
8. Anything that will bite R2 or R3 (Renode findings 1 to 6 of the report: SysTick reads over the bus, 32-bit-only
   access, Renode's per-machine random seed, the stock targets on `i2c1`, the I2C model ignoring TIMINGR).

Build and run commands (filtered): from `firmware/`, `cmake --preset stm32h7 && cmake --build --preset stm32h7`,
`cmake --preset host && cmake --build --preset host && ctest --preset host -R stm32h7`; `uv run pytest
tests/unit/test_fw_board_stm32h7_stubs.py tests/unit/test_chip_schema.py -q`.

## Verdict

Accept, accept with fixes, or reject, with findings by severity (blocker, major, minor), each at file:line with the
evidence (numbers, commands run). Separate what the R1 commits must fix from what belongs to R1b, R2 or the owner
(ADR text edits are the owner's).
