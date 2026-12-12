# M4-R1c: R1b's review fixes (the tick over its bound, the contract-error flag, bus timeouts)

Review of R1b (`docs/briefs/round-07/review-m4-r1b.md`; findings in `docs/queue.md`, round 7, R1b): accept with fixes,
one blocker. R1b lands with the K group in landing 3, so this fix round works on the merged content.

Agent: firmware-builder (Opus), FRESH (this brief is the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-r1c` on `wip/07-r1c` (tip ad83cad: the round head, the K group K1 to K2c with the
3.0 header and `MECHSIM_BOARD_FLAG_CONTRACT_ERROR`, and R1b merged by the coordinator, spec conflicts resolved). Read
first: this brief; `docs/briefs/round-07/m4-r1b.md`; `firmware/board/stm32h7/` (`board_core.c`, `board.c`,
`board_blocks.h`, `startup.c`, `stm32h7.ld`); `board_interface/mechsim_board.h` (the flags); `firmware/CMakePresets.json`
and `firmware/cmake/`; `docs/spec/fw.md` FW-034 to FW-052. The reviewer's probes are in
`/home/user/scratch-07-r1b-review` (read-only for you: `load.c`, the `.resc` and `.out` files, `bw/board_core.c` its
word-wise zero fill); Renode and its client are in `/home/user/scratch-07-r1`; your scratch
`/home/user/scratch-07-r1c`. Call cap 70. One commit "M4-R1c: R1b review fixes (tick budget, contract-error flag, bus
timeouts)", no trailer, no push; author the configured identity (check `git config user.name` gives Tex Bonham). No
core C++ build; do not run `uv run pytest` (it starts a core build): Python only for the chip file's validation, as R1b
did.

## Blocker B1: the preset-built image runs every tick over e = T/10

The `stm32h7` preset compiles at `-g` with no optimisation; R1b's probe was built at `-O2` and hid it. On Renode over
12 ticks the preset gantry image takes 9493 cycles a tick (max 9498) against the 6400-cycle bound, so
`MECHSIM_BOARD_FLAG_TICK_OVER_BOUND` is set on every tick and every emulated run would end at its first tick (R2 ends
on any nonzero flag; ADR 0019). Cause: `zero_bytes` (`board_core.c:52-58`), a volatile byte loop now run over the
512-byte inputs and the 396-byte outputs at `-O0`. The reviewer measured, with a load app doing one 1 + 14 read a
tick: as committed 8427 cycles (flag set); word-wise zero fill at `-O0` 3440; `-Og` 3660; `-O2` 2261 (all flag 0).
Fix both:
- the zero fill word-wise (both structs are multiples of 4 bytes: a static assert each), or zero only what the tick
  does not fill; and
- ruling 14 (round 7, planned default): the `stm32h7` preset builds at `-O2 -g` (FW-008 requires identical warning
  flags, not optimisation; keep the warning set and warnings as errors, and fix any warning `-O2` adds). State the
  flags in fw.md's open parameter row.
Rerun the Renode probe on the PRESET-built gantry image (and the reference app image) and report `tick_cycles`,
`tick_cycles_max`, `burst_end_cycles` and `board_flags` 0 over at least 100 ticks. Probes of record use the preset's
flags from now on (say so in `chips/stm32h7/README.md`).

## Major M1: the contract-error flag (round 7 ruling 11)

Add a pure function in `board_core.c`, for example `mechsim_h7_contract_error(const mechsim_board_outputs *)`,
host-tested at the limits, returning 1 when `bus_request_count` is above `MECHSIM_BUS_TRANSACTION_COUNT`; or, for any
index below min(count, 8), `write_count` above `MECHSIM_BUS_WRITE_BYTES` or `read_count` above
`MECHSIM_BUS_READ_BYTES`; or any of the four `frame_read[]` not 0, 25, 26 or 27; or a nonzero `frame_read` on a channel
other than the one the board layer serves (`MECHSIM_H7_FRAME_CHANNEL`; native ends the run on an unbound channel,
ruling 13); or `uart_tx_count` above `MECHSIM_UART_TX_BYTES` or `event_count` above `MECHSIM_EVENT_LOG_COUNT` (native
ends the run on those too). Call it in `mechsim_h7_tick` right after the `tick_cycles` capture (`board.c:519`), before
`write_levels`, setting `MECHSIM_BOARD_FLAG_CONTRACT_ERROR`. Keep the truncations and the ERROR answer: they are the
memory-safety guards while the firmware runs to the period's end. Update the flag's comment in the header to list the
UART and event counts too (one comment line; the header is the K group's, landing with you), FW-050's "(the target has
no run to end)" and FW-052's "read nothing" texts, and the host test "counts above their sizes" gains the flag check.

## Major M3: a bus timeout must not end an emulated run (ruling 15, planned default)

R1b sets `PERIPHERAL_TIMEOUT` on an I2C timeout (`board.c:453`), which ends an emulated run, while native answers ERROR
for a stuck bus and continues (ADR 0018, `bus_stuck`). Make a bus timeout answer ERROR to the firmware and reset the
controller, with no board flag, so both modes behave alike; `PERIPHERAL_TIMEOUT` stays defined for a peripheral
timeout the firmware cannot see (say in FW-051 which, if any, remain). FW-051's text updated.

## Minors

- `board_core.c:133`: `done_tick < queue->tick` never delivers a reply completed at tick 0xFFFFFFFF once the tick
  wraps (49.7 days at 1 kHz) and holds its slot; compare for inequality, and test at the wrap.
- `chips/README.md:44-45`: the counter pins' Renode handle is the GPIO port and line (the platform routes the line to
  the timer input, `stm32h7.repl:641-652`), as `chip.yaml` and R1's table have it; correct the README's wording.
- Say in the report that FW-051's controller state machine (`board.c:374-486`) is covered by the probe and R2's stub
  only, not by host tests.

## Commands

From `firmware/`: `cmake --preset host && cmake --build --preset host && ctest --preset host`; `cmake --build --preset
host --target firmware_include_check`; `cmake --preset stm32h7 && cmake --build --preset stm32h7` with 0 warnings; the
Renode probe (as the reviewer's, on the preset-built images). Chip file: `uv run python -m mechsim.design.chip --validate
chips/stm32h7/chip.yaml` (or the form the README gives). Before the commit: `uv run ruff check .`, `uv run ruff format
--check .`, `python3 tools/check_imports.py`, `python3 tools/traceability.py`.

## Report

Each item with file:line; the probe's numbers at the preset's flags; host test counts; the commit.
