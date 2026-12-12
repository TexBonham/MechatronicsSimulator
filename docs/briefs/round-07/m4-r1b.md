# M4-R1b: the H7 board layer on board interface 3.0 (I2C mailbox, HX711 frames, the blocks from the header, chip.yaml)

Round 7. R1 (landed, landing 1) built the H7 board layer against header 2.2 and listed what waits for K2's 3.0 header:
the I2C controller on I2C1 through the bus fields, the HX711 bit-bang through the frame fields, the constant and debug
block declarations moved to the header, and `chips/stm32h7/chip.yaml` on K1's schema. K2 Part A (05a7c2c on
`wip/07-k2`) gave the 3.0 header: ADR 0018's mailbox and frame fields, the per-tick zero fill, and the blocks with R1's
names (`mechsim_board_constant_block` / `mechsim_board_constants`, `mechsim_board_debug_block` /
`mechsim_board_debug`, the fault record, magics, layout version 1, fault kinds and flags including
`MECHSIM_BOARD_FLAG_UART_OVERRUN`), not the H7 addresses. K1 (b572fb8) gave the chip schema's bus modes, peripheral
instances, clock limits and Renode handles.

Agent: firmware-builder (Opus), fresh, in a new worktree `/home/user/MechatronicsSimulator-07-r1b` on `wip/07-r1b`,
cut from `round/07-milestone-4` with K2 Part A merged in (`git merge 05a7c2c`; that brings K1 and K2 Part A; do not
merge later K2 commits). Read first: this brief; `docs/briefs/round-07/m4-r1.md` and the R1 review's "For R1b" items
in `docs/queue.md` (round 7, R1); ADR 0018 ("Semantics per tick", "Capacity invariant", "HX711 representation",
"Reset, brownout, freeze, slow-down"); ADR 0019's Consequences for `firmware/board/<chip>/`; the 3.0 header
`board_interface/mechsim_board.h`; `firmware/board/stm32h7/` and `chips/stm32h7/` as R1 left them; `chips/README.md`
and `mechsim/design/chip.py` (K1). Call cap 100; at the cap stop with a handoff note. Commits, no trailer, no push;
author the configured identity (check `git config user.name` gives Tex Bonham).

## Items

1. The blocks from the header: delete R1's declarations from `board_blocks.h` (the header now owns the types, names,
   magics, flags and fault kinds; keep only the H7 addresses, the SysTick constants and the board functions), so the
   build has one definition. The linker ASSERTs and the CI `nm` checks keep the addresses.
2. I2C1 through the mailbox (PB8 SCL, PB9 SDA, AF4): each tick, take `bus_request[0..count)` for the I2C bus the chip
   file binds; run them on the controller in request order, one at a time; deliver each completed transaction's reply
   in the first tick that starts at or after its end, so at least one tick after its request (ADR 0018), in completion
   order; at most 8 outstanding (accepted, in flight or completed and undelivered), the rest of a tick's requests
   listed in the next tick's `bus_refused_tag`, never dropped silently; status NACK on an address or data NACK, ERROR
   on a timeout (state the timeout in bus clocks and why). From the R1 review: send the register pointer and the data
   of a write as one NBYTES chunk of at most 29 bytes and end every write with STOP or AUTOEND (the overlay's target
   frames on FinishTransmission; a repeated start to another device without STOP would be joined wrongly); a read is
   a write of the pointer, a repeated start and the read. The queue and delivery logic as pure functions in
   `board_core.c`, host-tested: request order, completion order, the capacity of 8 with the refusal list (a burst of 9
   in one tick refuses the ninth, listed next tick), delivery no earlier than the next tick.
3. HX711 through the frame fields (PE2 PD_SCK, PE3 DOUT; one channel, channel 0 unless the chip file says otherwise):
   `frame_ready` latched at the start of the tick from DOUT low; `frame_read` 25, 26 or 27 bit-bangs that many pulses
   after the tick (inside the tick's budget: state the pulse width and the time for 27 pulses against the window of
   FW-035), the 24-bit word sign-extended into `frame_value` in the next tick with `frame_read_done` 1; a read while not
   ready returns the last word again with `frame_read_done` 1 (ADR 0018); power-down by holding PD_SCK high is not
   used by the board layer. Host tests for the word assembly (0x800000, 0x7FFFFF, 0, 0xFFFFFF) and the not-ready rule.
4. The zero fill and the per-tick semantics now as the 3.0 header states them (FW-036 text updated if needed).
5. `chips/stm32h7/chip.yaml` on K1's schema: the pins R1's README table lists, with modes, peripheral instances
   (I2C1 on PB8 and PB9), the I2C peripheral's clock limit (the H7's I2C at Fast-mode Plus, 1 MHz, with its source),
   the platform and overlay paths, and the Renode handle per pin; validated with
   `uv run python -m mechsim.design.chip` (or the test that validates shipped chips); `chips/stm32h7/README.md`
   updated. No SVD (owner item).
6. Spec: new FW rows for items 2 and 3 numbered from FW-050 (K2b may take FW-041 to FW-049), each with its host test,
   and the Renode-observed halves as strict stubs naming R2 or R3.

## Commands

From `firmware/`: `cmake --preset host && cmake --build --preset host && ctest --preset host`; `cmake --build --preset
host --target firmware_include_check`; `cmake --preset stm32h7 && cmake --build --preset stm32h7` with 0 warnings; the
smoke script once at the end if items 2 and 3 changed what it exercises (Renode is in `/home/user/scratch-07-r1`).
Python: `uv run pytest tests/unit/test_chip_schema.py tests/unit/test_fw_board_stm32h7_stubs.py -q` plus any new
file. Before each commit: `uv run ruff check .`, `uv run ruff format --check .`, `python3 tools/check_imports.py`,
`python3 tools/traceability.py`. No core C++ build.

## Report

Each item done or deferred with file:line; the host test results; the H7 build; the chip file validated; new FW rows
and stubs; commits; a handoff note if any.
