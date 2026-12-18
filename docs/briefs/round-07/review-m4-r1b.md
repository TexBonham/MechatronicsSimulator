# Review brief: M4-R1b (the H7 board layer on board interface 3.0)

Stage review from the spec and the diff (W-02), Fable, fresh, read-mostly. Reviewed alone, not with K3 (round 7 ruling
10 is amended: the K group's 3.0 header cannot land without R1b removing R1's copies of the block declarations, so R1b
lands with the K group in landing 3). Subject: `wip/07-r1b` in the worktree `/home/user/MechatronicsSimulator-07-r1b`,
commit c49f19a on 1f15b32 (the coordinator's merge of K2 Part A 05a7c2c onto the round head, spec conflicts resolved).
Diff: `git diff 1f15b32 c49f19a`. Brief of record: `docs/briefs/round-07/m4-r1b.md` (in the coordinator's checkout
`/home/user/MechatronicsSimulator`); ADR 0018 ("Semantics per tick", "Capacity invariant", "HX711 representation",
"Reset, brownout, freeze, slow-down"); ADR 0019's Consequences for `firmware/board/<chip>/`; the R1 review's "For
R1b" items (in `docs/queue.md`, round 7, R1). The writer's report is in your prompt. The pinned Renode release and the
client are in `/home/user/scratch-07-r1`; the writer's probe is in `/home/user/scratch-07-r1b/probe/`. Your scratch:
`/home/user/scratch-07-r1b-review`. Call cap 45. No core C++ build (another writer holds that lock); firmware builds
only.

## Check, in this order

1. The target's bus semantics against native mode's (ADR 0018): request order, one at a time, delivery in the first
   tick starting at or after the end (at least one tick after the request), completion order, at most 8 outstanding
   with the rest of a tick's requests in the next tick's refused list. Read the pure functions in `board_core.c`
   (lines 79 to 199) and their host tests: can each test fail? Where will native and emulated differ (Renode's I2C
   model completes at the register write, so emulated timing is the board layer's, not the bus's): state it for R2's
   cross-mode tolerance (CTL-015).
2. The I2C controller use (`board.c` `init_i2c`, `i2c_begin`, `i2c_step`, `i2c_abort`, `service_bus`): one NBYTES chunk
   of at most 29 bytes per write, STOP or AUTOEND at the end of every write, repeated start for reads (the R1 review's
   framing constraint on the overlay's target); NACK and the timeout rule (twice the ADR 0018 clock count of active
   service; on timeout a controller reset and `PERIPHERAL_TIMEOUT`); service after the step burst and before the
   T/2 - 2q deadline.
3. The HX711 frame path: `frame_ready` latched at tick start, 25 to 27 pulses at 1 microsecond high and low (54
   microseconds for 27, inside the window), the word sign-extended into the next tick with `frame_read_done`, a read
   while not ready returning the last word; host tests at 0x800000, 0x7FFFFF, 0, 0xFFFFFF.
4. The blocks now from the header: only the H7 addresses, SysTick constants and board functions left in
   `board_blocks.h`; `nm` addresses unchanged. Note: K2b's header (on `wip/07-k2`, landing with this) adds
   `MECHSIM_BOARD_FLAG_CONTRACT_ERROR` 0x20 (round 7 ruling 11); R1b truncates or answers ERROR on broken outputs today.
   Say exactly where the board layer must set the flag (a small integration fix the coordinator will apply on landing 3)
   and whether truncation then still happens.
5. `chips/stm32h7/chip.yaml`: validates; the 58 pins, modes and Renode handles match R1's README table; I2C1's 1 MHz
   limit sourced; the brownout threshold 1.58 V marked to check; the counter pins' handle form (GPIO port and line here,
   the timer and channel in `chips/README.md`): which is right for R2's client?
6. Spec and tests: FW-050 to FW-052 against the code; the three Python strict stubs naming R2; FW-036 and FW-037 texts
   after the change; traceability.

Commands: from `firmware/`, `cmake --preset host && cmake --build --preset host && ctest --preset host`,
`cmake --build --preset host --target firmware_include_check`, `cmake --preset stm32h7 && cmake --build --preset
stm32h7`; `uv run python -m mechsim.design.chip --validate chips/stm32h7/chip.yaml` (or the form the README gives).
Avoid `uv run pytest` here (it would start a core build).

## Verdict

Accept, accept with fixes, or reject, with findings by severity (blocker, major, minor) at file:line with evidence,
separating what R1b must fix from what belongs to the landing's integration fix, R2 or the owner.
