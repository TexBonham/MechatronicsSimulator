# M4-R2b: the Renode runtime, continued (the client's failure modes, Parts C, D and E)

R2 (`docs/briefs/round-07/m4-r2.md`; read it in full: Parts C, D, E, the rules and the commands bind this brief) committed
Part A (b6832a4: the measurements, the licence record, the vendored client, the include rule) and Part B (851c285:
`RenodeControllerRuntime` with the lifecycle, the start-up script with the seed first, the load checks, lockstep, the
time, startup and one-tick checks, the board flags, freeze, reset and brownout; CTL-027 to CTL-033) on `wip/07-r2`, and
stopped at 136 calls. Its measurements (Renode 1.17.1 pinned, the gantry image at `-O2 -g`): `run_for(1 ms)` 1.4 to
2.0 ms of wall time; socket calls 25 to 120 microseconds, in-process 1 to 3; a full gantry tick 3.2 to 3.8 ms on the
socket; the quantum without effect from 100 down to 10 microseconds; G1 to G4 emulated predicted at 7.5 to 12.5 minutes
against the 60-minute job. The socket transport stays (ADR 0019 decision 1: the in-process one would put .NET inside the
Python process under the sanitizers, and the socket does not dominate).

Agent: module-writer (Opus), FRESH (this brief, R2's brief and its two commits are the handoff), in the worktree
`/home/user/MechatronicsSimulator-07-r2` on `wip/07-r2` (tip 851c285; builds present). Read first: both briefs;
`git show --stat b6832a4 851c285` and the messages; `core/controller/renode/` as R2 left it; the vendored client's README.
The pinned Renode is in `/home/user/scratch-07-r1`; R2's harness and measurements in `/home/user/scratch-07-r2`; your
scratch `/home/user/scratch-07-r2b`. Call cap 150; at the cap stop with a handoff note. Commits per part, no trailer, no
push; author the configured identity (check `git config user.name` gives Tex Bonham). The machine is shared:
`MECHSIM_JOBS=2`; never leave a Renode child or a test process running when you stop (R2's orphaned children held the
build lock for 20 minutes): kill what you started, by process group.

## 1. First: the client's failure modes (ruling 19, round 7, planned default; invariant 7)

The pinned socket client calls `exit(EXIT_FAILURE)` on a socket error and blocks forever on a clean close, and writes
without `MSG_NOSIGNAL`, so a dead Renode can kill the host process, hang it, or raise SIGPIPE, instead of ending the run
with `ControllerError` (CTL-019). Ruling 19: patch the vendored client locally, as little as the failure modes need: a
socket error returns an error to the caller (the API's `renode_error_t` path) instead of exiting; every receive has a
timeout from the runtime's configuration and a clean close is an error; sends use `MSG_NOSIGNAL`. Keep the patch as a
file beside the client (`patches/0001-*.patch`, applied in the tree, the pristine release recoverable from the
checksums in the README), list each change in the README's licence and provenance section, and test each failure mode
with the runtime: Renode killed mid-run, the connection closed by Renode, a stalled Renode past the timeout: each a
`ControllerError` with the kernel time, the cause and Renode's log tail, the host process alive, no orphan child. The
owner confirms the patch at the gate (ADR 0019 decision 5 says vendored unchanged: the README states the deviation).

## 2. Part C: the pin map (R2's brief), with the callback barrier

Callbacks arrive with no ordering against `run_for`'s return. Before counting a period's step edges, wait (bounded, in
wall time from the configuration) until the counted rising edges per axis equal the debug block's emitted pulse counts
for that period; a timeout is a `ControllerError`. Then encoder edges in Gray-code order on the chip file's A and B lines
before `run_for` (FW-039's exact-count criterion across the 16-bit wrap), step edges signed by the last direction
callback, digital levels, the ADC at the code's centre (16 bits, the unit stated), UART transmit through the USART's file
backend, receive through `WriteChar` (R2 measured 0.85 ms per byte through `run_script`), the refusals by name.

## 3. Part D: buses and frames (route 2), as R2's brief states it

## 4. Part E: wiring, determinism, tests, as R2's brief states it

Also: the directory image build (`FirmwareImage` naming the firmware tree: build the `stm32h7` preset before the run,
passing `MECHSIM_H7_I2C_BUS`, `MECHSIM_H7_FRAME_CHANNEL`, `MECHSIM_H7_I2C_HZ` from the design's bindings, which K3 set
for the gantry: I2C1 bus 0 at 400 kHz, frame channel 0); R1's Renode stubs FW-034, 035, 037, 038, 039, 050, 051, 052 and
CTL-031 converted where the runtime now reads what they name; CTL-022 over a gantry case run twice emulated. K3b (on
`wip/07-k3`, landing soon) moves the gantry design onto the H7 with its IMU and frame channel: use `origin/wip/07-k3`'s
`designs/gantry/` read-only for the emulated gantry case if it has not landed on the round branch when you need it, and
say which you used.

## Report

The client patch and each failure mode's test; per part done or handed off; the cross-mode differences found (CTL-015);
stubs converted; test counts; commits; a handoff note if any.
