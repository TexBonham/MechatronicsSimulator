# Review brief: M4-R2 and R2b, Parts A to C (the Renode runtime: measurements, the client and its patch, lifecycle, lockstep, the pin map)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/07-r2` commits b6832a4 (Part A),
851c285 (Part B), 4a82d5e (the client's failure-mode patch, ruling 19), 9fa4c82 (Part C), e0bc414 (clang-tidy and
sanitizer fixes), on the round head 4d402b6. Diff: `git diff 4d402b6 e0bc414` (29 files, about 7200 insertions; the
vendored client under `core/controller/renode/third_party/` is upstream code: review only its patch and its build
rules). R2c works in `/home/user/MechatronicsSimulator-07-r2` beside you (Parts D, E): do NOT use that worktree. Use your
own detached worktree: `git -C /home/user/MechatronicsSimulator worktree add --detach
/home/user/MechatronicsSimulator-07-r2-review e0bc414` and remove it when you finish (`git worktree remove --force`).
Briefs of record: `docs/briefs/round-07/m4-r2.md`, `m4-r2b.md`; ADR 0019 (decisions 1 to 7); rulings 18, 19 (in
`docs/queue.md`, coordinator's checkout `/home/user/MechatronicsSimulator`). The writers' reports are condensed in your
prompt. Pinned Renode in `/home/user/scratch-07-r1`; your scratch `/home/user/scratch-07-r2-review`. Call cap 70.
`MECHSIM_JOBS=2`; kill every Renode child you start.

## Check, in this order

1. Invariant 7 and the client patch: the six changes in `patches/0001-*.patch` against the pristine release (checksums in
   the README); every failure path returns an error to the caller and the runtime turns each into `ControllerError` with
   the period, the virtual time and Renode's log tail; no path left that exits, hangs or raises SIGPIPE; the three
   failure-mode tests (killed, closed, stalled) can each fail; no orphan Renode after any of them (the process group).
2. Lifecycle and lockstep (decisions 1, 2, 4): the version check against `tools/renode.lock`; the start-up script (the
   seed first from the run seed, invariant 4; the stock `i2c1` sensors unregistered; the quantum at most T/10 and dividing
   T); load checks through the constant block with addresses from the configuration or the ELF symbols (invariant 2);
   the time offset, startup rule and one tick per period; any board flag ending the run; freeze, slow-down, reset (virtual
   time not going back, R2 measured), brownout.
3. The pin map (decision 3, Part C): Gray-code encoder edges and the 32768 refusal; the step-callback barrier (bounded,
   shortfall, excess, both directions, the direction rule) and whether the barrier's wait can deadlock or pass early;
   the ADC at the code's centre in whole millivolts (the 10-code bound derived); UART receive and transmit limits.
4. The boundary (invariant 5, CTL-017): the include rule in `tools/check_imports.py` and its tests; no client type in
   `RenodeRuntimeConfig` or any public header.
5. The measurements (Part A) as recorded, and ruling 18's prediction (7.5 to 12.5 minutes for G1 to G4): do the numbers
   support it, and what did they not measure (step callbacks at speed; R2b estimates a few ms per tick moving)?
6. Spec and tests (R-18): CTL-027 to CTL-035, the reworded CTL-009, CTL-011, CTL-018; the stubs converted (CTL-008, 016,
   017, 019, 031, FW-034, 035, 037, 038) and kept; Renode tests skipping without `MECHSIM_RENODE_PATH`.
7. Anything Parts D and E (R2c) or R3 will trip on, including R2b's encoder-wrap finding (Renode's timer throws below 0;
   ruling 22 starts the counters at mid-scale).

Build and run (filtered, in your worktree): `MECHSIM_JOBS=2 tools/locked_build.sh core debug -R 'renode|controller'`
with `MECHSIM_RENODE_PATH` set to the pinned Renode for the Renode cases.

## Verdict

Accept, accept with fixes, or reject, with findings by severity (blocker, major, minor) at file:line with evidence,
separating what R2c (working on these files now) must fold in from what belongs to R3 or the owner.
