# Review brief: M4-K4d (the gantry firmware's tick within the H7's budget)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only, narrow. Subject: `wip/07-k4d` (0488ce2 and any
later commit), cut from landing 9 (d6b2f73). Diff: `git diff d6b2f73 origin/wip/07-k4d`. Brief of record: `m4-k4d.md`
(coordinator's checkout `/home/user/MechatronicsSimulator/docs/briefs/round-07/`); round 7 ruling 32; ADR 0019 decision 2
(the T/10 tick budget, the step-pulse window). The writer's report is condensed in your prompt. Use your own detached
worktree (`git -C /home/user/MechatronicsSimulator worktree add --detach /home/user/MechatronicsSimulator-07-k4d-review
origin/wip/07-k4d`, removed when you finish); scratch `/home/user/scratch-07-k4d-review`. Call cap 40. `MECHSIM_JOBS=2`,
`-n 2`; kill every Renode child you start; the pinned Renode:
`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode`. The build lock is shared: prefer the
writer's built trees in `/home/user/MechatronicsSimulator-07-k4d` for runs at the same commit.

## Check

1. Exactness: `isqrt64` by squares and each cap's root taken only where the cap can bind. Is the new `isqrt64` the floor
   square root for every uint64 input the firmware can pass (its range, the boundary values, perfect squares, 2^64 - 1 if
   reachable)? Is "only where the cap can bind" a proof (the skipped root could not have been the minimum) or a heuristic?
   The writer's evidence: old against new replay, 46048 ticks byte for byte; the native baseline's 392 entries equal; host
   ctest 159 of 159. Can a host test show a divergence the replay would miss (a case outside the replayed ticks)?
2. The measurement: the runtime's worst-tick accessor (standard types, CTL-017) and the session file `worst-tick.txt` the
   runtime now writes (the Python side cannot reach the runtime). Is the file a reasonable test seam, documented, and
   harmless to a run (written where, when, on every path)? The `bind_cosim.cpp` and `renode_unavailable.cpp` edits: what
   do they expose, and does the non-Linux build still compile (MSVC: read it, no unreachable-code or unused warnings as
   errors)?
3. The margin: worst ticks after the change G1 2233, G2 2990, G3 4099 (64.0 %), G4 2989, G12 4400 (68.8 %) against 6400;
   CTL-015's table prints them. Is anything near the bound left (the burst end against T/2 - 2q)?
4. The writer's open items: emulated G12 now runs to its end and scores fail: is that the same verdict as native G12 (the
   baseline's G12 statuses) or a cross-mode difference? 99 archive digests changed: the firmware's and the commit's, or
   anything else?
5. Spec and contracts (R-18): `fw.md`'s budget row with the measured worst tick and its date; the contract `CLAUDE.md`
   files.

## Verdict

Accept, accept with fixes, or reject, with findings by severity at file:line with evidence.
