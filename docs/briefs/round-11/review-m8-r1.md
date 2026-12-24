# Review brief: M8-R1 (a tool's rated load, and a stepper outside its model)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-09-s1`
at 7ad834b (branch `wip/11-r1`), extension built and current: no edits, no commits, no `uv sync`, no checkout.
`git diff cd45b3e 7ad834b`. Brief: `docs/briefs/round-11/m8-r1.md`. Spec: INT-039, SCO-033, LIB-021, LIB-022, LIB-031, BLD-036,
TST-043, TST-044, INV-023 and the open-parameter rows of `int.md` and `lib.md`.

Scratch: `/home/user/scratch-11-r1-review/`, removed at the end. `-n 2` at most, one pytest at a time, split so that none runs
longer than a few minutes: two writers share the four cores; disk is tight (12 GB). Every shell: `export UV_SYSTEM_CERTS=1; unset
UV_NATIVE_TLS`, `uv run --no-sync`. Call cap 45.

## Check, in this order

1. **A load read wrong in silence.** The costly error: a tool that is over its rating and no row, no note, or a number too low.
   Work out by hand what the payload pulls on the tool's body, then read it from runs of your own: fixed, welded and released,
   picked up in the middle of a run, on a rope, a `payload_change` while it hangs, a payload with drag, an attachment off the
   tool's own body (a child or parent of it), two tools, a tool on a body reached through a fixed joint, a payload a design's own
   rope ends at (`BuildResult.payload_ropes`). `payload_loads` finds the run's own bodies as those the build's model does not
   name: what else can that be true of, and which attachment does it miss?
2. **The gantry's G7 and G9.** Both carry 2 kg and read 15.2 kg, about 129.5 N, 0.05 to 0.07 s after an e-stop and a power loss. The
   writer did not trace it. Is it the brake stopping the lift, by its torque and the moving mass (work the deceleration out), a
   ring of the weld or the rope, or a wrong number? An owner reads this line first.
3. **The mass it is stated as.** F_peak x load factor / |g|: the factor once, `design_load_carried`, `evaluate_from`, no gravity,
   gravity not along z, a sample that is not finite, the 1e-8 margin (derive it again; does it hide anything a user would see?).
4. **SCO-033.** A run that leaves the range and gets no line, or stays in it and gets one: a motor through a gear, a shaft turned by
   its load with the driver off, `microsteps` set by an override or a case, a curve in another unit, a lost motor whose
   shaft stands still while it is commanded past the last speed (the shaft never gets near 99 %: does the report say anything?),
   a not-valid interval. The two constants against LIB-022's rows and the test that ties them.
5. **Contracts.** `severity` accepted on `rating` alone and refused elsewhere with words; `CheckRow.labels` absent from every other
   check's JSON, so no archive or file of a shipped run but the gantry's changes; `copy.copy` of a shared check; the registry the
   run was given is the one read (LIB-007); no numpy `@`, `dot`, `linalg` or `arctan2` on a value that reaches a file (INV-023's row
   says which are allowed: `np.linalg.norm` is used here).
6. **Tests and rules.** Do the deliberate breaks fail (1 % in the force, g, the factor)? `test_scoring_steppers.py` and
   `test_integrity.py` changed: is either weaker than before? Spec and code in one commit, proposed marks, invariants 2, 3, 6, 7.

Settled, not yours: a flagged `fail` row changes no case's status, as with every other post-run check (goes to the owner).

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence (the file you used and the output) and the
fix; what you probed that held; what you did not check. Write the full text to `/home/user/coord-tools/review-m8-r1.md` as well.
