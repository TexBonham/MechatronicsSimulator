# Review brief: M8-V1 (what a run would refuse, `validate` refuses; the guide)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-10-v1`,
branch `wip/11-v1` at 09a3bc0, extension built: no edits, no commits, no `uv sync`. `git diff 3d9aacd 09a3bc0`. Brief:
`docs/briefs/round-11/m8-v1.md`. Spec: DES-058 (new), FAC-010, TST-027, TST-030.

Scratch: `/home/user/scratch-11-v1-review/`, removed at the end. `-n 2` at most, one pytest at a time: a writer shares the
four cores; disk is tight. Every shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`, `uv run --no-sync`. Call cap 50.

The writer says one test stays red by design: `test_the_code_names_a_shipped_type_in_no_other_place` (a map in U1's file; the
coordinator adds the entry). Another writer (U1) is replacing type names by declared built-ins in the wiring beside this.

## Check, in this order

1. **A design that runs is never refused.** The costly error. Try to make `design_problems` refuse something a run accepts:
   designs unlike the arm and the gantry (a motor on a lead screw, two motors on two rails, a sensor on a passive joint, an
   IMU alone, a driver whose step pin another part drives, open values everywhere, no motor but a power supply, `fixed`
   joints between shaft and gear, a design whose firmware only reads), CMake forms (macro, function, `foreach`, comments,
   brackets, upper case, a target spread over lines), a firmware tree that is a link. A run is the judge, not the reading.
2. **A design that a run refuses is named.** Plant mistakes of your own, not the writer's list. Is the line right, is the thing
   it says to add the thing that fixes it (do it and run), and are there lines that send the reader the wrong way when two
   mistakes meet?
3. **The duplicate rules.** `preflight.py` is 823 lines and states again what `core_wiring.py`, the core's signal layer and
   the builder enforce. Where it restates, what keeps the two from drifting: is the property test strong enough to catch a rule
   added to one side only? Could a rule call the run's own function instead? Name the worst case.
4. **The guide.** Follow it as a newcomer with only the page and the command line, in a folder outside the repository, and
   change something in it (another joint, another part). Where are you stuck, what is wrong, what is not said? Are its
   physical statements right (torque, ratio, the case's limits)?
5. **`--design`, the baseline and the facade.** Paths that are links, relative, on a folder of cases of two designs; a baseline
   that must stay byte for byte; the decision that saving through the facade is held to the schema alone. Does a `validate`
   on a case stay quick?
6. **Rules.** Spec edits in the same commit, proposed marks, nothing loosened, invariants 2, 3, 5, 7 and 9, plain words in every
   line a user sees.

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence (the design you used and both outputs) and
the fix; what you probed that held; what you did not check. Write the full text to
`/home/user/coord-tools/review-m8-v1.md` as well.
