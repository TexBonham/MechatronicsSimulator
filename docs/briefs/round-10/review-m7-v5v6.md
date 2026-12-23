# Review brief: M7-V5 (units and part tiers), M7-V6 (reference test per type), V4's fix round

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-09-s1`,
branch `wip/10-fix3` at 10ccae8, extension built: no edits, no commits, no `uv sync`. Three diffs:

- V5: `git diff 64bf11d 766443a`, brief `docs/briefs/round-10/m7-v5.md`. Product code: the one that matters most.
- V6: `git diff bdd4239 894ef8d` and the proof loads, `git show 61b108b`; brief `m7-v6.md`.
- V4's fix round: `git show 10ccae8`.

Your own scratch: `/home/user/scratch-10-v5v6-review/`. `-n 2`; other agents share four cores and 15 GB, and the container ran
out of memory today: one pytest at a time. Call cap 55. Every shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`.

## Check, in this order

1. **V5, units** (`mechsim/units.py` and every field that uses it). Four kinds: angle, ratio, angular speed, frequency. Try to
   get a wrong number through: units pint accepts under other names (`degree`, `arcmin`, `revolutions_per_minute`, `cycle`,
   `count`, `ppm`, `%`), powers and products, `deg` inside compound units, offsets, exponents, a unit in a place the
   schema's `dimension` strings give, `--set` overrides, sweeps, variations, baselines, FEA import, URDF and STEP import.
   Is any field given the wrong kind? Does a refused text name the field and file? Was any shipped number changed (the
   author says none; G1's recording differs in the stored design file only)?
2. **V5, tiers** (`ComponentType.tier_values` and its callers). Is there any place left that reads a value above the part's
   tier (builder, integrity, driver, scoring, facade, viewer, FEA export), or that reads the raw catalog entry? Are the six
   relabelled parts' new labels right for how they run? Is refusing an override above the tier right for every type?
3. **V6's references.** Rederive five of the eleven expected values and their tolerances. Does each test drive the type
   through its normal path with the shipped part's values, and would it fail on a 1 % error in the value it is about? The
   fastener rounding rule (half a unit of the area's third figure plus one unit of the load's): derived, or fitted to the
   72 values? The two corrected proof loads (class 4.8: M4 2720 N, M7 8960 N): right by the class's stress and area?
4. **V4's fix round.** Is the LIB-008 table (20 of 24 types) right and complete? The owner decides from it. Check the
   "what it would take" column on two kinds. Does the guard fail when a new shipped type is added untried?
5. **Rules.** Spec edits in the same commit, proposed marks, nothing loosened, invariants 3, 6 and 7.

## Report

A verdict per part (accept, accept with fixes, reject), findings by severity with file:line, evidence and the fix, what you
probed that held, what you did not check. Write the full text to `/home/user/scratch-10-v5v6-review/review.md` as well.
