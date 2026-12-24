# Review brief: M8-U2 (component types that say what they sense, act on and transmit)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-09-h1` at
a52e72f (branch `wip/11-u2`), extension built and current: no edits, no commits, no `uv sync`, no checkout.
`git diff cd45b3e a52e72f`. Brief: `docs/briefs/round-11/m8-u2.md`. Spec: LIB-008, LIB-007, LIB-021, DES-043, DES-058, BLD-005, BLD-025, and
lib.md's row "User-added types".

Scratch: `/home/user/scratch-11-u2-review/`, removed at the end. `-n 2` at most, one pytest at a time, split so that none runs
longer than a few minutes: two other reviewers share the four cores; 12 GB of disk. Every shell: `export UV_SYSTEM_CERTS=1; unset
UV_NATIVE_TLS`, `uv run --no-sync`. Call cap 45.

## Check, in this order

1. **A wrong result in silence.** The costly error: a user's type taken for something it is not, or a declaration read as another
   one. Write types of your own rather than copies: a gearbox stated as `lead_screw` with a dimensionless ratio, a belt whose
   ratio is the pitch circumference per turn, a sensor on the encoder built-in reading a `payload`, a brake type without `acts_on`,
   a transmission that names a `plugin.cpp` of its own beside its form, two forms' parameters in one type, a type at the tier
   below its stiffness. Work out by hand how far the machine should move and compare.
2. **`BUILT_INS` and `FORMS`** (`mechsim/library/registry.py`): entry by entry against what `_transmission`
   (`mechsim/builder/physics.py`), `core_wiring.py` and the C++ components read. One too many refuses a type that would run; one
   too few is a `KeyError` or a default in the middle of a run. The writer also refuses a declaration the built-in does not read:
   does that refuse a type someone could sensibly write? The pins folded in from `PORTS`: `inputs()`, `driven()`, `rail()`, `runner`, against
   what stood in the old table, name by name.
3. **Equality.** The copies' test (`tests/unit/test_library_user_copies.py`): does it try every type, target, field and form, and
   would it notice a copy that never ran? LIB-008's second half goes by that equality and does not run the LIB-021 references on
   the copies: is the argument sound, and does the row claim no more than it shows?
4. **`validate` and the run agree** (DES-058) for a user's switch, brake, belt, screw and gear, right and wrong, by files of your own; the
   lines name the instance and what to add, and read well to someone who never saw the code.
5. **Files of today.** A user's catalog written before this change: does one that ran still load, and does one that no longer does
   say what to add? Every shipped YAML valid; `schemas/component.json` against the models.
6. **Open values.** A rope's end point and `rest_length` left open: pending, not a crash, in `build`, `validate` and a run that closes them;
   a wrong rope beside an open one still refused.
7. **Rules.** The guard test's `ALLOWED` (four entries): forms of the neutral model only? A comparison of a type's name it misses?
   Changed tests weaker than before? Spec edits in the same commit, proposed marks, invariants 2, 3, 6, 7. The guide's two examples, followed as a
   reader would: do the words suffice to write the next type without asking?

Known: the contracts of `library/`, `design/`, `builder/` name the removed tables still (fix round). Naming the catalog folder in the
design is brief C1.

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence (the file you used and the output) and the
fix; what you probed that held; what you did not check. Write the full text to `/home/user/coord-tools/review-m8-u2.md` as well.
