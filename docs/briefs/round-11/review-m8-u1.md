# Review brief: M8-U1 (a user's own parts, and types known by what they are built on)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-10-b1`,
detached at e7279dd (branch `wip/11-u1`), extension built and current: no edits, no commits, no `uv sync`, no checkout.
`git diff 3d9aacd e7279dd`. Brief: `docs/briefs/round-11/m8-u1.md`. Spec: LIB-007, LIB-008, LIB-009, LIB-039 and lib.md's
open-parameter rows. What was measured before: `docs/briefs/round-10/lib-008-user-types.md`.

Scratch: `/home/user/scratch-11-u1-review/`, removed at the end. `-n 2` at most, one pytest at a time: a writer shares the four
cores; disk is tight. Every shell: `export UV_SYSTEM_CERTS=1; unset UV_NATIVE_TLS`, `uv run --no-sync`. Call cap 50.

Known and settled: the writer's five `test_joint_backlash.py` failures came from a stale extension in its worktree; the
coordinator ran them on this code with a current one, 22 passed.

## Check, in this order

1. **A wrong result in silence.** The costly error. Is there any path left where a user's part, type, bearing, rope or grade is
   given and the shipped one is read, or none is and nothing says so? Do not trust the list of `default_registry()` uses: find
   them yourself, `mechsim/scoring`, `record`, `viewer`, `facade` and the builder's structural code included, and try each with a
   part of a user's catalog that has a value of its own.
2. **`BUILT_INS`** (`mechsim/library/registry.py`): per built-in the category, parameters with dimensions, and pins it reads.
   Check it against what `core_wiring.py` and the C++ components really read, built-in by built-in: an entry too many refuses a
   type that would run; one too few is a `KeyError` or a default in the middle of a run. Is it a second copy of the shipped
   catalog that can drift, and what test would notice? A parameter with a default, an optional one, one in a higher tier.
3. **Parts across files.** Order of files, two files that need each other, a part of a type stated in the user's own second
   file, a type redefined, the same name twice, an empty file, a part above its type's tier, `placeholders`, serial and frame
   devices, a torque-speed curve in the wrong unit. Does the error name the file and the part? Does a shipped file still load as
   before, and does `validate` on a user's folder agree with `load_registry` on it?
4. **By category instead of name** (`fastener_grade`, the approximation tiers, `core_type`): a type whose built-in and category
   disagree; a Python-only type; `signals.slow_path` naming a user's type on a shipped built-in.
5. **The guard test** (`tests/invariant/test_known_by_built_in.py`): write a comparison of a type's name it does not find
   (`match`, a dict lookup, `in` a constant, `startswith`, an f-string). Which matter?
6. **Rules.** Changed tests (`test_data_files.py`, `test_runner.py`, `test_signal_tiers.py`, `test_serial_wiring.py`): is any
   weaker than before? Spec edits in the same commit, proposed marks, nothing loosened, invariants 2, 3, 6 and 7; no name of a
   design.

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence (the file you used and the output) and the
fix; what you probed that held; what you did not check. Write the full text to `/home/user/coord-tools/review-m8-u1.md` as well.
