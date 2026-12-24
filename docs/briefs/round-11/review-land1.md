# Re-checks for landing 1 (S1, V1, U1 merged)

Narrow, by the two stage reviewers, resumed. Read-only: no edits, no commits, no checkout, no `uv sync`, no push. Each has a
worktree of its own with a current extension, detached at a snapshot of the landing. `-n 2` at most, one pytest at a time, in
parts that end within a few minutes; leave out `long_run`, CI runs it. Call cap 15 each. Scratch under `/home/user/`, removed.

## V1's reviewer (`/home/user/MechatronicsSimulator-10-v1`)

`git diff 09a3bc0 8f92ea0` and `m8-v1-fix.md`. Your eight findings: closed or not, each by the case you found it with. Then:

- the new reading of `CMakeLists.txt` (`_names_from_variables`, `_understood`): one more way of your own for a design that runs to be
  refused, and one for a tree without the application to pass that the old text refused;
- an open value anywhere must give no line that a closed value would take away;
- the baseline rule by message text: a message the driver raises for this and the pattern misses.

## U1's reviewer (`/home/user/MechatronicsSimulator-09-h1`)

`git diff e7279dd 9a3f673` and `m8-u1-fix.md`: M1 to M3 closed or not, by your own files. Then what the landing itself adds, which
no one has reviewed: the registry passed through `validate_test_case_file`, `load_test_case` (`mechsim/testing/schema.py`),
`mechsim/facade/files.py` and `Facade.run_id_of`, `_check_identity`; the test
`test_what_validates_with_a_users_part_runs_and_is_archived`; LIB-007's open-parameter row. `git diff 8f92ea0 <snapshot> --
mechsim/facade mechsim/testing/schema.py`. The writers never saw each other's code: a design file that names a user's part, checked by
`validate` (V1) and run (U1): do they agree on each part category? Known and left to brief C1: the live wiring
(`facade/core_wiring.py`), the viewer's geometry, `list_designs`, FEA and STEP import read the shipped catalog, in words.

## Report

Each: accept, or what is still open, with file:line, the evidence and the fix. What you did not check.
