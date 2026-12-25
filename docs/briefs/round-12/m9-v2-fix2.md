# M9-V2, second fix round

On `wip/12-v2` from f76999a. From the narrow re-check (`/home/user/coord-tools/review-m9-v2-recheck.md`, its numbers in brackets): no design that runs is refused in 394 edits against the oracle; six things to mend. Each with a test that fails on f76999a, but for wording.

1. **"As every case here leaves it: ..." goes** (N1; the coordinator's own item 2 of the first fix brief asked for it, wrongly). Where the cases' own values are the mistake, a sound design loses its `valid design` and is told as refused, under a file found by its folder's name. The case it was meant for, the gantry's open supply, is now told by the design itself. So: a line that only the cases bring stands at each case,
   with the value the case gives named; a design's entry says what the design says alone; "as said of the file itself" only when that very file (its resolved path, as the cases were checked against it) said that line in this command. `test_preflight.py:1109-1116` turns round. FAC-010, TST-030.
2. **The case's rate** (N2) is told as the design's `firmware.tick_rate`. Name the field where the value stands: `rates.control_rate: 333.3 Hz is not a whole number of hertz ...`, in `validate` and in the run, and the run tells the case's own `rates.physics_step` line beside it as `validate` does.
3. **The property test and the rails** (N3): `_check_rails` taken out is not noticed in 400 draws on the arm, and it is the rule this branch rewrote. Edits of `power.rails` (consumers, `gated_by`, `controller_rail`) and of the power wires among the draws, the gantry a base of its own; seeded faults on `_check_rails` (gone, one condition turned) that the short test sees on it. The docstring says what stays unseen: a line
   added beside a true one, what a case gives, the folder's files. The short test stays under 60 s on one worker; what needs more goes under `long_run`.
4. **An error inside a rule** (N4) ends `validate` and `suite` with an uncaught traceback: the file's entry says `the check of the design failed: <type>: <words>`, exit code 2, and the other files are still checked. (That `suite --write-baseline` puts `not_run` over a good entry is brief V3's.)
5. **No power component at all and an open supply** (N6): told, since no value can make it right.
6. **Texts:** FW-006 and the constant name the stack they hold for, 8 MB (N5; the bound stays); the message says "runs of '*'". The five raises that keep a statement of their own (484, 684, 785, 1289, 1692; N7) get their reason in `run_rules.py`'s docstring, a line each, as in your table.

Run: the test files of what you touch, `-n 2`; `test_preflight.py` with its `long_run` tests; `tests/invariant` without `long_run`; `validate test_cases designs` before and after (64 lines, the same).

Report per item: done or not, the words before and after, the test's name; the short sweep's time; commands and counts, and what you did not run; commit and whether pushed.
