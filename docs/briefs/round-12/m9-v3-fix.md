# M9-V3, fix round

On `wip/12-v3` from 5abb334, with D1's head merged first (`git merge --no-ff wip/12-d1` at 262897c; its own fix round runs beside you and comes at the landing). From the stage review (`/home/user/coord-tools/review-m9-v3.md`), the invariant audit, and what D1 left in V3's files. The rule over all of it: a warning that a sound design gets is worse than a mistake that gets none.

1. **"Pressed over more than half the travel"** (review 1) hits flags, zone switches and a home switch read inverted. The files cannot tell a reversed switch from an inverted one. The design's line stands only for a switch with `normally_open: true` that reads pressed over at least 0.9 of the travel: a named constant, DES-061 says that it is chosen and why (a home or end switch takes the last tenth). The start line, too, only for
   `normally_open: true`, and no longer held back by the design's. Its words (review 5): "firmware that takes the first pressed reading for home ...", true whatever the firmware does. The reviewer's table of sound switches gives no line; P1's mistake 1 still gives one.
2. **Coils** (review 2): crossed is told only of a motor with two coil pins; with four, no order is judged; a missing wire is told of any count. The two orders of the review as tests.
3. **Told once in a suite** (review 4): the design's warnings stand at the first case of that design in a suite's report, as in `validate`. DES-061 takes SCO-008's words: neither the recording nor the baseline has them (the report file does).
4. **A look that fails itself** (review 8): `validate` ends with 2, as an error of the check does since V2 (TST-030); `run` and `suite` keep their result and say it. DES-061.
5. **What no run reads** (audit 2; `likely_mistakes.py:343`, by `reads()` in `library/registry.py:106`) can fall behind and turn a warning false. A test that finds it out from the runs and not from the table: for every value the warning can name, another value gives the same run, and a value the table calls read gives another (or say which cannot be shown so). DES-061 names the exemption for a type with a `plugin.python`.
6. **From D1:** (a) `facade/service.py`: `DiffEntry`, `_diff_entries` and `_diff_text` carry and print `Change.files`, so that `mechsim suite` names the file beside the design that changed, as `--report` does. (b) **Condition of D1's landing:** a run ended because a file changed or was saved again (`runner.FILE_CHANGED`; before the start and after the integrity results) replaces no `pass` or `fail`: a test for both places through
   `suite --write-baseline`, the file untouched to the byte.
7. **Texts:** FAC-010 says "the protocol's messages do not change" and changes two (review 9); `web/app.js` stands an answer without `warnings`; the guide's row on the switch ("It is pressed at the start" holds for a start on that side); DES-061 names what gets no line (review 10: grounds wired to each other and to no supply; a joint without limits; a driver of another built-in); `docs/human-test.md:12`: `validate` warns, the gantry
   shows three.

Settled by the coordinator: the guide's two rows stay out; the gantry's three lines stay (gate list); a criterion that ran and could not be measured still replaces a `pass` by `error` (review 6, for the owner).

Run: `test_likely_mistakes.py`, `test_preflight.py` with its `long_run` tests, `test_cli.py`, `test_facade_service.py`, `test_design_guide.py`, `test_design_files.py`, `test_scoring.py`, the browser test (say whether it ran or was skipped: the review's was), `tests/invariant` without `long_run`, ACC-044; `validate test_cases designs`: 64 lines and three warnings. `ruff check .`, `ruff format --check .`, `mypy mechsim`, read.

Report per item: done or not, the words before and after, the test's name; commands and counts, and what you did not run; commit and whether pushed.
