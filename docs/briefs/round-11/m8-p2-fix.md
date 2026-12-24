# M8-P2 and P3, fix round

One writer (P2's, resumed) for both halves: on `wip/11-p2`, first `git merge --ff-only wip/11-land4` (36dcf77, which holds both halves). From the invariant audit (`tests/CLAUDE.md`, variations) and the
stage review (`/home/user/coord-tools/review-m8-p2p3.md`; its numbers in brackets). `designs/GUIDE.md`, `docs/spec/acc.md` and the tests of both are yours for this round. Each item with a test that fails on
36dcf77, but for wording.

1. **`validate` against the run (M1).** Two refusals that need the case and its design alone still pass `validate`: rates that do not fit (`core_driver.py:588`, `rates: {physics_step: 3 ms}` on the lift) and
   `integrity.evaluate_from` after the last sample (`integrity/plugin.py:433`, today told after the whole run). Both into `start_problems`, through one function the driver and the check share. Where the end is not
   known from the case (it ends on a message or a state), only what is certain: past `max_duration`. TST-030's "not told" list then says what is so.
2. **Every wrong part is told (M2).** `library/schema.py:1087` stops at the first part that raises: a file with three mistakes is told one. Collect per part and per value, raise once; a form error beside them hides
   nothing it need not. `test_library_user_parts.py:178` pins one of two: correct it.
3. **Variations (audit).** `draw_variation` raises at the first bad parameter; TST-030 says all at once. Collect them.
4. **One error, one item (L4).** The facade's `errors` hold one line an item (the browser joins them); the second line of a cause in the printed run report stands under the first, indented; `suite --write-baseline`
   names the cause once.
5. **"At most" is so (L1).** The rated-load line rounds the load up, never above the capacity: 0.794046 reads `at most 0.795 kg`. The guide's line follows (its test compares the two).
6. **A sweep over an open parameter (L9, older than the round).** Every run of it fails with `sweeps[0].parameter: references undeclared open parameter ${t0}`, and `validate` says "valid case". Find out whether it ever ran.
   If the cause is one place in `prepare` or `_assign`, repair it with a test that runs such a sweep; if it is more, let `validate` say it cannot run, and report.
7. **Texts.** FAC-010 "in the file's words, none of the reading program's": no stronger than so, places are paths with indexes from 0 (L3). TST-044: an open value is taken, and judged when it is closed (L6).
   ACC-055: the law gives an upper bound of what is left of the loss (L7). The guide: `static_start` needs `evaluate_from` at two physics steps or later, 2 ms at the default step; the box's centre is 60 mm below
   the farthest reach of the body's shapes from its origin, in whichever direction that is (L8). `part 'x': part 'x' parameter` without the double (L9). `tests/CLAUDE.md`: the lines of `test_scoring.py`
   (860) and `test_facade_service.py` (755).

Not taken: L2 (the model's fields, not the type's: the next refusal says it), L5. For the owner: M3 (`state:` as a number is refused before the run; a contract). The guide stays within 480 lines.

Run: the test files of what you touch, `-n 2`, one group at a time; `tests/invariant` without `long_run` once in the background. CI has the rest. No recording, archive or stored result changes.
