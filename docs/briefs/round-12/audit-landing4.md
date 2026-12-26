# Invariant audit before landing 4 (Sonnet)

Two diffs, read-only: E3's fix round, `git -C /home/user/MechatronicsSimulator-09-s1 diff e8b2952..23b3997`; L2, `git -C /home/user/MechatronicsSimulator-10-land diff 1a2e10f..e5f48a8`. The nine invariants (`CLAUDE.md`) and spec maintenance (R-18, T4). Look hardest at: a tolerance outside its row or not a named constant; a behaviour changed without its spec row; a requirement cited by a test that does not test it; a failure that passes without a word (invariant 7); an engine class or name in the neutral layers or the report
(5); a design's name or number in code (2); determinism of what is printed and stored (4); `CLAUDE.md` rows that no longer match the code; a ternary or conditional expression, a missing brace. E3's first audit's items 1 to 4 (`m9-e3-fix.md`, end): closed? Where the two diffs meet (`translate.py`, `core_driver.py`, `phy.md`): what a merge must join by hand.

Findings by severity with file:line. At most 25 calls. No test run beyond `tests/invariant/test_import_boundaries.py` and single files.
