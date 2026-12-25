# Invariant audit of P1 and P2 (Sonnet)

Two diffs, read-only: P2, `git -C /home/user/MechatronicsSimulator-09-h1 diff c068863..05ca7f9`; P1, `git -C /home/user/MechatronicsSimulator-09-s1 diff c068863..<commit in the prompt>`. The nine invariants (`CLAUDE.md`) and spec maintenance (R-18, T4). Look hardest at: a tolerance or chosen number outside its row or not a named constant; a behaviour changed without its spec row; a requirement cited by a test that does not test it; a failure that passes without a word (invariant 7); an engine class or name in the neutral layers or the report (5); a design's name or number in code (2);
determinism of what is printed and stored (4); `CLAUDE.md` rows that no longer match the code; a ternary or conditional expression, a missing brace. What a merge of the two must join by hand (`sco.md`, the report's lines on `substeps`, the guide).

Findings by severity with file:line. At most 25 calls. No test run beyond `tests/invariant/test_import_boundaries.py` and single files.
