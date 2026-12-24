# M8-P2 and P3, fix round

On `wip/11-land4` from 36dcf77. From the invariant audit (items 1, 2) and the stage review (`/home/user/coord-tools/review-m8-p2p3.md`, the rest).

1. `mechsim/testing/runner.py:1134-1152`, `:1205`: `draw_variation` raises at the first bad parameter, so a second variation without a nominal value or with a wrong spread is told only on the next
   `validate`; TST-030's row says all at once. Collect them, as `fault_timeline` does.
2. `tests/CLAUDE.md`: two section lines (`test_scoring.py` 838 for 860, `test_facade_service.py` 608 for 755).
