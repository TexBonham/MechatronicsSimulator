# M9-E3, fix round (collected; the review's and the audit's findings to come)

On `wip/12-e3` from cdd5187, with `wip/12-land3` merged first (383fa1b: it has E2's line-length fix and D1's changes in `core_driver.py`). From the stage review (`/home/user/coord-tools/review-m9-e3.md`: part 1 accepted, part 2 with fixes) and the audit. Files beyond the briefs': `core/physics/native/` (`native_adapter.hpp`, `.cpp`), `core/bindings/`, `mechsim/physics/native/translate.py`,
`mechsim/testing/core_driver.py` where `tier_lines` stands, `docs/spec/phy.md`, their tests.

**A. A returned step that the rope's own model cannot carry still ends the run** (review 1, high; the condition of the landing). The set's error was, by accident, the one guard against a rope that turns too far in a step: seed 1677 of the review (8 undamped segments, 36.6 rad/s, 1 ms) now goes on to 1.12e10 J from 27 J, seed 1253 to 3.6e6 J, both with a pass. A run that ended in an error may go on only where the
answer is worth having. The gain comes from the pull along the start's direction against the store by the true length, x = l - sqrt(l^2 - (h u_t)^2), k e' x + k x^2 / 2 a segment and step. Against the kinetic energy of what turns that is about (h^2 k / m) theta^2 / 4 with theta = h u_t / l, m the mass at its ends: a turn of 0.04 rad doubles it for a node with h^2 k / m = 2800. So a limit on theta alone will not do;
that is the coordinator's estimate, to be derived properly. Wanted:
- a measure per segment and step, derived, that says how far a returned step can be off in energy against the motion it stands in, and a limit on it, named, in ENG-047's row, called chosen where it is chosen;
- a returned step above it ends the run with an error that says what is wrong and what helps (the rope by its name, how far it turns in a step, a smaller step or fewer segments), at the first such step, the state as it was;
- seeds 1677 and 1253 end so at 1 ms and run at 0.1 ms; the rigs of `m9-e3.md` (four-bar, load off its centre, driven rod, fall) run at 1 ms, or say which does not and what its energy does; of the 224 random runs: how many run, how many end so, and of those that run the worst rise of energy without input against the same run at 0.1 ms.

**B. The user is told** (invariant 7, ADR 0003; audit 1, review 1 (a)): a record in the adapter like `tier_record`, no new dataset, and one `approximation:` line a run when steps were settled by a return: how many, which rope, the first time, the largest value of A's measure. And for **steps without a return**, which gain energy by the same mechanism (2984 J of the review's 3028 J): the same measure, no error (such runs pass
today; the owner decides, gate list 13), but the line when the limit is passed. No shipped case has either line: show it on G5 to G16, the rope designs and the arm; if one has, stop and name it.

**C. The least-index rule** (review 2): no known rig needs it and no test fails without it (`test_rope_taut.cpp:485` counts second returns into `thrice`). A unit test of `rope_next_set` on a built cycle that fails when all are flipped at once.

**D. The texts** (review 3 to 6): the energy bound is what one segment's geometry can add, the scheme's own gains aside, tested on rigs without a hinge; the proof holds for the judged segments, with the others' set given, A symmetric (no slip, no loss) and no one-sided row, and what is only seen is called that; the cap is per settle, not per step, and 2^12 is not "every set" for two ropes; the error's advice is not true of the
round-off case; `rope_returns` counts returns within a step; the second-order tier's snap comes a step after the state that exceeded. ENG-047's returned-set part as a row of its own among the open parameters.

From the invariant audit:

1. B above. The same record carries the engine's `held_tension` of each rope, and `held_rope_lines` reads it in place of the recorded law tension (finding 6, PHY-036): since part 1 a held rope can pass its limit by the force that acted with no line, at one substep as well.
2. **The balance's bound for stiff ropes** (finding 2, `test_rope_taut.cpp:492`): the test uses k + c / h of the first segment and a reach with 0.1 m added, the row says "times k". One of the two is right: derive it, per segment, say it in ENG-047, and hold the test to it. No bound wider than its derivation.
3. **Tolerances in their rows and as named constants** (findings 3, 4): the dead band's 16 eps, the arc bound's 1e-14 of the reach, the cap of 4096 with its reason, ENG-034's 4 eps on the event's value; `1e-9`, `64.0` and `1e-14` in the tests as constants that name their row. The owner wants every tolerance changeable in one place.
4. **INT-022** (finding 5): the rope table's `snap` flag is set by the law's tension and can stand on a rope that never let go: the row and `table.py`'s docstring say so (the flag itself is for the owner, gate list item 8), so do `config.py:5` and `:76`.

Run: the C++ tests of `core/engine` and `core/physics` in `debug-sanitize` through the lock; the extension sync, then `test_default_tier_digest.py`, the rope, snap, native-adapter and `test_core_driver.py` tests in Python; `tests/invariant` without `long_run`; the `long_run` rope tests, ACC-029, ACC-030, ACC-037; G7, G9, G12 bit for bit against 77a184c's archives' datasets and report lines. `ruff check .`,
`ruff format --check .`, `mypy mechsim`, then `tools/traceability.py --write` last.

Report: the measure and its derivation in five sentences; the table of runs before, at cdd5187 and now (stopped, ran, ran with energy rising); the two lines as printed; per item done or not with the test's name; commands and counts, and what you did not run; commit and whether pushed.
