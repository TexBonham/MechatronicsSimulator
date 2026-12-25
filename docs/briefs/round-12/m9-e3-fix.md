# M9-E3, fix round (collected; the review's and the audit's findings to come)

**Condition of E3's landing** (coordinator): a run in which a taut set came back ended in an error until now, and goes on by an approximation. The user is told (invariant 7, ADR 0003): one line of the run's report for each run with `rope_returns` above 0, with how many steps, which rope and what may be wrong in them; an adapter record like `tier_record`, no new dataset. For this the writer may edit `core/physics/native/` (`native_adapter.hpp`, `.cpp`),
`core/bindings/bind_physics.cpp` and the place in `mechsim/testing/core_driver.py` where `tier_lines` stands. No shipped case has such a line: no report of a shipped case changes.

From the invariant audit:

1. The condition above (its finding 1). The same record carries the engine's `held_tension` of each rope, and `held_rope_lines` reads it in place of the recorded law tension (finding 6, PHY-036): since part 1 a held rope can pass its limit by the force that acted with no line, at one substep as well.
2. **The balance's bound for stiff ropes** (finding 2, `test_rope_taut.cpp:492`): the test uses k + c / h of the first segment and a reach with 0.1 m added, the row says "times k". One of the two is right: derive it, per segment, say it in ENG-047, and hold the test to it. No bound wider than its derivation.
3. **Tolerances in their rows and as named constants** (findings 3, 4): the dead band's 16 eps, the arc bound's 1e-14 of the reach, the cap of 4096 with its reason, ENG-034's 4 eps on the event's value; `1e-9`, `64.0` and `1e-14` in the tests as constants that name their row. The owner wants every tolerance changeable in one place.
4. **INT-022** (finding 5): the rope table's `snap` flag is set by the law's tension and can stand on a rope that never let go: the row and `table.py`'s docstring say so (the flag itself is for the owner, gate list item 8), so do `config.py:5` and `:76`.
