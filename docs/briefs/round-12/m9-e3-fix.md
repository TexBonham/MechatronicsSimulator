# M9-E3, fix round (collected; the review's and the audit's findings to come)

**Condition of E3's landing** (coordinator): a run in which a taut set came back ended in an error until now, and goes on by an approximation. The user is told (invariant 7, ADR 0003): one line of the run's report for each run with `rope_returns` above 0, with how many steps, which rope and what may be wrong in them; an adapter record like `tier_record`, no new dataset. For this the writer may edit `core/physics/native/` (`native_adapter.hpp`, `.cpp`),
`core/bindings/bind_physics.cpp` and the place in `mechsim/testing/core_driver.py` where `tier_lines` stands. No shipped case has such a line: no report of a shipped case changes.
