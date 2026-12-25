# Milestone 9 gate: decisions for the owner (draft, collected as the round goes)

Each with a recommendation when the gate is reached; nothing here is decided.

1. **G12 is flagged for impact** (R2): the E-stop drops the lift 0.08 mm onto its end stop, `rail_x_mount` 155.9 of 150 MPa with the placeholder factor 2, margin 0.96 of 1.5. The load at rest alone gives 1.32 with that factor. No status moves. The factor is the gantry team's.
2. **A `rated_load` criterion at a limit equal to the load** passes within 1e-8 relative, the rating check's own allowance (`at_most`, `at_least`; the strict ones stay strict). A tolerance, so the owner's to confirm.
3. **`safety_factor`** accepts statistics that mean nothing on one number (`amplitude`, `mean`, `settle_time`). Refusing them would refuse cases that load today.
4. **Memory of a run.** The run holds every recorded row: 68 to 71 KB a row on the gantry, measured 2026-12-24 at 6df5dda (G12 cut to one criterion, no fault: 5 s and 10 s at 1 ms 465 and 822 MB, 1 s and 2 s at 0.1 ms 793 and 1477 MB; the whole G12 at 1 ms 2.2 GB for 30 s, its archive 185 MB). So 30 s at 0.1 ms needs about 21 GB: it was killed at 11 GB in E2's work, with no
   word of the simulator's. Not in this round's plan. Choices: say the need before the run and refuse above a limit (small); write the rows out as they come (larger, the scoring and the checks read whole series); leave it and say it in the guide.
5. **A breakable fastening lets go one step earlier** (E2): the force it is judged by is recorded in the step that applied it. The review: right by INT-030's row ("the first tick at which the load strictly exceeds the breaking load"); before, one row late. To confirm.
6. **Contracts of the round:** impact's `rise_time`, the quantity `rated_load`, `validate`'s warnings, the baseline's second digest, the archive's entries.
7. **A joint that lands on its end stop** (E2's review): the stop is perfectly hard, so the recorded force of the two landing steps is an impulse over the step and grows as the step shrinks (G15's note already has 9.63, 9.70 and 10.71 MPa at 10, 20 and 40 substeps). Impact, strength peaks, and a fastening or load cell on a joint's reaction read it. This round says it in the
   spec. Choices: leave it so; give a travel limit a stiffness of its own, as contacts have (an engine piece); let the checks average over the landing (hides real peaks).
8. **Two places still read a rope's law tension** and can name an exceedance that no step applied (E3, found, not touched): the run's line on a rope held before the evaluation start (`held_rope_lines`) and the rope table's `snap` flag (INT-022).
9. **The report's `note:` lines** (L2's brief): G1 prints 22 on clearance and 24 on bearings, most with requirement numbers; ruling 4 covered the `approximation:` lines alone.
10. **The gantry's upper switches are warned of** (V3): `x_max_switch`, `y_max_switch` and `lift_max_switch` change at 0.5 m, exactly the joints' upper limit, so rounding decides whether a run ever reads them pressed. The only warnings on a shipped file, now also a note in every gantry report. Their place is the gantry team's (CAD).
