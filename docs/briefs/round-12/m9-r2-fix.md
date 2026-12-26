# M9-R2, fix round

On `wip/12-r2` from f77f273. From the invariant audit (`sco.md`, `int.md`) and the stage review (`/home/user/coord-tools/review-m9-r2.md`; its numbers in brackets). The review accepts the code; the first item is a finding about the gantry that the commit denies.

1. **G12 is flagged for impact, and was not (H1).** The review ran it at both commits: `rail_x_mount`, event at 22.527 s (the E-stop at full speed), 155.9 MPa against 150 MPa, margin 0.962 against 1.5, `impact_margin_below_minimum`. Your report has no row for G12 and the commit says "none flagged". Run it, on the final code of this round, and say why your table missed it; then run every
   gantry case again on the final code, one table, no case taken over from an earlier version. The flag stays (coordinator: it is what the rule finds, twice the stress the strength check already flags, on a placeholder factor; the owner is told); it changes no status. `docs/gantry-team-inputs.md` names it with its numbers beside G7 and G9; `integrity.yaml:33`: "of the catch" (L4).
2. **A limit equal to the load (M1).** `rated_load:<tool>` compares against the limit with the check's own allowance, `1e-8` relative, by its named constant, for `at_most` and `at_least`; `below` and `above` stay strict. The flag, the report's line and a criterion at the capacity then agree whatever holds the payload. SCO-014 says it. The guide's "by the number the report prints" goes.
3. **The window's end (M2).** The sample exactly `window` after an event is in it by the same slack as `rise_time`'s, in `events` and in the peak's window; the row says it is in. A test at window and rise time that are whole multiples of the step, at 1, 0.1 and 5 ms. This may move one sample of a peak without `rise_time` too: only the gantry lists the check; say if a row moves.
4. **The gantry's rows held by a test (M3):** a `long_run` test on G7, G9 and G12: the events, the least margin, flagged or not, in bands derived from what the case is, named placeholder values.
5. **Texts:** `int.md:45`, `:111`: the events do not depend on the step for a step that divides `rise_time` and `window` and resolves the load (L1, audit 2); the parenthesis on G7 and G9 split in two sentences (L2); "is none" but for one of its steps passing the threshold by itself (audit 3); the test bounds in time (audit 4). `sco.md:79`: rounded up within the capacity, five digits when
   flagged (audit 1). A `window` on a `rated_load` criterion is refused by `validate`, pointing to `integrity.evaluate_from` (L3). The guide stays within 480 lines.

Not taken: `safety_factor`'s statistics (would refuse cases that load today; for the owner at the gate).

Run: the brief's filtered command, `tests/invariant` without `long_run`, and the `long_run` tests that read integrity rows, the new one included.

Report per item; the full table of impact rows with the commit each case ran on; commands and counts; commit and whether pushed.
