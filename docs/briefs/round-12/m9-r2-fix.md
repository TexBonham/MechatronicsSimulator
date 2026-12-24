# M9-R2, fix round

On `wip/12-r2` from f77f273. From the invariant audit (items 1 to 4) and the stage review (`/home/user/coord-tools/review-m9-r2.md`, the rest).

1. `sco.md:79` (SCO-014): "which the report's line prints rounded up" holds within the capacity only; a FLAGGED line has five digits, rounded to nearest.
2. `int.md:45`, `:111` (INT-011): "the same whatever the step" and "does not depend on the run's step" are too wide: for a load that both steps resolve.
3. `int.md:111`: "without one a blow that rises over several steps is none": unless one of its steps passes the threshold by itself.
4. The test bounds in time (`h / 3`, `1e-9 s` on `event_time`) in the row, or derived from "dates to within one step" where they stand.
