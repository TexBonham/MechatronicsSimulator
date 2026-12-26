# M9-J: E3 and L2 joined, with the last fixes of both (collected; the two reviews' findings to come)

Branch `wip/12-land4` from the round branch; merge `wip/12-e3`, then `wip/12-l2`. Conflicts: `docs/spec/phy.md`, `docs/spec/traceability.md` (regenerate), `mechsim/testing/core_driver.py`.

**Join by hand** (audit before landing 4):

- `held_rope_lines`: E3's detail wording ("a step pulled it with"), L2's `Approximation`, plain text and return type. The end of the run: E3's `held_tensions(rope_record.values())`; `_hold_rope_peaks`, its `steps_before` import and `ROPE_MAX_TENSION` go.
- `rope_lines` (E3, `translate.py`) returns `Approximation` with a `Plain` for each of its two lines, in the form L2's count tests accept; an advised number of substeps passes the run's own. The advice is seen to work in a run. The plain line for a rope on `generalized_alpha` read again against what E3 does.
- PHY-041 says two texts, as PHY-039 does. The table `m9-l2-lines.md` gains the two lines and the changed one.

**From the audit:**

1. to 3.: with E3's second fix round (`m9-e3-fix2.md`).
4. L2's advice of `substeps` on contact, jerk, bias and efficiency has no upper bound where the modes' has 100: one rule for all, in SCO-013.

**From CI on e5f48a8:** `python-windows` red, two tests: `test_the_adapters_lines_on_every_shipped_design_are_plain_and_none_is_dropped[gantry-*]` takes the first file of the folder, which on Windows is `baseline.yaml` (paths sort without case there). It takes a case file, by the runner's own rule for what a case is.
