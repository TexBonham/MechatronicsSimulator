# M9-V2, fix round

On `wip/12-v2` from 36b624c. From the invariant audit (items 1 to 6) and the stage review (`/home/user/coord-tools/review-m9-v2.md`, the rest). Each with a test that fails on 36b624c, but for wording.

1. **The run says one line more than `validate`** (audit 2): `core_builder`'s `BuildError` path asks `design_problems` without the case's `control_rate`, so a design with a build error, a fractional `firmware.tick_rate` and a case that sets `rates.control_rate` is told "not a whole number of hertz" by the run and not by `validate`. The case's override rule stands
   twice (`facade/files.py:994`, `core_driver.py:1044`): one function, asked with the case everywhere.
2. **DES-058 and TST-030** say a run "is refused with those lines, all of them": the exception is a design whose application the shipped tree lacks, which the firmware's build names (audit 1). Either `validate`'s line in the run too, or the exception in both rows.
3. The builder's `DesignError` and `MaterialError` path and the adapter's refusal raise one message and drop the problems found (audit 3): all of them, or say why not.
4. "Before it builds" (audit 4): before any firmware or driver; the model has been built. The row says so.
5. FAC-010: the case of a design that loads and is refused names the design's file (audit 5).
6. `services.problems` is called outside `run_case`'s `try` (audit 7): an error there ends as a case that did not run, with its reason.
