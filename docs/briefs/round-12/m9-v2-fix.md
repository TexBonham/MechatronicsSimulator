# M9-V2, fix round

On `wip/12-v2` from 36b624c. From the invariant audit (items 1 to 6) and the stage review (`/home/user/coord-tools/review-m9-v2.md`, the rest). Each with a test that fails on 36b624c, but for wording.

1. **The property test cannot see a design that ran and is now refused** (review 1): the run's refusal is `design_problems` itself, so both agree by construction; a rule seeded to refuse sound designs passes it. Where `validate` has lines, run the design as the run was before (`Services.problems` None) and require that it is refused there too; count what is refused only
   by the new check and list it. Seed both kinds of fault and see each fail: a rule added, a rule taken out, on the arm and on the four-bar (its 24 draws reach neither brakes nor sensors: draw so that they do, or say which rules a base cannot reach).
2. **A rail's mistake beside an open supply** (review 2): the shipped gantry has `supply: ${logic_supply}`; without the wire `logic_psu.v_out -> imu.vcc` nothing can feed `imu.vcc`, `validate` calls the design valid, each case says the line and the run refuses. Tell what holds whatever the supply is (no wire at all ends at the pin; a wire from no supply; gates, consumers), and
   a line that every case of a design has is told once, of the design.
3. **The run says one line more than `validate`** (audit 2): `core_builder`'s `BuildError` path asks `design_problems` without the case's `control_rate`, so a design with a build error, a fractional `firmware.tick_rate` and a case that sets `rates.control_rate` is told "not a whole number of hertz" by the run and not by `validate`. The case's override rule stands
   twice (`facade/files.py:994`, `core_driver.py:1044`): one function, asked with the case everywhere.
4. **DES-058 and TST-030** say a run "is refused with those lines, all of them": the exception is a design whose application the shipped tree lacks, which the firmware's build names (audit 1). Either `validate`'s line in the run too, or the exception in both rows.
5. The builder's `DesignError` and `MaterialError` path and the adapter's refusal raise one message and drop the problems found (audit 3): all of them, or say why not.
6. "Before it builds" (audit 4): before any firmware or driver; the model has been built. The row says so.
7. FAC-010: the case of a design that loads and is refused names the design's file (audit 5).
8. `services.problems` is called outside `run_case`'s `try` (audit 7): an error there ends as a case that did not run, with its reason.
9. **A link to nothing** in the application's folder (review 3) is told by path. **A very long line** (review 4): the script dies on about 30,000 escapes in one line where the module reads it; bound the line in the module's rule and in FW-006's sentence (the script is not yours: say what it needs). **Advice** (review 5): every file of the folder is read whatever its suffix, so a
   `.DS_Store`, an object file or a `README.md` is told to be put elsewhere.
10. **The 54** (review 6): seven raises on the design alone keep a statement of their own (new lines 440, 484, 684, 701, 785, 1289, 1692) and are not among the eleven shared. For each: shared now, or the line of your table with why it cannot be.

`fac.md` (FAC-010's row) and `firmware/CLAUDE.md` are yours for this round; `include_check.cmake` gets one comment line that names `mechsim/builder/include_rule.py`.

Run: the test files of what you touch, `-n 2`; `test_preflight.py` with its `long_run` tests; `tests/invariant` without `long_run`; the `renode` tests of `test_firmware_application.py` (`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode MECHSIM_REQUIRE_RENODE=1`; the coordinator ran them on 36b624c: 16 passed). `validate test_cases designs` before and after.
