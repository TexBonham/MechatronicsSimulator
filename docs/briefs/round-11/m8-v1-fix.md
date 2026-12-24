# M8-V1 fix round

After the stage review (Fable: accept with fixes; full text `/home/user/coord-tools/review-m8-v1.md`, read it first) and the
invariant audit (two findings, both reproduced by the coordinator on 09a3bc0). Same worktree, branch and rules as
`m8-v1.md`. Call cap 60. Each fix has a test that fails on 09a3bc0.

## Fix

1. **A design that runs is refused** (review 1). `builds_application` cuts out every `function(mechsim_fw_...)`. Understand
   only what is known: a helper that names its target from its first argument, as the shipped `mechsim_fw_add_app` does,
   called with a literal name. Anything else that builds a target name from a variable passes. The review's four texts,
   `include(Apps)` with a module folder the reading cannot know, and `message([[#]]) mechsim_fw_add_app(...)` on one line go into
   `TREES`, expected True; the two forms the review ran are run in a test too, or say why not.
2. **An open value causes a refusal** (audit). The arm with its shoulder gear's `input` joint `${gear_shaft}`, an open parameter:
   `motor 'shoulder_motor': no belt, screw or gear is on its shaft joint`. DES-058: an open value is never a problem. Look for
   the same mistake in every other line that says something is absent or counts one (drivers, rails, consumers, gates, brakes,
   sources): make a planted open value a sweep over every field of the arm that can hold one, each expected to give no
   line that the closed design does not give.
3. **A lost baseline** (audit). An emulated target build fails inside the run, so the case's error reads `run error: target
   firmware build failed: ...` and `startswith(FIRMWARE_FAILURES)` misses it. Do not match text if a type or a field can carry it;
   if it cannot without a file that is not yours, match both forms and test each from the error the runner really makes.
4. **`validate` on a folder repeats its work** (review 3): 39 s against 28 s on `test_cases/gantry`. Reuse the prepared design;
   within one `validate` call a design's lines are worked out once per distinct design as the case leaves it. State the time
   after.
5. **What must pass is held by tests** (review 2): the designs under the review's "What held, passes and starts" become
   run-tied tests, a compact table of edits to the arm or the guide's lever; the copied values (`FRAME_BITS`, `FRAME_PULSES`, the
   IMU's register pair) are compared with the run's. Bound the time; the long tier takes what is slow.
6. **The words** (review 6, 8; audit's third): `runs` for one, `1 such channel`, the pins of the instance's own type instead of
   `coil_a`, `coil_b` and `signal`, the docstring at `:754`, "add `--design <file>`" where a case's design is not found; DES-058
   says "a brake on a revolute joint no transmission drives".
7. **The guide** (review 7): the motor turns 20 times, not the gear; a short section on sensors and other inputs (`senses`,
   `acts_on`, which type reads which joint, how the firmware reads one, which pins make pulses and which count, with a pointer to
   the arm); one line each on `status`, `source_hash` and `initial_state.payload`, or leave them out if a design runs without
   them; say plainly that the firmware step edits a file of the repository. Five or more rows of its table of mistakes
   refused by a run in the test. Keep it short.
8. **What your tests leave behind**: `/tmp/mechsim-native-build/` holds a `mechsim_fw_lever-*` and a `mechsim_fw_robot-*` build
   per copied tree. Your tests remove what they made, by the name of their own tree's folder; remove your `lever` and
   `robot` entries that are there now.

## Not in this round

The shared module for the duplicate rules (review 2) and what a baseline does when a case no longer fits its design
(review 4) are before the owner. `--design` through a linked folder (review 5) stays: `run` does the same.

## Run and report

As `m8-v1.md`: filtered while iterating, the fast tier once at the end, the static checks. Report per item what changed and the
test that fails without it, the new time of item 4, the counts, and anything not done.
