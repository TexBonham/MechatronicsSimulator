# M8-F1 fix round

On resume, same worktree and branch. From the audit (Sonnet, at 6e3f35f):

1. TST-045 (`docs/spec/tst.md:82`): the build key holds the application folder, the stamp the digest of its files, and other content
   empties the build folder. Marked proposed.
2. `mechsim/testing/core_wiring.py:947, 1056, 1070`: a file of the folder that goes or becomes unreadable between
   `application_problems` and `application_digest` ends in a bare `OSError`: a `WiringError` that names the folder and the file, with a test.
3. New wording not marked proposed: DES-040's clause (`des.md:69`), FW-006's (`fw.md:105`), DES-058's new clauses (this brief's name).
4. Stale: TST-034's list of commands (`tst.md:108`: `channels`, `import-step`); `designs/README.md:28`; the contracts `mechsim/CLAUDE.md:44`,
   and those of `mechsim/builder/` (34), `design/` (33), `facade/` (after 32), `testing/` (16), `core/controller/` (14, 46). Only the rows this brief
   changed; section line numbers are set at the landing.
5. **The CMake reader goes** (`builds_application` and all it uses in `mechsim/builder/preflight.py`: definitions, sets, presets, the tests'
   setting, `_behind_tests`, `_sets_tests`). Nearly every pass over it found another way a tree names its application (the stage review: a
   toolchain file named by a preset, a design refused that CMake builds). With `firmware.application` a user needs no tree of their own. In its place:
   - **The shipped tree** (`firmware` below the root): a design without `application` is refused when none of the tree's CMake files, comments
     left out, holds the target's name (`mechsim_fw_<design>`) as a word. Text only, nothing followed or expanded.
   - **Any other tree:** `validate` says nothing about its applications; the run's own refusal names the target. DES-058's list of what passes
     `validate` gains it, and the clauses about reading CMake go. The missing-file checks before it (`CMakeLists.txt`, presets) stay.
   - A test that the shipped rule finds the gantry's and the arm's applications and refuses a design of another name, one that another tree
     passes, and one that the run names the missing target. The plants and the parametrised trees for the old reader go.

From the stage review (Fable, at 6e3f35f: accept with fixes, no run used a controller other than the folder's; its text is
`/home/user/coord-tools/review-m8-f1.md`):

6. A stale generated header is compared only as `<folder>/channels.h`: in a subfolder or under another name it passes `validate` and runs with
   the old pins, and `mechsim channels --out <folder>/inc/channels.h` writes one there. Compare every file of the folder that opens as a
   generated header does (`HEADER_OPENS`), and `channels.h` directly in it whatever it opens with, as now; DES-059 says so. Tests: stale in
   a subfolder and stale under another name, refused by both; the same header fresh in a subfolder runs.
7. The refusal's words "so the firmware may read or drive another pin" are untrue when only the design's version changed: say that a pin, or
   the design's name or version on its first line, differs. The rule stays (the whole text); the version goes to the owner at the gate.
8. `mechsim channels --out` writes through a link whose file does not exist (`facade/service.py`, `target.exists()`): refuse an `out` that is a
   link; FAC-024 says so; a test.
9. `core_wiring.py:1155`, `build.chip is None` after `firmware_source` has refused it: remove, if mypy allows.

From CI (`python-windows` on 6e3f35f: 2 failed, 7444 passed; both are the tests', read by the coordinator):

10. `test_the_tree_itself_rebuilds_after_an_edited_or_an_added_file[plain]`: MSVC prints `#error:  edited`. Look for the compiler's own part
    of neither: the word `edited` with the file's name; the same for `added`.
11. `test_an_edit_of_any_file_is_seen_by_the_next_run_of_the_same_process`: the edit to `0u + 0u` is refused by gcc and clang through
    -Wtype-limits only; MSVC compiles it and the run goes on. Use an edit that every compiler refuses (`#error`), or one that every
    compiler builds and that ends in another state. Look through the file for other tests that rest on one compiler's warning.

Rules as in the brief: `/home/user/MechatronicsSimulator-10-b1` on `wip/11-f1`; spec edits in the same commit, new clauses marked proposed;
filtered tests while iterating, one run of the changed files' tests with the invariant tier at the end (`-n 2`), the full tier is CI's.
Commit as Tex Bonham, no trailers, push. Report: what changed per item, lines removed, what you could not do.
