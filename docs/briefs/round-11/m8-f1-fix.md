# M8-F1 fix round (draft: the stage review's findings are added when it reports)

On resume, same worktree and branch. From the audit (Sonnet, at 6e3f35f):

1. TST-045 (`docs/spec/tst.md:82`): the build key holds the application folder, the stamp the digest of its files, and other content
   empties the build folder. Marked proposed.
2. `mechsim/testing/core_wiring.py:947, 1056, 1070`: a file of the folder that goes or becomes unreadable between
   `application_problems` and `application_digest` ends in a bare `OSError`: a `WiringError` that names the folder and the file, with a test.
3. New wording not marked proposed: DES-040's clause (`des.md:69`), FW-006's (`fw.md:105`), DES-058's new clauses (this brief's name).
4. Stale: TST-034's list of commands (`tst.md:108`: `channels`, `import-step`); `designs/README.md:28`; the contracts `mechsim/CLAUDE.md:44`,
   and those of `mechsim/builder/` (34), `design/` (33), `facade/` (after 32), `testing/` (16), `core/controller/` (14, 46). Only the rows this brief
   changed; section line numbers are set at the landing.
5. `_behind_tests`, `_sets_tests` and what uses them in `mechsim/builder/preflight.py` go again, with the test and the clause of DES-058 that
   says so: 35 lines for a case that hardly arises now that a design brings its own folder.
