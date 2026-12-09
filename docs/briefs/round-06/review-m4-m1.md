# Review: M4-M1 (line endings in every file writer; minors)

Reviewer: Fable (general-purpose), read-only. Review from the spec and the diff only. Commit 369a97f on
`wip/06-m1` in `/home/user/MechatronicsSimulator-06-m1` (`git show --stat HEAD`; base 0f345fa). The brief:
`docs/briefs/round-06/m4-m1.md` (in the worktree) plus two additions the coordinator gave the writer: a TST row
with an invariant-tier test for the `long` label rule, and contract-file lines. Spec: round 6 ruling 18 in
`/home/user/MechatronicsSimulator/docs/queue.md` (a file the tool writes fresh uses LF on every platform; a
write-back preserves the file's own line endings byte for byte; test fixtures are written as bytes), rows INT-034,
DES-021, TST-027, the new INV-021 and TST-049, INT-030. Call cap 22. Change nothing; scratch under
`/home/user/scratch-06-m1-review/`; the worktree's environment is built (`uv run ...` there).

Check, with file:line and severity (blocker, major, minor):
1. The helper `mechsim/textfiles.py` (`write_fresh`, `write_back`, `newline_style`): a new top-level module in
   the package: does it sit inside the import rules (`tools/check_imports.py`, `tools/CLAUDE.md`; invariants 5
   and 9: it must import nothing but the standard library), and is a top-level module the right home against the
   layout in the root `CLAUDE.md` ("one subpackage per module")? `write_fresh` on text that already holds CRLF
   (a template read on Windows): normalised to LF? `write_back`: a file with mixed endings; a file without a
   final newline; a new file; an empty file; encoding (UTF-8 without BOM; what if the existing file has a BOM)?
   Atomicity is not asked for, but is a partial write on error any worse than before?
2. The sweep: the writer's table (the schema generators, the FEA import schema, record export JSON and CSV, the
   baseline writer as a write-back, the host build stamp, the URDF writer (where `newline="\n"` let CRLF text
   through), `write_beside`, the facade's suite reports and `import_urdf`, and the already-correct ones). Re-run
   the search yourself (`write_text`, `open(` with a write or append mode, `csv.writer`, `json.dump`, yaml dumps,
   h5 is binary) over `mechsim/` and `tools/`: anything missed? The baseline writer: TST-027 keeps the note's
   text: is "write-back preserves the existing file's endings, a new file is LF" stated in the row and tested
   with an LF and a CRLF target?
3. The tests: `tests/unit/test_line_endings.py` (each writer called into a temporary folder; bytes hold no `\r`
   for fresh, the original endings for write-back; does it fail on Linux when a writer is handed CRLF text: try
   one mutation in scratch: make one writer use `Path.write_text` again and see the unit test and the invariant
   scan both fail); `tests/invariant/test_line_ending_writers.py` (INV-021: the scan for text-mode writes without
   the helper or an explicit newline: how strict, what is on its allow-list and why, can a new writer slip past
   it with `open(p, "w")` spelled another way (`Path.open`, `io.open`, a mode variable)?).
4. TST-049 and `tests/invariant/test_ci_long_label.py`: asserts the rule as the workflow and the CMake lists
   state it (the label on the listed tests; the Windows debug step's ctest line excludes exactly `long`; no other
   job excludes it); INV-020's pin untouched. The writer notes a C++ comment still saying "no TST row states it"
   (`core/engine/CMakeLists.txt:105`), outside its files: the coordinator fixes it at the merge.
5. The I6 minor: the writer derived the neglected second-order drop as -(2/3) d theta_0^3 with theta_0 = m_b g d
   / (I w^2) = 1.19e-6 rad, at most d theta_0^3 = 3.4e-19 m, and kept the 1e-12 tolerance with the term stated in
   INT-030: re-derive the order (is the first neglected term cubic in theta_0, not quadratic: the block's drop
   under a small rotation about the weld point is d sin(theta) against d theta) and the number.
6. New invariants and rows (INV-021, TST-049): stubs converted in the same commit, traceability clean, the rows'
   wording; contract files (`mechsim/CLAUDE.md`, `mechsim/facade/CLAUDE.md` with `files.confine`,
   `mechsim/integrity/CLAUDE.md`, `tests/CLAUDE.md`).

Report: verdict (accept, accept with fixes, reject), findings in the order above. Under 350 words.
