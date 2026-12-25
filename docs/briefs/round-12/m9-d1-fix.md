# M9-D1, fix round

On `wip/12-d1` from 262897c. From the invariant audit (items 1 and 2) and the stage review (`/home/user/coord-tools/review-m9-d1.md`, the rest). Each with a test that fails on 262897c, but for wording.

1. **An absolute `materials.overrides` that points into the design's folder** (audit 2) is left out of the archive and of `design_files_hash`, and the note says it is not in the folder and stores the absolute path. By its resolved path it belongs to the folder; no absolute path is stored in an archive or a note.
2. **A damaged older archive in the runs folder** (audit 3; `archive.py`, `archived_design_files` catches `OSError` alone): it is read only to name files for the diff, so whatever is wrong with it, the suite goes on and the line says that the digest differs. Probe a truncated file, a text file named `.h5`, an archive without the group.
3. **A colon in a name** (review M1; `archive.py:186`, `runner.py:1018`): `C:mat.yaml`, `D:/x`, `x:stream` pass the folder rule and lead out of the folder when laid out on Windows. `_check_folder` refuses them; a run with such an override archives no entry and gets the note.
4. **An override deleted while the steps run** (review L1; `runner.py:1101`) leaves `run_case` as an uncaught `MaterialError` (as before this brief, but REC-030 now promises the name): the case's error.
5. **The note's words** (review L2; `runner.py:1005`): `sub/../x.yaml` is in the folder and belongs in the archive; a name the archive cannot hold (a backslash, a colon) is told as that, not as "not in the design's folder". REC-030's known gap names it, SCO-011 that the digest does not see an override that is not held.
6. **Saved unchanged** (review L5; `runner.py:951`): for a STEP file and a hull, whose SHA-256 the design records, the bytes alone are compared. For `integrity.yaml` and the override the time stays, since their readers open them by name until the integrity results; REC-030 says that saving one unchanged ends the run, and why. (Handing them the bytes would end that; not in this round.)
7. **Texts:** the digest of an archive older than this brief is not comparable (L3); a baseline with the digest does not load in an older mechsim (L4); REC-030's paragraph on the four kinds of file as a table: kind, taken when, asked again when, on a change (L7).

Not taken: names equal but for case (L6).

Run: the brief's five test files and `test_design_files.py`; `tests/invariant` without `long_run`; the `long_run` tests of baselines and archives; `ruff check .`, `ruff format --check .`, `mypy mechsim`, and read what they print.

Report per item: done or not, the words before and after, the test's name; commands and counts, and what you did not run; commit and whether pushed.

The audit's first finding (a run ended by a changed file replaces a good entry by `not_run`) is `m9-v3-fix.md` item 2. **D1 lands with V3's fix round or not at all.**
