# M9-D1, fix round

On `wip/12-d1` from 262897c. From the invariant audit (items 1 and 2) and the stage review (`/home/user/coord-tools/review-m9-d1.md`, the rest). Each with a test that fails on 262897c, but for wording.

1. **An absolute `materials.overrides` that points into the design's folder** (audit 2) is left out of the archive and of `design_files_hash`, and the note says it is not in the folder and stores the absolute path. By its resolved path it belongs to the folder; no absolute path is stored in an archive or a note.
2. **A damaged older archive in the runs folder** (audit 3; `archive.py`, `archived_design_files` catches `OSError` alone): it is read only to name files for the diff, so whatever is wrong with it, the suite goes on and the line says that the digest differs. Probe a truncated file, a text file named `.h5`, an archive without the group.

The audit's first finding (a run ended by a changed file replaces a good entry by `not_run`) is `m9-v3-fix.md` item 2. **D1 lands with V3's fix round or not at all.**
