# Review brief: M8-C1 (a design's own parts folder, and its files in the archive)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Worktree `/home/user/MechatronicsSimulator-10-b1` at 59d1daa (branch
`wip/11-c1`), extension built and current: no edits, no commits, no `uv sync`, no checkout. `git diff a9d4b6c 59d1daa`. Brief: `docs/briefs/round-11/m8-c1.md`
in `/home/user/MechatronicsSimulator-10-coord`. Spec: DES-060, REC-030, LIB-007 with the rule row "User-added types", DES-058, DES-059, FAC-008, TST-045.

Scratch: `/home/user/scratch-11-c1-review/`, removed at the end by its name; of `/tmp/mechsim-native-build/` only the folders your own runs made. `-n 2` at
most, one pytest at a time, none longer than a few minutes in the foreground: a writer shares the four cores. Every shell: `export UV_SYSTEM_CERTS=1;
unset UV_NATIVE_TLS`, `uv run --no-sync`. "Before" is `/home/user/MechatronicsSimulator-10-v1` at a9d4b6c, its extension current. Call cap 50.

## Check, in this order

1. **The shipped catalog in silence.** The costly error: any command or part of a run that reads a design with parts of its own against the shipped
   catalog, or against an older reading of the folder, and says nothing. Take a part of each category with one value changed and follow it through
   `validate` (design, case, folder, `integrity.yaml` alone, the parts file alone), `run`, `suite` with a baseline, `serve` with a live subscriber, replay, probes,
   export, `channels`, `import-step`, `fea-import`, `core_services` and `run_case` called by hand with and without a registry, sweeps and variations
   (several builds of one design in one process), `--set` of a part or a parameter. Attack how the catalog travels with the design: pydantic validates a
   loaded design again inside other models, `model_copy`, `copy.deepcopy`, `model_dump` and back, pickling to a worker process, a design built in Python.
   `catalog_beside` returns the base catalog for a design file it cannot read: can that hide a wrong answer?
2. **The archive is what ran (REC-030).** The parts' bytes are those the registry was made of, the firmware's those the library or image was built from,
   the design file's the ones the run read. Attack: a file edited, added, removed or renamed between load, build and end of run; the second reading in
   `_joined_catalog` (a change and a change back); a build taken from the cache of another process; a sweep; a failed run. Write an archive's files to an empty
   folder and run it: same recording? Entries: order, no absolute path, no user name, no clock; a file name outside ASCII; `archives_identical`.
3. **Nothing else moves.** The gantry, the arm, the four-bar: archives before and after byte for byte but for the commit; `design_hash`, `run_id`, seeds, digests.
   The design file's bytes now come from the run's first reading: is anything (CRLF, a byte order mark, a design edited while it runs) told or kept
   differently than before, and is it the right way round? Today's reader (10-v1) on a new archive, the new one on an old archive.
4. **The field.** `..`, absolute, `.`, a link out, a link inside, a file, an empty folder, a name the shipped catalog has, a type and a part in two files, a part whose
   type is in another file, a broken file, a folder shared with `firmware.application` or inside it, letters outside ASCII, `*.yml`: refused where the text says,
   once, with the file; else loaded. `validate` on the folder: each file once, no error said twice, no valid file blamed.
5. **Geometry from bodies alone.** A replay draws an archive whose parts exist nowhere now. What else of a replay still needs a catalog or a valid design?
6. **The guide.** Follow the parts section of `designs/GUIDE.md` from the command line in a folder of your own, as a reader who knows nothing else.
7. **The tests.** Break the code where an oracle claims to hold it and see one fail. The writer's own bug (the design's files lost when a build takes the design)
   was missed by 1083 tests: what else would the suite miss?

## Report

Accept, accept with fixes, or reject; findings by severity with file:line, evidence (the file you used and the output) and the fix; what you probed that held; what
you did not check. Write the full text to `/home/user/coord-tools/review-m8-c1.md` as well.
