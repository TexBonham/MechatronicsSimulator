# M8-C1, fix round

On `wip/11-c1` from 59d1daa. From the invariant audit (items 1 to 4) and the stage review (`/home/user/coord-tools/review-m8-c1.md`, the rest). Each with a test that
fails on 59d1daa, but for wording.

1. `mechsim/design/schema.py:1631`, `catalog_beside`: the bare `except Exception` returns the base catalog for a `design.yaml` that does not parse and for a
   `catalog` value the schema refuses. Only a missing file or a design without the field returns the base; anything else is a `DesignError` naming
   the design file. DES-060 says it.
2. **"Stated once" (review 1, audit 2).** `mechsim/facade/files.py` `told_once`, `service.py:809`, `cli.py:55-57`. The design's errors arrive one string a line, and only the
   line that carries a refused file's path is cut: every pydantic refusal (a wrong unit, a bound, an empty file) has more lines and is told twice, `integrity.yaml`'s
   entry repeats the design's words without its own name, and three paths in one command print the whole error three times. Hand the catalog's error over
   as one error, or cut by block; a second, different message stays; the entry of `integrity.yaml` begins with its own path; the cut runs once over all the
   paths of a command. Tests: a wrong unit, an empty file, two different errors, three paths in one command.
3. `mechsim/testing/core_wiring.py`, `controller_files`: the stamp and the folder are read after the load and outside the build lock, so another process that
   rebuilds in between makes both agree on bytes that did not run. Take the digest when the library or image is loaded, under the lock.
4. VIE-015 (`docs/spec/vie.md`): a replay's geometry comes from the archived design's bodies alone, so a design whose other sections no longer
   validate still draws. One clause, proposed.
5. A file in the catalog folder that is a catalog file by its look and not read, `*.yml` or `*.YAML`: refused by name with the name to give it. Today a broken `extra.yml`
   beside a good file passes without a word (review 2).
6. "unknown catalog part" and "unknown component type" in a design without `catalog`: the line ends by saying where one's own are named (`catalog: <folder>`, DES-060)
   (review 3). The guide says that the line stands at the top level of `design.yaml`.
7. REC-030's known gaps, in words: two runs of one design file with different parts files have one `design_hash` and one `run_id`, so the suite's report and baseline do not
   tell them apart (the archives do) (review 4; the rest is the owner's at the gate); a reader older than the field opens such an archive and refuses its
   geometry (review 6). DES-060: a change while the folder is read is found by a second reading (review 8).
8. Tests (review 9): the pin probe asks for a pin the recording has; the design file's hash after an edit during the run is the first reading's.

Not taken: a design that is pickled (review 7) is refused loudly and nothing pickles one.

Run: your own test files, `tests/unit/test_facade_files.py` or what holds `validate`, `tests/unit/test_cli.py`, `tests/unit/test_design_guide*.py`, and `tests/invariant` in the background,
`-n 2`, split so that no command takes longer than a few minutes. Not the full tier again: CI has it. An emulated run works here with
`MECHSIM_RENODE_PATH=/home/user/scratch-07-r1/renode/renode_1.17.1-portable/renode MECHSIM_REQUIRE_RENODE=1` (your renode test passes).
