# M8-C1, fix round

On `wip/11-c1` from 59d1daa. From the invariant audit (items 1 to 4) and the stage review (`/home/user/coord-tools/review-m8-c1.md`, the rest). Each with a test that
fails on 59d1daa, but for wording.

1. `mechsim/design/schema.py:1631`, `catalog_beside`: the bare `except Exception` returns the base catalog for a `design.yaml` that does not parse and for a
   `catalog` value the schema refuses. Only a missing file or a design without the field returns the base; anything else is a `DesignError` naming
   the design file. DES-060 says it.
2. `mechsim/facade/files.py`, `told_once`: it matches a refused file against the whole entry and rewrites every `catalog:` line of it. Match line by line, so a
   second, different message stays.
3. `mechsim/testing/core_wiring.py`, `controller_files`: the stamp and the folder are read after the load and outside the build lock, so another process that
   rebuilds in between makes both agree on bytes that did not run. Take the digest when the library or image is loaded, under the lock.
4. VIE-015 (`docs/spec/vie.md`): a replay's geometry comes from the archived design's bodies alone, so a design whose other sections no longer
   validate still draws. One clause, proposed.
