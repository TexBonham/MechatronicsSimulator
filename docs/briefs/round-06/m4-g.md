# M4-G: facade methods and CLI subcommands for the two imports; the facade's load case

Agent: module-writer (Opus). Worktree `../MechatronicsSimulator-06-g` on branch `wip/06-g` from
`round/06-milestone-4` (after briefs U and F have landed). Read first: root `CLAUDE.md` (tables),
`mechsim/facade/CLAUDE.md`, `mechsim/design/CLAUDE.md` (URDF import), `mechsim/integrity/CLAUDE.md` (export, FEA
import), spec rows FAC-001, FAC-013, FAC-014, FAC-016, FAC-020 (`docs/spec/fac.md`), TST-034 (`tst.md`), DES-021,
DES-051 (`des.md`), INT-032 to INT-035 with the "Load handoff" section (`int.md`), ADR 0015 (the protocol: what a
new request kind must carry), round 6 rulings 7 and 8 in `docs/queue.md`. Call cap 120. Commit once ("M4-G:
import-urdf and fea-import through the facade; load case complete"), no trailer, no push.

You own: `mechsim/facade/service.py`, `files.py`, `protocol.py` and the server's request table as the new
requests need, `schemas/facade.json` regenerated, `mechsim/cli.py`, the facade conformance tests and the facade
and CLI unit tests, `docs/spec/fac.md`, `tst.md`, the "Load handoff" section of `int.md`, the DES-021 row's
command sentence, the README's command list and `docs/human-test.md`'s command table, `mechsim/facade/CLAUDE.md`,
`web/README.md` only if the protocol table there lists request kinds. Three small fixes in files of briefs U and
F come with you (their review's minors): `mechsim/design/urdf.py:171` (the refusal of a world root's collision
primitives says the remedy: give the root an `<inertial>` so it becomes a body fixed to the world);
`mechsim/integrity/export.py:427` (a test for the unreadable-HDF5 error); `mechsim/integrity/fea_import.py:43,53`
(`8Hz` without a space gets a message that says a space is needed, not "unit 'Hz' is refused").

## Items

1. `Facade.import_urdf(urdf_path, out_path, material, process)` and `Facade.fea_import(result_path, design_path)`:
   thin calls into `mechsim.design.urdf` and `mechsim.integrity.fea_import`, each returning a result model (the
   written path, the design name and version, notes, and for URDF the draft or release status with its reason);
   domain errors become `FacadeError` with a code, a message naming the file and element, and the requirement ID
   (FAC-020), never a traceback (FAC-014's rule for runs applies to these too); paths are confined as
   `write_file` confines them (state the rule you apply and test an escape attempt).
2. CLI: `mechsim import-urdf <file.urdf> --out <design.yaml> --material <name> --process <name>` and
   `mechsim fea-import <result.yaml> --design <design.yaml>`, through the facade only: `mechsim/cli.py` still
   imports exactly the three facade modules (`tests/unit/test_facade_service.py:83-91` must pass unedited). The
   module entry points (`python -m mechsim.design.urdf`, `python -m mechsim.integrity.fea_import`) stay and print
   the same lines.
3. Protocol: request kinds for the two imports with their answers, in `protocol.py` and the generated schema;
   bump the protocol's minor version as ADR 0015 prescribes for an additive change; the conformance suite gets a
   case per new request (a good import, a refused one). The browser client is not changed.
4. The facade's `load_case` (FAC-013): pass the design blob hash from the run's metadata, the case's evaluation
   start, and the design's joints, so the text the facade returns equals, byte for byte, the file written beside
   the archive for the same run (assert it), with no run-time payload joints listed unless the export's own rule
   lists them; `validate` recognises the `fea_result` file kind (`files.py`) and validates it against its schema.
5. Rows (R-18): FAC-013 restated; a new FAC row each for the two imports (next free IDs, M4, unit, strict stub
   first is not needed since you write code and test together: add the row and its test); TST-034 unchanged in
   wording but its test covers the two new subcommands; the "Load handoff" section and the DES-021 row say
   `mechsim fea-import` and `mechsim import-urdf`.

## Oracles

- The pendulum URDF fixture imported through `mechsim import-urdf` writes a file byte-identical to the module
  entry point's output for the same arguments.
- `mechsim fea-import` on the reference cantilever result writes the same calibration block the module form
  writes; a version mismatch exits nonzero with one `error:` line and leaves the design file's bytes unchanged.
- `load_case` through the facade for a recorded reference cantilever run equals the `.load_case.json` and `.csv`
  beside its archive byte for byte.
- A request of each new kind over the protocol round-trips through the schema; an unknown field is rejected.

## Commands

Filtered: `uv run pytest tests/unit/test_facade_service.py tests/unit/test_facade_protocol.py tests/unit/test_cli.py
tests/unit/test_integrity_facade.py tests/unit/test_urdf_import.py tests/unit/test_fea_handoff.py
tests/acceptance/test_facade_conformance_stubs.py tests/invariant/test_fac_stubs.py tests/invariant/test_schema_facade.py -q -n 4`.
At the end: `uv run ruff check .`, `uv run ruff format --check .`, `uv run mypy`, `python3 tools/check_imports.py`,
`python3 tools/traceability.py`. No full suite here: CI runs it after the coordinator pushes (W-09).

## Report

The agent file's template, under 200 words, plus: the protocol version before and after, and the new request
kinds with their fields (this is a contract change the owner reviews).
