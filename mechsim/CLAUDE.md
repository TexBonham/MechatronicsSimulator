# mechsim/: Python application layer

One subpackage per module (R-14, ADR 0005). Python 3.12, uv, ruff, mypy strict (L1-L3).

| Subpackage | Holds | Spec prefix |
|---|---|---|
| `library/` | Component types, plugin interface, shipped catalog (YAML) | LIB |
| `materials/` | Materials database, process rules, direction-dependent limits | MAT |
| `design/` | Design-file schema, loader, validation, CAD import (STEP, URDF) | DES |
| `builder/` | Design file to engine-neutral physics model, wiring, chip config (ADR 0003) | BLD |
| `physics/` | Adapters: `native/` (own engine binding; the MuJoCo bridge retired, ADR 0004), `chrono/` (reserved in the architecture doc, not created; ADR 0004 open item) | PHY |
| `testing/` | Test-case schema, runner, fault fan-out, sweeps, regression | TST |
| `record/` | Recorder, HDF5 run archive, CSV/JSON/MAT exports | REC |
| `integrity/` | Mechanical integrity check plugins, safety factors, load-case export (ADR 0009) | INT |
| `scoring/` | Pass criteria, suite reports, regression diffs | SCO |
| `facade/` | Facade service and protocol (ADR 0006) | FAC |
| `viewer/` | Replay and event timeline, served through `facade/` | VIE |
| `run_lines.py` | An approximation line's two texts (SCO-013): `Approximation(detail, Plain(text, kind, subjects, substeps, always))` is the detail, a `str`, with `.plain` beside it, made where the line is made; `report_lines(lines) -> (ReportLine(text, details, always, plain), ...)` joins alike lines and puts `always` last; `plain_json`, `with_plain`, `PLAIN_KEY` for the archive; a note of the report may be an `Approximation` too (`note_text(note)` prints it, `NOTES_PLAIN_KEY` in the archive); `WIDTH`. A new line without a plain text fails `tests/unit/test_run_lines.py` |
| `textfiles.py` | `write_fresh(path, text)` (LF on every platform, CRLF in `text` turned to LF), `write_back(path, text)` (the existing file's endings, `newline_style`: its first line's; LF when absent), `lf_text`; every text write goes through these or passes `newline` (round 6 ruling 18; scan `tests/invariant/test_line_ending_writers.py`) | INV-021 |
| `units.py` | Quantity strings to SI floats: `parse_quantity(text, dimension)`, `read_quantity`, `dimension_problem(quantity, dimension)` (the end of a refusal, or None), `dimension_fits(given, expected)`, `dimensions_equal`, `quantity_field`; pint's registry with the angle as a dimension `[angle]`, the kinds `ANGLE`, `RATIO`, `ANGULAR_SPEED`, `FREQUENCY`, `TRAVEL_PER_ANGLE`, `ROTATIONAL_STIFFNESS`, `ROTATIONAL_DAMPING` (INV-003) | INV |
| `schema_base.py` | `StrictModel` (extra forbid, strict) every data-file model derives from; its error for a field it does not have names those it has (past `NAMED_FIELDS` the most alike); `format_errors` (one line per validation error), which every loader's report goes through; `one_line(error)`: a parser's error on one line | INV |

Physics adapters: everything under `physics/`. Only the neutral model crosses into an adapter (invariant 5).

## Import rules

| Import | Allowed only in |
|---|---|
| MuJoCo | Nowhere (retired, ADR 0004; `tools/check_imports.py`, PHY-026) |
| Qt, display libraries | `viewer/` (invariant 9) |
| Reference collision library | Tests only (ADR 0002) |
| OCP, CoACD (the extra `mechsim[cad]`) | `design/step/` and tests (DES-017) |
| pint | Load-time parsing; never the tick loop (L5) |

Checked by the invariant tier's import-boundary test.

## Conventions

- pydantic v2 models are the source; JSON Schemas in `schemas/` are generated, checked in, staleness-tested (L4).
- Quantities in files are unit strings (`"2.5 kg"`), parsed by pint at load; plain SI floats inside (L5).
- YAML via ruamel.yaml round-trip mode (L6).
- Signal names dotted `instance.signal`, unique per design; operator messages use requirements doc labels verbatim (D2).
- One integer seed per run; SeedSequence spawns one child generator per module instance in fixed order (D1).
- HDF5 archives record design file, test case, seed, mode, git hashes (L8).
- CLI (`cli.py`, console script `mechsim` -> `cli:main_exit`): argparse, commands validate, run, suite (a suite file or a case folder; `--report <path>`, `--write-baseline <path>`), replay (L9), serve, import-urdf, import-step, fea-import (FAC-021, FAC-023, FAC-022; paths under `--files-root`, default the current folder), `channels <design.yaml> [--out <file>]` (FAC-024, the design's `channels.h`; not confined to `--files-root`);
  `run`/`suite` take `--set name=value`, `--out`; `validate`, `run`, `suite` take `--design <designs>/<name>/design.yaml`. Exit 0 passed (or all
  files valid), 1 a criterion failed (or a file invalid), 2 error: run error, case not run, unknown file kind, missing
  path, usage error, or no driver wired. `default_services()` wires `testing.core_driver` (unwired if the extension is
  not built).
- Tests: `@pytest.mark.req("LIB-001")`; stubs are strict xfail.

## Contracts

| Subpackage | Contract |
|---|---|
| `library/` | `library/CLAUDE.md` |
| `materials/` | `materials/CLAUDE.md` |
| `design/` | `design/CLAUDE.md` |
| `physics/` | `physics/CLAUDE.md` |
| `testing/` | `testing/CLAUDE.md`; real driver `testing/core_driver.py`: `CoreDriver`, `RecordingView`, `RecordArchiver`, `RecordArchiveReader`, `core_builder`, `core_services`; core parties from a build `testing/core_wiring.py` |
| `record/` | `record/CLAUDE.md` |
| `integrity/` | `integrity/CLAUDE.md`; runner hook `integrity.service.IntegrityService`, config `integrity.yaml` beside the design |
| `scoring/` | `scoring/CLAUDE.md` |
| `facade/` | `facade/CLAUDE.md` |

## Section index

| Section | File | Line |
|---|---|---|
| validate | cli.py | 50 |
| run, suite, replay | cli.py | 78 |
| imports | cli.py | 142 |
| serve | cli.py | 196 |
