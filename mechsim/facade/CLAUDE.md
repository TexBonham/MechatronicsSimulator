# mechsim/facade/: contract

Facade service and protocol (ADR 0006, ADR 0007, ADR 0015 proposed). Spec: `docs/spec/fac.md` (service rules
section). Every client (CLI, `web/`) imports only `mechsim.facade` (FAC-001, FAC-016); the facade alone reaches the
runner, recorder, scoring and viewer.

| File | Holds |
|---|---|
| `protocol.py` | Message models (below) |
| `service.py` | `Facade(services, runs_dir)`, `FacadeServices(runner, reader, designs_root, live, files_root)` (= the CLI's `CliServices`), `default_services()` (archive reader always; runner and live wiring when the core extension imports), `FacadeError(code, message, requirement_id, field)`, result models |
| `files.py` | `file_kind`, `kind_of_text`, `validate_file(path, designs_root, runner, *, preflight=True, known=None, warned=None)` (`warned` takes the likely mistakes of a design or case without an error, DES-061, `<file>: warning: <line>` each, a look that failed itself being an error and the file then of no kind; `warnings_told_once(entries, folders)`: a design's own at its file, else at its first case; `likely_mistakes(design, registry)`: none for a design a run refuses; `preflight` False for `write_file`: schema alone; `known`: a `DesignLines`, one per `validate` call, so each distinct design as its cases leave it is checked and built once; `told_once(entries, folders)`: a design that does not load, or that a run refuses, is told in its own entry, and its cases name the file, that very one (`folders`' design, else the shipped one); a line only a case brings names the case's values (`_design_lines`) and stays; a design or case whose check failed itself has no kind, so that the CLI ends with 2; a case is also asked for `runner.start_problems`, `variant_problems` and `emulated_problems`, TST-030; kinds incl. `integrity`, `fea_result`), `base_registry(runner)` = what a design's own folder joins (DES-060), `lines_of(errors)`: every list of `errors` holds one line an item (FAC-010), `told_once(entries, folders)` = what is wrong with a catalog file, or with a design that does not load, stated in its own entry alone (a case then says `<case>: design: <file> does not load, as said of the file itself`); `service.catalog_errors_once(results, design)` is it over the results of all the paths of a command, called by the CLI, `WRITABLE_KINDS` = design, case; `confine(root, path, resolve)`: `path` (relative to the resolved `root` unless absolute) resolved by `resolve`, or `None` when outside `root`: under another anchor (Windows drive, share, drive-relative `a:x`), or `resolve` raising `OSError`; never raises (FAC-017, FAC-021, FAC-022; `_inside` maps `None` to `validation_failed`) |
| `decimate.py` | `decimate(times, t_start, t_end, points) -> indices`, `bucket_select`, `bucket_of`, `window` |
| `live.py` | `LiveWiring` protocol (`driver(on_row)`, `view(recording, build)`), `LiveDriver` (wraps the run's driver, mirrors rows into its own `Recorder`, subscription emits progress and batches every `CHUNK_ROWS` = 2048 rows and at the end), `Subscription`, `Batch`, `RunListener` |
| `core_wiring.py` | `CoreLiveWiring`: `CoreDriver(subscribers=...)`, the catalog the loaded design's (DES-060), rows as `TickRecord`, `record.reader.RecordingView` + `Kinematics.of` for partial recordings; imported only when the core is built |
| `server.py` | `serve(facade, host, port, *, token, web_root=WEB_ROOT) -> FacadeServer` (`port`, `url()`, `page_url()`, `close()`), `classify(frame)`, `ok_message`, `error_message`, `tick_batch_frames`, `static_file(web_root, path)`, `static_response(web_root, path)` |

## Facade methods (all synchronous; results are pydantic models)

| Method | Returns / rule |
|---|---|
| `list_designs(root)` | `DesignList`: name, path, version, errors, warnings (DES-061, without the file's name) per `<root>/*/design.yaml` |
| `validate(path, design=None)` | `ValidationResult` per YAML file of a folder or the file, `errors` and `warnings`; missing path `not_found`; a design, and a case's design with the case's values, also for what a run refuses (`builder/preflight.py`, DES-058); `design` = `<name>/design.yaml` of the cases (FAC-010): another design's case is an error with both names (`files.other_design`), no such file `not_found` |
| `run_case(case, design, sets, out_dir, dry, seed, mode, listener, subscriptions)` | Runs and suites archive the files they ran: an archiver with `for_run(designs_root, case_files)` (`RunFilesArchiver`, e.g. `RecordArchiver`) is bound to the run's designs root and the case file (a suite: its case files), FAC-013; `RunResultSummary`: run id, case id, status, archive, end reason/time, `report_text`, `error: RunErrorReport(party, t, cause, requirement_id=INV-007)`, `dry`, `notes` (the run report's notes, e.g. the integrity halt line, INT-026); never raises for a run error (FAC-014); seed/mode must equal the case's |
| `run_id_of(case, design, sets)` | `<case id>-seed<seed>`, `-<adapter>` appended off the default adapter (case's own or `physics.adapter` in `sets`; unknown value `validation_failed` naming the field) (TST-040); a `design` whose folder has not the name its case states is refused by it, `run_case` and `run_suite`: `validation_failed`, field `case` (FAC-010) |
| `run_suite(suite, design, sets, out_dir, report_path, baseline_path)` | `SuiteResultSummary` (suite_id, text, diff entries, `files` the line on the design's own files, `values` both values of a verdict that stayed and a value that moved, and text, written paths, errors, runs); writes `<out>/<name>_report.txt`; `baseline_path` through `testing.baseline.write_baseline` (target checked by `baseline_target_note` before any case runs, an invalid one `validation_failed`, TST-027), none written when the suite makes none (`_next_baseline`: no line when its own errors say why, one per reason when cases did not run because of their design (`_design_refusal`) or for a reason of their own while the file has a pass or fail of them (`RESULT_KEPT`), else `--write-baseline: <reason>` in `errors`) |
| `report(suite_id)`, `diff(suite_id)` | text + Markdown; diff entries in report order (FAC-012) |
| `replay_open(archive)` | `ReplayHandle` keyed by run id; archive reader only (FAC-008) |
| `events`, `timeline`, `probe(run_id, kind, name)`, `geometry` | viewer results (VIE-002 to VIE-006, VIE-015) |
| `member_stress(run_id)`, `swing_angle(run_id, load, attachment)` | `MemberStressResult` (unit Pa, times, members with area, second moments y and z, fibres y and z, start, end), `SwingAngleResult` (unit rad, times, values; down from the archived design's gravity, an unreadable archive `not_found`); VIE-010, VIE-011 |
| `integrity_results(run_id)`, `load_case(run_id, format)` | FAC-013: `IntegrityResultsResult` (the archived per-member table; `not_found` without one; `peak_stress`, `deflection`, `safety_factor` are `None` with `<quantity>_evaluated` false when integrity did not evaluate them, never NaN), `LoadCaseResult` (`csv` or `json` text, design version): byte for byte the `<run>.load_case.*` file beside the archive (blob from `design_hash`, start = first sample at or after the archived case's `integrity.evaluate_from` (`_evaluation_start`; non-HDF5 archive: first sample), joints `export.design_joints(archive)`, members less `end_loads_not_evaluated`, newline ended); requests `integrity_results`, `load_case`; `files.py` kind `integrity` (`integrity.yaml`) |
| `import_urdf(urdf_path, out_path, material, process)`, `fea_import(result_path, design_path)` | FAC-021, FAC-022: `UrdfImportSummary` (path, design name, version, `status` draft/release, `status_reason`, `notes` meshes and missing material/process), `FeaImportSummary` (path, design name, version, `members`, `notes` = the module's lines); paths through `_inside(path, requirement, field)` (files root, links resolved), URDF meshes too (`_mesh_files`, before the import; only `package://` skipped, the importer refusing it, any other reference a path to confine); URDF parsed before any write or folder; output `.yaml`, an existing one only if a design file (`_previous_design`), restored when the written file does not validate; status from `design_document`; errors `validation_failed` (DES-021, DES-037 process, FEA `FeaImportError.requirement`) or `not_found`, under `_write_lock`; `URDF_PROCESSES` for the CLI |
| `import_step(step_path, out_path, body, material, process=None, seed=0, declared_path=None, part=None)` | FAC-023: `StepImportSummary` (`files` written: entry, STEP copy, hulls, as `out_path/<name>`; `needs_mesh_contact`, `hull_count`, `hull_volume_ratio`, `mass_mismatches`, `notes`); the STEP file, `out` and the declared design through `_inside` (FAC-023, fields `step`, `out`, `declared`); `mechsim.design.step.document.import_step` under `_write_lock`, nothing written before the import succeeds; `CadExtraMissingError` `validation_failed` (FAC-023, naming `mechsim[cad]`), `StepError` `validation_failed` (DES-017, field `step`), a missing input or a refused write `not_found`; no protocol kind (CLI and Python only) |
| `write_channels(design_path, out_path=None)` | FAC-024: `ChannelsSummary` (path, `status` new/changed/unchanged); the design's `channels.h` into its `firmware.application`, or to `out_path`, where a link or a file that is no generated header is refused; not confined to the files root, no protocol request |
| `series(run_id, names, t_start, t_end, points)` | `SeriesWindow`, decimated; archive untouched (FAC-007) |
| `value_at(run_id, ref, t)` | latest sample at or before t; refs `pose:`, `joint:`, `signal:`, `actuator:` |
| `scrub`, `pause`, `step`, `advance` | `CursorResult` (index, t, paused, samples) |
| `read_file(path)`, `write_file(path, text)` | design and test case files under `files_root` only; a failed write restores the previous bytes |

## Server

| Request kind | Facade call |
|---|---|
| `list_designs`, `validate_design` | `list_designs()`, `validate(path)` |
| `run_case` (`design`, `test_case`, `seed`, `mode`, `sets` dotted name -> value, TST-040: passed to `run_id_of` and `run_case`) | worker thread; `run_progress`, `tick_batch` (header + one binary frame) while running, `run_ended`, then the one answer; one run at a time (`busy`) |
| `run_suite`, `report`, `diff` | `run_suite(suite, design)`, `report`, `diff` |
| `replay_open`, `scrub`, `pause`, `step`, `advance` (`dt`, ruling 22) | the replay and its cursor |
| `list_runs` | `list_runs()`: `RunList` of `<runs_dir>/*.h5` by run id plus open replays (`open`), sorted (ruling 22) |
| `subscribe_series` | open replay: `ok` then one batch; otherwise held for the next run of that run id on the connection |
| `events`, `timeline`, `geometry`, `value_at`, `probe`, `member_stress`, `swing_angle`, `read_file`, `write_file`, `integrity_results`, `load_case` | same-named methods |
| `import_urdf` (`urdf`, `out`, `material`, `process`), `fea_import` (`result`, `design`) | `import_urdf`, `fea_import` |

Static route (VIE-012): `process_request` answers a request without `Upgrade: websocket` from `web/` (`/` is
`index.html`; top-level `*.html`, `*.js`, `*.css`; `vendor/*`; `/favicon.ico` an empty 204; else 404; `..`, `.`, empty segments, `:`, backslash,
NUL and links resolving out of the root refused); an upgrade on any path needs the token. `mechsim serve` (CLI)
prints `page_url()`; the browser client opens `/ws?token=` on its own origin.

Paths in requests are relative to `files_root` unless absolute. Error codes: `unsupported_version` (FAC-003; the
version must be the int itself, `true` and `1.0` included as unsupported), `invalid_message` (bad JSON, binary, failed
validation; request id null when unparseable), `unknown_kind`, `validation_failed`, `not_found`, `busy`, `run_error`,
`internal`. Shutdown closes connections with 1001.

One terminal answer per request id. `run_case` answers `error` (`run_error`, `run_id`, `report` = the structured
run error) when the run ended in error or never started, else `ok` with the summary plus `stream_errors`; a listener
failure mid-run only lands in `stream_errors`. `run_ended.reason` is the runner's end reason (`end_time`, `message`,
`controller_state`, `max_duration`, `run_error`).

Locks: `_run_lock` admits one run or suite per service (a second gets `busy`), and every other facade call runs on a
worker thread under `_facade_lock`, while the run itself holds only `_run_lock` so replay requests stay served during
it. `close()` closes the listening socket and every connection, then waits for in-flight request tasks, so a running
run's worker thread finishes before `close()` returns.

Decimation: every window sample when `points` >= samples in [t_start, t_end]; otherwise `points` equal buckets
(half-open, last closed), each giving its sample nearest the centre (earlier on a tie, none when empty).

## protocol.py

Pydantic message models, `extra="forbid"`, strict types, no domain logic.

| Name | Role |
|---|---|
| `PROTOCOL_VERSION` | Integer, 1; exact match required (FAC-003); additive kinds keep it (ADR 0015 has no minor number) |
| `Message` | Discriminated union on `kind` of every message class |
| `parse_message(text)` | JSON text or bytes to a `Message`; raises `ValidationError` |
| `dump_message(msg)` | `Message` to JSON text |
| `render_schema()` | Generated JSON Schema text |
| `main(argv)` | `--write-schema` writes `schemas/facade_protocol.json` |

Envelope: `version`, `message_id`, `kind`, `payload`.

| Group | Kinds |
|---|---|
| Requests | `list_designs`, `validate_design`, `run_case`, `run_suite`, `replay_open`, `subscribe_series`, `scrub`, `pause` (`paused` bool), `step` (`forward`/`backward`), `advance` (`run_id`, `dt`), `list_runs` (ruling 22); `events`, `timeline`, `geometry` (`run_id`), `value_at` (`run_id`, `ref`, `t`), `probe` (`run_id`, `probe`, `name`), `member_stress` (`run_id`), `swing_angle` (`run_id`, `load`, `attachment`), `report`, `diff` (`suite_id`), `read_file` (`path`), `write_file` (`path`, `text`); `import_urdf` (`urdf`, `out`, optional `material`, optional `process` machined/molded/extrusion), `fea_import` (`result`, `design`) |
| Responses | `ok` (`request_id`, `result`), `error` (`request_id` or null, `code`, `message`, `requirement_id`) |
| Events | `run_progress`, `run_ended` (`reason`, + `integrity_halt`), `tick_batch`, `timeline_event` (`category`, `label`) |

Rules: times are simulated seconds, finite, >= 0, with `run_id`. `subscribe_series`: `t_start < t_end`,
`points >= 1`, unique series (FAC-018). `tick_batch`: `byte_length == (1 + len(series)) * sample_count * 8`, time
column first, float64 little-endian; one sample means `t_start == t_end` (FAC-019).

## Regenerate the schema

`uv run python -m mechsim.facade.protocol --write-schema` after every model change; staleness test:
`tests/invariant/test_schema_facade.py`. Examples: `schemas/examples/facade_*.json`.

## Tests

- Unit: `tests/unit/test_facade_protocol.py`, `tests/unit/test_facade_service.py` (fakes; FAC-015 runs P1 on the core)
- Conformance suite: `tests/acceptance/test_facade_conformance_stubs.py` (protocol only, one P1 run plus the CLI's
  for FAC-015, busy and one-answer checks; FAC-013 against the files beside a B1 archive; a good and a refused case
  per import kind)
- Invariant: `tests/invariant/test_fac_stubs.py` (clients import only the facade)
- Browser client and static route: `tests/unit/test_web_client.py` (ruling 21: no browser); in a headless Chromium:
  `tests/acceptance/test_web_client_browser.py` (marker `browser`, CI job `python-browser`)

## Section index

| Section | File | Line |
|---|---|---|
| Base models | protocol.py | 55 |
| Request payloads | protocol.py | 73 |
| Response payloads | protocol.py | 193 |
| Event payloads | protocol.py | 212 |
| Messages | protocol.py | 270 |
| Schema | protocol.py | 485 |
| Frames and messages | server.py | 89 |
| Listener and connections | server.py | 196 |
| Facade server | server.py | 233 |
| Static files | server.py | 481 |
| Serve entry point | server.py | 533 |
| Result models | service.py | 190 |
| Helpers | service.py | 527 |
| Facade | service.py | 805 |
