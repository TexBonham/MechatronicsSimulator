# Spec: Facade service and protocol (FAC)

## Purpose

The facade (`mechsim/facade/`) is the one serializable surface every client uses to drive the simulator: a Python
service over the core binding, speaking a versioned protocol with a schema in `schemas/` and a client-independent
conformance suite. Streaming and decimation live here, not in clients; replay reads archives only. The protocol and
transport are proposed in ADR 0015; FAC-018 to FAC-020 carry its message rules; FAC-021 and FAC-022 bring the two
imports (URDF, FEA results) to every client.

"Architecture doc" below is `docs/Mechatronic Simulator — Architecture and Technology Recommendation.md`.

## Interfaces with

| Module | This spec's requirements | Their requirements |
|---|---|---|
| TST | FAC-001, FAC-010, FAC-015 | TST-030 to TST-035 |
| REC | FAC-006, FAC-007, FAC-008, FAC-011 | REC-019, REC-020, REC-024 |
| SCO | FAC-012 | SCO-008, SCO-010, SCO-012 |
| INT | FAC-013, FAC-022 | INT-022, INT-032, INT-033, INT-034, INT-035 |
| VIE | FAC-005, FAC-011, FAC-016, FAC-018, FAC-019 | VIE-012, VIE-013, VIE-014 |
| DES | FAC-017, FAC-021 | DES-008, DES-011, DES-015, DES-021, DES-036, DES-037, DES-051 |
| KER, PHY, SIG, CTL | FAC-009, FAC-014 | KER-015, KER-016, PHY-009, CTL-019, KER-026 |

## Requirements

Requirement: one shall-statement. Source: a document and section, an ADR, or a ruling ID. Milestone: M1 to M5,
spike, phase 1, or roadmap; "spike" is the calibration spike before phase 1 (R-12): engine packages 1 and 2 plus their
analytical references. Tier: unit, reference, acceptance or invariant. Tolerance: a value with its unit, "<value>
(<qualifier>)", "identical", "bitwise identical", "n/a", "not set (owed by <who>)", or "not set (owed by <who>,
proposed <value>)".

| ID | Requirement | Source | Milestone | Tier | Tolerance |
|---|---|---|---|---|---|
| FAC-001 | Every client shall drive the simulator through the one facade and through no other entry point. | ADR 0006, Decision, Facade; Architecture doc, Repository starting point, invariant 9; Ruling R-15 | M1 | unit | n/a |
| FAC-002 | Every facade request and response shall serialize to and from the protocol schema without loss. | ADR 0006, Decision, Facade; ADR 0007, Decision, Facade | phase 1 | unit | n/a |
| FAC-003 | Every facade exchange shall carry the protocol version, and the service shall reject a request of an unsupported version with an error naming both versions. | ADR 0007, Decision, Facade; Ruling R-16 | phase 1 | unit | n/a |
| FAC-004 | The protocol schema shall live in `schemas/`, generated from its pydantic models and checked by the schema staleness test. | ADR 0007, Decision, Facade; ADR 0012 (L4) | phase 1 | unit | n/a |
| FAC-005 | The facade shall ship a client-independent conformance suite that every client, the browser client and any standalone app alike, must pass. | ADR 0007, Decision, Facade; ADR 0007, Consequences; Ruling R-16 | phase 1 | unit | n/a |
| FAC-006 | The service shall stream run data to clients from the recorder's streaming interface. | ADR 0006, Decision, Recorder; ADR 0007, Decision, Streaming and decimation | M1 | unit | n/a |
| FAC-007 | The service shall decide what reaches a client and at what rate, decimating in the service, and decimation shall never change the recording. | ADR 0007, Decision, Streaming and decimation; ADR 0007, Consequences; Ruling R-16 | M1 | unit | n/a |
| FAC-008 | Replay through the facade shall read run archives only, never live engine state. | ADR 0006, Decision, Replay; Ruling R-15 | M1 | unit | n/a |
| FAC-009 | The facade service shall be Python in `mechsim/facade/`, calling the core runtime through its pybind11 binding. | ADR 0006, Decision; Architecture doc, Repository starting point, layout (`core/bindings/`, `mechsim/facade/`); Ruling R-14 | M1 | unit | n/a |
| FAC-010 | The facade shall expose the validate, run, suite and replay operations the CLI commands use. | ADR 0006, Decision, First client; ADR 0012 (L9) | M1 | unit | n/a |
| FAC-011 | The facade shall expose an archive's recorded series and events, and the value of any body, joint, pin or signal at any recorded time. | ADR 0006, Decision, Replay; Architecture doc, Modules: outputs, Viewer and replay row | M1 | unit | n/a |
| FAC-012 | The facade shall expose pass/fail reports and regression diffs. | Architecture doc, Modules: outputs, Scoring row; ADR 0007, Consequences | M2 | unit | n/a |
| FAC-013 | The facade shall expose integrity results, each member row stating `state` (`valid`, `not_valid`) and `not_valid_from` (rulings 69, 72, brief M3-I5), and the load-case export, whose text shall equal byte for byte the file the run wrote beside its archive in the same format (INT-032, INT-033; service rules). A run through the facade archives the files it ran wherever they lie: the design file under the run's designs root (the `design` path's), the case file the runner ran (among the case files the run or suite named, by the blob hash the runner took), so a case kept outside the repository's `test_cases/` serves the export; no service keeps a designs or cases root of its own once a run has named its files (brief M4-D1). Known limits, each `not_found`, never a guessed start: a sweep run whose archived case leaves `integrity.evaluate_from` open (the archive holds the unresolved value), and an archive that records no test case file (a run that named no case files, through the runner alone, finds its case under the cases root, the repository's `test_cases/` by default); archiving the resolved start is a recorder change for a later brief. | Architecture doc, Modules: outputs, Structural analysis and Exports rows; ADR 0007, Consequences | M3 | unit | n/a |
| FAC-014 | The facade shall return every run error (solver failure, drift, emulator fault) to the client as a structured error report. | Architecture doc, Repository starting point, invariant 7 | M1 | unit | n/a |
| FAC-015 | A run started through the facade by any client shall produce the same archive as the same run started from the CLI. | Architecture doc, Repository starting point, invariant 4; ADR 0007, Consequences | M1 | unit | n/a |
| FAC-016 | Client code shall hold no domain logic: every value a client shows comes from the facade. | ADR 0007, Decision, Client role; Ruling R-16 | M1 | invariant | n/a |
| FAC-017 | The facade shall expose reading and writing design and test case files, validating every write against the file's schema. `write_file` writes the client's text verbatim: the client owns the file's bytes, and the facade neither normalises nor preserves line endings (an LF save over a CRLF design makes it LF; round 6 ruling 18, INV-021). | Architecture doc, Repository starting point, invariant 3; Seams reserved for the roadmap, GUI design and test editors row | M1 | unit | n/a |
| FAC-018 | A series subscription shall name one or more distinct series, a simulated-time window whose start is before its end, and a point count of at least one per series, and the service shall decimate to that count: every window sample when the count covers them, otherwise the count's equal buckets over the window (half-open, the last closed), each contributing its sample nearest the bucket centre, the earlier on a tie and none when empty. | ADR 0015 (proposed), Decision, Decimation request; ADR 0007, Decision, Streaming and decimation | phase 1 | unit | n/a |
| FAC-019 | Time series shall cross the protocol as a header message naming the run, the series, the dtype float64, little-endian byte order and the sample count, followed by one binary frame of (1 + series count) x sample count x 8 bytes, time column first; a header whose byte length disagrees shall be rejected. | ADR 0015 (proposed), Decision, Binary frames | phase 1 | unit | n/a |
| FAC-020 | Every error response shall carry an error code and a message, and the ID of the violated requirement where one applies. | ADR 0015 (proposed), Decision, Messages; Architecture doc, Repository starting point, invariant 7 | phase 1 | unit | n/a |
| FAC-021 | The facade shall import a URDF file as a design file (DES-021), answering the file written, the design name and version, its draft or release status with the reason and notes, with both paths and every mesh the URDF references confined to the files root as file writes are (FAC-017; only `package://`, the scheme the importer refuses, is skipped, every other reference is a path and confined), an existing output overwritten only when it is a design file and its previous bytes restored when the written file does not validate, and every refusal a structured error naming the file; the module entry point (`python -m mechsim.design.urdf`) keeps its own behaviour: no confinement, any output overwritten. | Round 6 ruling 7 (`docs/queue.md`); Architecture doc, Repository starting point, invariant 9 | M4 | unit | n/a |
| FAC-022 | The facade shall import an FEA result file into a design file's calibrations (INT-034), answering the design file written, its name and version and the members calibrated, with both paths confined to the files root as file writes are (FAC-017), every refusal a structured error and the design file's bytes unchanged on a refusal (INT-035). | Round 6 ruling 7 (`docs/queue.md`); Architecture doc, Repository starting point, invariant 9 | M4 | unit | n/a |

## Open parameters

| Parameter | Current value | Owed by |
|---|---|---|
| Facade protocol and transport | proposed in ADR 0015: JSON over WebSocket, binary float64 frames for series; service on `websockets` (asyncio, >= 13), token as `?token=` on the URL, 401 at the handshake otherwise (M2-F1) | owner (ADR 0015 acceptance) |
| Version compatibility rule (exact match or semver range) | proposed in ADR 0015: exact match on an integer version, currently 1 | owner (ADR 0015 acceptance) |
| Default decimation policy and client rate requests | client request proposed in ADR 0015 (FAC-018); algorithm (M2-F1): every window sample when `points` >= the window's samples, otherwise `points` equal buckets over [t_start, t_end] (half-open, the last closed), each contributing its sample nearest the bucket centre (the earlier on a tie, none when empty); live streams emit each bucket once the recording has passed it | owner (ADR 0015 acceptance) |
| Whether designs and results are shared across a team | not set | owner (Requirements doc, Assumptions and open questions) |

## Service rules (M2-F1)

| Rule | Value |
|---|---|
| Requests beyond the phase 1 set (additive kinds) | `events`, `timeline`, `geometry`, `value_at`, `probe` (open replay, FAC-011, VIE-002 to VIE-006, VIE-015); `report`, `diff` (by the `suite_id` a `run_suite` result names, FAC-012); `read_file`, `write_file` (FAC-017); `member_stress` (`run_id`) and `swing_angle` (`run_id`, `load`, `attachment`) (open replay, VIE-010, VIE-011, brief R); `integrity_results` (`run_id`: the per-member table archived with the run, `not_found` when none; a quantity integrity did not evaluate, such as the deflection of a member built rigid, is `null` with its `<quantity>_evaluated` flag false, never a NaN, brief X1c) and `load_case` (`run_id`, `format` `csv` or `json`: the export of the "Load handoff" section of `int.md` as `write_beside` writes it, byte for byte, newline ended: the design blob hash from the run's metadata, the evaluation start as the first recorded sample at or after the archived case's `integrity.evaluate_from` (the first sample when the case has no integrity section, or for an archive that is not HDF5 and so records no case; an HDF5 archive recording no case file is `not_found`), the archived design file's joints (every recorded joint, with the export's note, when the archive records no design file), and the member ends less the members the archived table flags `end_loads_not_evaluated`; an archived case that does not load, a start past the last sample, or any export error is `not_found`) (open replay, FAC-013, brief I1, brief M4-G); `validate` knows the `integrity` file kind (`integrity.yaml`, INT-002) and the `fea_result` kind (top-level `schema_version`, `design_version`, `members`; checked by `fea_import.load_result` against `schemas/fea_result.json`, INT-034); `advance` (`run_id`, `dt`: the playing cursor by dt, held while paused, leftover time carried) and `list_runs` (archives under the service's runs folder by run id, plus open replays marked `open`) (ruling 22, brief M2-X5; the browser client lists runs and plays back through them, M2-F3) |
| Error codes (the protocol's `ErrorCode`, all emitted) | `unsupported_version` (FAC-003; a version that is not the integer itself, booleans and floats included), `invalid_message` (unparseable, binary or failing validation; request id null when unparseable), `unknown_kind`, `validation_failed` (refused file or request), `not_found`, `busy` (a run or suite already going), `run_error` (a run that ended in error or never started), `internal` |
| Run errors (FAC-014) and answers | one terminal answer per request id: a run that ended in error, or a case stopped before t = 0, answers `error` with code `run_error`, the run id (null when it never got one) and `report` (party, simulated time, cause, requirement `INV-007`); otherwise `ok` with the summary and `stream_errors` (subscriptions that could not be served). A run that started sends `run_ended` before the answer, its `reason` the runner's end reason: `end_time`, `message`, `controller_state`, `max_duration` or `run_error` |
| Live subscriptions | `subscribe_series` on a run id that is not an open replay is held for the next run of that id on the connection; a run's id is `<case id>-seed<seed>` |
| Static route (M2-F2, VIE-012) | a request without a WebSocket upgrade is a plain GET of the browser client under `web/`: `/` is `index.html`, then top-level `*.html`, `*.js`, `*.css` and `vendor/*` only, never a path outside `web/`; anything else 404. A WebSocket upgrade on any path needs the token (FAC-005); the browser client uses `/ws?token=` |
| Files (FAC-017) | read and write only design and test case files under the service's files root; a write is checked in place and the previous bytes restored when it does not validate |
| Imports (FAC-021, FAC-022, brief M4-G) | `import_urdf` (`urdf`, `out` a `.yaml` file, optional `material`, optional `process` `machined`, `molded` or `extrusion`) and `fea_import` (`result`, `design`) are additive kinds answered by `ok` with the result. Paths: relative to the files root unless absolute; resolved with every link followed, each must lie inside the root (a path under another drive or share, or one whose resolution fails, lies outside: never an error of its own), else `validation_failed` (FAC-021 or FAC-022, field the payload key). Every mesh file the URDF references (relative to the URDF's folder, `file://` stripped; `package://` skipped, the importer refusing it; any other text, `://` or not, a path) must lie inside the root too, checked before the importer looks for it (field `urdf`). An existing output that is not a design file (or not a file) is refused (`validation_failed`, FAC-021, field `out`); an existing design file is overwritten and restored byte for byte when the written file does not validate (FAC-021, the loader's errors); a new file is written as the module writes it, byte for byte, LF line ends on every platform (ruling 18). The URDF is parsed before anything is written or any folder made; the output's folder is then made as `write_file` makes it. A missing input file, or an output the file system refuses, is `not_found` (FAC-021, FAC-022); a process outside the three is `validation_failed` (DES-037, field `process`); a refused URDF is `validation_failed` with DES-021 and the importer's message (the file and element); a refused FEA result is `validation_failed` with the importer's requirement (`FeaImportError.requirement`: INT-035 for a version mismatch, else INT-034), and the design file keeps its bytes. URDF answer: `path`, `design_name`, `design_version`, `status` (`draft` while any value is open), `status_reason` (`no value is open`, or the open geometry parameters of links without a collision primitive), `notes` (each kept mesh as `<body> <role> mesh: <resolved path>`, the world's first, DES-051; a missing material or process, DES-037). FEA answer: `path`, `design_name`, `design_version`, `members`, `notes` (`<design>: calibrated <member> from <result> (source fea)`, the module's lines). The CLI's `mechsim import-urdf` and `mechsim fea-import` confine to `--files-root`, the current folder unless given. The protocol version stays 1: ADR 0015 has an integer version with exact match and no minor number, and every additive kind so far kept it |

## Out of scope

| Item | Seam it belongs to |
|---|---|
| Rendering, scrubbing and overlays | VIE |
| Archive writing | REC |
| CLI argument parsing | TST |
| Engine debug viewer | ENG (`core/viewer_debug/`, ADR 0007) |
