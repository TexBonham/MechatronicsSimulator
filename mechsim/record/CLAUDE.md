# mechsim/record: contract

Recorder, HDF5 run archive, archive reader, exports, run-twice comparison (REC). h5py and scipy only here; no engine
types. `reader.py` imports `mechsim.testing.driver` and `.runner` types (no cycle: of record, testing and scoring import
`archive.py` and `validity.py`, which import nothing of theirs; all else only `core_driver.py` does).

| File | Holds |
|---|---|
| `tick.py` | `TickRecord` and physics structs, frozen mirror of `core/kernel/.../tick_record.hpp` (incl. `coupling`: `CouplingSample(name, kind, value, digest)`, kinds none/real/integer/flag/payload; `PhysicsOutputs.joint_positions`, `joint_drive_torques` (`JointDriveTorque(joint, torque)`), `payloads` (`PayloadState(body, carrier, attached, force)`, carrier `WORLD_BODY` = -1 once released); `RopeTension(tension = load end, slack, max_tension)`); `RecordError` |
| `layout.py` | `FIXED_SERIES` (path, unit, axis, dtype) canonical order; `BODY_SERIES` (the four `physics/bodies/*`, attr `names` only when named); `MEMBER_SERIES`, `ROPE_SERIES` (`ROPE_TENSION`, slack, `ROPE_MAX_TENSION`); `COLUMN_SERIES`, `Columns(names, units)`, `label_series`; `Series` (+ `names`, `units`), `Recording`; `seconds()` |
| `stream.py` | `Recorder(base_rate, columns=None, bodies=())` (`bodies` names the body series' columns, count checked at the first row): `write_row`, `write_block(RowBlock)` (bulk intake: the same series, checks and messages as `write_row` per row; a failing block stores nothing; refused while a subscriber is registered, subscribers take rows through `write_row` only, REC-019), `subscribe(cb) -> int`, `unsubscribe`, `recording()`, `flush(path, identity, end)`; `RowLayout` (counts and names fixed by the first row), `RowBlock(layout, columns, coupling_kinds, states, state_index, events, drive_error)` |
| `archive.py` | `RunIdentity` (controller_mode native, emulated, none; physics_adapter mujoco (archives of the retired bridge still read), native), `RunEnd`, `RunFault`, `write_archive(path, identity, end, recording, extra, columns)` (`extra` -> root attrs `meta_<key>`, read back as `RunArchive.extra`), `RunArchive(path)` reader, `coupling()`, `records()` replay, `repository_commit`, `tool_version`; `design_files_hash(files)` (SCO-011; `RunIdentity.design_files_hash` is that of its own `design_folder`, stored nowhere), `archived_design_files(path)` (the files alone; None for no archive or a damaged one, never an error), `stays_in_a_folder(name)` (the rule of an entry's path, a colon and a backslash refused) |
| `export.py` | `export_csv`, `export_json`, `export_mat(archive, path, names)`; index-column series exported with per-column names and units (`series[name] [unit]`, JSON `names`/`units`, MAT `series_columns`/`series_column_units`) |
| `reader.py` | Engine-free read side (ruling 17; nothing from `mechsim._core`): `Kinematics`/`JointKinematics` (`of(model)`, `to_json`, `from_json`), `RecordingView` (+ `validity`, `first_springs`; the `RecordView` scoring and replay read: `pose:`, `joint:`, `actuator:`, `signal:` refs, events by the label table), `RecordArchiveReader.open(path) -> (RunMetadata, RecordingView)` (metadata `members`, `material_overrides`, `variation`, `integrity` from the extras; approximation lines from `approximations`, with their plain texts from `approximations_plain` where the archive has it, `mechsim.run_lines.with_plain`), `DriverError`; re-exported by `testing/core_driver.py` |
| `cpu.py` | `cpu_math_features() -> tuple \| None` (of `FEATURES` avx2, fma, fma4: what the C library's math functions use, glibc's active bits or the UCRT's switch; None off x86-64 or unreadable), `at_level(features)` (both avx2 and fma), `level_line(features, machine)` (the report note below it) (REC-029); never numpy's flags, which follow its own variable |
| `validity.py` | `CarriedValidity(member, flagged, since, ratio, work)` (`reason()`, `covers(t)`: flagged and t > since), `flagged(records)`, `validity_json`/`validity_from_json`, `VALIDITY_KEY` = `carried_validity`, `NOT_VALID_KIND` = `integrity_not_valid`, `NOT_VALID_FLAG` = `not_valid` (rulings 69, 72) |
| `compare.py` | `archives_identical(a, b) -> Report(identical, content_identical, first_difference)` |

## Archive layout (format version 2; reader accepts 1 and 2)

- Root attrs: format, format_version, design_name/version/source_hash, test_case_id/hash, seed (uint64),
  controller_mode, physics_adapter (`mujoco`, `native`; absent reads `mujoco`, TST-040; new runs write `native` only), signals_slow_path (tuple of type names, root attr comma-joined only when not empty, LIB-009), cpu_math_features (comma-joined, empty for none, absent when not known, REC-029), physics_static_start (bool, written only when true; absent reads false; PHY-038, TST-048), base/physics/control_rate (int64 [num, den]), repository_commit, tool_version, end_outcome,
  end_time, end_ticks, fault_party/time/cause on run_error, `series` (canonical names).
- `time/tick`, `time/seconds`, `physics/...`, `signals/{pins,rails,actuator_efforts}/<name>` (group attr `names`),
  `controller/state` (index into `controller/state_names`), `events` (row, tick, seconds, source, kind, detail),
  `inputs/design_file`, `inputs/test_case_file` (bytes); `inputs/design_folder/<path>` (bytes; REC-030): the design's own
  files as they ran, only for a design with any; `RunIdentity.design_folder` = `((path, bytes), ...)` in name order, `/`
  between, no path that leads out of a folder. From `RunReport.firmware_files` (`core_wiring.controller_party`, taken with the
  build under its lock), `design_catalog_files` and the runner's `_Beside` (`integrity.yaml`, the materials override, STEP
  files and hulls), joined by the runner into `RunMetadata.design_folder`.
- `coupling` group attrs `names`, `kinds` (name order); series `coupling/value/<name>` (float64, NaN for none and
  payload) and `coupling/digest/<name>` (S64, SHA-256 of a payload's canonical content, empty otherwise) (REC-028).
  Transmissions also record `shaft_load_torque`, `force`, `stretch`, `power_flow` (0 static, 1 forward, 2 backward).
- Per joint coordinate (one column per `joint_positions` entry, neutral order): `physics/joint_positions` (m or rad),
  `physics/joint_drive_torques/torque` (N or N m, 0 where undriven) and `physics/joint_drive_torques/driven` (bool);
  a drive on a joint outside the positions, or two on one joint, is a `RecordError`; replay returns drives in joint
  order (REC-027). Transmission `slip` (C's field) is `physics/transmissions/slip` (m or rad, one column per
  transmission). Per payload: `physics/payloads/{body, carrier (int64, -1 world), attached, force (N, 3)}`.
- Structural (REC-004, REC-026): `physics/members/{start,end}_{moment,force}` ([rows, members, 3]) and
  `physics/ropes/{tension (load end), slack, max_tension}` ([rows, ropes]); columns named by `model_columns` (lumped
  member's `structural_member` or name; rope name). A format 2 archive without `max_tension` replays `tension`.
- Integrity events (REC-010): source and kind `integrity`, detail `IntegrityCrossing.detail()` (canonical JSON
  `limit, member, quantity, tier, value`). Extras written by `RecordArchiver`: `members` (`members_json`),
  `variation` (JSON or null), `material_overrides` + `material_overrides_sha256` (when the design names a file),
  `integrity` (`IntegrityResults.to_json`, when attached), `carried_validity` (`validity_json`, when the run has a carrying member; `CoreDriver.carried_validity`), read back onto `RecordingView.validity`.
- Index-column series (`layout.COLUMN_SERIES`: members, ropes, transmissions, joint positions, drive torques, payloads) carry
  dataset attrs `names` and `units` (per column, REC-018) from `Columns(names, units)` the driver builds from the
  neutral model: `Recorder(base_rate, columns)` (counts checked at the first row) or
  `write_archive(..., columns=)` (overrides). Without them `names` and `units` are empty and `unit` is the
  conditional string (`m or rad`, `N or N m`). `Series.names`, `Series.units` read them back.
- Version 1 archives lack the joint, drive and payload series and the labels: `records()` replays those fields empty;
  `RunArchive.format_version`; any other version is a `RecordError`.
- Every series: attrs `unit`, `axis` (`tick` or `contact`); `counts` on the flattened per-DOF joint and constraint
  forces. Contacts are ragged: one entry per contact with `row`, `tick`, `seconds`.

## Conventions

- First row fixes entity counts and named series; later rows must match. Rows strictly advance in time.
- Determinism: fixed write order, chunks of `CHUNK_ROWS` = 1024 rows, no compression, `track_times=False`,
  fixed-length strings (NUL rejected), no wall clock.
- Exports prepend the axis time series; CSV headers `name[i,j] [unit]`; MAT v5 cells `series_names`,
  `series_units`, `series_values`; JSON rejects NaN.
- Synthetic rows for tests: `tests/unit/test_record_support.py`.

## Section index

| Section | File | Line |
|---|---|---|
| Run records | archive.py | 97 |
| Repository and tool identity | archive.py | 232 |
| HDF5 helpers | archive.py | 254 |
| Writer | archive.py | 308 |
| Value conversions | archive.py | 384 |
| Reader | archive.py | 412 |
| Kinematics | reader.py | 45 |
| Record view | reader.py | 185 |
| Archive reader | reader.py | 354 |
