# tests/: contract

Python test tiers (T1); C++ tests under `core/<module>/tests/`. Detail: `tests/README.md`.

## Tiers

| Directory | Tier |
|---|---|
| `unit/` | Per-module |
| `reference/` | Analytical reference; named tolerances in `reference/spec_tolerances.py` |
| `acceptance/` | G1-G16 plus pendulum |
| `invariant/` | Import boundaries, schemas, determinism |

## Markers

- `@pytest.mark.req("ID")`: cites a requirement (registered in `pyproject.toml`)
- `@pytest.mark.xfail(strict=True, reason="stub")`: marks a stub
- `@pytest.mark.browser`: drives `web/` in a real Chromium (`acceptance/test_web_client_browser.py`);
  skips with one reason without a browser, so `python`, `python-windows` and `python-long` skip it; CI job
  `python-browser` installs Chromium and sets `MECHSIM_REQUIRE_BROWSER=1` (a missing browser then fails). The
  conftest scheduler ignores `xdist_group`, so under `-n 4` each worker serving one of its tests starts its own
  server and runs; accepted
- `@pytest.mark.renode`: runs the controller emulated on the pinned Renode (ADR 0019); `conftest.py`'s
  `pytest_runtest_setup` skips it with one reason (`renode_skip_reason`) unless `MECHSIM_RENODE_PATH` names the release,
  and `MECHSIM_REQUIRE_RENODE=1` turns that skip into a failure (a job that installs Renode); needs the `stm32h7`
  toolchain too; CI workflow `emulated` (job `renode`) runs `uv run pytest -m renode -n 2` with both set (INV-020).
  `acceptance/emulated_support.py`: a gantry case (or another suite folder's, `folder=`, the arm's `ARM`) copied with
  its `controller_mode` switched, timed runs that must have an archive recording the mode asked for
  (`check_archive_mode`) and, emulated, exactly one new Renode session of the
  process (`<pid>-<n>`) with a non-empty `renode.log`, native none (`check_runtime_sessions`); an emulated run's
  `TimedRun.worst` is the session's `worst-tick.txt` (`read_worst_tick`; absent only after a failed write, named),
  its `summary()` the share of the H7 board layer's tick bound (`tick_bound_cycles`, from `board_blocks.h`) with each
  period as a `run_for` count, not seconds; `tick_budget_cycles` is 80 % of it (5120 at 1 kHz, FW-035, FW-070), a
  failure over it in CTL-015's G1 to G4, in G12 emulated (`acceptance/test_ctl_stubs.py`), in the arm's A3 run in
  both modes and in its counted worst path (`acceptance/test_arm_stubs.py`; `acceptance/cases/ARM_FW070.yaml`, folder
  `EVIDENCE`: cases driven for a measurement, in no suite or baseline; its `ARM_LIMIT_FW062` and `ARM_STOP_FW062` are
  the native homing back-offs from the lower limits and stops), marker `renode`, each required to reach its end
  time. `pin_agreements` compares every recorded pin of two archives as a whole series (`series_shift`: 0 row for row, 1
  the emulated one a tick late, None neither; CTL-015 passes 0 only); the CI log's lines starting with CTL-015 (a case, a pin that differs) and
  CTL-022 (a case) carry the measured value and its bound for the gate's validator. `mode_text` and `mode_case` require the mode line once and
  accept a case with no baseline line or the one baseline. The invariant tier reads the `renode` markers of the cases
  the job names from their sources (`pytest_marks` in `invariant/test_inv_stubs.py`), importing no acceptance module.
- CTL-010's native half is static (`unit/test_ctl_stubs.py`): the board header's identifiers used as functions equal
  the four entry points (a stated allow-list aside) with no function pointer, no `firmware/app/` source names an
  interrupt, and the native shim calls the tick once with no thread, signal or timer; each check has its caught
  forms.
- `@pytest.mark.cad`: needs the extra `mechsim[cad]` (STEP import); `unit/step_support.py` `require_cad()` skips naming
  the extra, or fails under `MECHSIM_REQUIRE_CAD=1` (CI job `python-cad`, INV-020); fixtures are OCP primitives
  written to STEP (`write_step`, `box`, `cylinder`, `torus`, `l_section`, `compound`, `face_only`, `transformed`,
  `remove_one_face`) and `ExactImporter`, a stand-in with exact values and no OCP

## Firmware builds (`unit/firmware_support.py`)

`copy_tree(directory)` (the firmware tree with the board interface beside it, to build from or break), `configure` /
`configured` (a preset into an output folder), `build(out, target)`, `compile_lines(tree, out)` -> `CompileLine`s,
`application_sources`, `require_cross_compiler()` (with marker `renode`). Users: `unit/test_firmware_language.py`,
`unit/test_firmware_presets.py`, `invariant/test_firmware_boundary.py`.

## Stub conventions

- Python: `req` plus strict xfail; body `raise NotImplementedError`.
- C++: `[<ID>][!shouldfail][stub]` tags with `FAIL("stub");`.

## Session fixtures and xdist (`conftest.py`)

- `case_runs` (`CaseRuns(directory)`): `get(case, bindings)` -> `(RunResult, CoreDriver)`, one live run per process
  and key for the session; key `content_key` (TST-046); each run appends a line to `<directory>/case-runs.log`.
- Every test taking `case_runs` is in run group `case_runs`, every one taking `native_gantry` in `native_gantry`
  (`run_group`); `addopts` carries `--dist loadgroup`, served by the conftest's own scheduler
  (`pytest_xdist_make_scheduler`, `load_groups`, `group_scope`, TST-047; xdist 3.8's group suffix is lost under
  pytest 9.2), so `-n 4` runs each group on one worker and each case once per session. CI passes `-n 4` on the three
  python jobs' pytest lines (INV-020); PHY-023's child pytest runs `-n 0`.
- Workers share one firmware host build session (`set_build_session(testrunuid)`, TST-045).
- The terminal summary prints the session's whole-case runs through `case_runs`.

## Section index, `unit/test_traceability_tool.py`

| Section | File | Line |
|---|---|---|
| Helpers | `tests/unit/test_traceability_tool.py` | 25 |
| Spec table parsing | `tests/unit/test_traceability_tool.py` | 62 |
| Python citations | `tests/unit/test_traceability_tool.py` | 168 |
| C++ citations | `tests/unit/test_traceability_tool.py` | 324 |
| Repository collection | `tests/unit/test_traceability_tool.py` | 431 |
| Matrix | `tests/unit/test_traceability_tool.py` | 571 |
| CLI | `tests/unit/test_traceability_tool.py` | 642 |

## Section index, `unit/test_component_schema.py`

| Section | File | Line |
|---|---|---|
| Worked examples | `tests/unit/test_component_schema.py` | 97 |
| Facets | `tests/unit/test_component_schema.py` | 153 |
| Tiers | `tests/unit/test_component_schema.py` | 355 |
| Parameters | `tests/unit/test_component_schema.py` | 410 |
| Part resolution | `tests/unit/test_component_schema.py` | 485 |
| Parts | `tests/unit/test_component_schema.py` | 662 |
| Category rules | `tests/unit/test_component_schema.py` | 735 |
| Plugin reference | `tests/unit/test_component_schema.py` | 837 |
| Structure | `tests/unit/test_component_schema.py` | 860 |

## Section index, `unit/test_neutral_model.py`

| Section | File | Line |
|---|---|---|
| Worked example | `tests/unit/test_neutral_model.py` | 222 |
| Run configuration defaults | `tests/unit/test_neutral_model.py` | 284 |
| Required fields | `tests/unit/test_neutral_model.py` | 314 |
| Bounds | `tests/unit/test_neutral_model.py` | 467 |
| Types and units | `tests/unit/test_neutral_model.py` | 602 |
| Unknown keys and empty collections | `tests/unit/test_neutral_model.py` | 698 |
| Names and references | `tests/unit/test_neutral_model.py` | 778 |
| Collision shapes | `tests/unit/test_neutral_model.py` | 857 |
| Joint types | `tests/unit/test_neutral_model.py` | 877 |
| Determinism and SI content | `tests/unit/test_neutral_model.py` | 932 |
| Joint tiers, contacts, names | `tests/unit/test_neutral_model.py` | 985 |

## Section index, large test files

| Section | File | Line |
|---|---|---|
| Pendulum and the neutral model | unit/test_builder.py | 70 |
| Mass properties | unit/test_builder.py | 176 |
| Shapes and contacts | unit/test_builder.py | 199 |
| Lumped and structural members | unit/test_builder.py | 271 |
| Transmissions | unit/test_builder.py | 384 |
| STEP bodies | unit/test_builder.py | 438 |
| Shipped gantry, rigid members, module order | unit/test_builder.py | 739 |
| Loud failures | unit/test_builder.py | 857 |
| Shipped examples | unit/test_design_schema.py | 102 |
| Header and version | unit/test_design_schema.py | 193 |
| Open parameters | unit/test_design_schema.py | 304 |
| Bodies | unit/test_design_schema.py | 400 |
| Joints | unit/test_design_schema.py | 835 |
| Components | unit/test_design_schema.py | 1011 |
| Signals and pin bindings | unit/test_design_schema.py | 1118 |
| Power | unit/test_design_schema.py | 1244 |
| Environment, firmware, structural | unit/test_design_schema.py | 1281 |
| Wiring and rail consumers | unit/test_design_schema.py | 1382 |
| Contact environment | unit/test_design_schema.py | 1583 |
| Chip pin map | unit/test_design_schema.py | 1828 |
| Operator messages | unit/test_design_schema.py | 1908 |
| Errors | unit/test_design_schema.py | 1988 |
| CAD mass cross-check | unit/test_design_schema.py | 2045 |
| Milestone 2 senses, acts_on, event codes (DES-043, DES-045) | unit/test_design_schema.py | 2127 |
| Milestone 3 structural data (DES-033, DES-034, BLD-019, BLD-032, LIB-030) | unit/test_design_schema.py | 2264 |
| Loading, design version, resolution | unit/test_runner.py | 97 |
| Initial state and controller precondition | unit/test_runner.py | 161 |
| Command timeline | unit/test_runner.py | 204 |
| Fault timeline | unit/test_runner.py | 259 |
| End conditions and run errors | unit/test_runner.py | 392 |
| Configuration, seeds, mode, dry | unit/test_runner.py | 468 |
| Suites and sweeps | unit/test_runner.py | 572 |
| Suite files | unit/test_runner.py | 676 |
| Fault routing through the driver | unit/test_runner.py | 785 |
| Overrides and part substitution | unit/test_runner.py | 829 |
| Seeded variations and suite-file sweeps (brief R) | unit/test_runner.py | 1005 |
| Statistics | unit/test_scoring.py | 83 |
| Criteria | unit/test_scoring.py | 183 |
| Cases and errored runs | unit/test_scoring.py | 605 |
| Suites, report, baselines | unit/test_scoring.py | 641 |
| Damped settle, structural criteria, crossings, variations (brief R) | unit/test_scoring.py | 838 |
| Shipped examples | unit/test_test_case_schema.py | 120 |
| Header | unit/test_test_case_schema.py | 182 |
| Open parameters | unit/test_test_case_schema.py | 332 |
| Initial state | unit/test_test_case_schema.py | 393 |
| Commands | unit/test_test_case_schema.py | 528 |
| Faults | unit/test_test_case_schema.py | 600 |
| End condition | unit/test_test_case_schema.py | 764 |
| Criteria | unit/test_test_case_schema.py | 814 |
| Sweeps, variations, baseline | unit/test_test_case_schema.py | 1140 |
| Suite file | unit/test_test_case_schema.py | 1262 |
| Files | unit/test_test_case_schema.py | 1332 |
| Fixtures and helpers | unit/test_record.py | 57 |
| Body, joint and contact channels | unit/test_record.py | 83 |
| Named signal checks | unit/test_record.py | 145 |
| Actuators, joints and payloads | unit/test_record.py | 174 |
| Index columns and writer labels | unit/test_record.py | 264 |
| Archive format version | unit/test_record.py | 347 |
| Controller state and fault log | unit/test_record.py | 384 |
| Stepper and estop catalog entries | unit/test_library_catalog.py | 26 |
| Milestone 2 catalog types (LIB-019, LIB-025, LIB-026, LIB-027) | unit/test_library_catalog.py | 47 |
| Parametrized case builders | unit/test_library_catalog.py | 182 |
| Shipped files and placeholders | unit/test_library_catalog.py | 266 |
| Sensor types | unit/test_library_catalog.py | 329 |
| Milestone 3 structural types (LIB-020, LIB-030) | unit/test_library_catalog.py | 568 |
| Clients reach the simulator only through the facade | unit/test_facade_service.py | 72 |
| validate, run, suite, replay (FAC-010) | unit/test_facade_service.py | 113 |
| Run errors (FAC-014) | unit/test_facade_service.py | 281 |
| Replay: series, events, values (FAC-008, FAC-011) | unit/test_facade_service.py | 309 |
| Decimation rule (FAC-007, FAC-018) | unit/test_facade_service.py | 390 |
| Live streaming (FAC-006, FAC-007) | unit/test_facade_service.py | 426 |
| Facade run equals runner run (FAC-015, FAC-007) | unit/test_facade_service.py | 546 |
| Files (FAC-017) | unit/test_facade_service.py | 571 |
| Overlays (VIE-010, VIE-011) and the cursor's carried time (VIE-009) | unit/test_facade_service.py | 608 |
| Imports (FAC-021, FAC-022) | unit/test_facade_service.py | 696 |
| Fixtures and helpers | acceptance/test_acc_stubs.py | 39 |
| ACC-001 to ACC-008 | acceptance/test_acc_stubs.py | 106 |
| Refusal helpers | acceptance/test_acc_stubs.py | 237 |
| ACC-009 to ACC-024 | acceptance/test_acc_stubs.py | 259 |
| ACC-025 to ACC-028 | acceptance/test_acc_stubs.py | 533 |
| ACC-029 to ACC-032 | acceptance/test_acc_stubs.py | 1098 |
| G16, motor sizing (ACC-031, ACC-032, LIB-017) | acceptance/test_acc_stubs.py | 1468 |
| In motion, evaluation start 0 (ACC-032, rulings 93, 95) | acceptance/test_acc_stubs.py | 1903 |
| ACC-033 to ACC-034 | acceptance/test_acc_stubs.py | 2098 |
| ACC-035 to ACC-045 | acceptance/test_acc_stubs.py | 2151 |
| PHY-016 | acceptance/test_acc_stubs.py | 2744 |
| Native references (ACC-037, ACC-039 to ACC-043) | acceptance/test_acc_stubs.py | 2747 |

Filled gantry: `test_builder_support.py`.

Line endings (INV-021): `unit/test_line_endings.py` gives the file writers it lists (schema generators, exports, baseline, build stamp, URDF, integrity files, the facade's reports and import) CRLF text; `invariant/test_line_ending_writers.py`
scans `mechsim/` and `tools/` for the text-write spellings INV-021 lists (`ALLOWED` by path and line: reads through a non-`Path` `.open(`).
CI labels (TST-049): `invariant/test_ci_long_label.py` reads the four workflows and `core/engine/CMakeLists.txt`.
