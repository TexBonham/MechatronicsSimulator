# tests/: contract

Python test tiers (T1); C++ tests under `core/<module>/tests/`. Detail: `tests/README.md`.

## Tiers

| Directory | Tier |
|---|---|
| `unit/` | Per-module |
| `reference/` | Analytical reference; named tolerances in `reference/spec_tolerances.py`; `test_user_copies.py` (LIB-008): each Python reference test that cites LIB-021, run again on a user's copy of its type, about 20 s; a new one joins through its docstring's "LIB-021: `type`" |
| `acceptance/` | G1-G16 plus pendulum; `test_user_machine.py` (ACC-055): two machines of users, `fixtures/lift/` and `fixtures/turntable/`, outside the repository from the command line, one `Machine` entry each with its hand numbers, about 12 s; the turntable on the emulated chip too (marker `renode`); `test_jib_arm.py` (ACC-056): `fixtures/jib/`, what its report advises runs, about 30 s; `test_screw_carriage.py` (ACC-057): `fixtures/carriage/`, what its report advises leads to a motor that by hand keeps every step, about 45 s; `unit/test_design_guide.py` reads the lift for the guide's lines and quantities |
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
- A new approximation line needs a plain text (SCO-013): `unit/run_lines_support.py` `assert_plain(line)` holds its rules (two sentences, no requirement or ruling, no formula, 240 characters printed).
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
| Helpers | `unit/test_traceability_tool.py` | 25 |
| Spec table parsing | `unit/test_traceability_tool.py` | 62 |
| Python citations | `unit/test_traceability_tool.py` | 168 |
| C++ citations | `unit/test_traceability_tool.py` | 324 |
| Repository collection | `unit/test_traceability_tool.py` | 431 |
| Matrix | `unit/test_traceability_tool.py` | 571 |
| CLI | `unit/test_traceability_tool.py` | 642 |

## Section index, `unit/test_component_schema.py`

| Section | File | Line |
|---|---|---|
| Worked examples | `unit/test_component_schema.py` | 97 |
| Facets | `unit/test_component_schema.py` | 153 |
| Tiers | `unit/test_component_schema.py` | 366 |
| Parameters | `unit/test_component_schema.py` | 421 |
| Part resolution | `unit/test_component_schema.py` | 496 |
| Parts | `unit/test_component_schema.py` | 673 |
| Category rules | `unit/test_component_schema.py` | 746 |
| Plugin reference | `unit/test_component_schema.py` | 848 |
| Structure | `unit/test_component_schema.py` | 871 |

## Section index, `unit/test_neutral_model.py`

| Section | File | Line |
|---|---|---|
| Worked example | `unit/test_neutral_model.py` | 222 |
| Run configuration defaults | `unit/test_neutral_model.py` | 284 |
| Required fields | `unit/test_neutral_model.py` | 314 |
| Bounds | `unit/test_neutral_model.py` | 467 |
| Types and units | `unit/test_neutral_model.py` | 602 |
| Unknown keys and empty collections | `unit/test_neutral_model.py` | 698 |
| Names and references | `unit/test_neutral_model.py` | 778 |
| Collision shapes | `unit/test_neutral_model.py` | 857 |
| Joint types | `unit/test_neutral_model.py` | 877 |
| Determinism and SI content | `unit/test_neutral_model.py` | 932 |
| Joint tiers, contacts, names | `unit/test_neutral_model.py` | 985 |

## Section index, large test files

| Section | File | Line |
|---|---|---|
| Pendulum and the neutral model | unit/test_builder.py | 71 |
| Mass properties | unit/test_builder.py | 177 |
| Shapes and contacts | unit/test_builder.py | 200 |
| Lumped and structural members | unit/test_builder.py | 272 |
| Transmissions | unit/test_builder.py | 385 |
| STEP bodies | unit/test_builder.py | 439 |
| Shipped gantry, rigid members, module order | unit/test_builder.py | 740 |
| Loud failures | unit/test_builder.py | 860 |
| Shipped examples | unit/test_design_schema.py | 102 |
| Header and version | unit/test_design_schema.py | 238 |
| Open parameters | unit/test_design_schema.py | 349 |
| Bodies | unit/test_design_schema.py | 445 |
| Joints | unit/test_design_schema.py | 880 |
| Components | unit/test_design_schema.py | 1056 |
| Signals and pin bindings | unit/test_design_schema.py | 1163 |
| Power | unit/test_design_schema.py | 1289 |
| Environment, firmware, structural | unit/test_design_schema.py | 1326 |
| Wiring and rail consumers | unit/test_design_schema.py | 1427 |
| Contact environment | unit/test_design_schema.py | 1628 |
| Chip pin map | unit/test_design_schema.py | 1873 |
| Operator messages | unit/test_design_schema.py | 1953 |
| Errors | unit/test_design_schema.py | 2033 |
| CAD mass cross-check | unit/test_design_schema.py | 2090 |
| Milestone 2 senses, acts_on, event codes (DES-043, DES-045) | unit/test_design_schema.py | 2172 |
| Milestone 3 structural data (DES-033, DES-034, BLD-019, BLD-032, LIB-030) | unit/test_design_schema.py | 2309 |
| Loading, design version, resolution | unit/test_runner.py | 102 |
| Initial state and controller precondition | unit/test_runner.py | 165 |
| Command timeline | unit/test_runner.py | 208 |
| Fault timeline | unit/test_runner.py | 263 |
| End conditions and run errors | unit/test_runner.py | 396 |
| Configuration, seeds, mode, dry | unit/test_runner.py | 472 |
| Suites and sweeps | unit/test_runner.py | 576 |
| Suite files | unit/test_runner.py | 682 |
| Fault routing through the driver | unit/test_runner.py | 791 |
| Overrides and part substitution | unit/test_runner.py | 835 |
| Seeded variations and suite-file sweeps (brief R) | unit/test_runner.py | 1011 |
| Statistics | unit/test_scoring.py | 93 |
| Criteria | unit/test_scoring.py | 193 |
| Cases and errored runs | unit/test_scoring.py | 615 |
| Suites, report, baselines | unit/test_scoring.py | 713 |
| Damped settle, structural criteria, crossings, variations (brief R) | unit/test_scoring.py | 861 |
| Shipped examples | unit/test_test_case_schema.py | 122 |
| Header | unit/test_test_case_schema.py | 184 |
| Open parameters | unit/test_test_case_schema.py | 334 |
| Initial state | unit/test_test_case_schema.py | 395 |
| Commands | unit/test_test_case_schema.py | 615 |
| Faults | unit/test_test_case_schema.py | 687 |
| End condition | unit/test_test_case_schema.py | 853 |
| Criteria | unit/test_test_case_schema.py | 903 |
| Sweeps, variations, baseline | unit/test_test_case_schema.py | 1267 |
| Suite file | unit/test_test_case_schema.py | 1389 |
| Files | unit/test_test_case_schema.py | 1459 |
| Fixtures and helpers | unit/test_record.py | 66 |
| Body, joint and contact channels | unit/test_record.py | 92 |
| Named signal checks | unit/test_record.py | 154 |
| Actuators, joints and payloads | unit/test_record.py | 183 |
| Index columns and writer labels | unit/test_record.py | 273 |
| Archive format version | unit/test_record.py | 356 |
| Controller state and fault log | unit/test_record.py | 393 |
| Stepper and estop catalog entries | unit/test_library_catalog.py | 26 |
| Milestone 2 catalog types (LIB-019, LIB-025, LIB-026, LIB-027) | unit/test_library_catalog.py | 47 |
| Parametrized case builders | unit/test_library_catalog.py | 184 |
| Shipped files and placeholders | unit/test_library_catalog.py | 268 |
| Sensor types | unit/test_library_catalog.py | 331 |
| Milestone 3 structural types (LIB-020, LIB-030) | unit/test_library_catalog.py | 571 |
| Clients reach the simulator only through the facade | unit/test_facade_service.py | 73 |
| validate, run, suite, replay (FAC-010) | unit/test_facade_service.py | 114 |
| Run errors (FAC-014) | unit/test_facade_service.py | 455 |
| Replay: series, events, values (FAC-008, FAC-011) | unit/test_facade_service.py | 483 |
| Decimation rule (FAC-007, FAC-018) | unit/test_facade_service.py | 564 |
| Live streaming (FAC-006, FAC-007) | unit/test_facade_service.py | 600 |
| Facade run equals runner run (FAC-015, FAC-007) | unit/test_facade_service.py | 720 |
| Files (FAC-017) | unit/test_facade_service.py | 745 |
| Overlays (VIE-010, VIE-011) and the cursor's carried time (VIE-009) | unit/test_facade_service.py | 755 |
| Imports (FAC-021, FAC-022) | unit/test_facade_service.py | 870 |
| Fixtures and helpers | acceptance/test_acc_stubs.py | 46 |
| ACC-001 to ACC-008 | acceptance/test_acc_stubs.py | 113 |
| Refusal helpers | acceptance/test_acc_stubs.py | 244 |
| ACC-009 to ACC-024 | acceptance/test_acc_stubs.py | 266 |
| ACC-025 to ACC-028 | acceptance/test_acc_stubs.py | 540 |
| ACC-029 to ACC-032 | acceptance/test_acc_stubs.py | 1252 |
| G16, motor sizing (ACC-031, ACC-032, LIB-017) | acceptance/test_acc_stubs.py | 1622 |
| In motion, evaluation start 0 (ACC-032, rulings 93, 95) | acceptance/test_acc_stubs.py | 2057 |
| ACC-033 to ACC-034 | acceptance/test_acc_stubs.py | 2252 |
| ACC-035 to ACC-045 | acceptance/test_acc_stubs.py | 2309 |
| PHY-016 | acceptance/test_acc_stubs.py | 2909 |
| Native references (ACC-037, ACC-039 to ACC-043) | acceptance/test_acc_stubs.py | 2912 |

Filled gantry: `test_builder_support.py`.

Line endings (INV-021): `unit/test_line_endings.py` gives the file writers it lists (schema generators, exports, baseline, build stamp, URDF, integrity files, the facade's reports and import) CRLF text; `invariant/test_line_ending_writers.py`
scans `mechsim/` and `tools/` for the text-write spellings INV-021 lists (`ALLOWED` by path and line: reads through a non-`Path` `.open(`).
CI labels (TST-049): `invariant/test_ci_long_label.py` reads the four workflows and `core/engine/CMakeLists.txt`.
