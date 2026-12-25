# Spec: Recorder and archives (REC)

## Purpose

The recorder (`mechsim/record/`) is the single sink of every run: it captures every tick's physical, electrical,
controller and event data with the simulated time, writes one HDF5 archive per run that identifies exactly what
produced it, exports CSV, JSON and MAT files, and exposes a streaming seam from milestone 1. It computes nothing about
the recording; integrity (INT), scoring (SCO) and the viewer (VIE) read from it.

"Architecture doc" below is `docs/Mechatronic Simulator — Architecture and Technology Recommendation.md`;
"Requirements doc" is `docs/Mechatronic Simulator — Requirements.md`.

## Interfaces with

| Module | This spec's requirements | Their requirements |
|---|---|---|
| KER | REC-001, REC-011, REC-019, REC-023 | KER-014, KER-018, KER-022, KER-024 |
| PHY | REC-002, REC-003, REC-004, REC-026 | PHY-003, PHY-004, PHY-007 |
| SIG | REC-005, REC-006, REC-009, REC-027 | SIG-013, SIG-016, SIG-026, SIG-028 |
| CTL | REC-007 | CTL-018 |
| DES | REC-013, REC-014, REC-030 | DES-008, DES-059, DES-060 |
| TST | REC-012, REC-013, REC-025, REC-030 | TST-022, TST-031, TST-033, TST-045 |
| INT | REC-001, REC-004, REC-010 | INT-022, INT-023, INT-024 |
| SCO | REC-001, REC-008, REC-030 | SCO-001, SCO-011 |
| FAC | REC-019, REC-024 | FAC-006, FAC-008 |
| VIE | REC-024 | VIE-001 |

## Requirements

Requirement: one shall-statement. Source: a document and section, an ADR, or a ruling ID. Milestone: M1 to M5,
spike, phase 1, or roadmap; "spike" is the calibration spike before phase 1 (R-12): engine packages 1 and 2 plus their
analytical references. Tier: unit, reference, acceptance or invariant. Tolerance: a value with its unit, "<value>
(<qualifier>)", "identical", "bitwise identical", "n/a", "not set (owed by <who>)", or "not set (owed by <who>,
proposed <value>)".

| ID | Requirement | Source | Milestone | Tier | Tolerance |
|---|---|---|---|---|---|
| REC-001 | The recorder shall be the single sink of run data: integrity, scoring, the viewer and exports read the recording and never live run state, except the tier 1 integrity party, which reads live member loads through the kernel. | Architecture doc, Modules: outputs, introduction; ADR 0010, Decision (tier 1 is a kernel party); KER-018; INT-023 | M1 | unit | n/a |
| REC-002 | The recorder shall record every body's pose and velocity on every physics tick. | Architecture doc, Modules: outputs, Recorder row; Data flows, run step 4 | M1 | unit | n/a |
| REC-003 | The recorder shall record every joint force and contact force on every physics tick. | Architecture doc, Modules: outputs, Recorder row | M1 | unit | n/a |
| REC-004 | The recorder shall record every structural member's end-loads on every physics tick, in the member frame (x from the start to the end node, y and z the section's principal axes; ruling 24).; the archive metadata shall carry the engine's per carrying member validity record (`carried_validity`: member, flagged, flag time, largest dynamic ratio, pair work; brief M3-I5, ruling 69) when the run has a carrying member | Architecture doc, Modules: outputs, Recorder row; ADR 0010, Decision, interface requirement | M3 | unit | n/a |
| REC-005 | The recorder shall record every signal on every pin, in both directions between the signal layer and the controller. | Architecture doc, Modules: outputs, Recorder row; Modules: core, Signal layer row | M1 | unit | n/a |
| REC-006 | The recorder shall record the state of every power rail. | Architecture doc, Modules: outputs, Recorder row | M1 | unit | n/a |
| REC-007 | The recorder shall record the controller states and the controller fault log the controller runtime reports. | Architecture doc, Modules: outputs, Recorder row; Modules: core, Controller runtime row | M1 | unit | n/a |
| REC-008 | The recorder shall record every injected fault and every safety event with its simulated time. | Architecture doc, Modules: outputs, Recorder row | M1 | unit | n/a |
| REC-009 | The recorder shall record every operator command and status message with its simulated time, using the message labels verbatim. | Architecture doc, Modules: outputs, Recorder row; ADR 0012 (D2) | M1 | unit | n/a |
| REC-010 | The recorder shall record every in-loop integrity event with its simulated time. | ADR 0010, Consequences | M3 | unit | n/a |
| REC-011 | The recorder shall stamp every recorded sample and event with the simulated time. | Architecture doc, Modules: outputs, Recorder row | M1 | unit | n/a |
| REC-012 | The recorder shall write one HDF5 archive per run through h5py. A runs folder (`--out`) that cannot be made because a file stands on its path is refused naming that file, before any case runs (the second sentence, round 10, the review of brief M7-B1; owner 2026-12-23). | ADR 0012 (L8) | M1 | unit | n/a |
| REC-013 | The run archive shall carry the design file, the test case, the seed, the controller mode and the git hashes as attributes. | ADR 0012 (L8) | M1 | unit | n/a |
| REC-014 | The run archive shall carry the design version as the semver string plus the design file's git blob hash. | ADR 0012 (D3) | M1 | unit | n/a |
| REC-015 | The recorder shall export any recorded series as CSV. | Architecture doc, Modules: outputs, Recorder and Exports rows; Requirements doc, Outputs and acceptance criteria, Outputs per run | M1 | unit | n/a |
| REC-016 | The recorder shall export any recorded series as JSON. The JSON file is written with LF line endings on every platform (INV-021). | Architecture doc, Modules: outputs, Recorder and Exports rows; Requirements doc, Outputs and acceptance criteria, Outputs per run | M1 | unit | n/a |
| REC-017 | The recorder shall export any recorded series as a MAT file. | Architecture doc, Modules: outputs, Recorder and Exports rows; Requirements doc, Outputs and acceptance criteria, Outputs per run | M1 | unit | n/a |
| REC-018 | Every archive series and export shall hold SI values and state the unit of each quantity explicitly; an index-column series with per-column names and units (round 4 ruling 18) is exported with them: CSV header cells `series[name] [unit]`, JSON `names` and `units`, MAT `series_columns` and `series_column_units`. The body series (`physics/bodies/*`) carry per-column body names when the driver gives them (`Recorder(..., bodies=)`, dataset attr `names`; `CoreDriver` gives the neutral bodies then the native adapter's member nodes `<member>.node<k>`, PHY-003); without them they carry no `names`. The attribute is additive: no format version bump, a reader that ignores it reads the archive unchanged (owner confirms at the gate). | Architecture doc, Repository starting point, invariant 3; ADR 0012 (L5) | M1 | unit | n/a |
| REC-019 | The recorder shall expose a streaming interface through which a consumer receives recorded ticks during a run. | ADR 0006, Decision, Recorder; Ruling R-15 | M1 | unit | n/a |
| REC-020 | A streaming consumer shall not change the recording or the run it observes. | ADR 0006, Decision, Recorder; Architecture doc, Repository starting point, invariant 4 | M1 | unit | n/a |
| REC-021 | No run archive shall be tracked in git. | ADR 0012 (D4) | M1 | invariant | n/a |
| REC-022 | Two archives from the same design, test case, seed and controller mode shall be identical in every recorded series and attribute. | Architecture doc, Repository starting point, invariant 4; Requirements doc, Physics and structural analysis requirements, Dynamics, Deterministic runs | M1 | invariant | n/a |
| REC-023 | The recorder shall write no wall-clock time or other nondeterministic value into the recorded series or attributes. | Architecture doc, Repository starting point, invariant 4 | M1 | unit | n/a |
| REC-024 | A run archive shall hold everything replay needs, so that a run replays without the engine that produced it. | ADR 0006, Consequences | M1 | unit | n/a |
| REC-025 | The run archive shall record how the run ended: end condition reached, or the run error report with its simulated time. | Architecture doc, Data flows, run step 4; Repository starting point, invariant 7 | M1 | unit | n/a |
| REC-026 | The recorder shall record every rope's maximum segment tension and load-end tension on every physics tick. | Architecture doc, Modules: core, Physics engine row, Interface out; ADR 0016 | M3 | unit | n/a |
| REC-027 | The recorder shall record the actuator torques and forces the signal layer applies to physics on every tick, with the joint positions and joint drive torques and the payload attachment states physics reports, each column named and with its unit when the neutral model supplies them. | Architecture doc, Modules: core, Signal layer row, Interface out; Requirements doc, Outputs and acceptance criteria, Outputs per run | M1 | unit | n/a |
| REC-028 | The recorder shall record every coupling variable at each row's sync point, a scalar by value and a typed payload by the SHA-256 digest of its canonical content, so that run-twice comparison covers the co-simulation traffic. | Architecture doc, Repository starting point, invariant 4; KER-022 | M1 | unit | n/a |
| REC-029 | The run archive shall record which of FMA, FMA4 and AVX2 the C library's math functions may use on the machine that ran it, as the C library reports them (glibc's active feature bits, which follow its tunables; the UCRT's FMA3 switch, with Windows' AVX2 flag), and a run on x86-64 without both FMA and AVX2, or where they cannot be read, shall carry a report note saying that its recording may differ in last digits from one made with both. No stored digest is compared with such a run (INV-022). The record itself is not part of the recording that INV-004 and INV-023 compare: two machines at the level may differ in it (FMA4). | Decisions row 55 (owner 2026-12-23); Architecture doc, Repository starting point, invariant 4 | M7 | unit | n/a |
| REC-030 | The run archive shall hold the files of the design's own that the run was made of (brief M8-C1, owner 2026-12-24): its catalog files (DES-060) and the sources of its firmware, every file of `firmware.application` that is the design's (DES-059); and, proposed, brief M9-D1, the other files a run reads beside `design.yaml`: `integrity.yaml`, the file `materials.overrides` names, and the STEP file and the hull files of every body that names them. Each is a dataset of bytes, `inputs/design_folder/<path>`, the path below the design file's folder with `/` between its parts, in name order; `RunArchive.identity.design_folder` gives them back. A design with none has no such group and its archive is as before it. The format's version stays 2: a reader from before the group opens an archive that has it, though one older than the design's field `catalog` or `firmware.application` refuses its geometry, for which it checks the whole design file; an older archive reads as one without, and one from before brief M9-D1 as one with its catalog and firmware alone. The bytes are those of what ran, never of a later reading: the catalog's are the ones the run's registry was made of, read once a run; the firmware's are the ones its build was made of, taken with it under the build's lock, together with the copy of the library or of the chip's image that the run loads (TST-045), and a folder that changes while it is built ends the run in an error; the design file's and the case file's bytes and hashes are the run's one reading too. The files the run opens by their names have several readers (the build, the design rules, the tier 1 limits, the integrity results), so the run takes the bytes of each before the first of them and asks after the last whether the file is still that one, as the table "Files a run opens by name" states it; what the checks before the build read of them can only refuse the run. One that is not ends the run in an error that names it, `<file>: changed, or saved again, while the run was made of it: run again`, and no archive is written; a reader that meets the other file first says so in its own words, and once the run has started the line stands after them; a file made or taken away meanwhile is such a change. A catalog file or a source edited after the start of the run is archived as it ran (proposed, brief M9-D1). An override file is held by its place in the design's folder, however the design names it (`sub/../x.yaml`, an absolute path); one that lies outside the folder has no entry, and a report note says so. Nor has a file whose name has a backslash or a colon, which may lead out of a folder it is written to on Windows: a report note names it and asks for another name. The text of an override is in the metadata either way, and no archive and no note states an absolute path of one, but for the design file's own text (proposed, brief M9-D1). Where the files of a design are more than 50 MB (50 000 000 bytes) together a report note gives their size and the largest, and the archive holds them all the same (proposed, brief M9-D1). No entry has an absolute path, a user's name or a time of the clock, a path that would lead out of a folder it is written to, on any system, is refused by writer and reader alike, and `archives_identical` compares the files. Known gap, what a repeat of the run also needs and no archive holds: the Python plugin of a type on the slow path, an override file outside the design's folder, as a file, a file whose name the archive cannot hold, and the simulator itself, of which the commit is named; and an override that the design names by an absolute path, or through a folder that has no file of its own, is in the archive but not where the design file looks for it in another folder. But for those the archive's own files, written to an empty folder, repeat the run: the same recording and the same `.integrity.json` beside it, bit for bit. Two runs of one design file with different files beside it have one `design_hash` and one run id: `design_files_hash` (SCO-011), which `RunArchive.identity` makes from the files the archive holds and no attribute repeats, tells them apart (proposed, brief M9-D1). Of an archive from before brief M9-D1 it is the digest of its catalog and firmware alone, `unset` where it has neither, and not comparable with that of a later one of the same design. | Brief M8-C1; brief M9-D1; milestone 8 goal; REC-013; REC-024; TST-045 | M8 | unit | n/a |

## Files a run opens by name

REC-030; proposed, brief M9-D1. All are taken when the case and the design are loaded, before the build.

| File | Asked again | By | Edited before the run starts | Edited after it |
|---|---|---|---|---|
| STEP file of a body | before the run starts | its bytes | the run ends in an error | archived as it ran |
| Hull file of a body | before the run starts | its bytes | the run ends in an error | archived as it ran |
| `integrity.yaml` | before the run starts and after the integrity results | its bytes and the times of its last writing and of its last change of state | the run ends in an error | the run ends in an error |
| The file of `materials.overrides` | before the run starts and after the integrity results | its bytes and those two times | the run ends in an error | the run ends in an error |

The build reads a STEP file and a hull only against the SHA-256 the design records (BLD-044), so their bytes say all:
saving one unchanged does nothing. `integrity.yaml` and the override are opened by their names until the integrity results,
and equal bytes at both ends do not tell of others in between: so the times count, and saving one of these two unchanged, or
changing its permissions or its links, ends the run as an edit does.

## Open parameters

| Parameter | Current value | Owed by |
|---|---|---|
| Recording rate of pulse-level signals finer than the physics step | not set | phase 1 contracts |
| HDF5 archive layout (groups, datasets, attribute names) | format `mechsim-run-archive` version 2 (adds joint, drive and payload series and per-column `names` and `units`); the reader also accepts version 1, missing series reading as empty; layout in `mechsim/record/CLAUDE.md` | set (M1-F, M2-B) |
| Which git hashes are recorded (repository, firmware tree, design file) | repository HEAD commit (`unset` outside git), design file blob hash, test case file blob hash; firmware tree not set | firmware tree: M1 integration |
| Archive comparison rule for run-twice determinism (bitwise file or recorded content) | recorded content; `archives_identical` also reports byte identity, which the synthetic run-twice test asserts | phase 1 contracts |
| Streaming interface shape and back-pressure | C++ seam: `RecorderSink::subscribe`, callback per row, synchronous, in subscription order (brief C5); Python consumer `Recorder.subscribe`, same semantics; `InMemoryRecorderSink` stores each row before dispatch, hands it out const, removes a subscriber that throws and keeps its error (REC-020), applies subscribe and unsubscribe made inside a callback from the next row, and `drain()` returns rows since the last drain (M1-B, for owner review); facade-side shape and back-pressure not set; bulk intake (brief M4-P2a): `InMemoryRecorderSink.drain_blocks()` hands drained rows to the Python recorder as column blocks, `Recorder.write_block` stores them as `write_row` would row by row (archives byte-identical) and is refused while the recorder has a subscriber, so a `Recorder.subscribe` consumer still receives every row through `write_row`, and a sink subscriber still receives each row during the run; payload digests (REC-028) hash the canonical text built in C++, byte for byte the Python canonical form; the pin payloads hold every field that crosses the coupling, the serial bus and frame channel traffic and the controller's peripheral epoch included (M4-K3c, round 7 ruling 20, planned default; the canonical form is a contract, owner confirms at the gate), and emulated mode's register images, conversion words and bus log, which cross it in emulated runs; in a native run the register images and the bus log stay at their defaults while `frame_word` carries the amplifier model's pending HX711 word (M4-R2d; corrected by the R2c and R2d review), each struct's bound fields in name order: `PinInputs` adc_sample, bus_image, bus_image_count, bus_refused_bus, bus_refused_count, bus_refused_device, bus_refused_tag, bus_reply, bus_reply_count, counter_delta, digital_in, frame_read_done, frame_ready, frame_value, frame_word, uart_rx, uart_rx_count; `PinOutputs` bus_log, bus_log_count, bus_request, bus_request_count, digital_out, direction, enable, event_count, event_log, fault_code, frame_read, peripheral_epoch, peripheral_reset_cause, state_code, step_count, uart_tx, uart_tx_count; `BusReply` bus, device, read, read_count, status, tag; `BusRequest` bus, device, read_count, tag, write, write_count; `BusImage` bus, device, nack, registers; `BusLogEntry` bus, count, data, device, read, reg | phase 1 ADR (facade protocol) |
| MAT file version | 5, uncompressed, via `scipy.io.savemat` | set (M1-F) |
| Structural series and events (REC-004, REC-010, REC-026) | every physics tick, per lumped member `physics/members/{start,end}_{moment,force}` (N m, N, three values each, member frame: x along the member, y and z the section's principal axes; the bridge's world-axis wrenches rotated by the member root frame's recorded orientation, ruling 24) and per rope `physics/ropes/tension` (load-end, N), `physics/ropes/max_tension` (largest segment, N) and `slack`, each with per-column `names` (the member's structural name, the rope's name) from the driver (format 2 conventions; an older format 2 archive without `max_tension` replays the load-end tension); the kernel's `RopeTension` carries both (`tension` at the load end, `max_tension`, ruling 40). A tick's model changes (rope snap, load release, spring, constraint and payload changes) are events of source `physics` and kind `model_change`, detail `<kind> <source> <index> value <value>` (ruling 26). An integrity crossing is an event of source and kind `integrity` whose detail is canonical JSON `{limit, member, quantity, tier, value}` (SI; `IntegrityCrossing` in `mechsim/testing/driver.py`), recorded at its tick. Run metadata adds `members` (the structural member list: name, material, area, second moments about z and y, length, extreme-fibre distances along y and z), `material_overrides` (text) and `material_overrides_sha256`, `variation` (drawn values), `integrity` (the per-member table and the optional per-rope table: peak tension, its time, flags) | brief R (M3) |

## Out of scope

| Item | Seam it belongs to |
|---|---|
| Computing stress, safety factors and load cases from the recording | INT |
| Evaluating pass criteria | SCO |
| Decimation for clients | FAC |
| Replay display | VIE |
| Thermal losses (recorded but not integrated in v1) | Roadmap, Architecture doc Seams table |
