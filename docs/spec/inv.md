# Spec: Invariants (INV)

## Purpose

The repository-wide invariants every change must keep. INV-001 to INV-009 are the nine invariants of the architecture
doc in order, with their text verbatim and their enforcement as the root `CLAUDE.md` Invariants table states it.
INV-010 onward make the spec process and the invariant test tier (ADR 0008, ruling T1) themselves requirements.
INV-005 and INV-009 are verified by `tests/invariant/test_import_boundaries.py`.

"Architecture doc" below is `docs/Mechatronic Simulator — Architecture and Technology Recommendation.md`; the
enforcement named in each Source is from the Invariants table of the root `CLAUDE.md`.

## Interfaces with

| Module | This spec's requirements | Their requirements |
|---|---|---|
| REC | INV-004, INV-014 | REC-022, REC-023 |
| TST | INV-003, INV-004, INV-012 | TST-009, TST-028, TST-029 |
| FAC | INV-009 | FAC-001, FAC-016 |
| VIE | INV-009 | VIE-014 |
| ACC | INV-004 | ACC-045 |
| Every module | INV-001 to INV-019 | n/a |

## Requirements

Requirement: one shall-statement. Source: a document and section, an ADR, or a ruling ID. Milestone: M1 to M5,
spike, phase 1, or roadmap; "spike" is the calibration spike before phase 1 (R-12): engine packages 1 and 2 plus their
analytical references. Tier: unit, reference, acceptance or invariant. Tolerance: a value with its unit, "<value>
(<qualifier>)", "identical", "bitwise identical", "n/a", "not set (owed by <who>)", or "not set (owed by <who>,
proposed <value>)".

| ID | Requirement | Source | Milestone | Tier | Tolerance |
|---|---|---|---|---|---|
| INV-001 | The controller never sees true state. Everything between physics and controller crosses the signal layer as electrical signals through the pin-binding table. No convenience path from controller code to physics state, in either mode. | Architecture doc, Repository starting point, invariant 1. Enforced by review | M1 | invariant | n/a |
| INV-002 | Nothing design-specific in code. The gantry exists only under designs/, test_cases/ and firmware/. A requirement that can only be met by special-casing a design is a gap in the library and is flagged, not patched. | Architecture doc, Repository starting point, invariant 2. Enforced by review | M1 | invariant | n/a |
| INV-003 | Data files are the source of truth. Every YAML file validates against its schema; SI units internally, units explicit in files; the GUI editor, when it exists, writes the same files. | Architecture doc, Repository starting point, invariant 3. Enforced by the schema-validation hook and the CI invariant tier (schema validity) | M1 | invariant | n/a |
| INV-004 | Determinism. The same design, test case, seed and controller mode give an identical recording. Any source of nondeterminism is seeded or removed. | Architecture doc, Repository starting point, invariant 4. Enforced by the CI invariant tier (run-twice determinism) | M1 | invariant | n/a |
| INV-005 | Engines and emulators stay behind adapters. No engine (own engine) or Renode type crosses the mechsim/physics/ adapter boundary or the core/controller/ runtime boundary; the engine-neutral physics model (ADR 0003) is the only thing that crosses into an adapter. | Architecture doc, Repository starting point, invariant 5. Enforced by the import-boundary hook and the CI invariant tier (import boundaries) | M1 | invariant | n/a |
| INV-006 | Fidelity tiers are additive. Adding a higher tier to a component never changes the lower tier's results. | Architecture doc, Repository starting point, invariant 6. Enforced by review | M1 | invariant | n/a |
| INV-007 | Failures are errors. Solver drift, solver failure and emulator faults end the run with a report; they never produce silent numbers. | Architecture doc, Repository starting point, invariant 7. Enforced by review | M1 | invariant | n/a |
| INV-008 | The board interface is the only coupling to firmware. Firmware application code includes the interface header and nothing else from the simulator or any vendor HAL. | Architecture doc, Repository starting point, invariant 8. Enforced by the firmware host build, which rejects other includes (Ruling C2) | M1 | invariant | n/a |
| INV-009 | The core is headless. Nothing outside viewer code depends on Qt or a display. Every client drives the simulator through one serializable facade; replay reads run archives; the recorder's streaming seam exists from milestone 1. The CLI is the first client and the one CI uses. | Architecture doc, Repository starting point, invariant 9; ADR 0006. Enforced by the import-boundary hook and the CI invariant tier (import boundaries) | M1 | invariant | n/a |
| INV-010 | Every behavior change shall cite the requirement IDs it implements or changes and carry its spec edit in the same commit. | Ruling R-18; ADR 0008, Decision, Behavior changes. Enforced by stage review | M1 | invariant | n/a |
| INV-011 | The traceability check shall pass: every non-withdrawn requirement has a citing test, every citation names a defined requirement, and the committed matrix equals the regenerated one. | Ruling R-18; ADR 0008, Decision, Traceability test and Traceability matrix | M1 | invariant | n/a |
| INV-012 | Every shipped YAML file shall validate against its schema in `schemas/`. | Ruling T1; ADR 0008, Decision, test tiers, Invariant; Architecture doc, Repository starting point, invariant 3 | M1 | invariant | n/a |
| INV-013 | Every schema in `schemas/` shall equal the schema generated from its pydantic model. | Ruling L4; ADR 0012 (L4), Consequences | M1 | invariant | n/a |
| INV-014 | Running each shipped design and test case twice with the same seed and controller mode shall give identical recordings. | Ruling T1; ADR 0008, Decision, test tiers, Invariant; Architecture doc, Repository starting point, invariant 4 | M1 | invariant | n/a |
| INV-015 | An executable import-boundary check over the whole repository shall fail on any engine or emulator type outside its adapter and on any Qt or display dependency outside viewer code. | Ruling T1; ADR 0008, Consequences; ADR 0006, Consequences | M1 | invariant | n/a |
| INV-016 | Every requirement shall have a test stub committed as a strict expected failure before any code is written for it. | Ruling T3; ADR 0008, Decision, Stubs | M1 | invariant | n/a |
| INV-017 | A stub that passes without being converted shall fail the test run. | Ruling T3; ADR 0008, Consequences | M1 | invariant | n/a |
| INV-018 | Every test tolerance shall be stated in a spec, and a tolerance shall change only by a reviewed spec edit. | Ruling T4; ADR 0008, Decision, Tolerances | M1 | invariant | n/a |
| INV-019 | CI shall run lint, type checks and every test tier headless on Ubuntu. | Ruling R1; ADR 0012 (R1); ADR 0006, Consequences | M1 | invariant | n/a |
| INV-020 | The cpp, python and firmware CI workflows shall each run on both `ubuntu-24.04` and `windows-2022`, with the python job's lint, type and test steps identical on both (the test step `uv run pytest -m "not long_run" -n 4`, four pytest-xdist workers, brief M4-V); the long-run test tier (the `long_run` marker: the acceptance checks of G2 to G16 on whole native runs, the G16 sweep, the G1 to G16 batch, PHY-023's re-run of the reference tier) runs in one further Linux job (`uv run pytest -m long_run -n 4`), so the two main jobs run every other test, among them G1, G3 and G8 end to end on native and the pendulum (the bridge's G7 run retired with it, ADR 0004); a third Linux job, `python-browser`, installs Playwright's Chromium (`uv run playwright install --with-deps chromium`) and runs `MECHSIM_REQUIRE_BROWSER=1 uv run pytest tests/acceptance/test_web_client_browser.py -q`, without `-n` because the module shares one served process and its runs and the suite's scheduler does not keep a module on one worker; the jobs without a browser skip that file (brief M4-W); a fourth Linux job (five jobs in all), `python-cad`, installs the STEP extra and runs the tests marked `cad` only (`uv sync --locked --extra cad`, then `MECHSIM_REQUIRE_CAD=1 uv run pytest -m cad -n 4 -rs`, `-rs` listing any skip), under which a STEP test that would skip fails; the other jobs install no extra and those tests skip naming `mechsim[cad]` (brief M5-C1) (briefs M3-X2b, M3-X2d, M3-X2e; measured 2026-11-14 on the WSL runner: main set 1328 s in M3-X2e on a shared machine, long-run set 3705 s in M3-X2d plus PHY-023's 191 s, about 3900 s, under the long job's 120 minute limit). A fourth workflow, `emulated`, is Linux only (ADR 0019 decision 7): its one job, `renode`, runs on pushes to main, `round/**`, `claude/**` and the landing heads `wip/**-land*` and on every pull request, and on no other `wip/**` push (round 7 ruling 27); it downloads nothing but the pinned Renode release from `tools/renode.lock`'s URL, checks the archive against the lock's SHA-256 on every run, cache hit included (a cached archive failing it is deleted and downloaded once more from the lock's URL, the job failing only if the fresh archive fails too; brief M4-R3b), caches the archive keyed by version and checksum, builds the `stm32h7` images, and runs the C++ Renode tests by label (`ctest --preset debug -L renode`, a skip in its output failing the step) and the Python ones (`uv run pytest -m renode -n 2`: CTL-015's G1 to G4 in both modes, CTL-022's runs twice, G12 emulated with its tick budget, FW-035, brief M5-K5, and the arm's A3 in both modes with its tick budget, FW-070 and ACC-048, brief M5-K5c; the `stm32h7` build step builds the reference stub, the probe, the gantry and the arm images) with `MECHSIM_REQUIRE_RENODE=1`, under which a Renode test that would skip fails, C++ and Python alike; its limit is 60 minutes (ADR 0019 decision 6; brief M4-R3). | Ruling R1; open ruling 5 (Windows only, macOS out); brief M2-W; round 7 ruling 27 | M2 | invariant | n/a |
| INV-021 | A text file the tool writes fresh shall use LF line endings on every platform, whatever line endings the text it writes carries (a CRLF template included); a write-back of an existing file (the FEA calibration write-back, INT-034; the suite's `--write-baseline` onto an existing baseline, TST-027) shall keep that file's own line endings (its first line's, CRLF or LF) byte for byte, a byte order mark on it dropped. Both go through `mechsim/textfiles.py` (`write_fresh`, `write_back`): the `--write-schema` generators of every module, the JSON record export, the baseline writer, the host build stamp, the URDF import's design file, the integrity files beside an archive (report, load case JSON and CSV), the facade's suite reports and URDF import, the FEA write-back. The CSV exports (record, load case) write the csv module's rows with `lineterminator="\n"`, LF as well. Not covered by the rule: the facade's `write_file` writes the client's text verbatim (FAC-017: the client owns the bytes; neither normalised nor preserved). Two lines of defence: an invariant scan of `mechsim/` and `tools/` fails on the text-write spellings it can see without an explicit non-None `newline` (`write_text`; `open`, `io.open`, `os.fdopen` in a write, append, exclusive or update mode without `b`; a method `.open(` whose mode is not a literal read mode, reads through other objects' `open` allow-listed by path and line; `NamedTemporaryFile`, `TemporaryFile`, `SpooledTemporaryFile` in a text mode; `json.dump`; a `dump(data, target)` whose target is not a `StringIO` or a module's own text buffer); what it cannot see (a `write_bytes` of unnormalised text, a handle passed in from elsewhere) is caught only by the per-writer unit cases, so a new writer needs its own case. Open item: 194 of 197 `write_text(` calls under `tests/` pass no `newline`, so ruling 18's fixtures clause (test fixtures written as bytes) is not enforced; a later sweep. | Round 6 ruling 18 (`docs/queue.md`); brief M4-M1 | M4 | invariant | n/a |
| INV-022 | The default tier's arithmetic shall be pinned by a stored digest (invariant 6; ENG-055, ADR 0017 reference oracle 8, brief M5-E17): G1 and P1 run end to end on the default tier and the SHA-256 of their archives' numeric datasets (every integer, unsigned, float and boolean dataset in name order: its name, little-endian dtype and shape, then its bytes; text datasets such as the approximation lines left out) equals the value stored in `tests/invariant/test_default_tier_digest.py` for the platform and the compiler that built the extension (`platform.system()` and the extension's `build_compiler`: `Linux-gcc`, `Linux-clang`, `Windows-msvc`), because invariant 4 holds per platform and build (Decisions row 55); the test prints the digest so a CI log carries it. A change to the default tier's arithmetic moves a digest and fails the test: the change's brief records the new values with its reason, never silently. The CI jobs that run the test (`python`, Linux gcc; `python-windows`, Windows MSVC) set `MECHSIM_REQUIRE_DEFAULT_TIER_DIGEST=1`, so a configuration with no stored value fails there; elsewhere a missing value skips, naming the digest to record and where. The digest sees a one-ulp change of one numeric value. | ADR 0017 (Consequences, bit identity; round 7 amendment); brief M5-E17 | M5 | invariant | digest equal to the stored value, bit for bit |

## Open parameters

| Parameter | Current value | Owed by |
|---|---|---|
| How review-enforced invariants (INV-001, INV-002, INV-006, INV-007, INV-010) get an executable check, if any | not set | invariant-auditor brief, phase 0c |
| Windows in the CI matrix | joined in milestone 2 (INV-020): MSVC presets `windows-debug`, `windows-release`, firmware `host` | ADR 0012 (R1) |
| Strict expected failures for C++ tests | `[!shouldfail][stub]` tags (tests/README.md) | ADR 0008 open item |

## Out of scope

| Item | Seam it belongs to |
|---|---|
| Module-level determinism details (seeding, archive content) | TST, REC |
| Firmware include rule as a build rule | FW |
| Module behavior | Each module's own spec |
