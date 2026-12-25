"""The in-process facade (ADR 0006, FAC-001, FAC-009): the one entry point every client drives the simulator through.
Plain synchronous methods returning pydantic result models; the CLI and the WebSocket service both call only this.
Run errors come back as structured reports, never as exceptions (FAC-014); request errors raise `FacadeError` with a
protocol error code (FAC-020)."""

from __future__ import annotations

import bisect
import math
import threading
import xml.etree.ElementTree as ElementTree
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Literal, Protocol, runtime_checkable

import h5py  # type: ignore[import-untyped]
from pydantic import Field, JsonValue, TypeAdapter, ValidationError

from mechsim.builder.application import CHANNELS_HEADER, HEADER_OPENS, design_channels_header
from mechsim.builder.preflight import design_problems
from mechsim.builder.result import BuildError
from mechsim.design.schema import (
    Design,
    DesignError,
    Name,
    design_registry,
    load_design,
    read_design,
    validate_design_file,
    yaml_loader,
)
from mechsim.design.step import INSTALL_HINT, CadExtraMissingError, StepError
from mechsim.design.step.document import add_arguments, declared_mass, import_step
from mechsim.design.urdf import SIMPLE_PROCESSES, UrdfError, XmlUrdfImporter, design_document, design_text
from mechsim.facade.decimate import decimate
from mechsim.facade.files import (
    WRITABLE_KINDS,
    DesignLines,
    base_registry,
    confine,
    kind_of_text,
    likely_mistakes,
    lines_of,
    other_design,
    told_once,
    validate_file,
    warnings_told_once,
)
from mechsim.facade.live import LiveWiring, RunListener, Subscription, live_factory
from mechsim.facade.protocol import ErrorCode
from mechsim.integrity.export import design_joints, load_case
from mechsim.integrity.fea_import import FeaImportError, import_results
from mechsim.integrity.plugin import LOADS_NOT_EVALUATED, IntegrityError
from mechsim.library.registry import Registry
from mechsim.record.archive import RunArchive
from mechsim.record.tick import RecordError
from mechsim.record.validity import CarriedValidity, flagged
from mechsim.schema_base import StrictModel, format_errors, one_line
from mechsim.scoring.score import (
    CaseScore,
    CriterionResult,
    ScoringError,
    SuiteScore,
    diff_sections,
    report_markdown,
    report_text,
    suite_baseline,
    values_text,
)
from mechsim.testing.baseline import (
    Baseline,
    BaselineDiff,
    BaselineError,
    baseline_target_note,
    load_baseline,
    write_baseline,
)
from mechsim.testing.driver import Archiver, ArchiveReader, Builder, BuildResult, RecordView, RunMetadata
from mechsim.testing.runner import (
    FILE_CHANGED,
    UNKNOWN_DESIGN,
    RunnerError,
    RunResult,
    Services,
    SuiteRun,
    run_case,
    run_id,
    run_suite,
    suite_cases,
)
from mechsim.testing.schema import (
    ADAPTER_SETTING,
    DESIGNS_ROOT,
    ROOT,
    SUITE_FILE,
    Case,
    CaseError,
    adapter_refusal,
    load_test_case,
)
from mechsim.textfiles import write_fresh
from mechsim.viewer import (
    ANGLE_UNIT,
    STRESS_UNIT,
    OverlayError,
    ProbeError,
    ReplayCursor,
    ReplayError,
    body_geometry,
    down_from_design,
    member_stress,
    probe,
    swing_angle,
    timeline,
)

RUN_ERROR_REQUIREMENT = "INV-007"
URDF_PROCESSES = SIMPLE_PROCESSES
# The CLI imports only the facade (TST-034): the STEP command's arguments and install hint come through here (FAC-023).
STEP_INSTALL_HINT = INSTALL_HINT
add_step_arguments = add_arguments
CORE_MODULE = "mechsim._core"
ProbeKind = Literal["body", "joint", "pin", "signal"]


class FacadeError(Exception):
    """A request the facade refuses; `code` is the protocol error code, `field` names the offending input."""

    def __init__(
        self, code: ErrorCode, message: str, requirement_id: str | None = None, field: str | None = None
    ) -> None:
        super().__init__(message)
        self.code: ErrorCode = code
        self.message = message
        self.requirement_id = requirement_id
        self.field = field


@dataclass(frozen=True)
class FacadeServices:
    """The runner's services, the archive reader, the designs folder, live-row wiring and the folder files are read
    from and written to (FAC-017). The CLI's `CliServices` is this class."""

    runner: Services | None = None
    reader: ArchiveReader | None = None
    designs_root: Path = DESIGNS_ROOT
    live: LiveWiring | None = None
    files_root: Path = ROOT


@runtime_checkable
class RunFilesArchiver(Protocol):
    """An archiver that records the files a run named (FAC-013, FAC-021): the design file under the run's designs root
    and the case file the runner ran among the run's case files, never a root of its own."""

    def for_run(self, designs_root: Path, case_files: Sequence[Path]) -> Archiver: ...


def _for_run(runner: Services, case_files: Sequence[Path]) -> Services:
    archiver: object = runner.archiver
    if isinstance(archiver, RunFilesArchiver):
        return replace(runner, archiver=archiver.for_run(runner.designs_root, case_files))
    return runner


def _suite_case_files(suite: Path) -> list[Path]:
    try:
        return suite_cases(suite)[1]
    except (RunnerError, OSError):
        return []


def default_services() -> FacadeServices:
    """The archive reader always (replay needs no engine, VIE-016); the runner and live wiring over the core binding
    when the extension is built, else unwired (runs refused, validate and replay still work)."""
    from mechsim.record.reader import RecordArchiveReader

    reader = RecordArchiveReader()
    try:
        from mechsim.facade.core_wiring import CoreLiveWiring
        from mechsim.testing.core_driver import core_services
    except ImportError as error:
        if error.name is None or not error.name.startswith(CORE_MODULE):
            raise
        return FacadeServices(reader=reader)
    return FacadeServices(runner=core_services(), reader=reader, live=CoreLiveWiring())


# ===== Result models ===================================================


class DesignEntry(StrictModel):
    name: str
    path: str
    version: str | None
    errors: list[str]
    warnings: list[str] = Field(default_factory=list)


class DesignList(StrictModel):
    designs: list[DesignEntry]


class RunEntry(StrictModel):
    run_id: str
    archive: str | None
    open: bool


class RunList(StrictModel):
    runs: list[RunEntry]


class FileValidation(StrictModel):
    """`warnings`: what is likely wrong in a design or a case that has no error (DES-061)."""

    path: str
    kind: str | None
    errors: list[str]
    warnings: list[str] = Field(default_factory=list)


class ValidationResult(StrictModel):
    files: list[FileValidation]


class RunErrorReport(StrictModel):
    """Who failed, when (simulated s), why, and the requirement a run error answers to (FAC-014, INV-007)."""

    party: str
    t: float
    cause: str
    requirement_id: str


class DrySummary(StrictModel):
    base_rate: str
    commands: int
    faults: int


class RunResultSummary(StrictModel):
    run_id: str | None
    case_id: str
    status: str
    archive: str | None
    end_reason: str | None
    end_time: float | None
    report_text: str
    error: RunErrorReport | None
    dry: DrySummary | None
    notes: list[str] = Field(default_factory=list)


class DiffEntry(StrictModel):
    """`files`: what changed of the design's own files, at the last entry of its case in a section; `values`: `<then> ->
    <now>` of an entry whose status stayed and whose measured value moved (SCO-010)."""

    section: str
    case: str
    criterion: str
    old: str | None
    new: str | None
    files: str | None = None
    values: str | None = None


class SuiteResultSummary(StrictModel):
    suite_id: str
    name: str
    status: str
    report_text: str
    diff_text: str | None
    diff: list[DiffEntry]
    report_path: str | None = None
    markdown_path: str | None
    baseline_path: str | None
    errors: list[str]
    runs: list[RunResultSummary]


class ReportResult(StrictModel):
    suite_id: str
    text: str
    markdown: str


class DiffResult(StrictModel):
    suite_id: str
    entries: list[DiffEntry]
    text: str | None


class ReplayHandle(StrictModel):
    run_id: str
    case_id: str
    design_name: str
    design_version: str
    seed: int
    controller_mode: str
    end_reason: str
    end_time: float
    error: str | None
    samples: int
    t_first: float
    t_last: float


class EventEntry(StrictModel):
    t: float
    source: str
    kind: str
    detail: str


class EventList(StrictModel):
    run_id: str
    events: list[EventEntry]


class SeriesWindow(StrictModel):
    """Decimated samples: `values[i]` is the column of `series[i]`, aligned with `times` (FAC-007, FAC-018)."""

    run_id: str
    series: list[str]
    units: list[str]
    times: list[float]
    values: list[list[float]]


class ValueAt(StrictModel):
    run_id: str
    ref: str
    t: float
    value: float
    unit: str


class ProbeColumnResult(StrictModel):
    name: str
    unit: str
    values: list[float]


class ProbeResult(StrictModel):
    run_id: str
    kind: str
    name: str
    times: list[float]
    columns: list[ProbeColumnResult]


class TimelineEntryResult(StrictModel):
    t: float
    category: str
    label: str
    source: str


class TimelineResult(StrictModel):
    run_id: str
    entries: list[TimelineEntryResult]


class MemberStressEntry(StrictModel):
    member: str
    area: float = Field(description="Section area, m^2 (the member list's section).")
    second_moment_y: float = Field(description="Second moment about the member y axis, m^4.")
    second_moment_z: float = Field(description="Second moment about the member z axis, m^4.")
    fibre_y: float = Field(description="Extreme-fibre distance along y, m.")
    fibre_z: float = Field(description="Extreme-fibre distance along z, m.")
    start: list[float]
    end: list[float]


class MemberStressResult(StrictModel):
    """Peak normal stress |N| / A + |M_y| c_z / I_y + |M_z| c_y / I_z at each member end per sample, Pa (VIE-010)."""

    run_id: str
    unit: str
    times: list[float]
    members: list[MemberStressEntry]


class IntegrityMemberResult(StrictModel):
    """One member row; a quantity integrity did not evaluate (a member built rigid has no deflection) is an explicit
    state, the value None and its `_evaluated` flag false, never a NaN in a number field (FAC-013, invariant 7)."""

    member: str
    peak_stress: float | None = Field(
        description="Peak stress at the design load, Pa (INT-022); None when not evaluated."
    )
    peak_stress_evaluated: bool
    peak_stress_time: float
    deflection: float | None = Field(description="Peak deflection, m; None when not evaluated.")
    deflection_evaluated: bool
    deflection_time: float
    safety_factor: float | None = Field(
        description="Smallest minimum-strength safety factor over the run; None when not evaluated."
    )
    safety_factor_evaluated: bool
    safety_factor_time: float
    flags: list[str]
    state: Literal["valid", "not_valid"] = Field(
        default="valid",
        description=(
            "not_valid: the engine flagged the member's one-way carried-load result (rulings 69, 72); its values count "
            "the samples up to `not_valid_from` and a criterion reading it after then is unevaluable."
        ),
    )
    not_valid_from: float | None = Field(default=None, description="Flag time, s; None while valid.")


def _state(member: str, records: dict[str, CarriedValidity]) -> Literal["valid", "not_valid"]:
    if member in records:
        return "not_valid"
    return "valid"


def _since(member: str, records: dict[str, CarriedValidity]) -> float | None:
    if member in records:
        return records[member].since
    return None


def _evaluated_value(value: float) -> float | None:
    if math.isnan(value):
        return None
    return value


class IntegrityResultsResult(StrictModel):
    """The per-member integrity table the run attached (INT-022, FAC-013)."""

    run_id: str
    members: list[IntegrityMemberResult]


class LoadCaseResult(StrictModel):
    """The load-case export (FAC-013) as file text in the requested format."""

    run_id: str
    format: str
    design_version: str
    text: str


class SwingAngleResult(StrictModel):
    """Swing angle of a suspended load from the vertical through its attachment per recorded sample, rad (VIE-011)."""

    run_id: str
    load: str
    attachment: str
    unit: str
    times: list[float]
    values: list[float]


class GeometryResult(StrictModel):
    run_id: str
    bodies: list[dict[str, JsonValue]]


class CursorResult(StrictModel):
    run_id: str
    index: int
    t: float
    paused: bool
    samples: int


class FileContent(StrictModel):
    path: str
    kind: str
    text: str


class WriteResult(StrictModel):
    path: str
    kind: str


class UrdfImportSummary(StrictModel):
    """A URDF import (FAC-021, DES-021): the design file written, its name and version, its status with the reason,
    and notes (mesh references kept as files, DES-051; a material or process the import was not given, DES-037)."""

    path: str
    design_name: str
    design_version: str
    status: Literal["draft", "release"]
    status_reason: str
    notes: list[str]


class FeaImportSummary(StrictModel):
    """An FEA result import (FAC-022, INT-034): the design file calibrated, its name and version, the members written
    and one note per member."""

    path: str
    design_name: str
    design_version: str
    members: list[str]
    notes: list[str]


class StepImportSummary(StrictModel):
    """A STEP body import (FAC-023, DES-017 to DES-023): the files written (the body entry, the STEP copy, the hulls),
    the DES-020 flag with its two quantities, the declared-mass mismatches (DES-022) and notes."""

    files: list[str]
    needs_mesh_contact: bool
    hull_count: int
    hull_volume_ratio: float
    mass_mismatches: list[str]
    notes: list[str]


class ChannelsSummary(StrictModel):
    """A design's pin header (FAC-024): where it is, and whether it was written there (`new`, `changed`) or held the
    same bytes and was left alone (`unchanged`)."""

    path: str
    status: Literal["new", "changed", "unchanged"]


# ===== Helpers ==========================================================


def catalog_errors_once(results: Sequence[ValidationResult], design: Path | None = None) -> list[ValidationResult]:
    """What `validate` found at the paths of one command, given with this `design`: what is wrong with a catalog file is
    told in that file's entry alone, whichever path brought it (DES-060), and a warning of a design in that design's
    (DES-061). Done twice, it changes nothing more."""
    files = [file for result in results for file in result.files]
    entries = [(Path(file.path), file.kind, file.errors) for file in files]
    folders: list[Path] = []
    if design is not None:
        folders.append(design.parent)
    told = iter(told_once(entries, folders))
    warned = iter(warnings_told_once([(Path(file.path), file.kind, file.warnings) for file in files], folders))
    return [
        ValidationResult(
            files=[file.model_copy(update={"errors": next(told), "warnings": next(warned)}) for file in result.files]
        )
        for result in results
    ]


@dataclass
class _Replay:
    archive: Path
    metadata: RunMetadata
    view: RecordView
    cursor: ReplayCursor
    criteria: tuple[CriterionResult, ...]


PACKAGE_SCHEME = "package://"


def _mesh_files(urdf: Path) -> list[Path]:
    """Every mesh file a URDF references, resolved as the importer resolves it (relative to the URDF's folder,
    `file://` stripped; `package://`, the one scheme the importer knows and refuses, skipped, any other text a path
    to confine, FAC-021), read before the import so a mesh outside the files root is refused before it is looked for.
    Malformed XML gives none: the importer reports it."""
    try:
        root = ElementTree.parse(urdf).getroot()
    except (ElementTree.ParseError, OSError):
        return []
    found: list[Path] = []
    for mesh in root.iter("mesh"):
        reference = mesh.get("filename", "")
        if reference.startswith(PACKAGE_SCHEME):
            continue
        if reference.startswith("file://"):
            reference = reference[len("file://") :]
        if reference != "":
            found.append(urdf.parent / reference)
    return found


def _error_report(result: RunResult) -> RunErrorReport | None:
    score = result.score
    if score.status != "error":
        return None
    t = 0.0
    if score.end_time is not None:
        t = float(score.end_time)
    text = score.error or "run error"
    party = "runner"
    if result.report is not None and result.report.error is not None:
        text = result.report.error
        party = "run"
    elif score.ran or score.end_reason == "run_error":
        party = "driver"
    name, separator, rest = text.partition(": ")
    if separator != "" and " " not in name and party != "runner":
        party = name
        text = rest
    return RunErrorReport(party=party, t=t, cause=text, requirement_id=RUN_ERROR_REQUIREMENT)


def _summary(result: RunResult, name: str, dry_run: bool = False) -> RunResultSummary:
    score = result.score
    dry: DrySummary | None = None
    if dry_run and result.config is not None:
        dry = DrySummary(
            base_rate=str(result.config.base_rate), commands=len(result.commands), faults=len(result.faults)
        )
    archive: str | None = None
    if result.archive is not None:
        archive = str(result.archive)
    identifier: str | None = None
    if result.metadata is not None:
        identifier = result.metadata.run_id
    return RunResultSummary(
        run_id=identifier,
        case_id=score.case_id,
        status=score.status,
        archive=archive,
        end_reason=score.end_reason,
        end_time=score.end_time,
        report_text=report_text(SuiteScore(name, score.design, (score,))),
        error=_error_report(result),
        dry=dry,
        notes=list(score.notes),
    )


def _diff_entries(diff: BaselineDiff | None) -> list[DiffEntry]:
    if diff is None:
        return []
    entries: list[DiffEntry] = []
    for title, changes in diff_sections(diff):
        for change in changes:
            entries.append(
                DiffEntry(
                    section=title,
                    case=change.case,
                    criterion=change.criterion,
                    old=change.old,
                    new=change.new,
                    files=change.files,
                    values=change.values,
                )
            )
    return entries


def _diff_text(entries: Sequence[DiffEntry]) -> str:
    """Newly passing and newly failing first, then unchanged, missing, added (SCO-010)."""
    lines = ["Regression diff against the baseline:"]
    for entry in entries:
        said = f"  {entry.section}: {entry.case}/{entry.criterion} ({entry.old} -> {entry.new})"
        lines.append(f"{said}{values_text(entry.values)}")
        if entry.files is not None:
            lines.append(f"    {entry.case}: {entry.files}")
    return "\n".join(lines) + "\n"


class _NotedBuilder:
    """The run's builder, keeping the text of each design it could not build."""

    def __init__(self, builder: Builder) -> None:
        self._builder = builder
        self.failures: list[str] = []

    def __call__(self, design: Design, adapter: str = "native") -> BuildResult:
        try:
            return self._builder(design, adapter)
        except RunnerError as error:
            self.failures.append(str(error))
            raise


# How the driver's error opens when the design's firmware is what does not build or load (`mechsim/testing/
# core_wiring.py`), for the host and for the chip. A score carries the error as text alone: the driver raises one type
# for all it refuses. "emulated firmware load failed" is not one: no Renode on this computer reads the same.
FIRMWARE_FAILURES = (
    "firmware host build failed",
    "firmware load failed",
    "target firmware build failed",
    "target firmware build made no image",
)
# How it opens when the design's own data is what the running firmware or the chip's emulation cannot be matched with.
DESIGN_MISMATCHES = ("firmware state code ", "emulated mode: the design", "emulated mode: pin ")
# What `mechsim.scoring.score.run_failed` puts before the error of a run that failed once started, where the emulated
# target is built.
RUN_FAILED = "run error: "
# After a reason of `--write-baseline` whose cause is the case's error in the suite's report, given there and not twice.
IN_THE_REPORT = ", as its error in the report says"
# Why a case that did not run for a reason of its own ends the write: a `not_run` tells less than what the file has.
RESULT_KEPT = "its error in the report says why, and the file keeps the result it has of it"


def _design_refusal(case: CaseScore, runner: Services, unbuilt: Sequence[str]) -> str | None:
    """Why the design of a case that did not run is the reason it did not (TST-027): its file is missing, does not
    load, has another version, does not build, or no case could run it (DES-058); a cause the suite's report gives is
    named and not repeated. None when the case or what it left open is the reason, or a file of the design that changed
    while the run was made of it: as the file stands now it is not what the run was refused for."""
    if FILE_CHANGED in (case.error or ""):
        return None
    path = runner.designs_root / case.design.name / "design.yaml"
    if not path.is_file():
        return f"no design file {path}"
    try:
        design = load_design(path, runner.registry)
    except DesignError:
        return f"its design does not load{IN_THE_REPORT}"
    if design.version != case.design.version:
        return f"it is written against {case.design.name} {case.design.version}, the design is {design.version}"
    said = case.error or ""
    if case.end_reason == "run_error":
        said = said.removeprefix(RUN_FAILED)
    for failure in unbuilt:
        if said.startswith(failure):
            return f"its design does not build{IN_THE_REPORT}"
    if said.startswith(FIRMWARE_FAILURES):
        return f"its design does not build{IN_THE_REPORT}"
    if said.startswith(DESIGN_MISMATCHES):
        return f"its design does not fit its firmware or chip{IN_THE_REPORT}"
    problems = design_problems(design, design_registry(design, runner.registry))
    if len(problems) > 0:
        return f"no case can run its design: {problems[0]}"
    return None


def _next_baseline(
    run: SuiteRun, runner: Services, unbuilt: Sequence[str] = (), last: Baseline | None = None
) -> tuple[Baseline | None, list[str]]:
    """The suite's summary as a baseline (`suite --write-baseline`, TST-027), or None and why it makes none. A suite
    that did not load or whose runs errored has said why already and adds no line, so it ends as without the flag: so
    does one without a design of its own, or with a case file that did not load (it has no criterion to list). Cases
    that did not run because of their design make none either, a line per reason, so a good baseline is not replaced
    by `not_run` entries; `unbuilt` holds the texts of the designs that did not build. Nor does a case that did not run
    for whatever reason when `last`, the baseline to be written over, has a pass or a fail of it."""
    nominal = [case for case in run.score.cases if case.sweep is None and case.variation is None]
    if len(run.errors) > 0 and run.score.design.name == UNKNOWN_DESIGN.name:
        return None, []
    if any(case.error is not None and len(case.criteria) == 0 for case in nominal):
        return None, []
    judged: set[str] = set()
    if last is not None:
        judged = {entry.case for entry in last.entries if entry.status in ("pass", "fail")}
    refusals: dict[str, list[str]] = {}
    for case in nominal:
        if case.ran:
            continue
        reason = _design_refusal(case, runner, unbuilt)
        if reason is None and case.case_id in judged:
            reason = RESULT_KEPT
        if reason is not None:
            refusals.setdefault(reason, []).append(case.case_id)
    if len(refusals) > 0:
        return None, [
            f"--write-baseline: nothing written: {', '.join(names)} did not run: {reason}"
            for reason, names in refusals.items()
        ]
    try:
        return suite_baseline(run.score), []
    except ValidationError as error:
        return None, [f"--write-baseline: suite {run.score.name}: {message}" for message in format_errors(error)]
    except ScoringError as error:
        if len(run.errors) > 0 or run.score.status == "error":
            return None, []
        return None, [f"--write-baseline: {error}"]


def _reason(error: OSError) -> str:
    return error.strerror or str(error) or type(error).__name__


def _check_runs_folder(folder: Path) -> None:
    """Refuses a runs folder that cannot be made because a file stands on its path (REC-012), so no run is lost to it
    at its end."""
    for path in (folder, *folder.parents):
        if path.exists() or path.is_symlink():
            if not path.is_dir():
                raise FacadeError("validation_failed", f"--out: {folder}: {path} is not a folder", "REC-012", "out")
            return


def _check_baseline_name(suite: Path) -> None:
    """Refuses `--write-baseline` for a suite folder whose name no baseline can hold (TST-027): it names its suite."""
    if not suite.is_dir() or (suite / SUITE_FILE).is_file():
        return
    try:
        TypeAdapter(Name).validate_python(suite.name)
    except ValidationError as error:
        (reason,) = format_errors(error)
        message = f"--write-baseline: suite folder {suite.name!r}: {reason}; rename it or give it a {SUITE_FILE}"
        raise FacadeError("validation_failed", message, "TST-027", "baseline") from error


def _plain(value: Any) -> JsonValue:
    if isinstance(value, dict):
        return {str(key): _plain(item) for key, item in value.items()}
    if isinstance(value, list | tuple):
        return [_plain(item) for item in value]
    if value is None or isinstance(value, str | int | float | bool):
        return value
    return str(value)


# ===== Facade ===========================================================


class Facade:
    """One instance per service. Replay handles and suite results live for the instance (keyed by run id and suite
    id); every method is safe to call from one thread at a time per handle."""

    def __init__(self, services: FacadeServices | None = None, runs_dir: Path = Path("runs")) -> None:
        self._services = services or FacadeServices()
        self.runs_dir = runs_dir
        self._replays: dict[str, _Replay] = {}
        self._suites: dict[str, tuple[SuiteResultSummary, str]] = {}
        self._scores: dict[Path, tuple[CriterionResult, ...]] = {}
        self._write_lock = threading.Lock()

    @property
    def services(self) -> FacadeServices:
        return self._services

    # ----- designs and files ------------------------------------------

    def list_designs(self, root: Path | None = None) -> DesignList:
        folder = root or self._services.designs_root
        entries: list[DesignEntry] = []
        registry = base_registry(self._services.runner)
        for path in sorted(folder.glob("*/design.yaml")):
            design, errors = read_design(path, registry)
            warnings: list[str] = []
            if design is not None:
                warnings = likely_mistakes(design, design_registry(design, registry))
            version: str | None = None
            try:
                data = yaml_loader().load(path.read_text(encoding="utf-8"))
            except Exception:
                data = None
            if isinstance(data, dict) and isinstance(data.get("version"), str):
                version = data["version"]
            entries.append(
                DesignEntry(
                    name=path.parent.name,
                    path=str(path),
                    version=version,
                    errors=lines_of(errors),
                    warnings=lines_of(warnings),
                )
            )
        return DesignList(designs=entries)

    def list_runs(self) -> RunList:
        """Archives `<runs_dir>/*.h5` (run id = file stem) and every open replay, by run id (ruling 22)."""
        found: dict[str, RunEntry] = {}
        if self.runs_dir.is_dir():
            for path in sorted(self.runs_dir.glob("*.h5")):
                found[path.stem] = RunEntry(run_id=path.stem, archive=str(path), open=False)
        for name, replay in self._replays.items():
            found[name] = RunEntry(run_id=name, archive=str(replay.archive), open=True)
        return RunList(runs=[found[key] for key in sorted(found)])

    def validate(self, path: Path, design: Path | None = None) -> ValidationResult:
        """Every YAML file under a folder, or the one file (DES-036), a design and a case's design for what a run would
        refuse as well (DES-058); a missing path is `not_found`. `design` is the design file of the cases among them,
        as `run_case` takes it, for one outside the designs folder; a case of another design is an error (FAC-010)."""
        designs_root = self._services.designs_root
        if design is not None:
            designs_root = self._designs_root(design)
        files: list[Path] = []
        if path.is_dir():
            files.extend(sorted(path.rglob("*.yaml")))
        elif path.is_file():
            files.append(path)
        else:
            raise FacadeError("not_found", f"{path}: no such file or folder", "FAC-010", "path")
        results: list[FileValidation] = []
        known = DesignLines()
        for file in files:
            other: str | None = None
            if design is not None:
                other = other_design(file, design)
            if other is not None:
                results.append(FileValidation(path=str(file), kind="case", errors=[other]))
                continue
            warned: list[str] = []
            kind, errors = validate_file(file, designs_root, self._services.runner, known=known, warned=warned)
            results.append(FileValidation(path=str(file), kind=kind, errors=errors, warnings=warned))
        (result,) = catalog_errors_once([ValidationResult(files=results)], design)
        return result

    def _inside(self, path: Path, requirement: str = "FAC-017", field: str = "path") -> Path:
        """`path` relative to the files root unless absolute, links resolved; outside the root, on another drive, or
        not resolvable at all: `validation_failed` (`files.confine`)."""
        root = self._services.files_root.resolve()
        resolved = confine(root, path, Path.resolve)
        if resolved is None:
            raise FacadeError("validation_failed", f"{path}: outside the files root {root}", requirement, field)
        return resolved

    def read_file(self, path: Path) -> FileContent:
        """A design or test case file's text (FAC-017); any other file is refused."""
        target = self._inside(path)
        if not target.is_file():
            raise FacadeError("not_found", f"{path}: no such file", "FAC-017", "path")
        text = target.read_bytes().decode("utf-8")
        kind = self._writable_kind(target, text, path)
        return FileContent(path=path.as_posix(), kind=kind, text=text)

    def _writable_kind(self, target: Path, text: str, shown: Path) -> str:
        try:
            kind = kind_of_text(target, text)
        except Exception as error:
            raise FacadeError(
                "validation_failed", f"{shown}: YAML parse error: {one_line(error)}", "FAC-017", "text"
            ) from error
        if kind not in WRITABLE_KINDS:
            raise FacadeError("validation_failed", f"{shown}: not a design or test case file", "FAC-017", "path")
        return kind

    def write_file(self, path: Path, text: str) -> WriteResult:
        """Writes a design or test case file only when the new text validates against its schema (FAC-017, DES-036);
        the file is checked in place and restored byte for byte when it does not validate."""
        target = self._inside(path)
        if target.suffix != ".yaml":
            raise FacadeError("validation_failed", f"{path}: not a .yaml file", "FAC-017", "path")
        kind = self._writable_kind(target, text, path)
        with self._write_lock:
            previous: bytes | None = None
            if target.is_file():
                previous = target.read_bytes()
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(text.encode("utf-8"))
            _, errors = validate_file(target, self._services.designs_root, self._services.runner, preflight=False)
            if len(errors) > 0:
                if previous is None:
                    target.unlink()
                else:
                    target.write_bytes(previous)
                raise FacadeError("validation_failed", "\n".join(errors), "FAC-017", "text")
        return WriteResult(path=path.as_posix(), kind=kind)

    # ----- imports -----------------------------------------------------

    def import_urdf(
        self, urdf_path: Path, out_path: Path, material: str | None = None, process: str | None = None
    ) -> UrdfImportSummary:
        """FAC-021: the design file `mechsim.design.urdf` writes for the same arguments (DES-021). Both paths, and every
        mesh the URDF references, are confined to the files root as `write_file` confines paths; the output is a
        `.yaml` file. An existing output is overwritten only when it is a design file, and its previous bytes come back
        when the written file does not validate. Nothing is written, no folder made, before the URDF has parsed."""
        source = self._inside(urdf_path, "FAC-021", "urdf")
        target = self._inside(out_path, "FAC-021", "out")
        if not source.is_file():
            raise FacadeError("not_found", f"{urdf_path}: no such URDF file", "FAC-021", "urdf")
        if target.suffix != ".yaml":
            raise FacadeError("validation_failed", f"{out_path}: the design must be a .yaml file", "FAC-021", "out")
        if process is not None and process not in SIMPLE_PROCESSES:
            message = f"process {process!r} must be one of {', '.join(SIMPLE_PROCESSES)}"
            raise FacadeError("validation_failed", message, "DES-037", "process")
        for reference in _mesh_files(source):
            self._inside(reference, "FAC-021", "urdf")
        try:
            result = XmlUrdfImporter().import_file(source)
        except UrdfError as error:
            raise FacadeError("validation_failed", str(error), "DES-021", "urdf") from error
        text = design_text(result, target, material, process)
        with self._write_lock:
            previous = self._previous_design(target, out_path)
            try:
                target.parent.mkdir(parents=True, exist_ok=True)
                write_fresh(target, text)
            except OSError as error:
                raise FacadeError("not_found", f"{out_path}: {error}", "FAC-021", "out") from error
            if previous is not None:
                errors = validate_design_file(target)
                if len(errors) > 0:
                    target.write_bytes(previous)
                    raise FacadeError("validation_failed", "\n".join(errors), "FAC-021", "out")
        document = design_document(result, material, process)
        status: Literal["draft", "release"] = "release"
        reason = "no value is open"
        if document["status"] == "draft":
            status = "draft"
            opened = ", ".join(str(item["name"]) for item in document["open_parameters"])
            reason = f"open geometry of links without a collision primitive: {opened}"
        notes = [f"world {mesh.role} mesh: {mesh.path}" for mesh in result.world_meshes]
        notes.extend(f"{body.name} {mesh.role} mesh: {mesh.path}" for body in result.bodies for mesh in body.meshes)
        if material is None:
            notes.append("no material given: the loader rejects the bodies until each states one (DES-037)")
        if process is None:
            notes.append("no process given: the loader rejects the bodies until each states one (DES-037)")
        return UrdfImportSummary(
            path=out_path.as_posix(),
            design_name=result.name,
            design_version=str(document["version"]),
            status=status,
            status_reason=reason,
            notes=notes,
        )

    def _previous_design(self, target: Path, shown: Path) -> bytes | None:
        """The bytes of an existing design file at `target`, None when there is no file; any other file is refused."""
        if not target.exists():
            return None
        previous = b""
        kind: str | None = None
        if target.is_file():
            previous = target.read_bytes()
            try:
                kind = kind_of_text(target, previous.decode("utf-8"))
            except Exception:
                kind = None
        if kind != "design":
            raise FacadeError(
                "validation_failed", f"{shown}: exists and is not a design file; not overwritten", "FAC-021", "out"
            )
        return previous

    def import_step(
        self,
        step_path: Path,
        out_path: Path,
        body: str,
        material: str,
        process: str | None = None,
        seed: int = 0,
        declared_path: Path | None = None,
        part: str | None = None,
    ) -> StepImportSummary:
        """FAC-023: the files `mechsim.design.step` writes for the same arguments, into the folder `out_path`. The STEP
        file, the folder and the declared design are confined to the files root; nothing is written, no folder made,
        before the import has succeeded."""
        source = self._inside(step_path, "FAC-023", "step")
        target = self._inside(out_path, "FAC-023", "out")
        if not source.is_file():
            raise FacadeError("not_found", f"{step_path}: no such STEP file", "FAC-023", "step")
        declared = None
        try:
            if declared_path is not None:
                design = self._inside(declared_path, "FAC-023", "declared")
                if not design.is_file():
                    raise FacadeError("not_found", f"{declared_path}: no such design file", "FAC-023", "declared")
                declared = declared_mass(design, body, base_registry(self._services.runner))
            with self._write_lock:
                outcome = import_step(
                    source,
                    target,
                    body,
                    material,
                    process=process,
                    seed=seed,
                    declared=declared,
                    part=part,
                    registry=base_registry(self._services.runner),
                )
        except CadExtraMissingError as error:
            raise FacadeError("validation_failed", str(error), "FAC-023", "step") from error
        except StepError as error:
            raise FacadeError("validation_failed", str(error), "DES-017", "step") from error
        except OSError as error:
            raise FacadeError("not_found", f"{out_path}: {error}", "FAC-023", "out") from error
        mismatches: list[str] = []
        if outcome.mass_check is not None:
            mismatches = [mismatch.quantity for mismatch in outcome.mass_check.mismatches]
        result = outcome.result
        return StepImportSummary(
            files=[(out_path / path.name).as_posix() for path in outcome.files],
            needs_mesh_contact=result.needs_mesh_contact,
            hull_count=len(result.hulls),
            hull_volume_ratio=result.hull_volume / result.volume,
            mass_mismatches=mismatches,
            notes=outcome.notes,
        )

    def fea_import(self, result_path: Path, design_path: Path) -> FeaImportSummary:
        """FAC-022: `mechsim.integrity.fea_import.import_results` writes each member's calibration into the design file
        (INT-034). Both paths are confined to the files root as `write_file` confines them. A refused import leaves
        the design file's bytes as they were and is `validation_failed` (INT-035 for a version mismatch, else INT-034),
        a missing input `not_found`."""
        result_file = self._inside(result_path, "FAC-022", "result")
        design_file = self._inside(design_path, "FAC-022", "design")
        for path, shown, field in ((result_file, result_path, "result"), (design_file, design_path, "design")):
            if not path.is_file():
                raise FacadeError("not_found", f"{shown}: no such file", "FAC-022", field)
        registry = base_registry(self._services.runner)
        with self._write_lock:
            try:
                members = import_results(result_file, design_file, registry)
            except FeaImportError as error:
                raise FacadeError("validation_failed", str(error), error.requirement, "result") from error
            except OSError as error:
                raise FacadeError("not_found", f"{design_path}: {error}", "FAC-022", "design") from error
            design = load_design(design_file, registry)
        return FeaImportSummary(
            path=design_path.as_posix(),
            design_name=design.name,
            design_version=design.version,
            members=list(members),
            notes=[f"{design_path}: calibrated {member} from {result_path} (source fea)" for member in members],
        )

    # ----- firmware ----------------------------------------------------

    def write_channels(self, design_path: Path, out_path: Path | None = None) -> ChannelsSummary:
        """FAC-024: the design's `channels.h` (BLD-043) into its own firmware folder (`firmware.application`, DES-059,
        made when it is not there), or to `out_path`, where any other file than such a header is kept. Not confined to
        the files root: a design lies anywhere on the disk, and no protocol message reaches this."""
        if not design_path.is_file():
            raise FacadeError("not_found", f"{design_path}: no such design file", "FAC-024", "path")
        try:
            design = load_design(design_path, base_registry(self._services.runner))
            header = design_channels_header(design, design_registry(design))
        except DesignError as error:
            raise FacadeError("validation_failed", str(error), "FAC-024", "path") from error
        except BuildError as error:
            lines = "\n".join(f"{design_path}: {line}" for line in error.failures)
            raise FacadeError("validation_failed", lines, "FAC-024", "path") from error
        if header is None or design.firmware is None:
            message = f"{design_path}: no channels without a 'firmware' block that names its chip"
            raise FacadeError("validation_failed", message, "FAC-024", "path")
        if out_path is None:
            if design.firmware.application is None:
                message = (
                    f"{design_path}: no 'firmware.application' to write {CHANNELS_HEADER} to: add it, or give --out"
                )
                raise FacadeError("validation_failed", message, "FAC-024", "out")
            target = design_path.parent / design.firmware.application / CHANNELS_HEADER
            if not target.resolve().is_relative_to(design_path.parent.resolve()):
                message = f"{target}: leads out of the design's folder, to {target.resolve()}: remove that link"
                raise FacadeError("validation_failed", message, "FAC-024", "path")
        else:
            target = out_path
            if target.is_symlink():
                message = f"{target}: is a link, to {target.resolve()}: name the file itself"
                raise FacadeError("validation_failed", message, "FAC-024", "out")
        made = header.encode("utf-8")
        with self._write_lock:
            try:
                status: Literal["new", "changed", "unchanged"] = "new"
                if target.exists():
                    held = target.read_bytes()
                    status = "changed"
                    if held == made:
                        status = "unchanged"
                    elif out_path is not None and not held.startswith(HEADER_OPENS.encode()):
                        message = f"{target}: exists and is not a generated {CHANNELS_HEADER}; not overwritten"
                        raise FacadeError("validation_failed", message, "FAC-024", "out")
                if status != "unchanged":
                    target.parent.mkdir(parents=True, exist_ok=True)
                    write_fresh(target, header)
            except OSError as error:
                raise FacadeError("not_found", f"{target}: {_reason(error)}", "FAC-024", "out") from error
        return ChannelsSummary(path=target.as_posix(), status=status)

    # ----- runs --------------------------------------------------------

    def _designs_root(self, design: Path) -> Path:
        """`design` names `<designs>/<name>/design.yaml`; its folder's parent is the designs root."""
        if design.name != "design.yaml" or not design.is_file():
            raise FacadeError("not_found", f"{design}: not a <designs>/<name>/design.yaml file", "FAC-010", "design")
        return design.resolve().parent.parent

    def _runner(self, design: Path | None, cases: Sequence[Path]) -> Services:
        """The run's services, with the designs root of `design` when one is given. A run opens the design its case
        names, so each of `cases` must then name this one: another machine is never run in its place (FAC-010)."""
        runner = self._services.runner
        if runner is None:
            raise FacadeError("not_found", "no simulation driver is wired into this build", "FAC-009")
        if design is None:
            return runner
        root = self._designs_root(design)
        others = [line for line in (other_design(case, design) for case in cases) if line is not None]
        if len(others) > 0:
            raise FacadeError("validation_failed", "\n".join(others), "FAC-010", "case")
        return replace(runner, designs_root=root)

    def run_id_of(self, case: Path, design: Path | None = None, sets: Mapping[str, str] | None = None) -> str:
        """The run id a nominal run of the case gets, for subscribing before it starts: `<case id>-seed<seed>`, with
        `-<adapter>` on any adapter but the default, the case's own or `physics.adapter` in `sets` (TST-040)."""
        runner = self._runner(design, [case])
        try:
            loaded = load_test_case(case, runner.designs_root, runner.registry)
        except CaseError as error:
            raise FacadeError("validation_failed", str(error), "TST-009", "case") from error
        adapter: str = loaded.physics.adapter
        if sets is not None and ADAPTER_SETTING in sets:
            adapter = sets[ADAPTER_SETTING]
        refusal = adapter_refusal(adapter)
        if refusal is not None:
            raise FacadeError("validation_failed", refusal, "TST-040", ADAPTER_SETTING)
        return run_id(loaded, None, None, adapter)

    def _check_identity(
        self, case: Path, designs_root: Path, seed: int | None, mode: str | None, registry: Registry | None
    ) -> None:
        """A requested seed or mode must be the case's own; a case that does not load is left to the runner, which
        scores it as not run with the reason (TST-023)."""
        if seed is None and mode is None:
            return
        try:
            loaded = load_test_case(case, designs_root, registry)
        except (CaseError, OSError):
            return
        if seed is not None and seed != loaded.seed:
            raise FacadeError(
                "validation_failed", f"{case}: seed {seed} requested, the case runs seed {loaded.seed}", "TST-009"
            )
        written = loaded.controller_mode or "none"
        if mode is not None and mode != written:
            raise FacadeError(
                "validation_failed", f"{case}: mode {mode} requested, the case runs mode {written}", "TST-036"
            )

    def run_case(
        self,
        case: Path,
        design: Path | None = None,
        sets: Mapping[str, str] | None = None,
        out_dir: Path | None = None,
        dry: bool = False,
        seed: int | None = None,
        mode: str | None = None,
        listener: RunListener | None = None,
        subscriptions: Sequence[Subscription] = (),
    ) -> RunResultSummary:
        """One run through the runner, scored and archived under `out_dir` (the facade's runs folder by default).
        A run error is the summary's `error`, never an exception (FAC-014). With a listener and live wiring, rows
        stream as progress and decimated batches while the run goes (FAC-006, FAC-007)."""
        runner = _for_run(self._runner(design, [case]), [case])
        self._check_identity(case, runner.designs_root, seed, mode, runner.registry)
        live = self._services.live
        if listener is not None and live is not None:
            runner = replace(runner, driver=live_factory(live, listener, subscriptions))
        target = out_dir or self.runs_dir
        if not dry:
            _check_runs_folder(target)
        result = run_case(case, runner, sets, target, dry)
        if result.archive is not None:
            self._scores[result.archive.resolve()] = result.score.criteria
        return _summary(result, case.stem, dry)

    def run_suite(
        self,
        suite: Path,
        design: Path | None = None,
        sets: Mapping[str, str] | None = None,
        out_dir: Path | None = None,
        report_path: Path | None = None,
        baseline_path: Path | None = None,
    ) -> SuiteResultSummary:
        """Every case of the suite, the regression diff, `<out>/<name>_report.txt`, and on request the shareable
        Markdown report (SCO-012) and the summary as a baseline file, unless it makes none (`_next_baseline`)."""
        last: Baseline | None = None
        if baseline_path is not None:
            try:
                baseline_target_note(baseline_path)
                if baseline_path.exists():
                    last = load_baseline(baseline_path)
            except BaselineError as error:
                raise FacadeError("validation_failed", f"--write-baseline: {error}", "TST-027", "baseline") from error
            _check_baseline_name(suite)
        if report_path is not None and not report_path.parent.is_dir():
            message = f"--report: {report_path}: no such folder: {report_path.parent}"
            raise FacadeError("not_found", message, "SCO-012", "report")
        target = out_dir or self.runs_dir
        _check_runs_folder(target)
        cases = _suite_case_files(suite)
        runner = _for_run(self._runner(design, cases), cases)
        unbuilt: list[str] = []
        if baseline_path is not None:
            builder = _NotedBuilder(runner.builder)
            unbuilt = builder.failures
            runner = replace(runner, builder=builder)
        run = run_suite(suite, runner, sets, target)
        text = report_text(run.score)
        entries = _diff_entries(run.diff)
        diff_text: str | None = None
        if run.diff is not None:
            diff_text = _diff_text(entries)
        report = target / f"{run.score.name}_report.txt"
        markdown = report_markdown(run.score, run.diff)
        markdown_path: str | None = None
        errors = list(run.errors)
        written_report: str | None = None
        try:
            target.mkdir(parents=True, exist_ok=True)
            write_fresh(report, text)
            written_report = str(report)
        except OSError as error:
            errors.append(f"--out: {report}: {_reason(error)}")
        if report_path is not None:
            try:
                write_fresh(report_path, markdown)
                markdown_path = str(report_path)
            except OSError as error:
                errors.append(f"--report: {report_path}: {_reason(error)}")
        written_baseline: str | None = None
        if baseline_path is not None:
            baseline, refused = _next_baseline(run, runner, unbuilt, last)
            errors += refused
            if baseline is not None:
                try:
                    write_baseline(baseline_path, baseline)
                    written_baseline = str(baseline_path)
                except BaselineError as error:
                    raise FacadeError(
                        "validation_failed", f"--write-baseline: {error}", "TST-027", "baseline"
                    ) from error
                except OSError as error:
                    errors.append(f"--write-baseline: {baseline_path}: {_reason(error)}")
        for case_run in run.runs:
            if case_run.archive is not None:
                self._scores[case_run.archive.resolve()] = case_run.score.criteria
        suite_id = f"{run.score.name}-{len(self._suites) + 1}"
        summary = SuiteResultSummary(
            suite_id=suite_id,
            name=run.score.name,
            status=run.score.status,
            report_text=text,
            diff_text=diff_text,
            diff=entries,
            report_path=written_report,
            markdown_path=markdown_path,
            baseline_path=written_baseline,
            errors=errors,
            runs=[_summary(case_run, case_run.score.case_id) for case_run in run.runs],
        )
        self._suites[suite_id] = (summary, markdown)
        return summary

    def _suite(self, suite_id: str) -> tuple[SuiteResultSummary, str]:
        if suite_id not in self._suites:
            raise FacadeError("not_found", f"no suite result {suite_id!r}", "FAC-012", "suite_id")
        return self._suites[suite_id]

    def report(self, suite_id: str) -> ReportResult:
        """The pass/fail report of a suite this facade ran: text and shareable Markdown (FAC-012, SCO-012)."""
        summary, markdown = self._suite(suite_id)
        return ReportResult(suite_id=suite_id, text=summary.report_text, markdown=markdown)

    def diff(self, suite_id: str) -> DiffResult:
        """The regression diff of a suite this facade ran, in report order (FAC-012, SCO-010)."""
        summary, _ = self._suite(suite_id)
        return DiffResult(suite_id=suite_id, entries=summary.diff, text=summary.diff_text)

    # ----- replay ------------------------------------------------------

    def replay_open(self, archive: Path) -> ReplayHandle:
        """Opens a run archive through the archive reader alone (FAC-008, VIE-016); the handle is the run id."""
        reader = self._services.reader
        if reader is None:
            raise FacadeError("not_found", "no archive reader is wired into this build", "FAC-008")
        if not archive.is_file():
            raise FacadeError("not_found", f"{archive}: no such archive", "FAC-008", "archive")
        try:
            metadata, view = reader.open(archive)
        except (OSError, ValueError, KeyError) as error:
            raise FacadeError("not_found", f"{archive}: not a run archive: {error}", "FAC-008", "archive") from error
        times = list(view.times())
        try:
            cursor = ReplayCursor(times)
        except ReplayError as error:
            raise FacadeError("not_found", f"{archive}: {error}", "VIE-016", "archive") from error
        criteria = self._scores.get(archive.resolve(), ())
        self._replays[metadata.run_id] = _Replay(archive, metadata, view, cursor, criteria)
        report = metadata.report
        return ReplayHandle(
            run_id=metadata.run_id,
            case_id=metadata.case_id,
            design_name=metadata.design_name,
            design_version=metadata.design_version,
            seed=metadata.seed,
            controller_mode=metadata.controller_mode or "none",
            end_reason=report.reason,
            end_time=report.end_time,
            error=report.error,
            samples=len(times),
            t_first=times[0],
            t_last=times[-1],
        )

    def is_open(self, run_id: str) -> bool:
        return run_id in self._replays

    def _replay(self, run_id: str) -> _Replay:
        if run_id not in self._replays:
            raise FacadeError("not_found", f"no open replay {run_id!r}", "FAC-008", "run_id")
        return self._replays[run_id]

    def events(self, run_id: str) -> EventList:
        replay = self._replay(run_id)
        events = [
            EventEntry(t=event.time, source=event.source, kind=event.kind, detail=event.detail)
            for event in replay.view.events()
        ]
        return EventList(run_id=run_id, events=events)

    def timeline(self, run_id: str) -> TimelineResult:
        """Commands, faults, safety events and criterion failures at their simulated times (VIE-002); criterion
        failures for runs this facade scored."""
        replay = self._replay(run_id)
        entries = timeline(replay.view.events(), replay.criteria, replay.metadata.report.end_time)
        return TimelineResult(
            run_id=run_id,
            entries=[
                TimelineEntryResult(t=entry.t, category=entry.category, label=entry.label, source=entry.source)
                for entry in entries
            ],
        )

    def series(self, run_id: str, names: Sequence[str], t_start: float, t_end: float, points: int) -> SeriesWindow:
        """Recorded series decimated to at most `points` samples over [t_start, t_end] (FAC-007, FAC-018)."""
        replay = self._replay(run_id)
        if len(names) == 0 or len(set(names)) != len(names):
            raise FacadeError("validation_failed", "series names must be one or more and distinct", "FAC-018")
        if points < 1 or not t_start < t_end:
            raise FacadeError("validation_failed", "need points >= 1 and t_start < t_end", "FAC-018")
        times = list(replay.view.times())
        kept = decimate(times, t_start, t_end, points)
        units: list[str] = []
        columns: list[list[float]] = []
        for name in names:
            try:
                recorded = replay.view.series(name)
            except KeyError as error:
                raise FacadeError("not_found", f"no series {name!r} in run {run_id}", "FAC-011", "series") from error
            units.append(recorded.unit)
            columns.append([float(recorded.values[index]) for index in kept])
        return SeriesWindow(
            run_id=run_id, series=list(names), units=units, times=[times[index] for index in kept], values=columns
        )

    def value_at(self, run_id: str, ref: str, t: float) -> ValueAt:
        """A body (`pose:`), joint (`joint:`), pin or signal (`signal:`) value at the latest recorded time at or
        before t (FAC-011)."""
        replay = self._replay(run_id)
        times = list(replay.view.times())
        index = max(bisect.bisect_right(times, t) - 1, 0)
        try:
            recorded = replay.view.series(ref)
        except KeyError as error:
            raise FacadeError("not_found", f"no series {ref!r} in run {run_id}", "FAC-011", "ref") from error
        return ValueAt(run_id=run_id, ref=ref, t=times[index], value=float(recorded.values[index]), unit=recorded.unit)

    def probe(self, run_id: str, kind: ProbeKind, name: str) -> ProbeResult:
        """VIE-003 to VIE-006, computed in `mechsim.viewer` (VIE-014)."""
        replay = self._replay(run_id)
        try:
            found = probe(replay.view, kind, name)
        except ProbeError as error:
            raise FacadeError("not_found", str(error.args[0]), "FAC-011", "name") from error
        return ProbeResult(
            run_id=run_id,
            kind=kind,
            name=name,
            times=list(found.times),
            columns=[
                ProbeColumnResult(name=column.name, unit=column.unit, values=list(column.values))
                for column in found.columns
            ],
        )

    def member_stress(self, run_id: str) -> MemberStressResult:
        """VIE-010 overlay, computed in `mechsim.viewer` from the recorded end-loads and the archived member list."""
        replay = self._replay(run_id)
        try:
            found = member_stress(replay.view, replay.metadata.members)
        except OverlayError as error:
            raise FacadeError("not_found", f"run {run_id}: {error.args[0]}", "VIE-010", "run_id") from error
        return MemberStressResult(
            run_id=run_id,
            unit=STRESS_UNIT,
            times=[float(t) for t in replay.view.times()],
            members=[
                MemberStressEntry(
                    member=entry.member,
                    area=entry.area,
                    second_moment_y=entry.second_moment_y,
                    second_moment_z=entry.second_moment_z,
                    fibre_y=entry.fibre_y,
                    fibre_z=entry.fibre_z,
                    start=list(entry.start),
                    end=list(entry.end),
                )
                for entry in found
            ],
        )

    def integrity_results(self, run_id: str) -> IntegrityResultsResult:
        """FAC-013: the per-member table archived with the run; `not_found` when the run carries none."""
        replay = self._replay(run_id)
        results = replay.metadata.integrity
        if results is None:
            raise FacadeError("not_found", f"run {run_id}: no integrity results", "FAC-013", "run_id")
        records = flagged(tuple(replay.view.validity))
        return IntegrityResultsResult(
            run_id=run_id,
            members=[
                IntegrityMemberResult(
                    member=entry.member,
                    peak_stress=_evaluated_value(entry.peak_stress),
                    peak_stress_evaluated=not math.isnan(entry.peak_stress),
                    peak_stress_time=entry.peak_stress_time,
                    deflection=_evaluated_value(entry.deflection),
                    deflection_evaluated=not math.isnan(entry.deflection),
                    deflection_time=entry.deflection_time,
                    safety_factor=_evaluated_value(entry.safety_factor),
                    safety_factor_evaluated=not math.isnan(entry.safety_factor),
                    safety_factor_time=entry.safety_factor_time,
                    flags=list(entry.flags),
                    state=_state(entry.member, records),
                    not_valid_from=_since(entry.member, records),
                )
                for entry in results.members
            ],
        )

    def load_case(self, run_id: str, file_format: str) -> LoadCaseResult:
        """FAC-013, INT-032, INT-033: the load case exactly as `export.write_beside` writes it beside the archive: the
        design blob hash from the run's metadata, the case's evaluation start (the first recorded sample at or after
        its `integrity.evaluate_from`, the integrity report's first sample), the archived design file's joints (every
        recorded joint, with the export's note, when the archive records none), and the member ends less the members
        the archived table flags `end_loads_not_evaluated`; the text ends with a newline as the files do."""
        if file_format not in ("csv", "json"):
            raise FacadeError("invalid_message", f"unknown load-case format {file_format!r}", "FAC-013", "format")
        replay = self._replay(run_id)
        metadata = replay.metadata
        members = metadata.members
        if metadata.integrity is not None:
            rigid = {row.member for row in metadata.integrity.members if LOADS_NOT_EVALUATED in row.flags}
            members = tuple(member for member in members if member.name not in rigid)
        try:
            joints = design_joints(replay.archive)
            found = load_case(
                replay.view,
                members,
                metadata.design_name,
                metadata.design_version,
                metadata.run_id,
                design_blob=metadata.design_hash,
                evaluate_from=self._evaluation_start(replay),
                joints=joints,
            )
        except IntegrityError as error:
            raise FacadeError("not_found", f"run {run_id}: {error.args[0]}", "FAC-013", "run_id") from error
        text = found.to_json()
        if file_format == "csv":
            text = found.to_csv()
        if not text.endswith("\n"):
            text += "\n"
        return LoadCaseResult(run_id=run_id, format=file_format, design_version=metadata.design_version, text=text)

    def _evaluation_start(self, replay: _Replay) -> float | None:
        """The first recorded sample at or after the archived case's `integrity.evaluate_from` (0 when the case has no
        integrity section, and for an archive that is not HDF5, which records no case; an HDF5 archive recording no
        case file is `not_found`, never a guessed start); a start past the last sample is passed on as it is, for
        the export to refuse; None for an empty recording."""
        times = list(replay.view.times())
        if len(times) == 0:
            return None
        start = 0.0
        if h5py.is_hdf5(replay.archive):
            start = self._archived_case_start(replay)
        index = bisect.bisect_left(times, start)
        if index >= len(times):
            return start
        return float(times[index])

    def _archived_case_start(self, replay: _Replay) -> float:
        run_id = replay.metadata.run_id
        try:
            with RunArchive(replay.archive) as stored:
                text = stored.identity.test_case_file
        except (OSError, ValueError, KeyError, RecordError) as error:
            raise FacadeError("not_found", f"run {run_id}: {replay.archive}: {error}", "FAC-013", "run_id") from error
        if len(text) == 0:
            raise FacadeError(
                "not_found",
                f"run {run_id}: {replay.archive} records no test case file, so its evaluation start is unknown",
                "FAC-013",
                "run_id",
            )
        try:
            case = Case.model_validate(yaml_loader().load(text.decode("utf-8")))
            if case.integrity is None:
                return 0.0
            return case.integrity.start_seconds()
        except (ValidationError, ValueError, TypeError) as error:
            reason = str(error)
            if isinstance(error, ValidationError):
                reason = "; ".join(format_errors(error))
            raise FacadeError(
                "not_found", f"run {run_id}: the archived test case does not load: {reason}", "FAC-013", "run_id"
            ) from error

    def swing_angle(self, run_id: str, load: str, attachment: str) -> SwingAngleResult:
        """VIE-011 overlay: the load body's swing from the vertical (the archived design's gravity) through the
        attachment body's origin, or through the world origin for `world`."""
        replay = self._replay(run_id)
        try:
            with RunArchive(replay.archive) as archive:
                design_file = archive.identity.design_file
        except (OSError, ValueError, KeyError) as error:
            raise FacadeError(
                "not_found", f"run {run_id}: cannot read the design from the archive: {error}", "VIE-011", "run_id"
            ) from error
        try:
            found = swing_angle(replay.view, load, attachment, down=down_from_design(design_file))
        except OverlayError as error:
            raise FacadeError("not_found", f"run {run_id}: {error.args[0]}", "VIE-011", "load") from error
        return SwingAngleResult(
            run_id=run_id,
            load=load,
            attachment=attachment,
            unit=ANGLE_UNIT,
            times=[float(t) for t in replay.view.times()],
            values=list(found.values),
        )

    def geometry(self, run_id: str) -> GeometryResult:
        """Body geometry from the design file the archive carries (VIE-015); reads only (VIE-017)."""
        replay = self._replay(run_id)
        design_file = b""
        try:
            with RunArchive(replay.archive) as archive:
                design_file = archive.identity.design_file
        except (OSError, ValueError, KeyError):
            design_file = b""
        try:
            bodies = body_geometry(design_file)
        except DesignError as error:
            raise FacadeError("not_found", f"run {run_id}: {error}", "VIE-015", "run_id") from error
        plain: list[dict[str, JsonValue]] = []
        for body in bodies:
            plain.append(
                {
                    "body": body.body,
                    "kind": body.kind,
                    "file": body.file,
                    "shapes": [
                        {
                            "shape": shape.shape,
                            "position": _plain(shape.position),
                            "orientation": _plain(shape.orientation),
                            "sizes": _plain(shape.sizes),
                        }
                        for shape in body.shapes
                    ],
                }
            )
        return GeometryResult(run_id=run_id, bodies=plain)

    def _cursor(self, run_id: str, action: str, value: Any) -> CursorResult:
        replay = self._replay(run_id)
        try:
            if action == "scrub":
                state = replay.cursor.scrub(value)
            elif action == "pause":
                state = replay.cursor.pause(value)
            elif action == "advance":
                state = replay.cursor.advance(value)
            else:
                state = replay.cursor.step(value)
        except ReplayError as error:
            raise FacadeError("validation_failed", str(error), "VIE-007", "t") from error
        return CursorResult(run_id=run_id, index=state.index, t=state.t, paused=state.paused, samples=state.samples)

    def scrub(self, run_id: str, t: float) -> CursorResult:
        return self._cursor(run_id, "scrub", t)

    def pause(self, run_id: str, paused: bool) -> CursorResult:
        return self._cursor(run_id, "pause", paused)

    def step(self, run_id: str, direction: Literal["forward", "backward"]) -> CursorResult:
        return self._cursor(run_id, "step", direction)

    def advance(self, run_id: str, dt: float) -> CursorResult:
        return self._cursor(run_id, "advance", dt)
