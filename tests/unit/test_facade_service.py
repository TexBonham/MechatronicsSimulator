"""The in-process facade (FAC-001, FAC-006 to FAC-012, FAC-014, FAC-015, FAC-017, FAC-018; TST-034)."""

from __future__ import annotations

import ast
import hashlib
import json
import math
import ntpath
import re
from collections.abc import Callable, Sequence
from dataclasses import replace
from fractions import Fraction
from pathlib import Path, PureWindowsPath
from typing import Any

import pytest

from mechsim.facade.decimate import bucket_select, decimate
from mechsim.facade.files import confine
from mechsim.facade.live import Batch, LiveDriver, Subscription
from mechsim.facade.service import DiffEntry, Facade, FacadeError, FacadeServices
from mechsim.record.archive import write_archive
from mechsim.record.layout import PINS, Recording
from mechsim.record.stream import Recorder
from mechsim.record.tick import TickRecord
from mechsim.testing.driver import EndSpec, MemberSection, RunConfig, RunMetadata, RunReport, Series
from mechsim.testing.runner import Services
from tests.unit.test_record_support import finished, identity, synthetic_rows
from tests.unit.test_runner_fakes import (
    MACHINE_CASE,
    FakeArchiver,
    FakeArchiveReader,
    FakeBuilder,
    InMemoryFakeDriver,
    Row,
    recording_from,
    unrun_baseline,
    write_case,
    write_designs,
)

ROOT = Path(__file__).resolve().parents[2]
ANGLE = "joint:pivot.position"
SETS = {"link_mass": "1 kg"}


def fake_services(tmp_path: Path, error_tick: int | None = None) -> FacadeServices:
    designs = write_designs(tmp_path)

    def driver() -> InMemoryFakeDriver:
        return InMemoryFakeDriver(
            lambda n, t: Row({ANGLE: 0.05 + n, "signal:mcu.pa0": 3.3}),
            {ANGLE: "rad", "signal:mcu.pa0": "V"},
            {"homed": False},
            error_tick=error_tick,
        )

    runner = Services(driver, FakeBuilder(), FakeArchiver(), designs)
    return FacadeServices(runner, FakeArchiveReader(), designs, files_root=tmp_path)


def run_machine(tmp_path: Path, error_tick: int | None = None) -> tuple[Facade, Any]:
    facade = Facade(fake_services(tmp_path, error_tick))
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    return facade, facade.run_case(case, sets=SETS, out_dir=tmp_path / "runs")


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


# ===== Clients reach the simulator only through the facade =============


def _imported_modules(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            names.add(node.module)
    return names


@pytest.mark.req("FAC-001", "TST-034")
def test_the_cli_and_web_clients_import_no_runner_recorder_or_scoring() -> None:
    clients = [ROOT / "mechsim" / "cli.py", *sorted((ROOT / "web").rglob("*.py"))]
    forbidden = ("mechsim.testing", "mechsim.record", "mechsim.scoring")
    for client in clients:
        for module in _imported_modules(client):
            assert not module.startswith(forbidden), f"{client} imports {module}"
    mechsim_modules = {m for m in _imported_modules(ROOT / "mechsim" / "cli.py") if m.startswith("mechsim")}
    assert mechsim_modules == {"mechsim.facade.files", "mechsim.facade.server", "mechsim.facade.service"}


@pytest.mark.req("FAC-009")
def test_the_facade_is_python_in_mechsim_facade_and_runs_on_the_core_binding() -> None:
    from mechsim.facade.core_wiring import CoreLiveWiring
    from mechsim.facade.service import default_services
    from mechsim.testing.core_driver import CoreDriver

    # FAC-009: the facade service is Python in mechsim/facade/ and runs on the core binding: its default runner makes
    # a CoreDriver, which drives the pybind11 extension.
    services = default_services()
    assert Facade.__module__ == "mechsim.facade.service"
    assert services.runner is not None
    assert isinstance(services.runner.driver(), CoreDriver)
    assert isinstance(services.live, CoreLiveWiring)
    assert "mechsim._core" in CoreDriver.run.__globals__["core"].__name__


# ===== validate, run, suite, replay (FAC-010) ===========================


@pytest.mark.req("FAC-010")
def test_validate_reports_each_file_and_a_missing_path_is_not_found(tmp_path: Path) -> None:
    facade = Facade(fake_services(tmp_path))
    result = facade.validate(ROOT / "designs" / "pendulum")
    assert [(Path(f.path).name, f.kind, f.errors) for f in result.files] == [("design.yaml", "design", [])]
    with pytest.raises(FacadeError) as raised:
        facade.validate(tmp_path / "missing")
    assert (raised.value.code, raised.value.message) == ("not_found", f"{tmp_path / 'missing'}: no such file or folder")


def _outside(tmp_path: Path, name: str = "pendulum") -> tuple[Path, Path]:
    """A copy of the pendulum and one of its cases outside the repository, the design under `name`."""
    design = tmp_path / "mine" / name / "design.yaml"
    design.parent.mkdir(parents=True)
    text = (ROOT / "designs" / "pendulum" / "design.yaml").read_text(encoding="utf-8")
    design.write_text(text.replace("name: pendulum\n", f"name: {name}\n", 1), encoding="utf-8")
    case = tmp_path / "cases" / "P1.yaml"
    case.parent.mkdir()
    text = (ROOT / "test_cases" / "pendulum" / "P1_period.yaml").read_text(encoding="utf-8")
    case.write_text(re.sub(r"name: pendulum\b", f"name: {name}", text, count=1), encoding="utf-8")
    return design, case


@pytest.mark.req("FAC-010", "DES-058")
def test_validate_takes_the_design_of_a_case_outside_the_designs_folder(tmp_path: Path) -> None:
    """Every case among the paths is checked against the design given, and a file that is no case is not."""
    design, case = _outside(tmp_path, "swing")
    facade = Facade(replace(fake_services(tmp_path), runner=None))
    assert "no design file" in facade.validate(case).files[0].errors[0]
    assert [(f.kind, f.errors) for f in facade.validate(case, design).files] == [("case", [])]
    (case.parent / "design.yaml").write_text(design.read_text(encoding="utf-8"), encoding="utf-8")
    (case.parent / "broken.yaml").write_text("design: {name: [\n", encoding="utf-8")
    found = {Path(f.path).name: (f.kind, len(f.errors)) for f in facade.validate(case.parent, design).files}
    assert found == {"P1.yaml": ("case", 0), "design.yaml": ("design", 0), "broken.yaml": (None, 1)}


@pytest.mark.req("FAC-010", "DES-058")
def test_a_case_whose_design_is_not_in_the_designs_folder_is_told_of_the_design_option(tmp_path: Path) -> None:
    _, case = _outside(tmp_path, "swing")
    facade = Facade(fake_services(tmp_path))
    (line,) = facade.validate(case).files[0].errors
    assert line.startswith(f"{case}: design.name: no design file ")
    assert line.endswith(": if the design lies elsewhere, add `--design <folder>/<name>/design.yaml`")
    text = case.read_text(encoding="utf-8").replace("name: swing", "name: pendulum").replace("0.1.0", "9.9.9", 1)
    case.write_text(text, encoding="utf-8")
    (line,) = facade.validate(case).files[0].errors
    assert "--design" not in line


@pytest.mark.req("FAC-010", "DES-058", "INT-038")
def test_the_cases_of_a_folder_have_each_design_checked_and_built_once(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Once per design as a case leaves it: the gantry in three cases of one temperature and one of another, and the
    lines of a design that fails are told of each case."""
    from mechsim.facade import files
    from mechsim.facade.service import default_services

    text = (ROOT / "test_cases" / "gantry" / "G3.yaml").read_text(encoding="utf-8")
    text = re.sub(r"^baseline: .*\n", "", text, flags=re.MULTILINE)
    folder = tmp_path / "cases"
    folder.mkdir()
    for index in range(1, 4):
        (folder / f"G{index}.yaml").write_text(text.replace("id: G3", f"id: G{index}"), encoding="utf-8")
    (folder / "G4.yaml").write_text(
        text.replace("id: G3", "id: G4") + "parameters: {ambient_temperature: 300 K}\n", encoding="utf-8"
    )
    checked: list[str] = []
    built: list[str] = []

    def check(design: Any, registry: Any) -> list[str]:
        checked.append(design.name)
        return said

    def builder(design: Any, adapter: str) -> Any:
        built.append(adapter)
        return services.runner.builder(design, adapter)

    said: list[str] = []
    services: Any = default_services()
    monkeypatch.setattr(files, "design_problems", check)
    facade = Facade(replace(services, runner=replace(services.runner, builder=builder)))
    assert [file.errors for file in facade.validate(folder).files] == [[], [], [], []]
    assert (len(checked), len(built)) == (2, 2)
    said = ["arm: a line"]
    found = facade.validate(folder).files
    assert [file.errors for file in found] == [[f"{file.path}: design 'gantry': arm: a line"] for file in found]
    assert (len(checked), len(built)) == (5, 2), "the design as its file has it once more, to tell whose the line is"


@pytest.mark.req("FAC-010")
def test_validate_refuses_a_case_of_another_design_and_says_both_names(tmp_path: Path) -> None:
    design, case = _outside(tmp_path, "swing")
    other = ROOT / "designs" / "pendulum" / "design.yaml"
    files = Facade(fake_services(tmp_path)).validate(case, other).files
    assert [f.kind for f in files] == ["case"]
    assert len(files[0].errors) == 1
    assert (
        files[0]
        .errors[0]
        .startswith(f"{case}: design.name: the case is for design 'swing', --design names 'pendulum' ({other})")
    )
    assert design.is_file()


@pytest.mark.req("FAC-010")
def test_a_run_and_a_suite_refuse_a_case_of_another_design(tmp_path: Path) -> None:
    """The case names 'swing', the design given is the pendulum in a folder beside swing's: a run opens the design its
    case names, and would take that one without a word."""
    design, case = _outside(tmp_path, "swing")
    other = design.parent.parent / "pendulum" / "design.yaml"
    other.parent.mkdir()
    other.write_text((ROOT / "designs" / "pendulum" / "design.yaml").read_text(encoding="utf-8"), encoding="utf-8")
    facade = Facade(fake_services(tmp_path))
    said = f"{case}: design.name: the case is for design 'swing', --design names 'pendulum' ({other})"
    calls = {
        "run": lambda: facade.run_case(case, other, out_dir=tmp_path / "runs"),
        "suite": lambda: facade.run_suite(case.parent, other, out_dir=tmp_path / "runs"),
        "id": lambda: facade.run_id_of(case, other),
    }
    for name, call in calls.items():
        with pytest.raises(FacadeError) as raised:
            call()
        assert (raised.value.code, raised.value.field) == ("validation_failed", "case"), name
        assert raised.value.message.startswith(said), name
    assert not (tmp_path / "runs").exists() or list((tmp_path / "runs").iterdir()) == []
    assert facade.run_id_of(case, design).startswith("P1-seed")


@pytest.mark.req("FAC-010")
@pytest.mark.parametrize("wrong", ["missing", "folder", "other_name"])
def test_validate_refuses_a_design_argument_that_is_no_design_file(tmp_path: Path, wrong: str) -> None:
    design, case = _outside(tmp_path, "swing")
    given = {
        "missing": design.parent.parent / "none" / "design.yaml",
        "folder": design.parent,
        "other_name": design.rename(design.parent / "machine.yaml"),
    }[wrong]
    with pytest.raises(FacadeError) as raised:
        Facade(fake_services(tmp_path)).validate(case, given)
    assert (raised.value.code, raised.value.field) == ("not_found", "design")
    assert str(given) in raised.value.message


@pytest.mark.req("DES-058")
def test_a_case_is_checked_for_what_a_run_refuses_in_its_design(tmp_path: Path) -> None:
    """The design's problem is the case's error, with the design's name; a value the case closes with something the
    design does not have is one too; a value left to `--set` is none."""
    designs = tmp_path / "designs"
    text = (ROOT / "designs" / "arm" / "design.yaml").read_text(encoding="utf-8")
    (designs / "arm").mkdir(parents=True)
    path = designs / "arm" / "design.yaml"
    path.write_text(text.replace("  path: firmware\n", "  path: myfw\n", 1), encoding="utf-8")
    case = next(iter(sorted((ROOT / "test_cases" / "arm").glob("A*.yaml"))))
    facade = Facade(replace(fake_services(tmp_path), runner=None, designs_root=designs))
    errors = facade.validate(case).files[0].errors
    assert len(errors) == 1
    assert errors[0].startswith(f"{case}: design 'arm': firmware.path: 'myfw' is no folder")
    opened = text.replace("      supply: logic_psu\n", "      supply: ${logic_supply}\n", 1)
    declared = "open_parameters:\n  - {name: logic_supply, dimension: choice, owed_by: owner, note: test%s}\nbodies:\n"
    for default, expected in (("", 0), (", default: logic_psu", 0), (", default: other_psu", 1)):
        path.write_text(opened.replace("bodies:\n", declared % default, 1), encoding="utf-8")
        errors = facade.validate(case).files[0].errors
        assert len(errors) == expected, errors
        assert all("its values do not fit the design" in line and "'other_psu'" in line for line in errors)


@pytest.mark.req("FAC-017", "DES-058")
def test_a_design_a_run_would_refuse_can_still_be_written(tmp_path: Path) -> None:
    """A write is checked against the schema alone: a design is saved while it is being made."""
    facade = Facade(fake_services(tmp_path))
    text = (ROOT / "designs" / "arm" / "design.yaml").read_text(encoding="utf-8")
    text = text.replace("  path: firmware\n", "  path: myfw\n", 1)
    (tmp_path / "designs" / "arm").mkdir(parents=True)
    facade.write_file(Path("designs/arm/design.yaml"), text)
    written = tmp_path / "designs" / "arm" / "design.yaml"
    assert written.read_text(encoding="utf-8") == text
    assert "'myfw' is no folder" in facade.validate(written).files[0].errors[0]


@pytest.mark.req("FAC-010")
def test_list_designs_names_each_design_folder_with_its_version(tmp_path: Path) -> None:
    facade = Facade(fake_services(tmp_path))
    listed = facade.list_designs()
    assert [(d.name, d.version, d.errors) for d in listed.designs] == [
        ("machine", "0.1.0", []),
        ("pendulum", "0.1.0", []),
    ]


@pytest.mark.req("FAC-010")
def test_run_case_returns_the_scored_summary_and_archive(tmp_path: Path) -> None:
    _, summary = run_machine(tmp_path)
    assert (summary.run_id, summary.case_id, summary.status, summary.end_reason) == (
        "M1-seed7",
        "M1",
        "fail",
        "end_time",
    )
    assert summary.archive == str(tmp_path / "runs" / "M1-seed7.h5")
    assert summary.report_text.startswith("Suite M1 (machine 0.1.0): FAIL\n")
    assert summary.error is None
    assert summary.dry is None


@pytest.mark.req("FAC-010")
def test_dry_run_returns_the_schedule_and_no_archive(tmp_path: Path) -> None:
    facade = Facade(fake_services(tmp_path))
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    summary = facade.run_case(case, sets=SETS, out_dir=tmp_path / "runs", dry=True)
    assert summary.dry is not None
    assert (summary.dry.base_rate, summary.dry.commands, summary.dry.faults) == ("1000", 2, 0)
    assert summary.archive is None


@pytest.mark.req("FAC-010")
def test_run_without_a_driver_or_with_a_wrong_design_file_is_refused(tmp_path: Path) -> None:
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    with pytest.raises(FacadeError) as raised:
        Facade(FacadeServices()).run_case(case)
    assert raised.value.message == "no simulation driver is wired into this build"
    with pytest.raises(FacadeError) as raised:
        Facade(fake_services(tmp_path)).run_case(case, design=case)
    assert (raised.value.field, raised.value.message) == ("design", f"{case}: not a <designs>/<name>/design.yaml file")


@pytest.mark.req("FAC-010")
def test_a_requested_seed_or_mode_must_be_the_cases_own(tmp_path: Path) -> None:
    facade = Facade(fake_services(tmp_path))
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    with pytest.raises(FacadeError) as raised:
        facade.run_case(case, sets=SETS, seed=8)
    assert raised.value.code == "validation_failed"
    with pytest.raises(FacadeError) as raised:
        facade.run_case(case, sets=SETS, mode="emulated")
    assert "mode emulated requested, the case runs mode native" in raised.value.message
    assert facade.run_id_of(case) == "M1-seed7"


@pytest.mark.req("TST-040", "FAC-010")
def test_run_id_of_follows_the_adapter_identity_rule(tmp_path: Path) -> None:
    facade = Facade(fake_services(tmp_path))
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    assert facade.run_id_of(case) == "M1-seed7"
    assert facade.run_id_of(case, sets={"physics.adapter": "native"}) == "M1-seed7"
    assert facade.run_id_of(case, sets={"other": "1"}) == "M1-seed7"
    with pytest.raises(FacadeError) as raised:
        facade.run_id_of(case, sets={"physics.adapter": "bullet"})
    assert raised.value.code == "validation_failed"
    with pytest.raises(FacadeError, match="the MuJoCo bridge was retired") as retired:
        facade.run_id_of(case, sets={"physics.adapter": "mujoco"})
    assert retired.value.code == "validation_failed"
    bridge = write_case(tmp_path / "bridge", MACHINE_CASE + "physics:\n  adapter: mujoco\n")
    with pytest.raises(FacadeError, match="the MuJoCo bridge was retired"):
        facade.run_id_of(bridge)
    assert raised.value.field == "physics.adapter"
    assert "bullet" in raised.value.message


class _StopError(Exception):
    pass


class _RecordingFacade(Facade):
    """The real run id rule; `run_case` records what the server passes and stops before running."""

    def __init__(self, services: FacadeServices) -> None:
        super().__init__(services)
        self.ids: list[str] = []
        self.sets: list[Any] = []

    def run_id_of(self, case: Path, design: Path | None = None, sets: Any = None) -> str:
        run_id = super().run_id_of(case, design, sets)
        self.ids.append(run_id)
        return run_id

    def run_case(self, case: Path, design: Path | None = None, sets: Any = None, *args: Any, **kwargs: Any) -> Any:
        self.sets.append(sets)
        raise _StopError


def _server_run(tmp_path: Path, payload: dict[str, Any]) -> _RecordingFacade:
    import asyncio

    from mechsim.facade.protocol import RunCasePayload
    from mechsim.facade.server import FacadeServer, _Connection

    facade = _RecordingFacade(fake_services(tmp_path))
    server = FacadeServer(facade, "token")
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    body = {"design": str(tmp_path / "designs" / "machine" / "design.yaml"), "test_case": str(case), "seed": 7}
    request = RunCasePayload.model_validate({**body, "mode": "none", **payload})

    async def run() -> None:
        connection = _Connection(None, asyncio.Queue())  # type: ignore[arg-type]
        with pytest.raises(_StopError):
            await server._run_case(connection, "r1", request)

    asyncio.run(run())
    return facade


@pytest.mark.req("TST-040", "FAC-005")
def test_the_run_request_sets_reach_the_run_id_through_the_server(tmp_path: Path) -> None:
    native = _server_run(tmp_path / "native", {"sets": {"physics.adapter": "native"}})
    assert native.ids == ["M1-seed7"]
    assert native.sets == [{"physics.adapter": "native"}]
    default = _server_run(tmp_path / "default", {})
    assert default.ids == ["M1-seed7"]
    assert default.sets == [None]


@pytest.mark.req("FAC-010", "FAC-012")
def test_suite_report_and_diff_are_served_by_suite_id(tmp_path: Path) -> None:
    facade = Facade(fake_services(tmp_path))
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE + "baseline: baseline.yaml\n")
    (suite / "baseline.yaml").write_text(unrun_baseline("demo", ["M1"]), encoding="utf-8")
    markdown = tmp_path / "report.md"
    summary = facade.run_suite(suite, sets=SETS, out_dir=tmp_path / "runs", report_path=markdown)
    assert (summary.name, summary.status, summary.errors) == ("demo", "fail", [])
    assert Path(summary.report_path).read_text(encoding="utf-8") == summary.report_text
    report = facade.report(summary.suite_id)
    assert report.markdown == markdown.read_text(encoding="utf-8")
    assert report.text == summary.report_text
    diff = facade.diff(summary.suite_id)
    assert [(e.section, e.case, e.criterion, e.old, e.new) for e in diff.entries] == [
        ("unchanged", "M1", "final_angle", "not_run", "fail")
    ]
    assert [(e.files, e.values) for e in diff.entries] == [(None, None)]
    # A client of before the two fields were builds and reads an entry without them.
    assert DiffEntry(section="added", case="M1", criterion="a", old=None, new="pass").values is None
    assert diff.text == "Regression diff against the baseline:\n  unchanged: M1/final_angle (not_run -> fail)\n"
    with pytest.raises(FacadeError) as raised:
        facade.report("nope")
    assert raised.value.code == "not_found"


# ===== Run errors (FAC-014) =============================================


@pytest.mark.req("FAC-014")
def test_a_run_error_is_a_structured_report_not_an_exception(tmp_path: Path) -> None:
    _, summary = run_machine(tmp_path, error_tick=4)
    assert summary.status == "error"
    assert summary.error is not None
    assert (summary.error.party, summary.error.cause, summary.error.requirement_id) == (
        "physics",
        "solver did not converge",
        "INV-007",
    )
    assert summary.error.t == pytest.approx(0.004, abs=0.0)


@pytest.mark.req("FAC-014")
def test_a_case_stopped_before_t0_reports_the_runner_and_its_reason(tmp_path: Path) -> None:
    facade = Facade(fake_services(tmp_path))
    case = write_case(tmp_path / "cases", MACHINE_CASE.replace("version: 0.1.0", "version: 9.9.9"))
    summary = facade.run_case(case, sets=SETS, out_dir=tmp_path / "runs")
    assert summary.status == "error"
    assert summary.run_id is None
    assert summary.error is not None
    assert (summary.error.party, summary.error.t, summary.error.requirement_id) == ("runner", 0.0, "INV-007")
    assert "9.9.9" in summary.error.cause


# ===== Replay: series, events, values (FAC-008, FAC-011) ================


@pytest.mark.req("FAC-008", "FAC-011")
def test_replay_reads_the_archive_series_events_and_values(tmp_path: Path) -> None:
    facade, summary = run_machine(tmp_path)
    handle = facade.replay_open(Path(summary.archive))
    assert (handle.run_id, handle.samples, handle.t_first, handle.t_last) == ("M1-seed7", 11, 0.0, 0.01)
    events = facade.events(handle.run_id).events
    assert [(e.t, e.kind, e.detail) for e in events] == [
        (0.002, "operator_message", "home"),
        (0.003, "operator_message", "target"),
    ]
    value = facade.value_at(handle.run_id, ANGLE, 0.0035)
    assert (value.t, value.value, value.unit) == (0.003, 3.05, "rad")
    assert facade.value_at(handle.run_id, "signal:mcu.pa0", 0.0).value == 3.3
    with pytest.raises(FacadeError) as raised:
        facade.value_at(handle.run_id, "joint:nothing.position", 0.0)
    assert raised.value.code == "not_found"


@pytest.mark.req("FAC-008")
@pytest.mark.req("VIE-009")
def test_list_runs_names_archives_and_open_replays_and_advance_moves_a_playing_cursor(tmp_path: Path) -> None:
    """Ruling 22: `list_runs` lists `<runs_dir>/*.h5` by run id, marking the open replays; `advance` moves the cursor
    only while playing."""
    facade, summary = run_machine(tmp_path)
    facade.runs_dir = Path(summary.archive).parent
    listed = facade.list_runs().runs
    assert [(entry.run_id, entry.open) for entry in listed] == [("M1-seed7", False)]
    assert listed[0].archive == summary.archive
    handle = facade.replay_open(Path(summary.archive))
    assert [(entry.run_id, entry.open) for entry in facade.list_runs().runs] == [("M1-seed7", True)]
    held = facade.advance(handle.run_id, 0.002)
    assert (held.index, held.paused) == (0, True)
    facade.pause(handle.run_id, False)
    moved = facade.advance(handle.run_id, 0.002)
    assert (moved.index, moved.t) == (2, pytest.approx(0.002, abs=1e-12))
    with pytest.raises(FacadeError) as raised:
        facade.advance("nothing", 0.001)
    assert raised.value.code == "not_found"
    facade.runs_dir = tmp_path / "absent"
    facade._replays.clear()
    assert facade.list_runs().runs == []


@pytest.mark.req("FAC-008")
def test_replay_needs_a_reader_and_an_archive(tmp_path: Path) -> None:
    with pytest.raises(FacadeError) as raised:
        Facade(FacadeServices()).replay_open(tmp_path / "a.h5")
    assert raised.value.message == "no archive reader is wired into this build"
    with pytest.raises(FacadeError) as raised:
        Facade(fake_services(tmp_path / "one")).replay_open(tmp_path / "a.h5")
    assert raised.value.message == f"{tmp_path / 'a.h5'}: no such archive"
    with pytest.raises(FacadeError) as raised:
        Facade(fake_services(tmp_path / "two")).events("M1-seed7")
    assert raised.value.code == "not_found"


@pytest.mark.req("FAC-007", "FAC-011", "FAC-018")
def test_series_are_decimated_in_the_service_and_the_archive_is_untouched(tmp_path: Path) -> None:
    facade, summary = run_machine(tmp_path)
    archive = Path(summary.archive)
    before = digest(archive)
    facade.replay_open(archive)
    # Samples at t_i = i ms, i = 0..10. Window [0, 0.01] in 3 buckets of 10/3 ms: centres 1.667, 5, 8.333 ms; nearest
    # samples 2, 5 and 8 ms. The angle row script is 0.05 + i.
    window = facade.series("M1-seed7", [ANGLE], 0.0, 0.01, 3)
    assert window.times == [0.002, 0.005, 0.008]
    assert window.values == [[2.05, 5.05, 8.05]]
    assert window.units == ["rad"]
    everything = facade.series("M1-seed7", [ANGLE, "signal:mcu.pa0"], 0.0, 0.01, 11)
    assert len(everything.times) == 11
    assert everything.values[1] == [3.3] * 11
    assert digest(archive) == before
    for names, start, end, points in (([ANGLE, ANGLE], 0.0, 0.01, 3), ([ANGLE], 0.01, 0.0, 3), ([ANGLE], 0.0, 0.01, 0)):
        with pytest.raises(FacadeError) as raised:
            facade.series("M1-seed7", names, start, end, points)
        assert (raised.value.code, raised.value.requirement_id) == ("validation_failed", "FAC-018")


# ===== Decimation rule (FAC-007, FAC-018) ===============================


@pytest.mark.req("FAC-007", "FAC-018")
def test_decimation_keeps_every_sample_when_points_cover_the_window() -> None:
    times = [0.0, 1.0, 2.0, 3.0, 4.0]
    assert decimate(times, 0.0, 4.0, 5) == [0, 1, 2, 3, 4]
    assert decimate(times, 0.0, 4.0, 50) == [0, 1, 2, 3, 4]
    assert decimate(times, 1.0, 3.0, 3) == [1, 2, 3]
    assert decimate(times, 5.0, 6.0, 3) == []


@pytest.mark.req("FAC-007", "FAC-018")
def test_decimation_takes_the_sample_nearest_each_bucket_centre() -> None:
    # t_i = i s, i = 0..9, window [0, 9], 3 buckets of 3 s: [0, 3), [3, 6), [6, 9]; centres 1.5, 4.5, 7.5. Each centre
    # is equidistant from two samples, so the earlier one wins: 1, 4, 7.
    times = [float(i) for i in range(10)]
    assert decimate(times, 0.0, 9.0, 3) == [1, 4, 7]
    # One bucket over [0, 9]: centre 4.5, samples 4 and 5 tie, the earlier wins.
    assert decimate(times, 0.0, 9.0, 1) == [4]
    # Irregular times: buckets [0, 5), [5, 10]; centres 2.5 and 7.5; 3.0 is nearer 2.5 than 0.0; the second bucket
    # holds only 9.0.
    assert decimate([0.0, 3.0, 9.0, 10.5], 0.0, 10.0, 2) == [1, 2]
    # An empty bucket contributes nothing: buckets [0, 4.5) and [4.5, 9] with centres 2.25 and 6.75; every sample is
    # in the first, where 2.0 is nearest 2.25.
    assert bucket_select([0.0, 1.0, 2.0], 0.0, 9.0, 2) == [2]


@pytest.mark.req("FAC-018")
def test_decimation_rejects_an_empty_window_or_zero_points() -> None:
    with pytest.raises(ValueError, match="FAC-018"):
        decimate([0.0], 1.0, 1.0, 1)
    with pytest.raises(ValueError, match="FAC-018"):
        decimate([0.0], 0.0, 1.0, 0)


# ===== Live streaming (FAC-006, FAC-007) ================================


class _RecordingView:
    def __init__(self, recording: Recording) -> None:
        self._recording = recording
        self.validity: tuple[Any, ...] = ()

    def times(self) -> Sequence[float]:
        return [float(t) for t in self._recording.series["time/seconds"].values]

    def series(self, reference: str) -> Series:
        name = reference.removeprefix("signal:")
        stored = self._recording.series[f"{PINS}/{name}"]
        return Series(tuple(self.times()), tuple(float(v) for v in stored.values), stored.unit)

    def controller_states(self) -> Sequence[str]:
        return []

    def events(self) -> Sequence[Any]:
        return []


class _RowDriver:
    """Hands each synthetic row to the live recorder as a kernel subscriber would (REC-019)."""

    def __init__(self, on_row: Callable[[TickRecord], None], rows: Sequence[TickRecord]) -> None:
        self.on_row = on_row
        self.rows = rows

    def load(self, build: Any, case: Any) -> None:
        pass

    def reported_controller_state(self) -> dict[str, bool | str]:
        return {}

    def configure(self, config: RunConfig) -> None:
        pass

    def set_initial_state(self, state: Any) -> None:
        pass

    def schedule_command(self, command: Any) -> None:
        pass

    def schedule_fault(self, fault: Any) -> None:
        pass

    def run(self, end: EndSpec) -> RunReport:
        for row in self.rows:
            self.on_row(row)
        return RunReport("end_time", len(self.rows) - 1, Fraction(1000))

    def recording(self) -> Any:
        return None


class _Wiring:
    def __init__(self, rows: Sequence[TickRecord]) -> None:
        self.rows = rows

    def driver(self, on_row: Callable[[TickRecord], None]) -> _RowDriver:
        return _RowDriver(on_row, self.rows)

    def view(self, recording: Recording, build: Any) -> _RecordingView:
        return _RecordingView(recording)


class _Listener:
    def __init__(self) -> None:
        self.progress_times: list[float] = []
        self.batches: list[Batch] = []
        self.failures: list[str] = []

    def progress(self, t: float) -> None:
        self.progress_times.append(t)

    def batch(self, batch: Batch) -> None:
        self.batches.append(batch)

    def failed(self, message: str) -> None:
        self.failures.append(message)


def _live(rows: Sequence[TickRecord], subscriptions: Sequence[Subscription]) -> _Listener:
    listener = _Listener()
    driver = LiveDriver(_Wiring(rows), listener, subscriptions)
    driver.load(object(), None)  # type: ignore[arg-type]
    driver.configure(RunConfig(Fraction(1000), None, Fraction(1000), 0, (), None))
    driver.run(EndSpec(max_tick=len(rows)))
    return listener


@pytest.mark.req("FAC-006", "FAC-007")
def test_live_batches_come_from_the_recorder_subscription_and_match_the_offline_decimation() -> None:
    rows = synthetic_rows(3, 5000, events=False, contacts=False)
    times = [row.time / 1000 for row in rows]
    subscription = Subscription(("signal:mcu.pa0",), 0.5, 4.5, 40)
    listener = _live(rows, [subscription])
    # CHUNK_ROWS = 2048: chunks end at rows 2048 and 4096, then the run's end, each a progress report.
    assert listener.progress_times == [2.047, 4.095, 4.999]
    assert [batch.sequence for batch in listener.batches] == list(range(len(listener.batches)))
    assert len(listener.batches) == 3
    streamed = [t for batch in listener.batches for t in batch.times]
    expected = bucket_select(times, 0.5, 4.5, 40)
    assert streamed == [times[index] for index in expected]
    assert len(streamed) == 40
    values = [v for batch in listener.batches for v in batch.columns[0]]
    assert values == [rows[index].pin_signals[0].value for index in expected]
    assert listener.failures == []


@pytest.mark.req("FAC-006")
def test_a_live_subscription_to_a_missing_series_fails_once_and_stops() -> None:
    rows = synthetic_rows(4, 300, events=False, contacts=False)
    listener = _live(rows, [Subscription(("signal:nothing",), 0.0, 0.2, 5)])
    assert listener.batches == []
    assert len(listener.failures) == 1


# ===== Facade run equals runner run (FAC-015, FAC-007) ==================


@pytest.mark.req("FAC-015", "FAC-007", "FAC-006")
def test_a_streamed_facade_run_archives_the_same_bytes_as_the_runner(tmp_path: Path) -> None:
    from mechsim.facade.service import default_services
    from mechsim.record.compare import archives_identical
    from mechsim.testing.runner import run_case

    services = default_services()
    assert services.runner is not None
    case = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
    listener = _Listener()
    subscription = Subscription(("joint:pivot.position",), 0.0, 24.4, 100)
    facade = Facade(services)
    summary = facade.run_case(case, out_dir=tmp_path / "facade", listener=listener, subscriptions=[subscription])
    direct = run_case(case, services.runner, None, tmp_path / "runner")
    assert summary.status == "pass"
    assert direct.archive is not None
    report = archives_identical(Path(summary.archive), direct.archive)
    assert report.identical, report.first_difference
    assert 0 < sum(len(batch.times) for batch in listener.batches) <= 100
    assert listener.failures == []


# ===== Files (FAC-017) ==================================================


@pytest.mark.req("FAC-017")
def test_files_are_read_and_written_only_as_valid_designs_and_cases(tmp_path: Path) -> None:
    facade = Facade(fake_services(tmp_path))
    design = Path("designs/pendulum/design.yaml")
    content = facade.read_file(design)
    assert content.kind == "design"
    text = content.text
    edited = text.replace("description: Single rigid link", "description: Edited rigid link")
    assert facade.write_file(design, edited).kind == "design"
    assert (tmp_path / design).read_bytes().decode("utf-8") == edited
    before = (tmp_path / design).read_bytes()
    with pytest.raises(FacadeError) as raised:
        facade.write_file(design, edited.replace("mass: 1 kg", "mass: -1 kg"))
    assert (raised.value.code, raised.value.requirement_id) == ("validation_failed", "FAC-017")
    assert (tmp_path / design).read_bytes() == before
    new_case = Path("cases/M1.yaml")
    with pytest.raises(FacadeError):
        facade.write_file(new_case, MACHINE_CASE.replace("seed: 7", "seed: -7"))
    assert not (tmp_path / new_case).exists()
    assert facade.write_file(new_case, MACHINE_CASE).kind == "case"
    for path, refused in (
        (Path("designs/pendulum/notes.txt"), text),
        (Path("baseline.yaml"), unrun_baseline("demo", ["M1"])),
        (Path("../outside.yaml"), text),
        (Path("bad.yaml"), "a: [unclosed"),
    ):
        with pytest.raises(FacadeError) as raised:
            facade.write_file(path, refused)
        assert raised.value.code == "validation_failed"
    with pytest.raises(FacadeError) as raised:
        facade.read_file(Path("designs/none.yaml"))
    assert raised.value.code == "not_found"


# ===== Overlays (VIE-010, VIE-011) and the cursor's carried time (VIE-009) ===


class _OverlayReader:
    """An archive reader whose view carries the structural rows' recording and a hanging load's poses."""

    def __init__(self, members: tuple[MemberSection, ...]) -> None:
        self.members = members

    def open(self, path: Path) -> tuple[RunMetadata, Any]:
        from tests.unit.test_record_structural import TICKS, _columns, _row

        recorder = Recorder(Fraction(1000), _columns())
        for tick in range(TICKS):
            recorder.write_row(_row(tick))
        times = [tick / 1000.0 for tick in range(TICKS)]
        angles = [0.01 * tick for tick in range(TICKS)]
        poses = {
            "pose:hook.x": [0.0] * TICKS,
            "pose:hook.y": [0.0] * TICKS,
            "pose:hook.z": [2.0] * TICKS,
            "pose:load.x": [math.sin(a) for a in angles],
            "pose:load.y": [0.0] * TICKS,
            "pose:load.z": [2.0 - math.cos(a) for a in angles],
        }
        view = recording_from(times, poses, "m")
        view.recording = recorder.recording()  # type: ignore[attr-defined]
        report = RunReport("end_time", TICKS - 1, Fraction(1000))
        metadata = RunMetadata("S1-seed0", "S1", "machine", "0.1.0", "a", "b", 0, None, None, report)
        return replace(metadata, members=self.members), view


# Rectangle w = 0.02 m (z), h = 0.04 m (y): I_z = w h^3 / 12, I_y = h w^3 / 12, c_y = 0.02 m, c_z = 0.01 m.
I_Z, I_Y = 0.02 * 0.04**3 / 12.0, 0.04 * 0.02**3 / 12.0
SECTIONS = (
    MemberSection("rail_x", "petg_printed", 8e-4, I_Z, 0.5, I_Y, 0.02, 0.01),
    MemberSection("rail_y", "petg_printed", 8e-4, I_Z, 0.5, I_Y, 0.015, 0.01),
)


def _overlay_facade(tmp_path: Path, members: tuple[MemberSection, ...] = SECTIONS) -> Facade:
    tmp_path.mkdir(parents=True, exist_ok=True)
    archive = tmp_path / "S1-seed0.h5"
    write_archive(archive, identity(design_file=b""), finished(6), Recorder(Fraction(1000)).recording())
    facade = Facade(FacadeServices(reader=_OverlayReader(members)))
    facade.replay_open(archive)
    return facade


@pytest.mark.req("VIE-010")
def test_the_facade_serves_member_stress_per_member_over_time(tmp_path: Path) -> None:
    result = _overlay_facade(tmp_path).member_stress("S1-seed0")
    assert (result.run_id, result.unit, result.times) == ("S1-seed0", "Pa", [0.0, 0.001, 0.002, 0.003, 0.004, 0.005])
    assert [entry.member for entry in result.members] == ["rail_x", "rail_y"]
    # Member 0 at tick t: start force (0, t, 0.5), start moment (t, 2 t, -1): N = 0, sigma = 2 t c_z / I_y + c_y / I_z.
    expected = [2.0 * t * 0.01 / I_Y + 0.02 / I_Z for t in range(6)]
    assert result.members[0].start == pytest.approx(expected, rel=1e-12)
    assert (result.members[1].fibre_y, result.members[1].fibre_z) == (0.015, 0.01)
    with pytest.raises(FacadeError) as raised:
        _overlay_facade(tmp_path / "short", SECTIONS[:1]).member_stress("S1-seed0")
    assert (raised.value.code, raised.value.requirement_id) == ("not_found", "VIE-010")


@pytest.mark.req("VIE-011")
def test_the_facade_serves_the_swing_angle_of_a_load(tmp_path: Path) -> None:
    facade = _overlay_facade(tmp_path)
    result = facade.swing_angle("S1-seed0", "load", "hook")
    # The load hangs 1 m below the hook at angle 0.01 t rad; the archived design file is empty, so down is -z.
    assert (result.load, result.attachment, result.unit) == ("load", "hook", "rad")
    assert result.values == pytest.approx([0.01 * t for t in range(6)], abs=1e-12)
    with pytest.raises(FacadeError) as raised:
        facade.swing_angle("S1-seed0", "load", "crane")
    assert (raised.value.code, raised.value.requirement_id, raised.value.field) == ("not_found", "VIE-011", "load")
    (tmp_path / "S1-seed0.h5").write_bytes(b"not an hdf5 file")
    with pytest.raises(FacadeError) as raised:
        facade.swing_angle("S1-seed0", "load", "hook")
    assert (raised.value.code, raised.value.field) == ("not_found", "run_id")
    assert "cannot read the design from the archive" in raised.value.message


@pytest.mark.req("VIE-009")
def test_the_facade_cursor_carries_leftover_play_time(tmp_path: Path) -> None:
    facade = _overlay_facade(tmp_path)
    facade.pause("S1-seed0", False)
    assert facade.advance("S1-seed0", 0.0006).index == 0
    assert facade.advance("S1-seed0", 0.0006).index == 1


# ===== Imports (FAC-021, FAC-022) =========================================

URDF_FIXTURE = ROOT / "tests" / "fixtures" / "urdf" / "pendulum.urdf"
URDF_MATERIAL = "aluminium_6063_t5_extrusion"
# A base link without <inertial> is the world; the arm has no collision primitive, so its geometry is open (DES-021).
DRAFT_URDF = (
    '<robot name="Two Link"><link name="base"/><link name="arm"><inertial><mass value="1"/>'
    '<inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link>'
    '<joint name="hinge" type="continuous"><parent link="base"/><child link="arm"/></joint></robot>'
)
FEA_MEMBER = "  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n"


def _files_facade(root: Path) -> Facade:
    return Facade(FacadeServices(files_root=root))


def _cantilever(folder: Path, name: str = "design.yaml") -> Path:
    text = (ROOT / "designs" / "cantilever_beam" / "design.yaml").read_text(encoding="utf-8")
    path = folder / name
    path.write_text(text, encoding="utf-8")
    return path


def _fea_result(folder: Path, version: str = "1.0.0", name: str = "result.yaml") -> Path:
    path = folder / name
    path.write_text(f"schema_version: 1\ndesign_version: {version}\nmembers:\n{FEA_MEMBER}", encoding="utf-8")
    return path


@pytest.mark.req("FAC-021", "DES-021")
def test_import_urdf_writes_the_module_output_and_answers_name_version_and_status(tmp_path: Path) -> None:
    from mechsim.design.urdf import import_urdf

    (tmp_path / "pendulum.urdf").write_bytes(URDF_FIXTURE.read_bytes())
    facade = _files_facade(tmp_path)
    result = facade.import_urdf(Path("pendulum.urdf"), Path("pendulum.yaml"), URDF_MATERIAL, "extrusion")
    assert (result.path, result.design_version, result.status) == ("pendulum.yaml", "0.1.0", "release")
    assert result.status_reason == "no value is open"
    assert result.notes == []
    import_urdf(tmp_path / "pendulum.urdf", tmp_path / "module.yaml", URDF_MATERIAL, "extrusion")
    assert (tmp_path / "pendulum.yaml").read_bytes() == (tmp_path / "module.yaml").read_bytes()


def _crlf_text_mode(monkeypatch: pytest.MonkeyPatch) -> None:
    """`Path.write_text` as on Windows: without an explicit `newline` every LF is written as os.linesep, CRLF."""
    original = Path.write_text

    def write_text(
        self: Path, data: str, encoding: str | None = None, errors: str | None = None, newline: str | None = None
    ) -> int:
        if newline is None:
            newline = "\r\n"
        return original(self, data, encoding=encoding, errors=errors, newline=newline)

    monkeypatch.setattr(Path, "write_text", write_text)


@pytest.mark.req("FAC-021", "FAC-017", "DES-021")
def test_every_file_the_facade_writes_is_lf_where_text_mode_writes_crlf(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Ruling 18: a file the tool writes fresh is LF on every platform. Under a CRLF text mode the facade's import is
    # still the module's bytes (written through `textfiles.write_fresh`), with no CR; a failed overwrite restores the
    # previous bytes CRLF and all; write_file keeps the client's text byte for byte, LF or CRLF (FAC-017).
    from mechsim.design.urdf import import_urdf

    _crlf_text_mode(monkeypatch)
    (tmp_path / "pendulum.urdf").write_bytes(URDF_FIXTURE.read_bytes())
    facade = _files_facade(tmp_path)
    facade.import_urdf(Path("pendulum.urdf"), Path("pendulum.yaml"), URDF_MATERIAL, "extrusion")
    import_urdf(tmp_path / "pendulum.urdf", tmp_path / "module.yaml", URDF_MATERIAL, "extrusion")
    written = (tmp_path / "pendulum.yaml").read_bytes()
    assert b"\r" not in written
    assert written == (tmp_path / "module.yaml").read_bytes()
    design = tmp_path / "design.yaml"
    crlf = (ROOT / "designs" / "pendulum" / "design.yaml").read_bytes().replace(b"\r\n", b"\n").replace(b"\n", b"\r\n")
    design.write_bytes(crlf)
    with pytest.raises(FacadeError, match="material"):
        facade.import_urdf(Path("pendulum.urdf"), Path("design.yaml"), None, "extrusion")
    assert design.read_bytes() == crlf
    lf_text = crlf.decode("utf-8").replace("\r\n", "\n")
    facade.write_file(Path("design.yaml"), lf_text)
    assert design.read_bytes() == lf_text.encode("utf-8")
    assert b"\r" not in design.read_bytes()
    facade.write_file(Path("design.yaml"), crlf.decode("utf-8"))
    assert design.read_bytes() == crlf


@pytest.mark.req("FAC-021", "DES-021", "DES-037")
def test_import_urdf_reports_a_draft_with_its_open_geometry_and_missing_material_and_process(tmp_path: Path) -> None:
    (tmp_path / "two.urdf").write_text(DRAFT_URDF, encoding="utf-8")
    result = _files_facade(tmp_path).import_urdf(Path("two.urdf"), Path("two.yaml"))
    assert (result.design_name, result.status) == ("two_link", "draft")
    assert result.status_reason == "open geometry of links without a collision primitive: arm_geometry"
    assert result.notes == [
        "no material given: the loader rejects the bodies until each states one (DES-037)",
        "no process given: the loader rejects the bodies until each states one (DES-037)",
    ]


@pytest.mark.req("FAC-021", "DES-051")
def test_import_urdf_notes_every_kept_mesh_reference(tmp_path: Path) -> None:
    mesh = '<visual><geometry><mesh filename="arm.stl"/></geometry></visual>'
    (tmp_path / "arm.stl").write_bytes(b"")
    (tmp_path / "two.urdf").write_text(DRAFT_URDF.replace("</inertial>", "</inertial>" + mesh), encoding="utf-8")
    result = _files_facade(tmp_path).import_urdf(Path("two.urdf"), Path("two.yaml"), URDF_MATERIAL, "machined")
    assert result.notes == [f"arm visual mesh: {tmp_path / 'arm.stl'}"]


@pytest.mark.req("FAC-021", "FAC-020", "DES-021")
def test_import_urdf_refusals_carry_code_requirement_and_field_and_write_nothing(tmp_path: Path) -> None:
    (tmp_path / "two.urdf").write_text(DRAFT_URDF, encoding="utf-8")
    (tmp_path / "loop.urdf").write_text('<robot name="r"><link name="a"/><link name="b"/></robot>', encoding="utf-8")
    (tmp_path / "blocker").write_text("a file where the output's folder would go\n", encoding="utf-8")
    facade = _files_facade(tmp_path)
    cases: list[tuple[str, str, str | None, str, str, str]] = [
        ("loop.urdf", "loop.yaml", None, "validation_failed", "DES-021", "urdf"),
        ("two.urdf", "two.yaml", "cast", "validation_failed", "DES-037", "process"),
        ("none.urdf", "none.yaml", None, "not_found", "FAC-021", "urdf"),
        ("two.urdf", "two.txt", None, "validation_failed", "FAC-021", "out"),
        ("two.urdf", "blocker/inner.yaml", None, "not_found", "FAC-021", "out"),
    ]
    for urdf, out, process, code, requirement, field in cases:
        with pytest.raises(FacadeError) as raised:
            facade.import_urdf(Path(urdf), Path(out), URDF_MATERIAL, process)
        assert (raised.value.code, raised.value.requirement_id, raised.value.field) == (code, requirement, field)
        assert not (tmp_path / out).exists()
    with pytest.raises(FacadeError, match=r"loop\.urdf"):
        facade.import_urdf(Path("loop.urdf"), Path("loop.yaml"))
    made = facade.import_urdf(Path("two.urdf"), Path("new/folder/two.yaml"), URDF_MATERIAL, "machined")
    assert (made.path, (tmp_path / "new" / "folder" / "two.yaml").is_file()) == ("new/folder/two.yaml", True)


@pytest.mark.req("FAC-021", "FAC-017")
def test_import_urdf_paths_are_confined_to_the_files_root(tmp_path: Path) -> None:
    # The rule of write_file (FAC-017): a path is relative to the files root unless absolute and, with every link
    # resolved, must lie inside the root; `..`, an absolute path elsewhere and a link out of the root are refused.
    root = tmp_path / "root"
    root.mkdir()
    outside = tmp_path / "outside"
    outside.mkdir()
    (root / "two.urdf").write_text(DRAFT_URDF, encoding="utf-8")
    (outside / "two.urdf").write_text(DRAFT_URDF, encoding="utf-8")
    (root / "link").symlink_to(outside, target_is_directory=True)
    facade = _files_facade(root)
    attempts = [
        (Path("two.urdf"), Path("../outside/two.yaml"), "out"),
        (Path("two.urdf"), outside / "two.yaml", "out"),
        (Path("two.urdf"), Path("link/two.yaml"), "out"),
        (Path("../outside/two.urdf"), Path("two.yaml"), "urdf"),
        (Path("link/two.urdf"), Path("two.yaml"), "urdf"),
    ]
    for urdf, out, field in attempts:
        with pytest.raises(FacadeError, match="outside the files root") as raised:
            facade.import_urdf(urdf, out, URDF_MATERIAL, "machined")
        assert (raised.value.code, raised.value.requirement_id, raised.value.field) == (
            "validation_failed",
            "FAC-021",
            field,
        )
    assert sorted(path.name for path in outside.iterdir()) == ["two.urdf"]
    assert not (root / "two.yaml").exists()
    inside = facade.import_urdf(root / "two.urdf", root / "two.yaml", URDF_MATERIAL, "machined")
    assert inside.status == "draft"


@pytest.mark.req("FAC-022", "INT-034")
def test_fea_import_writes_the_module_calibration_and_answers_the_members(tmp_path: Path) -> None:
    from mechsim.integrity.fea_import import import_results

    design = _cantilever(tmp_path)
    reference = _cantilever(tmp_path, "reference.yaml")
    _fea_result(tmp_path)
    result = _files_facade(tmp_path).fea_import(Path("result.yaml"), Path("design.yaml"))
    assert (result.path, result.design_name, result.design_version) == ("design.yaml", "cantilever_beam", "1.0.0")
    assert result.members == ["bar"]
    assert result.notes == ["design.yaml: calibrated bar from result.yaml (source fea)"]
    import_results(tmp_path / "result.yaml", reference)
    assert design.read_bytes() == reference.read_bytes()


@pytest.mark.req("FAC-022", "INT-034", "INT-035", "FAC-020")
def test_fea_import_refusals_carry_code_requirement_and_field_and_leave_the_design_unchanged(tmp_path: Path) -> None:
    design = _cantilever(tmp_path)
    _fea_result(tmp_path, "2.0.0", "other.yaml")
    (tmp_path / "ghost.yaml").write_text(
        f"schema_version: 1\ndesign_version: 1.0.0\nmembers:\n{FEA_MEMBER.replace('bar', 'ghost')}", encoding="utf-8"
    )
    (tmp_path / "bad.yaml").write_text("schema_version: [\n", encoding="utf-8")
    before = design.read_bytes()
    facade = _files_facade(tmp_path)
    cases = [
        ("other.yaml", "design.yaml", "validation_failed", "INT-035", "result"),
        ("ghost.yaml", "design.yaml", "validation_failed", "INT-034", "result"),
        ("bad.yaml", "design.yaml", "validation_failed", "INT-034", "result"),
        ("none.yaml", "design.yaml", "not_found", "FAC-022", "result"),
        ("ghost.yaml", "none.yaml", "not_found", "FAC-022", "design"),
        ("../result.yaml", "design.yaml", "validation_failed", "FAC-022", "result"),
        ("ghost.yaml", "/design.yaml", "validation_failed", "FAC-022", "design"),
    ]
    for result, target, code, requirement, field in cases:
        with pytest.raises(FacadeError) as raised:
            facade.fea_import(Path(result), Path(target))
        assert (raised.value.code, raised.value.requirement_id, raised.value.field) == (code, requirement, field)
        assert design.read_bytes() == before
    with pytest.raises(FacadeError, match=r"design version 2\.0\.0, but .* is version 1\.0\.0"):
        facade.fea_import(Path("other.yaml"), Path("design.yaml"))


@pytest.mark.req("FAC-021", "FAC-017")
def test_import_urdf_overwrites_only_a_design_file_and_restores_it_when_the_result_does_not_validate(
    tmp_path: Path,
) -> None:
    (tmp_path / "two.urdf").write_text(DRAFT_URDF, encoding="utf-8")
    (tmp_path / "pendulum.urdf").write_bytes(URDF_FIXTURE.read_bytes())
    baseline = tmp_path / "baseline.yaml"
    baseline.write_bytes((ROOT / "test_cases" / "gantry" / "baseline.yaml").read_bytes())
    notes = tmp_path / "notes.yaml"
    notes.write_text("just: a mapping\n", encoding="utf-8")
    (tmp_path / "folder.yaml").mkdir()
    facade = _files_facade(tmp_path)
    for target in ("baseline.yaml", "notes.yaml", "folder.yaml"):
        before = b""
        if (tmp_path / target).is_file():
            before = (tmp_path / target).read_bytes()
        with pytest.raises(FacadeError, match="exists and is not a design file") as raised:
            facade.import_urdf(Path("two.urdf"), Path(target), URDF_MATERIAL, "machined")
        assert (raised.value.code, raised.value.requirement_id, raised.value.field) == (
            "validation_failed",
            "FAC-021",
            "out",
        )
        if (tmp_path / target).is_file():
            assert (tmp_path / target).read_bytes() == before
    design = tmp_path / "design.yaml"
    design.write_bytes((ROOT / "designs" / "pendulum" / "design.yaml").read_bytes())
    previous = design.read_bytes()
    # Without a material the written design does not load (DES-037): the previous design comes back.
    with pytest.raises(FacadeError, match="material") as raised:
        facade.import_urdf(Path("pendulum.urdf"), Path("design.yaml"), None, "extrusion")
    assert (raised.value.code, raised.value.requirement_id) == ("validation_failed", "FAC-021")
    assert design.read_bytes() == previous
    replaced = facade.import_urdf(Path("pendulum.urdf"), Path("design.yaml"), URDF_MATERIAL, "extrusion")
    assert replaced.status == "release"
    assert design.read_bytes() != previous


@pytest.mark.req("FAC-021", "DES-021")
def test_a_refused_import_makes_no_folder_and_writes_no_file(tmp_path: Path) -> None:
    (tmp_path / "loop.urdf").write_text('<robot name="r"><link name="a"/><link name="b"/></robot>', encoding="utf-8")
    with pytest.raises(FacadeError):
        _files_facade(tmp_path).import_urdf(Path("loop.urdf"), Path("new/folder/loop.yaml"), URDF_MATERIAL)
    assert not (tmp_path / "new").exists()


@pytest.mark.req("FAC-021", "DES-051", "FAC-017")
@pytest.mark.parametrize(
    "reference",
    [
        "../outside/arm.stl",
        "file://../outside/arm.stl",
        "../outside/missing.stl",
        "a://../../outside/arm.stl",
        "file://{outside}/arm.stl",
    ],
)
def test_a_mesh_outside_the_files_root_is_refused_before_it_is_looked_for(tmp_path: Path, reference: str) -> None:
    root = tmp_path / "root"
    root.mkdir()
    # A folder named like a scheme: `a://../..` is a path through it to the root's parent, not a scheme to skip. Where
    # `a:` is a drive (Windows) no such folder can exist; the reference is then the drive a:, outside the root, refused.
    if Path("a:").drive == "":
        (root / "a:").mkdir()
    (tmp_path / "outside").mkdir()
    reference = reference.format(outside=tmp_path / "outside")
    (tmp_path / "outside" / "arm.stl").write_bytes(b"")
    mesh = f'<visual><geometry><mesh filename="{reference}"/></geometry></visual>'
    (root / "two.urdf").write_text(DRAFT_URDF.replace("</inertial>", "</inertial>" + mesh), encoding="utf-8")
    with pytest.raises(FacadeError, match="outside the files root") as raised:
        _files_facade(root).import_urdf(Path("two.urdf"), Path("two.yaml"), URDF_MATERIAL, "machined")
    assert (raised.value.code, raised.value.requirement_id, raised.value.field) == (
        "validation_failed",
        "FAC-021",
        "urdf",
    )
    assert not (root / "two.yaml").exists()


def _windows_resolve(path: PureWindowsPath) -> PureWindowsPath:
    """Resolution on a Windows filesystem with no links: an absolute path normalized; drive-relative and missing drives
    raise as `Path.resolve` does there (WinError 3, "The system cannot find the path specified")."""
    if not path.is_absolute() or path.drive.lower() == "a:":
        raise FileNotFoundError(3, "The system cannot find the path specified", path.drive)
    return PureWindowsPath(ntpath.normpath(str(path)))


@pytest.mark.req("FAC-017", "FAC-021", "FAC-022")
@pytest.mark.parametrize(
    ("reference", "inside"),
    [
        ("model\\arm.stl", "C:\\files\\model\\arm.stl"),
        ("C:/files/model/../arm.stl", "C:\\files\\arm.stl"),
        ("D:\\files\\arm.stl", None),
        ("d:arm.stl", None),
        ("a://../../outside/arm.stl", None),
        ("a:", None),
        ("\\\\server\\share\\files\\arm.stl", None),
        ("..\\outside\\arm.stl", None),
    ],
)
def test_a_path_under_another_windows_anchor_or_that_cannot_be_resolved_is_outside(
    reference: str, inside: str | None
) -> None:
    # Pure Windows path logic, so the drive rules hold on any host: the files root is C:\files; another drive, a
    # drive-relative path (joining it onto the root keeps its own drive), a share, or a resolution that raises is
    # outside, never an error that escapes.
    root = PureWindowsPath("C:\\files")
    found = confine(root, PureWindowsPath(reference), _windows_resolve)
    if inside is None:
        assert found is None
    else:
        assert found == PureWindowsPath(inside)


@pytest.mark.req("FAC-021")
def test_a_path_whose_resolution_raises_is_refused_as_outside_the_root(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # What Windows does to `a://../..` (WinError 3 out of Path.resolve), simulated on this host for one output path: the
    # facade answers the confinement refusal (FAC-021), not the OSError.
    (tmp_path / "pendulum.urdf").write_bytes(URDF_FIXTURE.read_bytes())
    original = Path.resolve

    def resolve(self: Path, strict: bool = False) -> Path:
        if self.name == "unreachable.yaml":
            raise FileNotFoundError(3, "The system cannot find the path specified", "a:")
        return original(self, strict=strict)

    monkeypatch.setattr(Path, "resolve", resolve)
    with pytest.raises(FacadeError, match=r"unreachable\.yaml: outside the files root") as raised:
        _files_facade(tmp_path).import_urdf(Path("pendulum.urdf"), Path("unreachable.yaml"), URDF_MATERIAL, "extrusion")
    assert (raised.value.code, raised.value.requirement_id, raised.value.field) == (
        "validation_failed",
        "FAC-021",
        "out",
    )
    assert not (tmp_path / "unreachable.yaml").exists()


@pytest.mark.req("FAC-021", "DES-021")
def test_a_package_mesh_is_left_to_the_importer_which_refuses_it(tmp_path: Path) -> None:
    root = tmp_path / "root"
    root.mkdir()
    mesh = '<visual><geometry><mesh filename="package://../../outside/arm.stl"/></geometry></visual>'
    (root / "two.urdf").write_text(DRAFT_URDF.replace("</inertial>", "</inertial>" + mesh), encoding="utf-8")
    with pytest.raises(FacadeError, match="package://") as raised:
        _files_facade(root).import_urdf(Path("two.urdf"), Path("two.yaml"), URDF_MATERIAL, "machined")
    assert (raised.value.code, raised.value.requirement_id) == ("validation_failed", "DES-021")
    assert not (root / "two.yaml").exists()


@pytest.mark.req("FAC-021", "DES-051", "FAC-017")
def test_a_file_mesh_inside_the_files_root_is_accepted(tmp_path: Path) -> None:
    (tmp_path / "meshes").mkdir()
    (tmp_path / "meshes" / "arm.stl").write_bytes(b"")
    mesh = '<visual><geometry><mesh filename="file://meshes/arm.stl"/></geometry></visual>'
    (tmp_path / "two.urdf").write_text(DRAFT_URDF.replace("</inertial>", "</inertial>" + mesh), encoding="utf-8")
    result = _files_facade(tmp_path).import_urdf(Path("two.urdf"), Path("two.yaml"), URDF_MATERIAL, "machined")
    assert result.notes == [f"arm visual mesh: {tmp_path / 'meshes' / 'arm.stl'}"]
    assert (tmp_path / "two.yaml").is_file()


@pytest.mark.req("FAC-010", "INT-034", "DES-035")
def test_validate_knows_the_fea_result_kind(tmp_path: Path) -> None:
    good = _fea_result(tmp_path, name="good.yaml")
    bad = tmp_path / "bad.yaml"
    bad.write_text(f"schema_version: 1\ndesign_version: 1.0\nmembers:\n{FEA_MEMBER}", encoding="utf-8")
    facade = _files_facade(tmp_path)
    (checked,) = facade.validate(good).files
    assert (checked.kind, checked.errors) == ("fea_result", [])
    (refused,) = facade.validate(bad).files
    assert refused.kind == "fea_result"
    assert len(refused.errors) == 1
    assert "design_version" in refused.errors[0]


def _case_elsewhere(folder: Path) -> Path:
    """The cantilever reference case kept outside `test_cases/`, cut to 0.6 s, counting integrity from 0.5137 s."""
    folder.mkdir(parents=True)
    text = (ROOT / "test_cases" / "cantilever_beam" / "B1_cantilever.yaml").read_text(encoding="utf-8")
    case = folder / "B1_cantilever.yaml"
    case.write_text(text.replace("at: 6 s", "at: 0.6 s") + "integrity:\n  evaluate_from: 0.5137 s\n", encoding="utf-8")
    return case


def _served_load_case(facade: Facade, archive: Path) -> None:
    run_id = facade.replay_open(archive).run_id
    for file_format in ("json", "csv"):
        served = facade.load_case(run_id, file_format).text
        assert served == archive.with_name(f"{archive.stem}.load_case.{file_format}").read_text(encoding="utf-8")
    data = json.loads(archive.with_name(f"{archive.stem}.load_case.json").read_text(encoding="utf-8"))
    # TST-044: the first 1 ms sample at or after 0.5137 s is 0.514 s.
    print(f"evaluate_from: expected the 0.514 s sample, exported {data['evaluate_from']!r} s")
    assert data["evaluate_from"] == pytest.approx(0.514, abs=1e-12)


@pytest.mark.req("FAC-013", "TST-044", "INT-032")
def test_a_case_outside_the_repository_cases_serves_its_load_case(tmp_path: Path) -> None:
    from mechsim.facade.service import default_services

    facade = Facade(default_services(), tmp_path / "runs")
    case = _case_elsewhere(tmp_path / "elsewhere")
    archive = facade.run_case(case).archive
    assert archive is not None
    _served_load_case(facade, Path(archive))
    suite_case = _case_elsewhere(tmp_path / "suite")
    suite = facade.run_suite(suite_case.parent, out_dir=tmp_path / "suite_runs")
    (run,) = suite.runs
    assert run.archive is not None
    _served_load_case(Facade(default_services(), tmp_path / "other"), Path(run.archive))
