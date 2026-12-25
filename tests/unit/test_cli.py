"""The CLI (TST-030 to TST-033, TST-035): validate, run, suite, replay; exit 0 pass, 1 fail, 2 error."""

from __future__ import annotations

import errno
import io
import json
import os
import re
import socket
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from mechsim.cli import EXIT_ERROR, EXIT_FAIL, EXIT_PASS, CliServices, default_services, file_kind, main
from mechsim.facade import service as facade_service
from mechsim.facade.service import Facade
from mechsim.testing.baseline import load_baseline
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import FILE_CHANGED, RunnerError, Services
from mechsim.testing.schema import Quantity
from tests.unit.test_design_files import INTEGRITY, MATERIALS, SINCE, _edited, _Editing, whole
from tests.unit.test_preflight import own_builds
from tests.unit.test_runner_fakes import (
    MACHINE_CASE,
    FakeArchiver,
    FakeArchiveReader,
    FakeBuilder,
    InMemoryFakeDriver,
    Row,
    unrun_baseline,
    write_case,
    write_designs,
)

ROOT = Path(__file__).resolve().parents[2]
SHIPPED = sorted(
    [
        *ROOT.glob("designs/*/design.yaml"),
        *ROOT.glob("designs/*/integrity.yaml"),
        *ROOT.glob("test_cases/**/*.yaml"),
        *ROOT.glob("chips/*/chip.yaml"),
        *ROOT.glob("mechsim/library/catalog/*.yaml"),
        *ROOT.glob("mechsim/materials/data/*.yaml"),
        *ROOT.glob("schemas/examples/*.yaml"),
    ]
)
ANGLE = "joint:pivot.position"


def call(argv: list[str], services: CliServices | None = None) -> tuple[int, str, str]:
    out = io.StringIO()
    err = io.StringIO()
    code = main(argv, services, out, err)
    return code, out.getvalue(), err.getvalue()


def cli_services(tmp_path: Path, angle: float = 0.05, error_tick: int | None = None) -> CliServices:
    designs = write_designs(tmp_path)

    def driver() -> InMemoryFakeDriver:
        return InMemoryFakeDriver(
            lambda n, t: Row({ANGLE: angle}), {ANGLE: "rad"}, {"homed": False}, error_tick=error_tick
        )

    runner = Services(driver, FakeBuilder(), FakeArchiver(), designs)
    return CliServices(runner, FakeArchiveReader(), designs)


# ===== validate ========================================================


@pytest.mark.req("TST-030")
@pytest.mark.parametrize("path", SHIPPED, ids=[str(path.relative_to(ROOT)) for path in SHIPPED])
def test_validate_accepts_every_shipped_file(path: Path) -> None:
    code, out, err = call(["validate", str(path)])
    assert (code, err) == (EXIT_PASS, "")
    *warnings, last = out.splitlines()
    assert last.startswith(f"{path}: valid ")
    # Each line is checked in `test_likely_mistakes.py` (DES-061): the gantry's three far switches, three motors and
    # four sensors, the arm's motor and two encoders.
    expected = 0
    if file_kind(path) in ("design", "case"):
        expected = {"gantry": 10, "arm": 3}.get(path.parent.name, 0)
    assert len(warnings) == expected, out


@pytest.mark.req("TST-030")
def test_validate_tells_the_kinds_apart() -> None:
    kinds = {path.relative_to(ROOT).as_posix(): file_kind(path) for path in SHIPPED}
    assert kinds["designs/pendulum/design.yaml"] == "design"
    assert kinds["test_cases/gantry/G3.yaml"] == "case"
    assert kinds["test_cases/gantry/baseline.yaml"] == "baseline"
    assert kinds["test_cases/gantry/suite.yaml"] == "suite"
    assert kinds["chips/stm32_placeholder/chip.yaml"] == "chip"
    assert kinds["mechsim/library/catalog/limit_switch.yaml"] == "catalog"
    assert kinds["mechsim/materials/data/abs_printed.yaml"] == "material"
    assert kinds["schemas/examples/physics_model.pendulum.yaml"] == "physics_model"
    assert kinds["schemas/examples/material_overrides.example.yaml"] == "material_overrides"
    assert None not in kinds.values()


@pytest.mark.req("TST-030")
def test_every_shipped_yaml_file_is_covered() -> None:
    every = {
        path
        for path in ROOT.rglob("*.yaml")
        if not any(
            part.startswith(".") or part in ("tests", "build", "node_modules") for part in path.relative_to(ROOT).parts
        )
    }
    assert every == set(SHIPPED)


def test_validate_an_invalid_physics_model_fails(tmp_path: Path) -> None:
    path = tmp_path / "physics_model.bad.yaml"
    path.write_text("schema_version: 1\n", encoding="utf-8")
    code, _, err = call(["validate", str(path)])
    assert code == EXIT_FAIL
    assert f"{path}: " in err


@pytest.mark.req("TST-030")
def test_validate_a_folder_runs_nothing() -> None:
    code, out, _ = call(["validate", str(ROOT / "test_cases")])
    assert code == EXIT_PASS
    # G1 to G11, G13, G14, P1, P2, the gantry baseline and suite, and the four reference cases (R1, S1, B1, B2).
    assert out.count(": valid ") == len(list((ROOT / "test_cases").rglob("*.yaml")))


@pytest.mark.req("TST-030")
def test_validate_reports_an_invalid_file_as_failed(tmp_path: Path) -> None:
    bad = tmp_path / "X1.yaml"
    bad.write_text("id: X1\ncriteria: []\n", encoding="utf-8")
    code, _, err = call(["validate", str(bad)])
    assert code == EXIT_FAIL
    assert f"{bad}: " in err


@pytest.mark.parametrize(
    ("text", "message"),
    [("just: notes\n", "not a design, test case"), ("[1, 2]\n", "not a design"), ("a: [\n", "YAML parse error")],
)
def test_validate_an_unknown_or_unreadable_file_is_an_error(tmp_path: Path, text: str, message: str) -> None:
    path = tmp_path / "other.yaml"
    path.write_text(text, encoding="utf-8")
    code, _, err = call(["validate", str(path)])
    assert code == EXIT_ERROR
    assert message in err


def test_validate_a_missing_path_is_an_error(tmp_path: Path) -> None:
    code, _, err = call(["validate", str(tmp_path / "none.yaml")])
    assert code == EXIT_ERROR
    assert "no such file or folder" in err


@pytest.mark.req("TST-030", "FAC-010")
def test_validate_takes_the_design_file_as_run_does(tmp_path: Path) -> None:
    """`--design` for a case whose design lies elsewhere: the right one passes, a missing one is an error once, the
    design of another machine fails with both names, and a second case path is checked against it as well."""
    services = cli_services(tmp_path)
    assert services.runner is not None
    design = services.designs_root / "machine" / "design.yaml"
    case = write_case(tmp_path / "cases", MACHINE_CASE.replace("name: machine", "name: pendulum"))
    other = ROOT / "designs" / "pendulum" / "design.yaml"
    code, out, err = call(["validate", str(case), str(case), "--design", str(design)], services)
    assert (code, out) == (EXIT_FAIL, "")
    assert err.count("the case is for design 'pendulum', --design names 'machine'") == 2
    missing = tmp_path / "none" / "design.yaml"
    code, out, err = call(["validate", str(case), str(case), "--design", str(missing)], services)
    assert (code, out) == (EXIT_ERROR, "")
    assert err.count(str(missing)) == 1
    shipped = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
    code, out, err = call(["validate", str(shipped), "--design", str(other)], services)
    assert (code, out, err) == (EXIT_PASS, f"{shipped}: valid case\n", "")


def test_a_usage_error_exits_2_and_help_exits_0(capsys: pytest.CaptureFixture[str]) -> None:
    assert call(["frobnicate"])[0] == EXIT_ERROR
    assert call([])[0] == EXIT_ERROR
    assert call(["--help"])[0] == EXIT_PASS


# ===== run =============================================================


@pytest.mark.req("TST-031")
def test_run_runs_one_case_and_writes_its_archive(tmp_path: Path) -> None:
    services = cli_services(tmp_path)
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    code, out, _ = call(["run", str(case), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")], services)
    assert code == EXIT_PASS
    assert (tmp_path / "runs" / "M1-seed7.h5").is_file()
    assert f"archive: {tmp_path / 'runs' / 'M1-seed7.h5'}" in out
    assert "Case M1: PASS" in out


@pytest.mark.parametrize(
    ("angle", "error_tick", "bindings", "code"),
    [
        (0.07, None, ["link_mass=1 kg"], EXIT_FAIL),
        (0.05, 3, ["link_mass=1 kg"], EXIT_ERROR),
        (0.05, None, [], EXIT_ERROR),
    ],
)
def test_run_exit_codes_for_fail_run_error_and_unresolved(
    tmp_path: Path, angle: float, error_tick: int | None, bindings: list[str], code: int
) -> None:
    services = cli_services(tmp_path, angle, error_tick)
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    arguments = ["run", str(case), "--out", str(tmp_path / "runs")]
    for binding in bindings:
        arguments.extend(["--set", binding])
    assert call(arguments, services)[0] == code


def test_run_dry_schedules_without_running(tmp_path: Path) -> None:
    services = cli_services(tmp_path)
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    code, out, _ = call(["run", str(case), "--set", "link_mass=1 kg", "--dry", "--out", str(tmp_path / "r")], services)
    assert code == EXIT_PASS
    assert out == "dry run M1: base rate 1000 Hz, 2 commands, 0 faults scheduled\n"
    assert not (tmp_path / "r").exists()


def test_run_with_a_malformed_binding_or_no_driver_is_an_error(tmp_path: Path) -> None:
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    code, _, err = call(["run", str(case), "--set", "link_mass"], cli_services(tmp_path))
    assert (code, err) == (EXIT_ERROR, "error: --set takes name=value, got 'link_mass'\n")
    code, _, err = call(["run", str(case)], CliServices())
    assert (code, err) == (EXIT_ERROR, "error: no simulation driver is wired into this build\n")


# ===== suite ===========================================================


@pytest.mark.req("TST-032")
def test_suite_runs_in_batch_and_writes_its_report(tmp_path: Path) -> None:
    services = cli_services(tmp_path)
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    write_case(suite, MACHINE_CASE.replace("id: M1", "id: M2"), "M2.yaml")
    out_dir = tmp_path / "runs"
    baseline = tmp_path / "next_baseline.yaml"
    code, out, _ = call(
        ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(out_dir), "--write-baseline", str(baseline)],
        services,
    )
    assert code == EXIT_PASS
    report = (out_dir / "demo_report.txt").read_text(encoding="utf-8")
    assert report.startswith("Suite demo (machine 0.1.0): PASS\n2 runs: 2 passed, 0 failed, 0 errored\n")
    assert report in out
    code, out, _ = call(["validate", str(baseline)])
    assert code == EXIT_PASS


def test_suite_prints_the_regression_diff_and_fails_on_a_failing_case(tmp_path: Path) -> None:
    services = cli_services(tmp_path, angle=0.07)
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE + "baseline: baseline.yaml\n")
    (suite / "baseline.yaml").write_text(
        unrun_baseline("demo", ["M1"]),
        encoding="utf-8",
    )
    code, out, _ = call(["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")], services)
    assert code == EXIT_FAIL
    assert "Regression diff against the baseline:\n  unchanged: M1/final_angle (not_run -> fail)\n" in out


@pytest.mark.req("SCO-009", "SCO-010", "SCO-011", "SCO-012", "TST-008")
def test_suite_file_run_prints_the_diff_and_writes_the_report_and_next_baseline(tmp_path: Path) -> None:
    services = cli_services(tmp_path)
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    write_case(suite, MACHINE_CASE.replace("id: M1", "id: M2"), "M2.yaml")
    (suite / "baseline.yaml").write_text(unrun_baseline("nightly", ["M1", "M3"]), encoding="utf-8")
    (suite / "suite.yaml").write_text(
        "name: nightly\ndesign:\n  name: machine\n  version: 0.1.0\ncases: [M1.yaml, M2.yaml]\n"
        "baseline: baseline.yaml\n",
        encoding="utf-8",
    )
    code, _, err = call(["validate", str(suite / "suite.yaml")])
    assert (code, err) == (EXIT_PASS, "")
    report = tmp_path / "report.md"
    baseline = tmp_path / "next.yaml"
    argv = ["suite", str(suite / "suite.yaml"), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    argv += ["--report", str(report), "--write-baseline", str(baseline)]
    code, out, _ = call(argv, services)
    assert code == EXIT_PASS
    assert (
        "Regression diff against the baseline:\n"
        "  newly passing: M1/final_angle (not_run -> pass)\n"
        "  missing: M3/final_angle (not_run -> None)\n"
        "  added: M2/final_angle (None -> pass)\n"
    ) in out
    text = report.read_text(encoding="utf-8")
    assert text.startswith("# Suite nightly: PASS\n")
    assert "### Newly passing (1)\n\n- M1 / final_angle: not_run -> pass\n" in text
    first = baseline.read_text(encoding="utf-8")
    code, _, _ = call(["validate", str(baseline)])
    assert code == EXIT_PASS
    call(argv, services)
    assert baseline.read_text(encoding="utf-8") == first
    assert report.read_text(encoding="utf-8") == text


def test_suite_with_no_cases_is_an_error(tmp_path: Path) -> None:
    (tmp_path / "empty").mkdir()
    code, _, err = call(["suite", str(tmp_path / "empty"), "--out", str(tmp_path / "runs")], cli_services(tmp_path))
    assert (code, err) == (EXIT_ERROR, "suite empty: no test case files\n")


SUITE_FILE = "name: demo\ndesign:\n  name: machine\n  version: 0.1.0\ncases: [M1.yaml]\nbaseline: baseline.yaml\n"
# (files of the suite folder, the suite argument under it, the message of stderr: {path} is that argument, {quoted}
# the same as Python quotes it)
BROKEN_SUITES: dict[str, tuple[dict[str, str], str, str]] = {
    "invalid_suite_file": (
        {"suite.yaml": "name: demo\ndesign:\n  name: machine\n  version: 0.1.0\ncases: [M1.yaml]\n"},
        "suite.yaml",
        "{path}: baseline: Field required\n",
    ),
    "missing_suite_file": (
        {},
        "suite.yaml",
        "{path}: YAML parse error: [Errno 2] No such file or directory: {quoted}\n",
    ),
    "missing_suite_folder": (
        {},
        "nowhere",
        "{path}: YAML parse error: [Errno 2] No such file or directory: {quoted}\n",
    ),
    "missing_case_file": (
        {"suite.yaml": SUITE_FILE, "baseline.yaml": unrun_baseline("demo", ["M1"])},
        "suite.yaml",
        "{path}: cases[0]: missing test case file 'M1.yaml'\n",
    ),
    "no_case_files": ({"notes.yaml": "a: 1\n"}, "", "suite demo: no test case files\n"),
}


@pytest.mark.req("TST-027", "TST-032")
@pytest.mark.parametrize("name", list(BROKEN_SUITES))
def test_a_suite_that_does_not_load_ends_the_same_with_write_baseline(tmp_path: Path, name: str) -> None:
    """The file's own error on stderr, exit code 2 and the same output with the flag as without it, and no baseline."""
    files, argument, message = BROKEN_SUITES[name]
    suite = tmp_path / "demo"
    suite.mkdir()
    for file, text in files.items():
        (suite / file).write_text(text, encoding="utf-8")
    services = cli_services(tmp_path)
    baseline = tmp_path / "next.yaml"
    path = suite / argument
    argv = ["suite", str(path), "--out", str(tmp_path / "runs")]
    plain = call(argv, services)
    assert (plain[0], plain[2]) == (EXIT_ERROR, message.format(path=path, quoted=repr(str(path))))
    assert call([*argv, "--write-baseline", str(baseline)], services) == plain
    assert not baseline.exists()


@pytest.mark.req("TST-027", "TST-032")
@pytest.mark.parametrize(
    ("text", "said"),
    [
        ("id: M2\ncriteria: 3\n", "criteria: Input should be a valid list"),
        ("id: M2\n  criteria: [\n", "M2.yaml: "),
        (MACHINE_CASE.replace("id: M1", "id: M2").replace("name: machine", "name: elsewhere"), "elsewhere"),
    ],
)
def test_a_suite_with_one_case_that_does_not_load_writes_no_baseline(tmp_path: Path, text: str, said: str) -> None:
    """Beside a case that passes: a broken case, a file that is no YAML, a case of a design that does not exist. The
    suite's output and exit code are the same with the flag as without, and a baseline without the case is not made."""
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    write_case(suite, text, "M2.yaml")
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    baseline = tmp_path / "next.yaml"
    services = cli_services(tmp_path)
    plain = call(argv, services)
    assert plain[0] == EXIT_ERROR
    assert said in plain[1] + plain[2]
    assert call([*argv, "--write-baseline", str(baseline)], services) == plain
    assert not baseline.exists()


@pytest.mark.req("TST-027")
def test_a_stale_baseline_of_the_suites_own_can_be_written_anew(tmp_path: Path) -> None:
    """An error of the diff alone leaves the summary whole: the suite ends as an error and the new file is written."""
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    services = cli_services(tmp_path)
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    own = suite / "baseline.yaml"
    assert call([*argv, "--write-baseline", str(own)], services)[0] == EXIT_PASS
    own.write_text(own.read_text(encoding="utf-8").replace("suite: demo", "suite: other"), encoding="utf-8")
    baseline = tmp_path / "next.yaml"
    code, _, err = call([*argv, "--write-baseline", str(baseline)], services)
    assert code == EXIT_ERROR
    assert "other" in err
    assert "suite: demo" in baseline.read_text(encoding="utf-8")


@pytest.mark.req("TST-027", "TST-032")
def test_a_case_that_does_not_load_ends_the_same_with_write_baseline(tmp_path: Path) -> None:
    """A folder whose only case has no criterion to list: the case's error stands in the report, exit code 2, with the
    flag as without it, and no baseline is written."""
    suite = tmp_path / "demo"
    case = write_case(suite, "id: M1\ncriteria: 3\n")
    argv = ["suite", str(suite), "--out", str(tmp_path / "runs")]
    baseline = tmp_path / "next.yaml"
    services = cli_services(tmp_path)
    plain = call(argv, services)
    assert (plain[0], plain[2]) == (EXIT_ERROR, "")
    assert f"{case}: criteria: Input should be a valid list\n" in plain[1]
    assert call([*argv, "--write-baseline", str(baseline)], services) == plain
    assert not baseline.exists()


@pytest.mark.req("TST-027", "TST-032", "SCO-011")
@pytest.mark.parametrize("broken", ["invalid", "missing", "other_version"])
def test_an_invalid_design_is_the_cases_error_and_leaves_the_baseline_as_it_is(tmp_path: Path, broken: str) -> None:
    """A design that does not load leaves its cases not run (TST-023): the design's error in the report, exit code 2,
    and with the flag the same output plus one line that names both cases and the reason. The baseline already there
    keeps its bytes, and none is made where there was none (milestone 7 gate, decision 7)."""
    services = cli_services(tmp_path)
    assert services.runner is not None
    design = services.designs_root / "machine" / "design.yaml"
    message = f"design.name: no design file {design}"
    reason = f"no design file {design}"
    if broken == "invalid":
        design.write_text("name: machine\nbogus: 1\n", encoding="utf-8")
        message = f"design: the design does not load: {design}: "
        reason = "its design does not load, as its error in the report says\n"
    elif broken == "missing":
        design.unlink()
    else:
        design.write_text(design.read_text(encoding="utf-8").replace("version: 0.1.0", "version: 0.2.0"), "utf-8")
        message = "design.version: case was written against 0.1.0, design is 0.2.0"
        reason = "it is written against machine 0.1.0, the design is 0.2.0"
    suite = tmp_path / "demo"
    case = write_case(suite, MACHINE_CASE)
    write_case(suite, MACHINE_CASE.replace("id: M1", "id: M2"), "M2.yaml")
    baseline = tmp_path / "next.yaml"
    argv = ["suite", str(suite), "--out", str(tmp_path / "runs")]
    code, out, err = call(argv, services)
    assert (code, err) == (EXIT_ERROR, "")
    assert f"{case}: {message}" in out
    refused = call([*argv, "--write-baseline", str(baseline)], services)
    assert refused[:2] == (code, out)
    assert refused[2].startswith(f"--write-baseline: nothing written: M1, M2 did not run: {reason}")
    assert not baseline.exists()
    good = unrun_baseline("demo", ["M1"]).replace("\n", "\r\n").encode("utf-8")
    baseline.write_bytes(good)
    assert call([*argv, "--write-baseline", str(baseline)], services) == refused
    assert baseline.read_bytes() == good


class _NoBuild(FakeBuilder):
    def __call__(self, design: Any, adapter: str) -> Any:
        raise RunnerError("build failed:\nrail 'a': no wire\nrail 'b': no wire")


@pytest.mark.req("TST-027")
@pytest.mark.parametrize("broken", ["build", *facade_service.FIRMWARE_FAILURES, "case"])
@pytest.mark.parametrize("in_the_run", [False, True])
def test_a_design_that_does_not_build_leaves_the_baseline_as_it_is(
    tmp_path: Path, broken: str, in_the_run: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Refused by the builder, or its firmware does not compile, before the run or in it: nothing is written and the
    line says why; what failed is the case's error in the report, and there alone. A case that did not run for a reason
    of its own, here a value nobody gave, is a result like another: listed `not_run` as before."""
    services = cli_services(tmp_path)
    assert services.runner is not None
    argv = ["suite", str(tmp_path / "demo"), "--out", str(tmp_path / "runs"), "--set", "link_mass=1 kg"]
    said = "its design does not build, as its error in the report says"
    cause = "rail 'b': no wire"
    runner = replace(services.runner, builder=_NoBuild())
    if broken in facade_service.FIRMWARE_FAILURES:
        failure = f"{broken}: main.c:3: error: expected ';'"
        cause = failure
        step = "set_initial_state"
        if in_the_run:
            step = "run"

        def refuse(*_: Any) -> Any:
            raise RunnerError(failure)

        driver = services.runner.driver()
        monkeypatch.setattr(driver, step, refuse)
        runner = replace(services.runner, driver=lambda: driver)
    elif broken == "case":
        # The fake machine's firmware stands in no tree of its own; with nothing wrong in the design, the case is why.
        monkeypatch.setattr(facade_service, "design_problems", lambda design, registry: [])
        argv = argv[:-2]
        runner = services.runner
    write_case(tmp_path / "demo", MACHINE_CASE)
    baseline = tmp_path / "next.yaml"
    code, out, err = call([*argv, "--write-baseline", str(baseline)], replace(services, runner=runner))
    assert code == EXIT_ERROR
    if broken == "case":
        assert err == ""
        assert "status: not_run\n" in baseline.read_text(encoding="utf-8")
        return
    assert err == f"--write-baseline: nothing written: M1 did not run: {said}\n"
    assert out.count(cause) == 1
    assert not baseline.exists()


@pytest.mark.req("TST-027")
@pytest.mark.parametrize("why", ["the case", "the check"])
def test_a_result_the_baseline_has_is_never_replaced_by_not_run(
    tmp_path: Path, why: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A case that no longer fits its design, or a check of the design that fails itself: the file keeps its bytes, and
    each case is named. A case the file does not have, or has as `not_run`, may be listed so."""
    monkeypatch.setattr(facade_service, "design_problems", lambda design, registry: [])
    fitting = services = cli_services(tmp_path)
    assert services.runner is not None
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    write_case(suite, MACHINE_CASE.replace("id: M1", "id: M2"), "M2.yaml")
    baseline = tmp_path / "next.yaml"
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    writing = [*argv, "--write-baseline", str(baseline)]
    call(writing, services)
    good = baseline.read_bytes()
    judged = {entry.case for entry in load_baseline(baseline).entries if entry.status in ("pass", "fail")}
    assert judged == {"M1", "M2"}
    if why == "the case":
        write_case(suite, MACHINE_CASE.replace("id: M1", "id: M2") + "parameters: {gone: 1 kg}\n", "M2.yaml")
        cause, named = "'gone': not an open parameter of the design or the case", "M2"
    else:

        def fails(design: Any) -> list[str]:
            raise TypeError("a mistake of the check")

        services = replace(services, runner=replace(services.runner, problems=fails))
        cause, named = "the check of the design failed: TypeError: a mistake of the check", "M1, M2"
    code, out, err = call(argv, services)
    assert (code, err) == (EXIT_ERROR, "")
    assert cause in out
    refused = call(writing, services)
    reason = "its error in the report says why, and the file keeps the result it has of it"
    assert refused == (EXIT_ERROR, out, f"--write-baseline: nothing written: {named} did not run: {reason}\n")
    assert baseline.read_bytes() == good
    baseline.write_text(unrun_baseline("demo", ["M1", "M2"]), encoding="utf-8")
    code, _, err = call(writing, services)
    assert (code, err) == (EXIT_ERROR, "")
    assert [entry.status for entry in load_baseline(baseline).entries if entry.case == "M2"] == ["not_run"]
    baseline.write_bytes(good)
    (suite / "M2.yaml").unlink()
    write_case(suite, MACHINE_CASE.replace("id: M1", "id: M3") + "parameters: {gone: 1 kg}\n", "M3.yaml")
    code, _, err = call(writing, fitting)
    assert (code, err) == (EXIT_ERROR, "")
    assert {entry.case: entry.status for entry in load_baseline(baseline).entries} == {"M1": "pass", "M3": "not_run"}


@pytest.mark.req("TST-027", "REC-030")
@pytest.mark.parametrize("when", ["build", "end"])
@pytest.mark.parametrize(("limit", "status"), [("0.1 rad", "pass"), ("100 rad", "fail")])
def test_a_run_ended_by_a_changed_file_replaces_no_result(tmp_path: Path, when: str, limit: str, status: str) -> None:
    """`integrity.yaml` saved again while the run is made of it: found before the driver starts, or once the integrity
    results are there."""
    design, case = whole(tmp_path)
    case.write_text(case.read_text(encoding="utf-8").replace("0.1 rad", limit), encoding="utf-8")
    baseline = tmp_path / "next.yaml"
    argv = ["suite", str(case.parent), "--out", str(tmp_path / "runs"), "--write-baseline", str(baseline)]
    sound = replace(default_services(), runner=core_services(tmp_path), designs_root=tmp_path)
    with own_builds():
        call(argv, sound)
        assert [entry.status for entry in load_baseline(baseline).entries] == [status]
        good = baseline.read_bytes()
        path = design.parent / INTEGRITY
        editing = _Editing(tmp_path, _edited(path), when)
        code, out, err = call(argv, replace(sound, runner=editing.services))
    assert f"{path}: {FILE_CHANGED}" in out
    reason = "its error in the report says why, and the file keeps the result it has of it"
    assert (code, err) == (EXIT_ERROR, f"--write-baseline: nothing written: L2 did not run: {reason}\n")
    assert baseline.read_bytes() == good


@pytest.mark.req("TST-027", "REC-030")
def test_a_design_that_loads_no_more_because_a_file_of_it_changed_is_told_by_the_change(tmp_path: Path) -> None:
    """An override broken while the run is made of it: the report's error is the change, not a design that does not
    load."""
    design, case = whole(tmp_path)
    baseline = tmp_path / "next.yaml"
    argv = ["suite", str(case.parent), "--out", str(tmp_path / "runs"), "--write-baseline", str(baseline)]
    sound = replace(default_services(), runner=core_services(tmp_path), designs_root=tmp_path)
    path = design.parent / MATERIALS

    def broken() -> None:
        path.write_text("{", encoding="utf-8")

    with own_builds():
        call(argv, sound)
        good = baseline.read_bytes()
        editing = _Editing(tmp_path, broken, "build")
        code, out, err = call(argv, replace(sound, runner=editing.services))
    assert FILE_CHANGED in out
    reason = "its error in the report says why, and the file keeps the result it has of it"
    assert (code, err) == (EXIT_ERROR, f"--write-baseline: nothing written: L2 did not run: {reason}\n")
    assert baseline.read_bytes() == good


@pytest.mark.req("FAC-012", "SCO-010", "SCO-011")
def test_the_printed_diff_names_the_design_file_that_changed(tmp_path: Path) -> None:
    """As `--report` does, under the case's line; the facade's entry has the line as `files`."""
    design, case = whole(tmp_path)
    services = replace(default_services(), runner=core_services(tmp_path), designs_root=tmp_path)
    argv = ["suite", str(case.parent), "--out", str(tmp_path / "runs")]
    unchanged = "  unchanged: L2/angle (pass -> pass)\n"
    with own_builds():
        assert call([*argv, "--write-baseline", str(case.parent / "baseline.yaml")], services)[0] == EXIT_PASS
        code, out, _ = call(argv, services)
        assert code == EXIT_PASS
        assert unchanged in out
        assert "the design's files" not in out
        _edited(design.parent / INTEGRITY)()
        report = tmp_path / "report.md"
        code, out, _ = call([*argv, "--report", str(report)], services)
        assert code == EXIT_PASS
        line = f"{SINCE}{INTEGRITY}"
        assert f"{unchanged}    L2: {line}\n" in out
        assert f"  - L2: {line}\n" in report.read_text(encoding="utf-8")
        _edited(design.parent / INTEGRITY)()
        summary = Facade(services).run_suite(case.parent, out_dir=tmp_path / "runs")
    (entry,) = summary.diff
    # With the baseline's own archive gone the baseline names the file.
    assert (entry.files, entry.values) == (line, None)


@pytest.mark.req("FAC-012", "SCO-010", "SCO-012")
def test_the_printed_diff_shows_both_values_where_one_moved_and_grows_by_no_line(tmp_path: Path) -> None:
    """In the terminal and in the Markdown report alike; the facade's entry has them as `values`."""
    _, case = whole(tmp_path)
    services = replace(default_services(), runner=core_services(tmp_path), designs_root=tmp_path)
    target = case.parent / "baseline.yaml"
    argv = ["suite", str(case.parent), "--out", str(tmp_path / "runs")]
    with own_builds():
        assert call([*argv, "--write-baseline", str(target)], services)[0] == EXIT_PASS
        _, same, _ = call(argv, services)
        (measured,) = [entry.measured for entry in load_baseline(target).entries]
        assert isinstance(measured, Quantity)
        text = target.read_text(encoding="utf-8")
        assert text.count(f"measured: {measured.text}\n") == 1
        target.write_text(text.replace(measured.text, "0.0123456 rad"), encoding="utf-8")
        report = tmp_path / "report.md"
        code, moved, _ = call([*argv, "--report", str(report)], services)
        summary = Facade(services).run_suite(case.parent, out_dir=tmp_path / "runs")
    assert code == EXIT_PASS
    both = f"0.0123 -> {measured.value:.3g} rad"
    assert "  unchanged: L2/angle (pass -> pass)\n" in same
    assert f"  unchanged: L2/angle (pass -> pass): {both}\n" in moved
    assert f"- L2 / angle: pass -> pass: {both}\n" in report.read_text(encoding="utf-8")
    assert len(moved.splitlines()) == len(same.splitlines()) + 1  # The line that names the Markdown report.
    (entry,) = summary.diff
    assert (entry.files, entry.values) == (None, both)


@pytest.mark.req("TST-027", "TST-032")
def test_a_run_that_errors_ends_the_same_with_write_baseline(tmp_path: Path) -> None:
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    baseline = tmp_path / "next.yaml"
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    services = cli_services(tmp_path, error_tick=3)
    code, out, err = call(argv, services)
    assert (code, err) == (EXIT_ERROR, "")
    written = call([*argv, "--write-baseline", str(baseline)], services)
    assert written == (code, f"{out}baseline: {baseline}\n", err)
    assert "status: error\n" in baseline.read_text(encoding="utf-8")


@pytest.mark.req("TST-027", "SCO-012")
def test_a_file_that_cannot_be_written_is_an_error_beside_the_suites_report(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    services = cli_services(tmp_path)
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    code, plain, _ = call(argv, services)
    assert code == EXIT_PASS
    nowhere = tmp_path / "absent" / "report.md"
    refused = f"error: --report: {nowhere}: no such folder: {nowhere.parent}\n"
    assert call([*argv, "--report", str(nowhere)], services) == (EXIT_ERROR, "", refused)
    folder = tmp_path / "folder"
    folder.mkdir()
    code, out, err = call([*argv, "--report", str(folder)], services)
    assert (code, out) == (EXIT_ERROR, plain)
    assert err.startswith(f"--report: {folder}: ")
    assert err.count("\n") == 1

    def full(path: Path, baseline: object) -> None:
        raise OSError(errno.ENOSPC, "No space left on device")

    monkeypatch.setattr(facade_service, "write_baseline", full)
    target = tmp_path / "next.yaml"
    written = call([*argv, "--write-baseline", str(target)], services)
    assert written == (EXIT_ERROR, plain, f"--write-baseline: {target}: No space left on device\n")


@pytest.mark.req("REC-012", "SCO-012")
def test_a_runs_folder_that_cannot_be_made_is_refused_before_any_case_runs(tmp_path: Path) -> None:
    """A file on the folder's path, at its end or above it: one error line naming the file, exit code 2, no run."""
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    blocked = tmp_path / "taken"
    blocked.write_text("", encoding="utf-8")
    services = cli_services(tmp_path)
    targets = [(blocked, blocked), (blocked / "runs", blocked), (blocked / "a" / "b", blocked)]
    nowhere = tmp_path / "nowhere"
    if os.name != "nt":  # Windows makes a symbolic link only with a privilege.
        nowhere.symlink_to(tmp_path / "absent")
        targets += [(nowhere, nowhere), (nowhere / "runs", nowhere)]
    for target, on_path in targets:
        refused = (EXIT_ERROR, "", f"error: --out: {target}: {on_path} is not a folder\n")
        assert call(["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(target)], services) == refused
        case = ["run", str(suite / "M1.yaml"), "--set", "link_mass=1 kg", "--out", str(target)]
        assert call(case, services) == refused
    fresh = tmp_path / "new" / "deeper"
    assert call(["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(fresh)], services)[0] == EXIT_PASS
    assert (fresh / "demo_report.txt").is_file()


@pytest.mark.req("SCO-012")
def test_a_suite_report_that_cannot_be_written_is_an_error_line_and_its_text_is_printed(tmp_path: Path) -> None:
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    services = cli_services(tmp_path)
    runs = tmp_path / "runs"
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(runs)]
    code, plain, _ = call(argv, services)
    assert code == EXIT_PASS
    report = runs / "demo_report.txt"
    report.unlink()
    report.mkdir()
    code, out, err = call(argv, services)
    assert (code, out) == (EXIT_ERROR, plain.replace(f"report: {report}\n", ""))
    assert err.startswith(f"--out: {report}: ")
    assert err.count("\n") == 1


@pytest.mark.req("TST-027")
def test_a_suite_folder_no_baseline_can_name_is_refused_before_any_case_runs(tmp_path: Path) -> None:
    suite = tmp_path / "Demo-1"
    write_case(suite, MACHINE_CASE)
    services = cli_services(tmp_path)
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    code, out, err = call([*argv, "--write-baseline", str(tmp_path / "next.yaml")], services)
    assert (code, out) == (EXIT_ERROR, "")
    assert err.startswith("error: --write-baseline: suite folder 'Demo-1': ")
    assert err.endswith("rename it or give it a suite.yaml\n")
    assert not (tmp_path / "runs").exists()
    assert call(argv, services)[0] == EXIT_PASS


@pytest.mark.req("TST-027")
def test_a_broken_case_file_is_not_a_second_design(tmp_path: Path) -> None:
    """The suite's design is the one its other cases name; the broken case's own error is what is reported."""
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    write_case(suite, "id: M2\n  criteria: [\n", "M2.yaml")
    services = cli_services(tmp_path)
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    code, out, err = call(argv, services)
    assert code == EXIT_ERROR
    assert "more than one design" not in out + err
    assert "M2.yaml: " in out + err
    (suite / "suite.yaml").write_text(SUITE_FILE.replace("[M1.yaml]", "[M1.yaml, M2.yaml]"), encoding="utf-8")
    (suite / "baseline.yaml").write_text(unrun_baseline("demo", ["M1", "M2"]), encoding="utf-8")
    code, out, err = call(argv, services)
    assert code == EXIT_ERROR
    assert "is written against" not in out + err
    assert "M2.yaml: " in out + err


@pytest.mark.req("TST-027", "TST-032")
def test_a_summary_that_makes_no_baseline_says_so(tmp_path: Path) -> None:
    """Two case files of one id pass on their own and cannot share a baseline (its entries are per case id): the
    suite's report stands, the reason is on stderr with exit code 2 and no baseline is written. So for a run without
    an archive, which has no identity for a baseline."""
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    write_case(suite, MACHINE_CASE, "M1_again.yaml")
    baseline = tmp_path / "next.yaml"
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    services = cli_services(tmp_path)
    code, out, err = call(argv, services)
    assert (code, err) == (EXIT_PASS, "")
    argv += ["--write-baseline", str(baseline)]
    refused = "--write-baseline: suite demo: entries[1]: duplicate entry M1/final_angle\n"
    assert call(argv, services) == (EXIT_ERROR, out, refused)
    # The diff against the suite's own baseline needs the same summary, so it names the same reason.
    own = suite / "baseline.yaml"
    (suite / "M1_again.yaml").rename(tmp_path / "again.yaml")
    assert call([*argv[:-1], str(own)], services)[0] == EXIT_PASS
    (tmp_path / "again.yaml").rename(suite / "M1_again.yaml")
    code, _, err = call(argv[:-2], services)
    assert (code, err) == (EXIT_ERROR, "baseline: suite demo: entries[1]: duplicate entry M1/final_angle\n")
    own.unlink()
    (suite / "M1_again.yaml").unlink()
    assert services.runner is not None
    unarchived = replace(services, runner=replace(services.runner, archiver=None))
    code, _, err = call(argv, unarchived)
    assert (code, err) == (EXIT_ERROR, "--write-baseline: M1: a baseline needs the run's archive identity\n")
    assert not baseline.exists()


# ===== replay ==========================================================


@pytest.mark.req("TST-033")
def test_replay_prints_the_event_timeline_from_the_archive_alone(tmp_path: Path) -> None:
    services = cli_services(tmp_path)
    case = write_case(tmp_path / "cases", MACHINE_CASE)
    call(["run", str(case), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")], services)
    no_engine = CliServices(None, FakeArchiveReader())
    code, out, _ = call(["replay", str(tmp_path / "runs" / "M1-seed7.h5")], no_engine)
    assert code == EXIT_PASS
    assert out == (
        "Run M1-seed7: case M1, design machine 0.1.0, seed 7, controller mode native\n"
        "    0.002000 s  operator  operator_message  home\n"
        "    0.003000 s  operator  operator_message  target\n"
        "ended: end_time at 0.01 s\n"
    )


def test_replay_of_a_missing_archive_or_without_a_reader_is_an_error(tmp_path: Path) -> None:
    code, _, err = call(["replay", str(tmp_path / "none.h5")], CliServices(None, FakeArchiveReader()))
    assert (code, err) == (EXIT_ERROR, f"error: {tmp_path / 'none.h5'}: no such archive\n")
    assert call(["replay", str(tmp_path / "none.h5")])[0] == EXIT_ERROR


# ===== serve ===========================================================


SERVE_URL = r"http://127\.0\.0\.1:(\d+)/\?token=([A-Za-z0-9_-]+)\n"


@pytest.mark.req("VIE-012")
def test_serve_check_prints_the_page_url_and_exits_0(tmp_path: Path) -> None:
    """`serve --check` starts the facade with the browser client on 127.0.0.1, prints the one URL line and stops."""
    services = CliServices(files_root=tmp_path)
    code, out, err = call(
        ["serve", "--check", "--files-root", str(tmp_path), "--runs", str(tmp_path / "runs")], services
    )
    assert (code, err) == (EXIT_PASS, "")
    match = re.fullmatch(SERVE_URL, out)
    assert match is not None, out
    assert int(match.group(1)) > 0
    assert len(match.group(2)) >= 32
    again = call(["serve", "--check"], services)[1]
    assert re.fullmatch(SERVE_URL, again) is not None
    assert again != out


@pytest.mark.req("VIE-012")
def test_serve_on_a_port_in_use_exits_2(tmp_path: Path) -> None:
    with socket.socket() as taken:
        taken.bind(("127.0.0.1", 0))
        taken.listen()
        port = taken.getsockname()[1]
        code, out, err = call(["serve", "--check", "--port", str(port)], CliServices(files_root=tmp_path))
    assert (code, out) == (EXIT_ERROR, "")
    assert err.startswith("error: ")


@pytest.mark.req("VIE-012")
def test_serve_rejects_a_bad_port_as_a_usage_error(tmp_path: Path) -> None:
    assert call(["serve", "--port", "http"], CliServices(files_root=tmp_path))[0] == EXIT_ERROR


@pytest.mark.req("VIE-012")
def test_serve_check_runs_from_the_console_entry() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "mechsim.cli", "serve", "--check"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
        timeout=60,
    )
    assert result.returncode == EXIT_PASS, result.stderr
    assert re.fullmatch(SERVE_URL, result.stdout) is not None


# ===== headless ========================================================


@pytest.mark.req("TST-035")
def test_the_cli_runs_with_no_display_and_loads_no_display_module() -> None:
    environment = {key: value for key, value in os.environ.items() if key not in ("DISPLAY", "WAYLAND_DISPLAY")}
    script = (
        "import sys\nfrom mechsim.cli import main\n"
        "code = main(['validate', 'designs/pendulum/design.yaml'])\n"
        "display = ('PySide6', 'PySide2', 'PyQt5', 'PyQt6', 'tkinter', 'matplotlib', 'OpenGL', 'pyqtgraph')\n"
        "print(code, sorted(name for name in sys.modules if name.split('.')[0] in display))\n"
    )
    result = subprocess.run(
        [sys.executable, "-c", script], cwd=ROOT, env=environment, capture_output=True, text=True, check=False
    )
    assert result.stdout.splitlines()[-1] == "0 []"
    module = subprocess.run(
        [sys.executable, "-m", "mechsim.cli", "validate", "designs/pendulum/design.yaml"],
        cwd=ROOT,
        env=environment,
        capture_output=True,
        text=True,
        check=False,
    )
    assert module.returncode == EXIT_PASS


# ===== import-urdf and fea-import through the facade (TST-034, FAC-021, FAC-022) =====

URDF_FIXTURE = ROOT / "tests" / "fixtures" / "urdf" / "pendulum.urdf"
URDF_MATERIAL = "aluminium_6063_t5_extrusion"
FEA_MEMBER = "  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n"


def _cantilever(path: Path) -> Path:
    text = (ROOT / "designs" / "cantilever_beam" / "design.yaml").read_text(encoding="utf-8")
    path.write_text(text, encoding="utf-8")
    return path


def _fea_result(path: Path, version: str) -> Path:
    path.write_text(f"schema_version: 1\ndesign_version: {version}\nmembers:\n{FEA_MEMBER}", encoding="utf-8")
    return path


@pytest.mark.req("TST-034", "FAC-021", "DES-021")
def test_import_urdf_writes_the_module_entry_point_bytes_and_prints_its_line(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    from mechsim.design import urdf

    urdf_path = tmp_path / "pendulum.urdf"
    urdf_path.write_bytes(URDF_FIXTURE.read_bytes())
    arguments = [str(urdf_path), "--out", str(tmp_path / "cli.yaml"), "--material", URDF_MATERIAL]
    code, out, err = call(["import-urdf", *arguments, "--process", "extrusion", "--files-root", str(tmp_path)])
    assert (code, out, err) == (EXIT_PASS, f"wrote {tmp_path / 'cli.yaml'}\n", "")
    module_arguments = [str(urdf_path), "--out", str(tmp_path / "module.yaml"), "--material", URDF_MATERIAL]
    assert urdf.main([*module_arguments, "--process", "extrusion"]) == 0
    assert capsys.readouterr().out == f"wrote {tmp_path / 'module.yaml'}\n"
    assert (tmp_path / "cli.yaml").read_bytes() == (tmp_path / "module.yaml").read_bytes()


@pytest.mark.req("TST-034", "FAC-021")
def test_import_urdf_confines_paths_to_the_current_folder_unless_given_a_root(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "pendulum.urdf").write_bytes(URDF_FIXTURE.read_bytes())
    monkeypatch.chdir(tmp_path)
    code, out, err = call(["import-urdf", "pendulum.urdf", "--out", "here.yaml", "--material", URDF_MATERIAL])
    assert (code, out, err) == (EXIT_PASS, "wrote here.yaml\n", "")
    code, out, err = call(["import-urdf", "pendulum.urdf", "--out", "../escaped.yaml"])
    assert (code, out) == (EXIT_ERROR, "")
    # The path is echoed in the platform's own spelling (..\\escaped.yaml on Windows); the root is the current folder.
    assert err == f"error: {Path('../escaped.yaml')}: outside the files root {tmp_path.resolve()}\n"
    assert err.count("\n") == 1
    assert not (tmp_path.parent / "escaped.yaml").exists()


@pytest.mark.req("TST-034", "FAC-021", "DES-021")
def test_import_urdf_errors_are_one_error_line_and_usage_errors_exit_2(tmp_path: Path) -> None:
    (tmp_path / "loop.urdf").write_text('<robot name="r"><link name="a"/><link name="b"/></robot>', encoding="utf-8")
    root = ["--files-root", str(tmp_path)]
    code, out, err = call(["import-urdf", str(tmp_path / "loop.urdf"), "--out", str(tmp_path / "l.yaml"), *root])
    assert (code, out) == (EXIT_ERROR, "")
    assert err.startswith("error: ")
    assert "loop.urdf" in err
    assert err.count("\n") == 1
    assert not (tmp_path / "l.yaml").exists()
    assert call(["import-urdf", str(tmp_path / "loop.urdf"), *root])[0] == EXIT_ERROR
    assert call(["import-urdf", "x.urdf", "--out", "x.yaml", "--process", "cast"])[0] == EXIT_ERROR


@pytest.mark.req("TST-034", "FAC-022", "INT-034", "INT-035")
def test_fea_import_writes_the_module_calibration_and_refuses_a_version_mismatch(tmp_path: Path) -> None:
    from mechsim.integrity import fea_import

    design = _cantilever(tmp_path / "design.yaml")
    reference = _cantilever(tmp_path / "reference.yaml")
    result = _fea_result(tmp_path / "result.yaml", "1.0.0")
    root = ["--files-root", str(tmp_path)]
    code, out, err = call(["fea-import", str(result), "--design", str(design), *root])
    module_out = io.StringIO()
    assert fea_import.main([str(result), "--design", str(reference)], out=module_out, err=io.StringIO()) == 0
    assert (code, err) == (EXIT_PASS, "")
    assert out == module_out.getvalue().replace(str(reference), str(design))
    assert out == f"{design}: calibrated bar from {result} (source fea)\n"
    assert design.read_bytes() == reference.read_bytes()
    before = design.read_bytes()
    other = _fea_result(tmp_path / "other.yaml", "2.0.0")
    code, out, err = call(["fea-import", str(other), "--design", str(design), *root])
    assert (code, out) == (EXIT_ERROR, "")
    assert err.startswith("error: ")
    assert err.count("\n") == 1
    assert "design version 2.0.0" in err
    assert "version 1.0.0" in err
    assert design.read_bytes() == before


@pytest.mark.req("TST-034", "FAC-022")
def test_fea_import_usage_and_path_errors_exit_2(tmp_path: Path) -> None:
    design = _cantilever(tmp_path / "design.yaml")
    result = _fea_result(tmp_path / "result.yaml", "1.0.0")
    assert call(["fea-import", str(result)])[0] == EXIT_ERROR
    # The root is given so both inputs lie under it on any platform (a root of "/" is the working folder's drive on
    # Windows, which need not hold the temporary folder): the missing design is reached, not the confinement.
    root = ["--files-root", str(tmp_path)]
    code, _out, err = call(["fea-import", str(result), "--design", str(tmp_path / "none.yaml"), *root])
    assert code == EXIT_ERROR
    assert err == f"error: --design {tmp_path / 'none.yaml'}: no such file\n"
    # Under another root the result is refused first, with the confinement message (FAC-022). Another drive is the same
    # refusal: test_facade_service's Windows anchor cases.
    elsewhere = tmp_path / "x"
    code, _out, err = call(["fea-import", str(result), "--design", str(design), "--files-root", str(elsewhere)])
    assert code == EXIT_ERROR
    assert err == f"error: {result}: outside the files root {elsewhere.resolve()}\n"


def _beam_elsewhere(root: Path, name: str, integrity: str | None) -> tuple[Path, Path]:
    """The reference cantilever copied under `root`, outside every default root, as design `name`, with its case cut
    to 0.2 s (the integrity table needs a recording, not the settled window) beside it."""
    folder = root / name
    folder.mkdir(parents=True)
    design = (ROOT / "designs" / "cantilever_beam" / "design.yaml").read_text(encoding="utf-8")
    (folder / "design.yaml").write_text(design.replace("name: cantilever_beam", f"name: {name}"), encoding="utf-8")
    if integrity is not None:
        (folder / "integrity.yaml").write_text(integrity, encoding="utf-8")
    case = (ROOT / "test_cases" / "cantilever_beam" / "B1_cantilever.yaml").read_text(encoding="utf-8")
    case = case.replace("name: cantilever_beam", f"name: {name}").replace("at: 6 s", "at: 0.2 s")
    (root / "B1_cantilever.yaml").write_text(case, encoding="utf-8")
    return folder / "design.yaml", root / "B1_cantilever.yaml"


RATED_MOUNT = (
    "schema_version: 1\nchecks:\n  - check: fastener\n    parameters:\n      ratings:\n        bar_mount: 1 N\n"
)


@pytest.mark.req("INT-002", "INT-022", "INT-023", "FAC-013")
def test_a_run_reads_the_integrity_file_beside_its_own_design_file(tmp_path: Path) -> None:
    # The copy rates the mount at 1 N. The mount carries the bar's weight, w L = 7.70085 N/m x 1 m = 7.70 N (the case's
    # own derivation: w L^4 / (8 E I) = 5.634768e-3 m with E I = 170.8333 N m^2 gives L = 1 m), as the mean reaction of
    # the run, so its peak is at least 7.70 N > 1 N: the post-run row is flagged at the copy's limit 1 N and tier 1
    # (on because the copy lists `fastener`) crosses. The shipped `integrity.yaml` lists no fastener check: a run that
    # read it would carry no fastener row and no crossing.
    design, case = _beam_elsewhere(tmp_path / "elsewhere", "cantilever_beam", RATED_MOUNT)
    out = tmp_path / "out"
    _code, text, err = call(["run", str(case), "--design", str(design), "--out", str(out)])
    assert err == ""
    assert "bar_mount fastener_load" in text
    report = json.loads((out / "B1-seed0.integrity.json").read_text(encoding="utf-8"))
    (fastener,) = [check for check in report["checks"] if check["check"] == "fastener"]
    (row,) = fastener["rows"]
    print(f"mount rating 1 N (the copy's), peak {row['value']} N against the weight 7.70 N")
    assert (row["subject"], row["limit"], row["flags"]) == ("bar_mount", 1.0, ["fastener_margin_below_minimum"])
    assert row["value"] >= 7.70085 * (1 - 1e-3)
    shipped_out = tmp_path / "shipped"
    shipped_case = tmp_path / "B1_cantilever.yaml"
    shipped_case.write_bytes(case.read_bytes())
    _code, text, err = call(["run", str(shipped_case), "--out", str(shipped_out)])
    assert err == ""
    assert "fastener_load" not in text
    shipped = json.loads((shipped_out / "B1-seed0.integrity.json").read_text(encoding="utf-8"))
    assert "fastener" not in [check["check"] for check in shipped["checks"]]


@pytest.mark.req("INT-002", "INT-022")
def test_a_design_of_a_new_name_gets_its_own_table_and_one_without_the_file_none(tmp_path: Path) -> None:
    # Ruling 27: the table comes from `integrity.yaml` beside the design file, wherever that lies; no file, no table.
    design, case = _beam_elsewhere(tmp_path / "named", "beam_copy", "schema_version: 1\n")
    out = tmp_path / "out"
    call(["run", str(case), "--design", str(design), "--out", str(out)])
    report = json.loads((out / "B1-seed0.integrity.json").read_text(encoding="utf-8"))
    assert [check["check"] for check in report["checks"]] == ["strength", "deflection"]
    bare, bare_case = _beam_elsewhere(tmp_path / "bare", "beam_bare", None)
    bare_out = tmp_path / "bare_out"
    call(["run", str(bare_case), "--design", str(bare), "--out", str(bare_out)])
    assert (bare_out / "B1-seed0.h5").is_file()
    assert not (bare_out / "B1-seed0.integrity.json").exists()
