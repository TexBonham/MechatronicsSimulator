"""Gantry cases run through the runner in a chosen controller mode (ADR 0019; brief M4-R2d): the shipped case file
copied with its `controller_mode` switched and its baseline line dropped (the copy lies outside the suite), each run
timed in wall seconds."""

from __future__ import annotations

import time
from dataclasses import dataclass, replace
from pathlib import Path

from mechsim.record import RunArchive
from mechsim.record.tick import RecordedEvent
from mechsim.testing.core_driver import RecordArchiver, core_services
from mechsim.testing.runner import RunResult, run_case
from mechsim.testing.schema import ROOT

GANTRY = ROOT / "test_cases" / "gantry"
NATIVE_LINE = "controller_mode: native\n"
BASELINE_LINE = "\nbaseline: baseline.yaml\n"
QUIET_KINDS = ("bus_transaction", "approximation")


def mode_case(name: str, mode: str, directory: Path) -> Path:
    """`test_cases/gantry/<name>.yaml` as `<directory>/<name>_<mode>.yaml` with `controller_mode: <mode>`."""
    text = (GANTRY / f"{name}.yaml").read_text(encoding="utf-8")
    assert text.count(NATIVE_LINE) == 1, name
    assert text.count(BASELINE_LINE) == 1, name
    text = text.replace(NATIVE_LINE, f"controller_mode: {mode}\n").replace(BASELINE_LINE, "\n")
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{name}_{mode}.yaml"
    path.write_text(text, encoding="utf-8")
    return path


@dataclass(frozen=True)
class TimedRun:
    result: RunResult
    wall_s: float

    @property
    def archive(self) -> Path:
        assert self.result.archive is not None, self.result.score.error
        return self.result.archive


def timed_run(case: Path, out: Path, mode: str) -> TimedRun:
    """One run of `case` through the runner with an archive under `out`; the archive records `mode` as the run's
    controller mode, so a comparison of modes cannot pass on two runs of one mode."""
    services = core_services()
    assert isinstance(services.archiver, RecordArchiver)
    services = replace(services, archiver=services.archiver.for_run(services.designs_root, [case]))
    start = time.monotonic()
    result = run_case(case, services, None, out)
    run = TimedRun(result, time.monotonic() - start)
    if result.archive is not None:
        check_archive_mode(result.archive, mode)
    return run


def check_archive_mode(archive: Path, mode: str) -> None:
    with RunArchive(archive) as reader:
        recorded = reader.identity.controller_mode
    assert recorded == mode, f"{archive}: the archive records controller_mode {recorded!r}, the run asked for {mode!r}"


def run_mode(name: str, mode: str, directory: Path) -> TimedRun:
    return timed_run(mode_case(name, mode, directory / "case"), directory / "archive", mode)


def plant_events(archive: Path) -> list[RecordedEvent]:
    """The run's events other than bus transactions and approximation lines, in record order."""
    with RunArchive(archive) as reader:
        return [event for _, event in reader.events() if event.kind not in QUIET_KINDS]
