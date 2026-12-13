"""Gantry cases run through the runner in a chosen controller mode (ADR 0019; brief M4-R2d): the shipped case file
copied with its `controller_mode` switched and its baseline line dropped (the copy lies outside the suite), each run
timed in wall seconds. Which runtime ran is proven by what only the emulated one leaves (brief M4-R3b): its session
directory `<work_dir>/renode-controller/<pid>-<n>/` with the Renode child's `renode.log` (`core/controller/CLAUDE.md`);
the archive's `controller_mode` is copied from the case file, so it shows only what the run asked for."""

from __future__ import annotations

import os
import shutil
import time
from dataclasses import dataclass, replace
from pathlib import Path

from mechsim.record import RunArchive
from mechsim.record.tick import RecordedEvent
from mechsim.testing.core_driver import RecordArchiver, core_services
from mechsim.testing.core_wiring import work_directory
from mechsim.testing.runner import RunResult, run_case
from mechsim.testing.schema import ROOT

GANTRY = ROOT / "test_cases" / "gantry"
NATIVE_LINE = "controller_mode: native\n"
BASELINE_LINE = "\nbaseline: baseline.yaml\n"
QUIET_KINDS = ("bus_transaction", "approximation")
SESSIONS = "renode-controller"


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
    """One run of `case` through the runner with an archive under `out`: an emulated run created exactly one Renode
    session of this process with a non-empty `renode.log`, a native run none, and the archive records `mode`, so a
    comparison of modes cannot pass on two runs of one runtime. A run without an archive fails here."""
    services = core_services()
    assert isinstance(services.archiver, RecordArchiver)
    services = replace(services, archiver=services.archiver.for_run(services.designs_root, [case]))
    sessions = session_root()
    remove_leftover_sessions(sessions, LEFTOVER_SESSIONS)
    before = renode_sessions(sessions)
    start = time.monotonic()
    result = run_case(case, services, None, out)
    run = TimedRun(result, time.monotonic() - start)
    assert result.archive is not None, f"{case.name} ({mode}): the run wrote no archive: {result.score.error}"
    check_runtime_sessions(sessions, before, renode_sessions(sessions), mode)
    check_archive_mode(result.archive, mode)
    return run


def session_root() -> Path:
    """Where the emulated runtime makes its session directories for a run through the core driver."""
    return work_directory() / SESSIONS


def renode_sessions(root: Path, pid: int | None = None) -> set[str]:
    """The names of the session directories under `root` made by process `pid` (this one by default): `<pid>-<n>`.
    Other xdist workers' sessions, in the same directory, carry their own pid."""
    if pid is None:
        pid = os.getpid()
    if not root.is_dir():
        return set()
    prefix = f"{pid}-"
    return {path.name for path in root.iterdir() if path.is_dir() and path.name.startswith(prefix)}


def check_runtime_sessions(root: Path, before: set[str], after: set[str], mode: str) -> None:
    """An emulated run created exactly one session directory (`after` less `before`) whose `renode.log` exists and is
    non-empty; any other run created none."""
    created = sorted(after - before)
    if mode != "emulated":
        assert created == [], f"a {mode} run created Renode sessions {created} under {root}"
        return
    assert len(created) == 1, f"an emulated run created {len(created)} Renode sessions under {root}, not 1: {created}"
    log = root / created[0] / "renode.log"
    assert log.is_file(), f"an emulated run's session {created[0]} has no renode.log: {log}"
    assert log.stat().st_size > 0, f"an emulated run's session {created[0]} has an empty renode.log: {log}"


def remove_leftover_sessions(root: Path, leftovers: frozenset[str]) -> None:
    """Removes the `leftovers` still under `root`: an ended process's sessions under the pid this one reuses, which
    the runtime would reuse (its counter starts at 0 in each process), so that a session this run makes is new."""
    for name in sorted(leftovers & renode_sessions(root)):
        shutil.rmtree(root / name)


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


# This process's sessions present at import, during collection, before it made any: ended processes' leftovers.
LEFTOVER_SESSIONS = frozenset(renode_sessions(session_root()))
