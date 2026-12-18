"""The emulated runs' mode check (briefs M4-R3, M4-R3b): CTL-015 compares a native and an emulated run and CTL-022 two
emulated runs, so a run whose runtime was not the one asked for must fail the helper, or both would pass on a
regression that ignored the mode. The archive's `controller_mode` is copied from the case file, so the runtime is
proven by what only the emulated one leaves: one new session directory of this process under the run's controller
work directory, holding a non-empty `renode.log`."""

from __future__ import annotations

import os
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest

from mechsim.record import Recorder
from mechsim.testing.core_wiring import controller_party
from tests.acceptance.emulated_support import (
    GANTRY,
    WorstTick,
    check_archive_mode,
    check_runtime_sessions,
    mode_case,
    mode_text,
    over_budget,
    reached_end,
    read_worst_tick,
    remove_leftover_sessions,
    renode_sessions,
    session_root,
    tick_bound_cycles,
    tick_budget_cycles,
    timed_run,
)
from tests.unit.test_record_support import BASE_RATE, finished, identity, synthetic_rows

PID = os.getpid()


def _archive(path: Path, mode: str) -> Path:
    recorder = Recorder(BASE_RATE)
    rows = synthetic_rows(3, 4)
    for row in rows:
        recorder.write_row(row)
    recorder.flush(path, identity(controller_mode=mode), finished(len(rows)))
    return path


def _session(root: Path, name: str, log: str | None = "Renode, version 1.17.1\n") -> str:
    (root / name).mkdir(parents=True)
    if log is not None:
        (root / name / "renode.log").write_text(log, encoding="utf-8")
    return name


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
@pytest.mark.parametrize("mode", ["native", "emulated"])
def test_the_archive_records_the_mode_the_run_asked_for(mode: str, tmp_path: Path) -> None:
    check_archive_mode(_archive(tmp_path / "run.h5", mode), mode)


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
@pytest.mark.parametrize(("recorded", "asked"), [("native", "emulated"), ("emulated", "native"), ("none", "emulated")])
def test_another_recorded_mode_fails_the_run(recorded: str, asked: str, tmp_path: Path) -> None:
    archive = _archive(tmp_path / "run.h5", recorded)
    with pytest.raises(AssertionError, match=f"records controller_mode '{recorded}', the run asked for '{asked}'"):
        check_archive_mode(archive, asked)


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
def test_the_sessions_are_this_processs_directories_only(tmp_path: Path) -> None:
    """xdist workers share the work directory, each with its own pid prefix; a pid that is a prefix of another's
    (12 of 123) is not mistaken for it, and a file is not a session."""
    assert renode_sessions(tmp_path / "absent", 12) == set()
    for name in ("12-0", "12-7", "123-0", "1-2", "x12-0"):
        _session(tmp_path, name)
    (tmp_path / "12-9").write_text("not a session", encoding="utf-8")
    assert renode_sessions(tmp_path, 12) == {"12-0", "12-7"}
    assert renode_sessions(tmp_path, 123) == {"123-0"}
    assert renode_sessions(tmp_path, 99) == set()


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
def test_an_emulated_run_with_one_new_session_and_its_log_passes(tmp_path: Path) -> None:
    before = {_session(tmp_path, f"{PID}-0")}
    _session(tmp_path, f"{PID}-1")
    assert check_runtime_sessions(tmp_path, before, renode_sessions(tmp_path), "emulated") == f"{PID}-1"


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
@pytest.mark.parametrize(
    ("made", "message"),
    [
        (lambda root: None, "created 0 Renode sessions"),
        (lambda root: (_session(root, f"{PID}-1"), _session(root, f"{PID}-2")), "created 2 Renode sessions"),
        (lambda root: _session(root, f"{PID}-1", None), "has no renode.log"),
        (lambda root: _session(root, f"{PID}-1", ""), "has an empty renode.log"),
        (lambda root: _session(root, f"{PID + 1}-0"), "created 0 Renode sessions"),
    ],
    ids=["none", "two", "no-log", "empty-log", "another-process"],
)
def test_an_emulated_run_without_exactly_one_logged_session_fails(
    made: Callable[[Path], Any], message: str, tmp_path: Path
) -> None:
    before = {_session(tmp_path, f"{PID}-0")}
    made(tmp_path)
    with pytest.raises(AssertionError, match=message):
        check_runtime_sessions(tmp_path, before, renode_sessions(tmp_path), "emulated")


@pytest.mark.req("CTL-015")
def test_a_native_run_creates_no_session(tmp_path: Path) -> None:
    before = {_session(tmp_path, f"{PID}-0")}
    assert check_runtime_sessions(tmp_path, before, renode_sessions(tmp_path), "native") is None
    _session(tmp_path, f"{PID}-1")
    with pytest.raises(AssertionError, match=rf"a native run created Renode sessions \['{PID}-1'\]"):
        check_runtime_sessions(tmp_path, before, renode_sessions(tmp_path), "native")


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
def test_a_dead_processs_sessions_under_this_pid_are_removed_before_a_run(tmp_path: Path) -> None:
    """A directory `<pid>-<n>` left by an ended process whose pid this one reuses would be reused by the runtime (its
    counter starts at 0 in every process) and so never be new; the leftovers, this pid's sessions present when the
    module was imported (before this process made any), are removed before a run, this process's own are kept."""
    leftover = _session(tmp_path, f"{PID}-0")
    own = _session(tmp_path, f"{PID}-1")
    other = _session(tmp_path, f"{PID + 1}-0")
    remove_leftover_sessions(tmp_path, frozenset({leftover, f"{PID}-5"}))
    assert sorted(path.name for path in tmp_path.iterdir()) == sorted([own, other])


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
def test_a_run_without_an_archive_fails(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """An emulated run with no Renode to start ends before t = 0, with no archive: the helper fails it rather than
    returning a run a comparison would skip."""
    monkeypatch.delenv("MECHSIM_RENODE_PATH", raising=False)
    case = mode_case("G1", "emulated", tmp_path / "case")
    with pytest.raises(AssertionError, match=r"G1_emulated.yaml \(emulated\): the run wrote no archive"):
        timed_run(case, tmp_path / "out", "emulated")


@pytest.mark.req("CTL-015")
@pytest.mark.req("CTL-022")
def test_an_emulated_case_run_by_the_native_runtime_fails(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The stage review's probe: the driver's controller party drops the Renode settings, so G1's emulated case runs
    natively and its archive still records `emulated`; no session directory is made, and the helper fails the run."""
    asked: list[bool] = []

    def ignoring_mode(build: Any, control_rate: Any, work_dir: Path, renode: Any = None, seed: int = 0) -> Any:
        asked.append(renode is not None)
        return controller_party(build, control_rate, work_dir, None, seed)

    monkeypatch.setattr("mechsim.testing.core_driver.controller_party", ignoring_mode)
    case = mode_case("G1", "emulated", tmp_path / "case")
    before = renode_sessions(session_root())
    with pytest.raises(AssertionError, match="an emulated run created 0 Renode sessions"):
        timed_run(case, tmp_path / "out", "emulated")
    assert asked == [True]
    assert renode_sessions(session_root()) == before


@pytest.mark.req("CTL-015")
def test_the_tick_bound_is_the_board_layers_tenth_of_a_period() -> None:
    """Brief M4-K4d: 64 MHz SysTick, 64000 cycles per 1 kHz period, e = T/10 (ADR 0019 decision 2, FW-035)."""
    assert tick_bound_cycles() == 6400
    assert tick_bound_cycles(500) == 12800


@pytest.mark.req("CTL-015")
def test_the_worst_tick_file_is_read_with_its_share_of_the_bound(tmp_path: Path) -> None:
    (tmp_path / "worst-tick.txt").write_text(
        "tick_cycles 5120\ntick_period 15101\nburst_end_cycles 7275\nburst_period 2\n", encoding="utf-8"
    )
    worst = read_worst_tick(tmp_path)
    assert worst == WorstTick(5120, 15101, 7275, 2)
    assert worst.summary() == (
        "worst tick 5120 cycles in period 15101 (run_for calls since load, not seconds: a held or frozen tick runs "
        "none), 80.0 % of the 6400-cycle bound; worst burst end 7275 cycles in period 2"
    )
    # K4d's review: the period index is a count, never printed as a time.
    assert " s)" not in worst.summary()
    assert "15.101" not in worst.summary()


@pytest.mark.req("CTL-015")
def test_the_worst_tick_file_written_at_load_reads_zeros(tmp_path: Path) -> None:
    """Brief M5-K5c: a run that ends before any tick has the file the runtime wrote at load."""
    (tmp_path / "worst-tick.txt").write_text(
        "tick_cycles 0\ntick_period 0\nburst_end_cycles 0\nburst_period 0\n", encoding="utf-8"
    )
    assert read_worst_tick(tmp_path) == WorstTick(0, 0, 0, 0)


@pytest.mark.req("CTL-015")
def test_an_absent_worst_tick_file_fails_by_name(tmp_path: Path) -> None:
    """Brief M5-K5c: absent only when a write failed (the runtime removes the file then), named, never a bare error."""
    with pytest.raises(AssertionError, match=r"worst-tick\.txt: absent: a write of the worst-tick file failed"):
        read_worst_tick(tmp_path)


@pytest.mark.req("CTL-015")
@pytest.mark.parametrize(
    "text",
    [
        "tick_cycles 1\ntick_period 2\nburst_end_cycles 3\n",
        "tick_period 2\ntick_cycles 1\nburst_end_cycles 3\nburst_period 4\n",
        "",
    ],
    ids=["short", "out-of-order", "empty"],
)
def test_a_malformed_worst_tick_file_fails(text: str, tmp_path: Path) -> None:
    (tmp_path / "worst-tick.txt").write_text(text, encoding="utf-8")
    with pytest.raises(AssertionError, match=r"worst-tick\.txt"):
        read_worst_tick(tmp_path)


@pytest.mark.req("CTL-015")
@pytest.mark.req("FW-035")
@pytest.mark.parametrize(("name", "baseline"), [("G1", True), ("G12", False)])
def test_a_case_is_copied_with_its_mode_and_without_its_baseline(name: str, baseline: bool, tmp_path: Path) -> None:
    """G1 carries a baseline line, G12 none (brief M5-K5); both copy with the mode set and every other line kept."""
    text = (GANTRY / f"{name}.yaml").read_text(encoding="utf-8")
    assert ("\nbaseline: baseline.yaml\n" in text) == baseline
    copied = mode_case(name, "emulated", tmp_path).read_text(encoding="utf-8")
    assert copied.count("\ncontroller_mode: emulated\n") == 1
    assert "controller_mode: native" not in copied
    assert "baseline:" not in copied
    expected = [line for line in text.splitlines() if not line.startswith("baseline:")]
    assert copied.splitlines() == [
        line.replace("controller_mode: native", "controller_mode: emulated") for line in expected
    ]


@pytest.mark.req("CTL-015")
@pytest.mark.parametrize(
    "text",
    [
        "id: X\nseed: 1\n",
        "id: X\ncontroller_mode: native\ncontroller_mode: native\n",
        "id: X\ncontroller_mode: native\n\nbaseline: baseline.yaml\n\nbaseline: baseline.yaml\n",
        "id: X\ncontroller_mode: native\nbaseline: other.yaml\n",
    ],
)
def test_a_case_without_one_mode_line_or_with_another_baseline_is_refused(text: str) -> None:
    with pytest.raises(AssertionError):
        mode_text(text, "X", "emulated")


@pytest.mark.req("FW-035")
def test_the_tick_budget_is_four_fifths_of_the_bound() -> None:
    assert tick_budget_cycles() == 5120
    assert tick_budget_cycles(500) == 10240


@pytest.mark.req("FW-035")
@pytest.mark.parametrize(("cycles", "over"), [(0, False), (4400, False), (5120, False), (5121, True), (6400, True)])
def test_a_worst_tick_over_the_budget_and_only_over_it_fails(cycles: int, over: bool) -> None:
    assert over_budget(cycles) is over
    assert over_budget(10240, 500) is False
    assert over_budget(10241, 500) is True


@pytest.mark.req("FW-035")
@pytest.mark.parametrize(
    ("reason", "end", "reached"),
    [
        ("end_time", 30.0, True),
        ("end_time", 29.999, True),
        ("end_time", 30.001, True),
        ("end_time", 29.998, False),
        ("end_time", 8.002, False),
        ("end_time", None, False),
        ("max_duration", 30.0, False),
        ("integrity_halt", 30.0, False),
        ("run_error", 14.002, False),
        (None, 30.0, False),
    ],
)
def test_a_run_reached_its_end_only_by_the_end_time_within_one_tick(
    reason: str | None, end: float | None, reached: bool
) -> None:
    assert reached_end(reason, end, 30.0) is reached
