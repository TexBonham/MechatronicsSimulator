"""Shipped cases run through the runner in a chosen controller mode (ADR 0019; brief M4-R2d): a case file of a suite
folder (the gantry's by default, the arm's `ARM` since brief M5-A2) copied with its `controller_mode` switched and
its baseline line dropped (the copy lies outside the suite), each run timed in wall seconds. Which runtime ran is
proven by what only the emulated one leaves (brief M4-R3b): its session
directory `<work_dir>/renode-controller/<pid>-<n>/` with the Renode child's `renode.log` (`core/controller/CLAUDE.md`);
the archive's `controller_mode` is copied from the case file, so it shows only what the run asked for. An emulated run
also leaves the runtime's `worst-tick.txt` there: the largest tick and burst-end cycles the board layer's debug block
showed, each with its period (brief M4-K4d), read against the H7 board layer's tick bound e = T/10 (ADR 0019
decision 2; `firmware/board/stm32h7/board_blocks.h`)."""

from __future__ import annotations

import os
import re
import shutil
import time
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from mechsim.record import RunArchive
from mechsim.record.layout import PINS
from mechsim.record.tick import RecordedEvent
from mechsim.testing.core_driver import RecordArchiver, core_services
from mechsim.testing.core_wiring import work_directory
from mechsim.testing.runner import RunResult, run_case
from mechsim.testing.schema import ROOT

GANTRY = ROOT / "test_cases" / "gantry"
ARM = ROOT / "test_cases" / "arm"
# Cases driven for a measurement only, in no suite and no baseline (brief M6-F1).
EVIDENCE = ROOT / "tests" / "acceptance" / "cases"
NATIVE_LINE = "controller_mode: native\n"
BASELINE_LINE = "\nbaseline: baseline.yaml\n"
PIN_SHIFTS = (0, 1)
QUIET_KINDS = ("bus_transaction", "approximation")
SESSIONS = "renode-controller"
WORST_TICK_FILE = "worst-tick.txt"
WORST_TICK_KEYS = ("tick_cycles", "tick_period", "burst_end_cycles", "burst_period")
BOARD_BLOCKS = ROOT / "firmware" / "board" / "stm32h7" / "board_blocks.h"
GANTRY_TICK_HZ = 1000


def mode_text(text: str, name: str, mode: str) -> str:
    """A case file's text with its one `controller_mode: native` line set to `mode` and its baseline line, when
    it has one, dropped (a baseline holds native runs; G12 has none, brief M5-K5); no other baseline line may stay."""
    assert text.count(NATIVE_LINE) == 1, name
    assert text.count(BASELINE_LINE) <= 1, name
    text = text.replace(NATIVE_LINE, f"controller_mode: {mode}\n").replace(BASELINE_LINE, "\n")
    assert re.search(r"^baseline:", text, re.MULTILINE) is None, name
    return text


def mode_case(name: str, mode: str, directory: Path, folder: Path = GANTRY) -> Path:
    """`<folder>/<name>.yaml` (`test_cases/gantry/` by default) as `<directory>/<name>_<mode>.yaml` with
    `controller_mode: <mode>`."""
    text = mode_text((folder / f"{name}.yaml").read_text(encoding="utf-8"), name, mode)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{name}_{mode}.yaml"
    path.write_text(text, encoding="utf-8")
    return path


def board_define(name: str) -> int:
    """An unsigned integer `#define` of the H7 board layer's `board_blocks.h`."""
    found = re.findall(rf"^#define {name} (\d+)u$", BOARD_BLOCKS.read_text(encoding="utf-8"), re.MULTILINE)
    assert len(found) == 1, f"{BOARD_BLOCKS}: {name} defined {len(found)} times"
    return int(found[0])


def tick_bound_cycles(tick_hz: int = GANTRY_TICK_HZ) -> int:
    """The board layer's bound on a tick, e = T/10 in SysTick cycles: 6400 at 64 MHz and 1 kHz."""
    period = board_define("MECHSIM_H7_SYSTICK_HZ") // tick_hz
    return period // board_define("MECHSIM_H7_BOUND_DIVISOR")


def tick_budget_cycles(tick_hz: int = GANTRY_TICK_HZ) -> int:
    """A firmware's tick budget emulated, 80 % of the bound: 5120 cycles at 1 kHz (fw.md Open parameters, tick budget,
    FW-035 for the gantry; FW-070 for the arm)."""
    return (4 * tick_bound_cycles(tick_hz)) // 5


def over_budget(tick_cycles: int, tick_hz: int = GANTRY_TICK_HZ) -> bool:
    """A worst tick over the emulated budget: a failure in G1 to G4 and G12 emulated (FW-035) and A3 emulated
    (FW-070)."""
    return tick_cycles > tick_budget_cycles(tick_hz)


def reached_end(end_reason: str | None, end_time: float | None, at_s: float, tick_hz: int = GANTRY_TICK_HZ) -> bool:
    """A run ended by its case's end time `at_s`, within one tick of it, so a run that ended early cannot pass a
    worst-tick budget on fewer ticks (brief M5-K5b)."""
    if end_reason != "end_time" or end_time is None:
        return False
    return abs(round(end_time * tick_hz) - round(at_s * tick_hz)) <= 1


@dataclass(frozen=True)
class WorstTick:
    """The runtime's largest tick and burst-end cycles of one run, each with the period it was read after: the count of
    the runtime's `run_for` calls since load, which is not the run's time (a tick held in reset or frozen runs no
    period, and the tick at t = 0 runs period 1; brief M5-K5c)."""

    tick_cycles: int
    tick_period: int
    burst_end_cycles: int
    burst_period: int

    def summary(self, tick_hz: int = GANTRY_TICK_HZ) -> str:
        bound = tick_bound_cycles(tick_hz)
        return (
            f"worst tick {self.tick_cycles} cycles in period {self.tick_period} (run_for calls since load, not "
            f"seconds: a held or frozen tick runs none), {100.0 * self.tick_cycles / bound:.1f} % of the {bound}-cycle "
            "bound; worst burst end "
            f"{self.burst_end_cycles} cycles in period {self.burst_period}"
        )


def read_worst_tick(session: Path) -> WorstTick:
    """`<session>/worst-tick.txt`, four `<key> <value>` lines in `WORST_TICK_KEYS` order. The runtime writes it at load
    with zeros, so a run that ended before any tick has it; it is absent only when a write failed, which the runtime
    reports on stderr, removing the file rather than leaving it stale (brief M5-K5c)."""
    path = session / WORST_TICK_FILE
    assert path.is_file(), f"{path}: absent: a write of the worst-tick file failed (the runtime's stderr names it)"
    lines = path.read_text(encoding="utf-8").splitlines()
    pairs = [line.split(" ") for line in lines]
    assert [pair[0] for pair in pairs] == list(WORST_TICK_KEYS), f"{session / WORST_TICK_FILE}: {lines}"
    return WorstTick(*(int(pair[1]) for pair in pairs))


@dataclass(frozen=True)
class TimedRun:
    result: RunResult
    wall_s: float
    worst: WorstTick | None = None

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
    wall_s = time.monotonic() - start
    assert result.archive is not None, f"{case.name} ({mode}): the run wrote no archive: {result.score.error}"
    created = check_runtime_sessions(sessions, before, renode_sessions(sessions), mode)
    check_archive_mode(result.archive, mode)
    worst = None
    if created is not None:
        worst = read_worst_tick(sessions / created)
    return TimedRun(result, wall_s, worst)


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


def check_runtime_sessions(root: Path, before: set[str], after: set[str], mode: str) -> str | None:
    """An emulated run created exactly one session directory (`after` less `before`) whose `renode.log` exists and is
    non-empty, returned by name; any other run created none."""
    created = sorted(after - before)
    if mode != "emulated":
        assert created == [], f"a {mode} run created Renode sessions {created} under {root}"
        return None
    assert len(created) == 1, f"an emulated run created {len(created)} Renode sessions under {root}, not 1: {created}"
    log = root / created[0] / "renode.log"
    assert log.is_file(), f"an emulated run's session {created[0]} has no renode.log: {log}"
    assert log.stat().st_size > 0, f"an emulated run's session {created[0]} has an empty renode.log: {log}"
    return created[0]


def remove_leftover_sessions(root: Path, leftovers: frozenset[str]) -> None:
    """Removes the `leftovers` still under `root`: an ended process's sessions under the pid this one reuses, which
    the runtime would reuse (its counter starts at 0 in each process), so that a session this run makes is new."""
    for name in sorted(leftovers & renode_sessions(root)):
        shutil.rmtree(root / name)


def check_archive_mode(archive: Path, mode: str) -> None:
    with RunArchive(archive) as reader:
        recorded = reader.identity.controller_mode
    assert recorded == mode, f"{archive}: the archive records controller_mode {recorded!r}, the run asked for {mode!r}"


def run_mode(name: str, mode: str, directory: Path, folder: Path = GANTRY) -> TimedRun:
    return timed_run(mode_case(name, mode, directory / "case", folder), directory / "archive", mode)


def rows_off(native: np.ndarray, emulated: np.ndarray, shift: int) -> np.ndarray:
    """The rows where the whole emulated series is not the native one `shift` rows late: the first `shift` rows are held
    against the native series' first row (the level before any tick's outputs), and the native series' last `shift` rows
    have no emulated row left to be read in. The two series have one length."""
    assert native.shape == emulated.shape, (native.shape, emulated.shape)
    late = np.concatenate((np.repeat(native[:1], shift), native[: len(native) - shift]))
    return np.asarray(np.nonzero(emulated != late)[0])


def series_shift(native: np.ndarray, emulated: np.ndarray) -> int | None:
    """CTL-015's comparison of one recorded pin (owner's ruling 2026-12-22): 0 when the whole series are equal row for
    row, 1 when the whole emulated series is the native one exactly one tick late (the startup hold, CTL-029), None
    for anything else, a series of another length included."""
    if native.shape != emulated.shape:
        return None
    for shift in PIN_SHIFTS:
        if len(rows_off(native, emulated, shift)) == 0:
            return shift
    return None


# What a CTL-015 line with a pin over its bound says of itself: the job that prints it passes (brief M6-F1 review, L4).
OPEN_FINDING = "OPEN FINDING, not a pass: CTL-015's pin half is a strict xfail stub until the owner sets its rule"


@dataclass(frozen=True)
class PinAgreement:
    """One recorded pin signal of a native and an emulated run: its whole-series shift, and at each shift of
    `PIN_SHIFTS` the number of rows off and, when there are any, the first and last of them as
    (row, native value, emulated value), the native value read `shift` rows earlier."""

    signal: str
    rows: int
    shift: int | None
    off: tuple[int, ...]
    ends: tuple[tuple[tuple[int, float, float], ...], ...]

    def line(self, case: str) -> str:
        """One CI log line for a pin that differs row for row (brief M6-F1 item 5): the ID, the case, the pin, the rows
        off at each shift against the bound 0, and for a pin over it at both that the finding is open."""
        verdict = {0: "equal row for row", 1: "one tick late", None: "NEITHER equal row for row NOR one tick late"}
        parts = []
        for shift, count, ends in zip(PIN_SHIFTS, self.off, self.ends, strict=True):
            text = f"shift {shift}: {count} of {self.rows} rows off"
            if ends:
                spots = ", ".join(f"row {row} native {ours!r} emulated {theirs!r}" for row, ours, theirs in ends)
                text += f" ({spots})"
            parts.append(text)
        text = f"CTL-015 {case} pin {self.signal}: {verdict[self.shift]}; {'; '.join(parts)}; bound 0 at one shift"
        if self.shift is None:
            text += f"; {OPEN_FINDING}"
        return text


def pin_counts(pins: list[PinAgreement]) -> str:
    """The pin half of a case's CTL-015 line: how many pins agree at each whole-series shift, those at neither against
    their bound of none, and with any there that the finding is open."""
    shifts = [pin.shift for pin in pins]
    neither = shifts.count(None)
    text = (
        f"{len(pins)} pins: {shifts.count(0)} equal row for row, {shifts.count(1)} one tick late, {neither} neither "
        "(bound 0)"
    )
    if neither > 0:
        text += f"; {OPEN_FINDING}"
    return text


def pin_agreement(signal: str, native: np.ndarray, emulated: np.ndarray) -> PinAgreement:
    off: list[int] = []
    ends: list[tuple[tuple[int, float, float], ...]] = []
    for shift in PIN_SHIFTS:
        rows = rows_off(native, emulated, shift)
        off.append(len(rows))
        spots: list[int] = []
        if len(rows) > 0:
            spots = sorted({int(rows[0]), int(rows[-1])})
        ends.append(tuple((row, float(native[max(row - shift, 0)]), float(emulated[row])) for row in spots))
    return PinAgreement(signal, len(native), series_shift(native, emulated), tuple(off), tuple(ends))


def pin_agreements(native: Path, emulated: Path) -> list[PinAgreement]:
    """Every recorded pin signal (the archive's pin group) of two archives with the same pins, in record order."""
    with RunArchive(native) as ours, RunArchive(emulated) as theirs:
        assert ours.named(PINS) == theirs.named(PINS)
        return [
            pin_agreement(
                signal,
                np.asarray(ours.series(f"{PINS}/{signal}").values),
                np.asarray(theirs.series(f"{PINS}/{signal}").values),
            )
            for signal in ours.named(PINS)
        ]


def plant_events(archive: Path) -> list[RecordedEvent]:
    """The run's events other than bus transactions and approximation lines, in record order."""
    with RunArchive(archive) as reader:
        return [event for _, event in reader.events() if event.kind not in QUIET_KINDS]


# This process's sessions present at import, during collection, before it made any: ended processes' leftovers.
LEFTOVER_SESSIONS = frozenset(renode_sessions(session_root()))
