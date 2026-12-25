"""How much faster than real time a shipped case runs (ENG-029).

Usage: uv run python tools/realtime_factor.py [case.yaml ...] [--repeats N]

Runs each case (default: every case under test_cases/) the way `mechsim run` does, archive included, with no
subscriber, and prints one line per case and one with where its time went. Two factors, both simulated time over wall
time:

- engine: over the time inside the physics party's steps (the engine's solve, and applying the tick's inputs);
- run: over the time from the kernel's first tick to the closed archive. Start-up (loading, building, compiling the
  firmware host library, wiring) and the scoring after the archive are reported apart.

The engine is timed with every party of the kernel wrapped in a Python one that times its step, which costs the run a
few microseconds a tick and the engine's own time nothing; the run is timed plain. The work of a case is the same in
every repeat (invariant 4) and a busy neighbour can only add to it, so the engine's reading is the smallest of the
repeats. The run's is one more run's, or, where `plain` is off, the wrapped one's own. The CPU time of the thread inside
the engine's steps is printed beside its wall time: a wall time well above it was taken on a machine that was not free.
"""

from __future__ import annotations

import argparse
import sys
import tempfile
import time
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

from mechsim import _core as core
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import case_files, run_case

ROOT = Path(__file__).resolve().parents[1]
CASES = ROOT / "test_cases"
ENGINE = "physics"
NANO = 1e-9


class MeasurementError(RuntimeError):
    """A case that did not run to its end: its times mean nothing."""


@dataclass
class Clock:
    """Nanoseconds inside one party: its steps by wall and by CPU, its exchange with the kernel (inputs, outputs and
    recorder row) by wall."""

    step: int = 0
    step_cpu: int = 0
    exchange: int = 0


class TimedParty(core.Party):  # type: ignore[misc]
    """A party that passes every call to `inner` and times it."""

    def __init__(self, inner: Any, clock: Clock) -> None:
        super().__init__()
        self._inner = inner
        self._clock = clock

    def name(self) -> str:
        return str(self._inner.name())

    def nominal_rate(self) -> Any:
        return self._inner.nominal_rate()

    def published(self) -> list[str]:
        return list(self._inner.published())

    def consumed(self) -> list[str]:
        return list(self._inner.consumed())

    def role(self) -> Any:
        return self._inner.role()

    def set_seed(self, child_seed: int) -> None:
        self._inner.set_seed(child_seed)

    def start(self, base_rate: Any) -> None:
        self._inner.start(base_rate)

    def finished(self) -> bool:
        return bool(self._inner.finished())

    def step(self, t: Any, dt: Any) -> None:
        cpu = time.thread_time_ns()
        wall = time.perf_counter_ns()
        self._inner.step(t, dt)
        self._clock.step += time.perf_counter_ns() - wall
        self._clock.step_cpu += time.thread_time_ns() - cpu

    def read_inputs(self, inputs: Any) -> None:
        wall = time.perf_counter_ns()
        self._inner.read_inputs(inputs)
        self._clock.exchange += time.perf_counter_ns() - wall

    def write_outputs(self, outputs: Any) -> None:
        wall = time.perf_counter_ns()
        self._inner.write_outputs(outputs)
        self._clock.exchange += time.perf_counter_ns() - wall

    def record(self, row: Any) -> None:
        wall = time.perf_counter_ns()
        self._inner.record(row)
        self._clock.exchange += time.perf_counter_ns() - wall

    def on_fault(self, fault: Any) -> None:
        # The binding offers no on_fault of a built-in party. A faulted run is refused by `timed_run`.
        pass


@dataclass
class Marks:
    """Instants of one run (perf_counter seconds) and the party clocks of a wrapped one."""

    first_tick: float = 0.0
    last_tick: float = 0.0
    driven: float = 0.0
    archiving: float = 0.0
    archived: float = 0.0
    parties: dict[str, Clock] = field(default_factory=dict)


class MarkedKernel:
    """The kernel with its run's ends marked and, when `wrap`, each party timed."""

    def __init__(self, inner: Any, marks: Marks, wrap: bool) -> None:
        self._inner = inner
        self._marks = marks
        self._wrap = wrap

    def __getattr__(self, name: str) -> Any:
        return getattr(self._inner, name)

    def register_party(self, party: Any) -> None:
        if self._wrap:
            clock = self._marks.parties.setdefault(str(party.name()), Clock())
            party = TimedParty(party, clock)
        self._inner.register_party(party)

    def run(self, end: Any, sink: Any) -> Any:
        self._marks.first_tick = time.perf_counter()
        report = self._inner.run(end, sink)
        self._marks.last_tick = time.perf_counter()
        return report


class MarkedDriver:
    """The run's driver with its return marked: the recording is built when `run` ends."""

    def __init__(self, inner: Any, marks: Marks) -> None:
        self._inner = inner
        self._marks = marks

    def __getattr__(self, name: str) -> Any:
        return getattr(self._inner, name)

    def run(self, end: Any) -> Any:
        report = self._inner.run(end)
        self._marks.driven = time.perf_counter()
        return report


class MarkedArchiver:
    def __init__(self, inner: Any, marks: Marks) -> None:
        self._inner = inner
        self._marks = marks

    def design_files(self, path: Path) -> tuple[tuple[str, bytes], ...] | None:
        files: tuple[tuple[str, bytes], ...] | None = self._inner.design_files(path)
        return files

    def write(self, path: Path, recording: Any, metadata: Any) -> str:
        self._marks.archiving = time.perf_counter()
        digest = str(self._inner.write(path, recording, metadata))
        self._marks.archived = time.perf_counter()
        return digest


@contextmanager
def marked_kernels(marks: Marks, wrap: bool) -> Iterator[None]:
    """`mechsim._core.make_kernel`, by which the driver makes the run's kernel, giving a marked one meanwhile."""
    original = core.make_kernel

    def make_kernel(config: Any) -> MarkedKernel:
        return MarkedKernel(original(config), marks, wrap)

    vars(core)["make_kernel"] = make_kernel
    try:
        yield
    finally:
        del vars(core)["make_kernel"]


@dataclass(frozen=True)
class Timing:
    """Seconds of one case: simulated, inside the engine's steps, and each part of the run."""

    case: str
    design: str
    ticks: int
    simulated: float
    engine: float
    engine_cpu: float
    parties: tuple[tuple[str, float], ...]
    start_up: float
    ticking: float
    recording: float
    evaluating: float
    archiving: float
    scoring: float

    @property
    def run(self) -> float:
        """From the first tick to the closed archive."""
        return self.ticking + self.recording + self.evaluating + self.archiving

    @property
    def engine_factor(self) -> float:
        return self.simulated / self.engine

    @property
    def run_factor(self) -> float:
        return self.simulated / self.run

    def line(self) -> str:
        slower = ""
        if self.run_factor < 1.0:
            slower = "  THE RUN IS SLOWER THAN REAL TIME"
        return (
            f"ENG-029 {self.design} {self.case}: engine {self.engine_factor:.2f} x real time, "
            f"run {self.run_factor:.2f} x; {self.simulated:.3f} s simulated in {self.ticks} ticks, engine "
            f"{self.engine:.3f} s ({self.engine_cpu:.3f} s CPU), run {self.run:.3f} s{slower}"
        )

    def split(self) -> str:
        parts = ", ".join(f"{name} {seconds:.3f}" for name, seconds in self.parties)
        return (
            f"  {self.case} seconds: ticking {self.ticking:.3f} (inside the parties, wrapped run: {parts}), recording "
            f"{self.recording:.3f}, integrity {self.evaluating:.3f}, archive {self.archiving:.3f}; apart: start-up "
            f"{self.start_up:.3f}, scoring {self.scoring:.3f}"
        )


def timed_run(case: Path, wrap: bool) -> Timing:
    marks = Marks()
    services = core_services()
    services = replace(
        services,
        driver=lambda: MarkedDriver(core_services().driver(), marks),
        archiver=MarkedArchiver(services.archiver, marks),
    )
    with tempfile.TemporaryDirectory() as folder, marked_kernels(marks, wrap):
        began = time.perf_counter()
        result = run_case(case, services, None, Path(folder))
        ended = time.perf_counter()
    if result.report is None or result.report.errored or result.archive is None:
        raise MeasurementError(f"{case.name}: did not run to its end: {result.score}")
    engine = Clock()
    parties: list[tuple[str, float]] = []
    for name, clock in marks.parties.items():
        parties.append((name, clock.step * NANO))
        parties.append((f"{name} exchange", clock.exchange * NANO))
        if name == ENGINE:
            engine = clock
    return Timing(
        case=case.stem,
        design=case.parent.name,
        ticks=int(result.report.end_tick),
        simulated=result.report.end_time,
        engine=engine.step * NANO,
        engine_cpu=engine.step_cpu * NANO,
        parties=tuple(parties),
        start_up=marks.first_tick - began,
        ticking=marks.last_tick - marks.first_tick,
        recording=marks.driven - marks.last_tick,
        evaluating=marks.archiving - marks.driven,
        archiving=marks.archived - marks.archiving,
        scoring=ended - marks.archived,
    )


def measure(case: Path, repeats: int, plain: bool = True) -> Timing:
    """The engine and the parties from the wrapped run whose engine time is the smallest of `repeats`, the rest from
    one plain run after them. Without `plain` everything is that wrapped run's, enough where the engine's own time
    hides a few microseconds a tick."""
    if repeats < 1:
        raise ValueError(f"repeats {repeats}: at least 1")
    runs = [timed_run(case, True) for _ in range(repeats)]
    fastest = min(runs, key=lambda timing: timing.engine)
    if fastest.engine <= 0.0:
        raise MeasurementError(f"{case.name}: no time inside a party named '{ENGINE}'")
    whole = fastest
    if plain:
        whole = timed_run(case, False)
        runs.append(whole)
    if len({(timing.ticks, timing.simulated) for timing in runs}) != 1:
        raise MeasurementError(f"{case.name}: the repeats simulated different times")
    return replace(whole, engine=fastest.engine, engine_cpu=fastest.engine_cpu, parties=fastest.parties)


def shipped_cases() -> list[Path]:
    """Every case file of every folder under test_cases/, in folder then natural order."""
    return [path for folder in sorted(CASES.iterdir()) if folder.is_dir() for path in case_files(folder)]


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="realtime_factor", description="Real-time factors of whole runs (ENG-029).")
    parser.add_argument("cases", nargs="*", type=Path, help="case files; default every shipped case")
    parser.add_argument(
        "--repeats", type=int, default=3, help="engine readings per case, the smallest counts (default 3)"
    )
    arguments = parser.parse_args(argv)
    cases = list(arguments.cases) or shipped_cases()
    slowest: Timing | None = None
    for case in cases:
        timing = measure(case.resolve(), arguments.repeats)
        sys.stdout.write(f"{timing.line()}\n{timing.split()}\n")
        sys.stdout.flush()
        if slowest is None or timing.engine_factor < slowest.engine_factor:
            slowest = timing
    if slowest is not None:
        sys.stdout.write(f"slowest engine: {slowest.design} {slowest.case}, {slowest.engine_factor:.2f} x real time\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
