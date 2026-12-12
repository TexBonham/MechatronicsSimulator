"""Whole-run determinism on the first bus-bound design with bus corruption (INV-004, REC-022, SIG-041; brief M4-K3b).

G1 (the gantry's shortest case, 2 s; its firmware reads the IMU over I2C every tick from its first, FW-060) run twice
through the runner with two `bus_corrupt` windows on the IMU gives byte-identical archives, and the two windows'
corrupted bytes differ: SIG-041 seeds each window's generator by its index among the component's windows.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import replace
from fractions import Fraction
from pathlib import Path

import pytest

from mechsim.record import RunArchive, archives_identical
from mechsim.testing.core_driver import RecordArchiver, core_services
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT

CASE = ROOT / "test_cases" / "gantry" / "G1.yaml"
BUS = "sensor_i2c"
CONTROL_HZ = 1000
FRACTION = "0.5"
FIRST = (500, 700)
SECOND = (1200, 1400)
BURST_READ = 12


def _corrupt_case(directory: Path) -> Path:
    text = CASE.read_text(encoding="utf-8")
    baseline = "\nbaseline: baseline.yaml\n"
    assert text.count(baseline) == 1
    assert "\nfaults:" not in text
    text = text.replace(baseline, "\n")
    text += "faults:\n"
    for start, end in (FIRST, SECOND):
        text += (
            f"  - kind: bus_corrupt\n    target: imu\n    start: {start} ms\n    end: {end} ms\n"
            f'    fraction: "{FRACTION}"\n'
        )
    directory.mkdir(parents=True)
    path = directory / "G1_bus_corrupt.yaml"
    path.write_text(text, encoding="utf-8")
    return path


def _reads(archive_path: Path) -> list[tuple[int, tuple[int, ...]]]:
    """(start tick, corrupted byte indices) of each IMU burst read on the bus, in record order."""
    reads: list[tuple[int, tuple[int, ...]]] = []
    with RunArchive(archive_path) as archive:
        for _, event in archive.events():
            if event.source != BUS or event.kind != "bus_transaction":
                continue
            words = event.detail.split()
            if words[words.index("read") + 1] != str(BURST_READ):
                continue
            start = round(float(words[words.index("start") + 1]) * CONTROL_HZ)
            corrupted: tuple[int, ...] = ()
            if "corrupt" in words:
                corrupted = tuple(int(index) for index in words[words.index("corrupt") + 1].split(","))
            reads.append((start, corrupted))
    return reads


def _in(window: tuple[int, int], reads: Sequence[tuple[int, tuple[int, ...]]]) -> list[tuple[int, ...]]:
    return [corrupted for start, corrupted in reads if window[0] <= start < window[1]]


@pytest.mark.req("INV-004")
@pytest.mark.req("REC-022")
@pytest.mark.req("SIG-041")
def test_inv_004_gantry_bus_corrupt_run_twice_gives_identical_archives(tmp_path: Path) -> None:
    """G1 with two 200-tick `bus_corrupt` windows on the IMU, run twice through the runner, gives byte-identical
    archives (invariant 4), corrupts read bytes only in reads starting inside a window, and draws each window's
    corruption from its own generator.

    Derivation of the checks (no bound here is fitted to a run):
    - FW-060: the firmware issues one 12-byte burst read on every tick with no read outstanding, and its 138 clocks
      at 400 kHz (345 us) end before the next 1 ms tick, so each tick's read starts at the tick (SIG-042) and a window
      [n0, n1) of ticks holds n1 - n0 = 200 reads.
    - SIG-041: a read belongs to a window when its start lies in [start, end); outside the windows no byte is
      replaced.
    - Each read byte is replaced with probability p = 1/2, one independent draw per byte, so a window's replaced-byte
      count over n = 200 x 12 = 2400 bytes is binomial(n, p): mean n p = 1200, sigma sqrt(n p (1 - p)) =
      sqrt(600) = 24.49. The check is five sigma, |count - 1200| <= 122.47, so 1078 to 1322 (strictly within 1077
      and 1323); a correct generator fails it with probability about 5.7e-7 per window (two-sided normal tail at
      five sigma), while a generator that skips the window, replaces every byte or draws with the wrong fraction
      lands far outside it.
    - Two windows drawing independent sequences give the same 2400-bit pattern with probability 2^-2400. Had the two
      windows shared one seed they would draw the same sequence over the same 200 reads of 12 bytes, and the
      patterns would be equal; so the patterns differ.
    - The archives' identity covers the reply bytes themselves: the pin inputs' digest holds each tick's bus replies
      (REC-028, M4-K3c), so a corrupted byte that differed between the runs would differ in the digest data set.
    """
    case = _corrupt_case(tmp_path / "case")
    services = core_services()
    assert isinstance(services.archiver, RecordArchiver)
    services = replace(services, archiver=services.archiver.for_run(services.designs_root, [case]))
    first = run_case(case, services, None, tmp_path / "first")
    second = run_case(case, services, None, tmp_path / "second")
    assert first.archive is not None
    assert second.archive is not None
    report = archives_identical(first.archive, second.archive)
    print(f"G1 bus_corrupt run-twice: identical={report.identical} content_identical={report.content_identical}")
    assert report.identical, report.first_difference

    reads = _reads(first.archive)
    for start, corrupted in reads:
        inside = FIRST[0] <= start < FIRST[1] or SECOND[0] <= start < SECOND[1]
        if not inside:
            assert corrupted == (), (start, corrupted)
        for index in corrupted:
            assert 0 <= index < BURST_READ, (start, corrupted)
    first_window = _in(FIRST, reads)
    second_window = _in(SECOND, reads)
    replaced = (sum(len(c) for c in first_window), sum(len(c) for c in second_window))
    print(
        f"reads in the windows {len(first_window)}, {len(second_window)} (expected {FIRST[1] - FIRST[0]}, "
        f"{SECOND[1] - SECOND[0]}); bytes replaced {replaced[0]}, {replaced[1]} of {BURST_READ * len(first_window)} "
        f"each (expected half)"
    )
    assert len(first_window) == FIRST[1] - FIRST[0]
    assert len(second_window) == SECOND[1] - SECOND[0]
    trials = BURST_READ * (FIRST[1] - FIRST[0])
    probability = float(Fraction(FRACTION))
    mean = trials * probability
    sigma = math.sqrt(trials * probability * (1.0 - probability))
    print(f"replaced-byte bound: {mean} +- 5 x {sigma:.4f} = [{mean - 5.0 * sigma:.2f}, {mean + 5.0 * sigma:.2f}]")
    assert abs(replaced[0] - mean) <= 5.0 * sigma, replaced
    assert abs(replaced[1] - mean) <= 5.0 * sigma, replaced
    assert first_window != second_window
