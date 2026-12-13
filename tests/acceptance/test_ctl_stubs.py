"""CTL acceptance tier: G1 to G4 with the same firmware in native and emulated mode (CTL-015; ADR 0019; brief M4-R2d).

CTL-015's cross-mode tolerance is not set (the owner's, `docs/spec/ctl.md`), so the test asserts each case's own pass
criteria in both modes, as native mode is judged, and records every difference with its size: each criterion's
measured value and worst time, each recorded pin signal, and each controller, operator and fault event's tick (where
a period's transmitted UART bytes land, ADR 0019 decision 3); and the wall time of each emulated case against R2's
prediction of 7.5 to 12.5 minutes for the four (ADR 0019 decision 6); and each emulated case's worst tick against the
board layer's bound e = T/10, so the margin shows at every run (brief M4-K4d; the board layer's flag stays the
failure)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from mechsim.record import RunArchive
from mechsim.record.layout import NAMED_GROUPS
from tests.acceptance.emulated_support import TimedRun, plant_events, run_mode

CASES = ("G1", "G2", "G3", "G4")
PREDICTED_S = (7.5 * 60.0, 12.5 * 60.0)
PINS = NAMED_GROUPS[0]


def _criteria_lines(name: str, native: TimedRun, emulated: TimedRun) -> list[str]:
    lines: list[str] = []
    for ours, theirs in zip(native.result.score.criteria, emulated.result.score.criteria, strict=True):
        assert ours.name == theirs.name
        difference = math.nan
        if ours.measured is not None and theirs.measured is not None:
            difference = theirs.measured - ours.measured
        lines.append(
            f"| {name} | {ours.name} | {ours.status} / {theirs.status} | {ours.measured!r} | {theirs.measured!r} | "
            f"{difference!r} {ours.unit} | {ours.worst_time!r} / {theirs.worst_time!r} |"
        )
    return lines


def _pin_lines(name: str, native: Path, emulated: Path) -> list[str]:
    lines: list[str] = []
    with RunArchive(native) as ours, RunArchive(emulated) as theirs:
        assert ours.named(PINS) == theirs.named(PINS)
        for signal in ours.named(PINS):
            first = ours.series(f"{PINS}/{signal}").values
            second = theirs.series(f"{PINS}/{signal}").values
            assert first.shape == second.shape, signal
            rows = np.nonzero(first != second)[0]
            if len(rows) == 0:
                continue
            largest = float(np.max(np.abs(first - second)))
            lines.append(
                f"| {name} | {signal} | {len(rows)} of {len(first)} rows | first row {int(rows[0])} | "
                f"largest {largest!r} |"
            )
    if len(lines) == 0:
        lines.append(f"| {name} | every recorded pin signal | 0 rows differ | | |")
    return lines


def _event_lines(name: str, native: Path, emulated: Path) -> list[str]:
    ours = plant_events(native)
    theirs = plant_events(emulated)
    lines = [f"| {name} | events | {len(ours)} native, {len(theirs)} emulated | | |"]
    for index in range(max(len(ours), len(theirs))):
        left = "-"
        right = "-"
        shift = "-"
        if index < len(ours):
            left = f"{ours[index].time} {ours[index].kind} {ours[index].detail}"
        if index < len(theirs):
            right = f"{theirs[index].time} {theirs[index].kind} {theirs[index].detail}"
        if index < len(ours) and index < len(theirs):
            shift = str(theirs[index].time - ours[index].time)
        lines.append(f"| {name} | event {index} | {left} | {right} | {shift} ticks |")
    return lines


@pytest.mark.req("CTL-015")
@pytest.mark.renode
def test_ctl_015_g1_to_g4_pass_in_both_modes_and_every_difference_is_recorded(tmp_path: Path) -> None:
    criteria = ["| Case | Criterion | Status native / emulated | Native | Emulated | Difference | Worst time |"]
    pins = ["| Case | Pin signal | Rows differing | First | Largest difference |"]
    events = ["| Case | Event | Native (tick kind detail) | Emulated | Shift |"]
    walls: list[str] = []
    ticks: list[str] = []
    total = 0.0
    failures: list[str] = []
    for name in CASES:
        native = run_mode(name, "native", tmp_path / name / "native")
        emulated = run_mode(name, "emulated", tmp_path / name / "emulated")
        total += emulated.wall_s
        walls.append(f"{name}: emulated {emulated.wall_s:.1f} s, native {native.wall_s:.1f} s")
        assert emulated.worst is not None, name
        ticks.append(f"{name}: {emulated.worst.summary()}")
        for mode, run in (("native", native), ("emulated", emulated)):
            score = run.result.score
            if score.status != "pass":
                failures.append(f"{name} {mode}: {score.status} {score.error} {score.criteria}")
        criteria += _criteria_lines(name, native, emulated)
        pins += _pin_lines(name, native.archive, emulated.archive)
        events += _event_lines(name, native.archive, emulated.archive)
    print("\n".join(["", *criteria, "", *pins, "", *events, "", *walls, "", *ticks]))
    print(
        f"emulated wall time for G1 to G4: {total:.1f} s ({total / 60.0:.2f} min) against R2's prediction "
        f"{PREDICTED_S[0]:.0f} to {PREDICTED_S[1]:.0f} s"
    )
    assert failures == []


@pytest.mark.req("CTL-015")
@pytest.mark.xfail(
    strict=True,
    reason=(
        "stub: the pin-output half of CTL-015 needs the owner's cross-mode tolerance (not set); the differences "
        "are recorded by test_ctl_015_g1_to_g4_pass_in_both_modes_and_every_difference_is_recorded"
    ),
)
def test_ctl_015_recorded_pin_outputs_within_the_cross_mode_tolerance() -> None:
    raise NotImplementedError
